// =====================================================================
// BLUETOOTH BRIDGE v2  (classic ESP32: WROOM / DevKit V1 - NOT an S3!)
// Sends the 16 kHz mono audio received from the S3 over UART to a speaker via Bluetooth A2DP.
// Library: "ESP32-A2DP" (Phil Schatzmann)
//
// v2 CHANGES
//  - CRC8 check on UART packets: a bad packet is dropped instead of causing noise.
//    (kopru.h on the S3 side must also be v2, upload both together!)
//  - Linear resampling 16k -> 44.1k (cleaner sound)
//  - Pre-buffer (~125 ms): the sound does not start choppy
//  - The sound fades out softly when the buffer runs empty (no click)
//  - Clearing the buffer no longer races with the audio task
//  - Uptime / disconnect / CRC / underrun counters are sent to the S3
// =====================================================================

#include "BluetoothA2DPSource.h"
#include <esp_system.h>
#include <esp_gap_bt_api.h>
#include <Preferences.h>

#define RX_PIN  16
#define TX_PIN  17
#define BR_BAUD 921600

BluetoothA2DPSource a2dp;

// =====================================================
// AUDIO BUFFER (single writer: loop, single reader: audio callback)
// =====================================================

#define RB 16384                 // ~1 s at 16 kHz

static int16_t rb[RB];

volatile uint32_t wr = 0;
volatile uint32_t rd = 0;
volatile uint32_t rate = 16000;
volatile uint32_t lastRxMs = 0;

// Request to clear the buffer: only the audio callback writes to rd
volatile bool clearReq = false;
volatile uint32_t clearTo = 0;

static void requestClear() {
  clearTo = wr;
  clearReq = true;
}

// =====================================================
// BLUETOOTH STATE
// =====================================================

static uint8_t target[6] = {0};

volatile bool want = false;
volatile bool targetSet = false;
volatile bool connected = false;

volatile uint32_t scanUntil = 0;

volatile bool attempting = false;
volatile uint32_t attemptMs = 0;
volatile uint32_t connectedAtMs = 0;
volatile int failCount = 0;

// Self-recovery: if the S3 said "stay connected", the bridge looks for the speaker itself
// and restarts if it gets stuck. The target and the request are stored permanently.
Preferences kp;
volatile bool stay = false;        // does the S3 want a connection
volatile int autoTries = 0;        // failed automatic attempts in a row

// Counters (shown on the S3 screen)
volatile uint16_t dropCount = 0;   // dropped while connected
volatile uint16_t crcErr = 0;      // bad UART packets
volatile uint16_t underruns = 0;   // the buffer ran empty while speaking

static esp_reset_reason_t bootReason = ESP_RST_UNKNOWN;

// =====================================================
// CRC8 (poly 0x07) - same as on the S3
// =====================================================

static uint8_t crc8(uint8_t crc, const uint8_t *p, size_t n) {
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// =====================================================
// QUEUE OF FOUND DEVICES
// =====================================================

struct Dev {
  uint8_t mac[6];
  int8_t rssi;
  char name[32];
};

QueueHandle_t devQ = nullptr;

bool onDevice(const char *ssid, esp_bd_addr_t addr, int rssi) {

  if ((int32_t)(scanUntil - millis()) > 0 && ssid && ssid[0] && devQ) {
    Dev d = {};
    memcpy(d.mac, addr, 6);
    d.rssi = (int8_t)rssi;
    strncpy(d.name, ssid, 31);
    d.name[31] = 0;
    xQueueSend(devQ, &d, 0);
  }

  if (!want || !targetSet) return false;      // do not connect unless the user selected it

  bool match = (memcmp(addr, target, 6) == 0);
  if (match) {
    Serial.printf("SELECTED DEVICE FOUND: %s\n", ssid ? ssid : "UNKNOWN");
    want = false;                             // single attempt
  }
  return match;
}

// =====================================================
// AUDIO CALLBACK: 16 kHz mono -> 44.1 kHz stereo (linear)
// =====================================================

int32_t audioCb(Frame *f, int32_t n) {

  static uint32_t acc = 0;
  static int16_t s0 = 0, s1 = 0;
  static bool playing = false;

  if (clearReq) {
    rd = clearTo;
    clearReq = false;
    playing = false;
  }

  uint32_t r = rate;
  if (r < 8000 || r > 48000) r = 16000;

  if (!playing) {
    uint32_t avail = (wr + RB - rd) % RB;
    // play once ~125 ms has built up, or if a short sound has ended (no new data for 150 ms)
    if (avail >= r / 8 || (avail > 0 && millis() - lastRxMs > 150)) {
      playing = true;
    }
  }

  for (int i = 0; i < n; i++) {

    acc += r;

    while (acc >= 44100) {
      acc -= 44100;
      s0 = s1;
      uint32_t cr = rd;
      if (playing && cr != wr) {
        s1 = rb[cr];
        rd = (cr + 1) % RB;
      } else {
        if (playing) {                        // the buffer ran out while speaking
          playing = false;
          if (millis() - lastRxMs < 150) underruns++;
        }
        s1 = (int16_t)((int32_t)s1 * 15 / 16);   // fade softly to zero (no click)
      }
    }

    float fr = (float)acc * (1.0f / 44100.0f);
    int16_t out = (int16_t)((float)s0 + (float)(s1 - s0) * fr);

    f[i].channel1 = out;
    f[i].channel2 = out;
  }

  return n;
}

// =====================================================
// CONNECTION STATE
// =====================================================

void onConn(esp_a2d_connection_state_t state, void *) {

  static bool wasConn = false;

  Serial.printf("A2DP state: %s\n", a2dp.to_str(state));

  connected = a2dp.is_connected();

  if (connected) {
    Serial.println("SPEAKER CONNECTED");
    autoTries = 0;
    requestClear();                           // drop old audio
    attempting = false;
    failCount = 0;
    connectedAtMs = millis();
    wasConn = true;
    return;
  }

  if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {

    if (wasConn) {
      dropCount++;
      wasConn = false;
    }

    bool failedNow =
      (attempting && millis() - attemptMs < 25000) ||
      (connectedAtMs != 0 && millis() - connectedAtMs < 15000);

    attempting = false;
    connectedAtMs = 0;

    if (failedNow) {
      failCount++;
      Serial.printf("Could not connect or dropped right away (attempt %d)\n", (int)failCount);
    }
  }
}

// =====================================================
// SEND A PACKET TO THE S3 (with CRC)
// =====================================================

void sendUp(uint8_t type, const uint8_t *p, uint16_t len) {
  uint8_t h[5] = { 0xAA, 0x55, type, (uint8_t)len, (uint8_t)(len >> 8) };
  uint8_t c = crc8(0, h + 2, 3);
  if (len && p) c = crc8(c, p, len);
  Serial2.write(h, 5);
  if (len && p) Serial2.write(p, len);
  Serial2.write(&c, 1);
}

// =====================================================
// INCOMING COMMANDS
// =====================================================

void handle(uint8_t type, uint8_t *p, uint16_t len) {

  switch (type) {

    case 1: {                                 // AUDIO DATA (int16 LE)
      if (!connected) break;
      for (int i = 0; i + 1 < len; i += 2) {
        uint32_t nx = (wr + 1) % RB;
        if (nx == rd) break;                  // full: drop the rest
        rb[wr] = (int16_t)(p[i] | (p[i + 1] << 8));
        wr = nx;
      }
      lastRxMs = millis();
      break;
    }

    case 2: {                                 // CONNECT
      if (!targetSet) {
        Serial.println("ERROR: select a target MAC first");
        break;
      }
      stay = true;
      kp.putBool("stay", true);
      autoTries = 0;
      if (failCount >= 3) {                   // after 3 failures in a row, delete the old pairing
        esp_bt_gap_remove_bond_device(target);
        failCount = 0;
        Serial.println("Old pairing deleted, will pair again");
      }
      want = true;
      attempting = true;
      attemptMs = millis();
      scanUntil = 0;
      Serial.println("User selection: connecting to the target device");
      break;
    }

    case 3: {                                 // DISCONNECT
      stay = false;
      kp.putBool("stay", false);
      want = false;
      attempting = false;
      connectedAtMs = 0;
      scanUntil = 0;
      if (a2dp.is_connected()) a2dp.disconnect();
      requestClear();
      Serial.println("Bluetooth connection released");
      break;
    }

    case 4: {                                 // VOLUME 0-127
      if (len >= 1) {
        a2dp.set_volume(p[0]);
        Serial.printf("Volume: %d\n", (int)p[0]);
      }
      break;
    }

    case 5: {                                 // SAMPLE RATE
      if (len >= 2) {
        uint32_t r = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
        if (r >= 8000 && r <= 48000) rate = r;
        Serial.printf("Sample rate: %lu\n", (unsigned long)rate);
      }
      break;
    }

    case 6: {                                 // CLEAR BUFFER (new stream)
      requestClear();
      break;
    }

    case 7: {                                 // SCAN
      if (devQ) xQueueReset(devQ);
      scanUntil = millis() + 30000;
      Serial.println("Bluetooth speaker scan started");
      break;
    }

    case 8: {                                 // TARGET MAC
      if (len != 6) {
        Serial.println("Invalid MAC packet");
        break;
      }
      if (memcmp(target, p, 6) != 0) failCount = 0;
      memcpy(target, p, 6);
      targetSet = true;
      kp.putBytes("mac", target, 6);
      Serial.printf("New target MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                    target[0], target[1], target[2], target[3], target[4], target[5]);
      break;
    }
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  bootReason = esp_reset_reason();

  Serial.println();
  Serial.printf("RESET REASON: %d ", (int)bootReason);
  switch (bootReason) {
    case ESP_RST_POWERON:  Serial.println("(normal power-on)"); break;
    case ESP_RST_SW:       Serial.println("(software reset)"); break;
    case ESP_RST_BROWNOUT: Serial.println("(BROWNOUT: NOT ENOUGH POWER!)"); break;
    case ESP_RST_PANIC:    Serial.println("(CODE CRASHED)"); break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      Serial.println("(WATCHDOG: code got stuck)"); break;
    default:               Serial.println(); break;
  }

  Serial2.setRxBufferSize(8192);
  Serial2.begin(BR_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);

  devQ = xQueueCreate(16, sizeof(Dev));
  if (!devQ) {
    Serial.println("COULD NOT CREATE THE DEVICE QUEUE");
    while (true) delay(1000);
  }

  // saved target + request (remembered even if the bridge restarts)
  kp.begin("kopru", false);
  if (kp.getBytes("mac", target, 6) == 6) {
    targetSet = true;
    stay = kp.getBool("stay", false);
    Serial.printf("Saved speaker: %02X:%02X:%02X:%02X:%02X:%02X (auto-connect: %s)\n",
                  target[0], target[1], target[2], target[3], target[4], target[5], stay ? "YES" : "NO");
  }

  a2dp.set_auto_reconnect(false);
  a2dp.set_ssid_callback(onDevice);
  a2dp.set_data_callback_in_frames(audioCb);
  a2dp.set_local_name("AMG Bridge");
  a2dp.set_volume(80);
  a2dp.set_on_connection_state_changed(onConn);

  a2dp.start();                               // does not connect until a target is selected

  Serial.println();
  Serial.println("==============================");
  Serial.println("AMG BRIDGE v2 READY (protocol with CRC)");
  Serial.println("Select the speaker on the S3 screen");
  Serial.println("==============================");
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  static uint8_t st = 0;
  static uint8_t type = 0;
  static uint8_t pl[1024];
  static uint16_t len = 0;
  static uint16_t got = 0;

  // ---- read everything received from the S3 ----
  uint8_t tmp[256];
  int av;
  while ((av = Serial2.available()) > 0) {

    int nr = Serial2.read(tmp, av > (int)sizeof(tmp) ? (int)sizeof(tmp) : av);
    if (nr <= 0) break;

    for (int k = 0; k < nr; k++) {
      uint8_t b = tmp[k];

      switch (st) {
        case 0:
          if (b == 0xAA) st = 1;
          break;

        case 1:
          st = (b == 0x55) ? 2 : (b == 0xAA ? 1 : 0);
          break;

        case 2:
          type = b;
          st = (type >= 1 && type <= 8) ? 3 : 0;
          break;

        case 3:
          len = b;
          st = 4;
          break;

        case 4:
          len |= (uint16_t)b << 8;
          got = 0;
          if ((type == 1 && (len == 0 || len > sizeof(pl) || (len & 1))) ||
              (type != 1 && len > 16)) {
            st = 0;                           // meaningless length: resync
          } else {
            st = len ? 5 : 6;
          }
          break;

        case 5:
          pl[got++] = b;
          if (got >= len) st = 6;
          break;

        case 6: {
          uint8_t h[3] = { type, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
          uint8_t c = crc8(crc8(0, h, 3), pl, len);
          if (c == b) handle(type, pl, len);
          else crcErr++;
          st = 0;
          break;
        }
      }
    }
  }

  // ---- send the found devices to the S3 ----
  Dev d;
  if (xQueueReceive(devQ, &d, 0)) {
    uint8_t m[38] = {};
    int n = strlen(d.name);
    if (n > 31) n = 31;
    memcpy(m, d.mac, 6);
    m[6] = (uint8_t)d.rssi;
    memcpy(m + 7, d.name, n);
    sendUp(0x11, m, 7 + n);
    Serial.printf("Found: %s RSSI:%d\n", d.name, d.rssi);
  }

  // ---- status (every 0.5 s) ----
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 500) {
    lastStatus = millis();

    uint8_t c = a2dp.is_connected() ? 1 : 0;
    sendUp(0x10, &c, 1);

    uint8_t r = (uint8_t)bootReason;
    sendUp(0x12, &r, 1);

    uint32_t up = millis() / 1000;
    uint8_t s[10] = {
      (uint8_t)up, (uint8_t)(up >> 8), (uint8_t)(up >> 16), (uint8_t)(up >> 24),
      (uint8_t)dropCount, (uint8_t)(dropCount >> 8),
      (uint8_t)crcErr, (uint8_t)(crcErr >> 8),
      (uint8_t)underruns, (uint8_t)(underruns >> 8)
    };
    sendUp(0x13, s, 10);
  }

  // ---- self-recovery (checks once per second) ----
  static uint32_t lastHeal = 0;
  if (millis() - lastHeal > 1000) {
    lastHeal = millis();
    bool busy = attempting && millis() - attemptMs < 15000;     // attempt in progress
    if (stay && targetSet && !a2dp.is_connected() && !busy) {
      autoTries++;
      Serial.printf("Speaker not connected, retrying (%d)\n", autoTries);
      want = true;
      attempting = true;
      attemptMs = millis();
      // it was connected in this session, dropped and did not return for ~1.5 min = Bluetooth is stuck (if the
      // speaker is off, dropCount is 0 after a restart, so it does not reset forever; it only retries every 15 s)
      if (autoTries >= 6 && dropCount > 0) {
        Serial.println("Bluetooth is stuck -> restarting the bridge");
        delay(200);
        ESP.restart();
      }
    }
  }

  // ---- summary on the serial monitor (every 5 s) ----
  static uint32_t lastLog = 0;
  if (millis() - lastLog > 5000) {
    lastLog = millis();
    Serial.printf("connected=%d buffer=%lu crcErr=%u underruns=%u drops=%u heap=%u\n",
                  (int)a2dp.is_connected(), (unsigned long)((wr + RB - rd) % RB),
                  crcErr, underruns, dropCount, (unsigned)ESP.getFreeHeap());
  }

  delay(1);
}
