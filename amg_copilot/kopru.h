#pragma once
// =====================================================================
// BRIDGE LINK: ESP32-S3 (screen) <-> classic ESP32 (Bluetooth A2DP speaker)
//
// v2 CHANGES
//  - CRC8 added to the UART packets. A lost / corrupted byte no longer turns the sound
//    into noise: the bad packet is dropped and the stream is picked up again.
//    (bluetooth_bridge.ino on the bridge must be the SAME version!)
//  - TTS audio is always sent as 16 kHz mono (like the test sound). Google returns 24 kHz
//    MP3, it is converted to 16 kHz here -> UART load reduced by 1/3.
//  - The bridge buffer is NOT cleared for every TTS part anymore (the sound used to cut out
//    and click between parts).
//  - If the downloaded data is not MP3 (a Google error page etc.) it is not decoded and
//    "TTS: BAD AUDIO DATA" is shown (garbage data used to cause noise).
//  - Speech is made from the original UTF-8 text instead of the ASCII text on screen,
//    and the language (tr/en) is chosen by looking at the text.
//  - Bridge uptime / reset / disconnect / CRC error counters are shown at the bottom
//    of the speaker page.
// =====================================================================

#include "MP3DecoderHelix.h"
using namespace libhelix;

#define BR_TX       1
#define BR_RX       2
#define BR_BAUD     921600
#define BR_OUT_RATE 16000      // audio sent to the bridge: 16 kHz mono

extern TFT_eSPI tft;
extern Preferences prefs;
extern bool aiSpeaking;
extern String aiReply;
extern int kbMode;
extern volatile int aiState;      // is an AI request running (1)
extern volatile bool micRec;     // is the microphone recording

uint16_t rgb(int r, int g, int b);
String urlEnc(const String &s);
void drawAIScreen();
void spkPage();

// Joke mode (in the main code): should the speaker stay connected, is there a joke to read
bool jokeKeepSpk();

// 1: once a speaker is selected it ALWAYS stays connected (turning sound/jokes off does not disconnect it).
// 0: connected only while AI / jokes / engine sound are on.
#define SPK_ALWAYS 1
extern volatile bool jokeSayReq;
extern String jokeSayText;
volatile bool jokeTtsOn = false;      // a joke is being read on the speaker right now
extern volatile bool jokeNetBusy;     // a joke is being prepared in the background (using the internet)

// Original (UTF-8) text to speak. The main code fills it for every new reply.
String ttsRaw = "";

static SemaphoreHandle_t brMux = nullptr;

static bool brConnected = false;
static uint32_t brSeen = 0;

// Reason for the bridge board's last reset (-1: not known yet)
static int brBoot = -1;

// Bridge statistics (0x13 packet)
static uint32_t brUp = 0;          // bridge uptime (s)
static uint16_t brDrops = 0;       // how many times the speaker connection dropped
static uint16_t brCrcErr = 0;      // bad packets seen by the bridge
static uint16_t brUnder = 0;       // how many times the audio buffer ran empty
static int brResets = 0;           // bridge resets since this startup
static uint16_t brMyCrcErr = 0;    // bad packets seen by the S3

// Prevents tapping the same device repeatedly
static uint8_t lastSelMac[6] = {0};
static uint32_t lastSelMs = 0;

static uint32_t brRate = BR_OUT_RATE;
static uint32_t brT0 = 0;
static uint32_t brSent = 0;

static volatile bool ttsBusy = false;
static volatile bool ttsStop = false;
static volatile bool ttsJoke = false;  // this speech is a radio joke: jingle before, howl after

struct SpkDev {
  uint8_t mac[6];
  int8_t rssi;
  char name[32];
};

static SpkDev spk[6];
static int nSpk = 0;

static int brVol = -1;      // volume 0-100 (-1: not read yet)

// Last speech (TTS) error, shown on the speaker page
static char ttsErr[40] = "";


// =====================================================
// CRC8 (poly 0x07) - identical on both boards
// =====================================================

static uint8_t brCrc8(uint8_t crc, const uint8_t *p, size_t n) {
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}


// =====================================================
// UART SENDING
// Packet: AA 55 type lenL lenH [data...] crc8(type..data)
// =====================================================

void brSend(uint8_t type, const uint8_t *p, uint16_t len) {

  static uint8_t buf[6 + 1024];

  if (len > 1024 || !brMux) return;

  xSemaphoreTake(brMux, portMAX_DELAY);

  buf[0] = 0xAA;
  buf[1] = 0x55;
  buf[2] = type;
  buf[3] = len & 0xFF;
  buf[4] = len >> 8;

  if (len && p) {
    memcpy(buf + 5, p, len);
  }

  buf[5 + len] = brCrc8(0, buf + 2, 3 + len);

  Serial1.write(buf, 6 + len);

  xSemaphoreGive(brMux);
}


// =====================================================
// VOLUME (stored in memory)
// =====================================================

static int brVolGet() {
  if (brVol < 0) brVol = prefs.getInt("spkV", 70);
  return brVol;
}

static void brSendVol() {
  uint8_t b = (uint8_t)(brVolGet() * 127 / 100);
  brSend(4, &b, 1);
}

static void brSetVol(int v) {
  if (v < 0) v = 0;
  if (v > 100) v = 100;
  brVol = v;
  prefs.putInt("spkV", v);
  brSendVol();
}


// =====================================================
// INCOMING PACKETS
// =====================================================

static void brHandle(uint8_t type, const uint8_t *p, int len) {

  if (type == 0x10 && len >= 1) {
    bool nc = (p[0] == 1);
    if (nc && !brConnected) brSendVol();   // just connected: send the saved volume
    brConnected = nc;
    brSeen = millis();
    return;
  }

  if (type == 0x12 && len >= 1) {          // bridge reset reason
    brBoot = p[0];
    brSeen = millis();
    return;
  }

  if (type == 0x13 && len >= 10) {         // bridge statistics
    uint32_t up = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    if (brUp > 3 && up + 2 < brUp) {
      brResets++;                          // uptime went backwards = the bridge restarted
      Serial.printf("!!! BRIDGE RESET (before %lus, now %lus)\n", (unsigned long)brUp, (unsigned long)up);
    }
    brUp = up;
    brDrops  = p[4] | (p[5] << 8);
    brCrcErr = p[6] | (p[7] << 8);
    brUnder  = p[8] | (p[9] << 8);
    brSeen = millis();
    return;
  }

  if (type == 0x11 && len > 7) {           // speaker found
    int i = 0;
    while (i < nSpk && memcmp(spk[i].mac, p, 6)) i++;

    if (i >= 6) {                          // list is full: replace the weakest signal
      i = 0;
      for (int k = 1; k < 6; k++) if (spk[k].rssi < spk[i].rssi) i = k;
      if ((int8_t)p[6] <= spk[i].rssi) return;
    }

    memcpy(spk[i].mac, p, 6);
    spk[i].rssi = (int8_t)p[6];
    int n = min(len - 7, 31);
    memcpy(spk[i].name, p + 7, n);
    spk[i].name[n] = 0;

    if (i == nSpk && nSpk < 6) nSpk++;
  }
}


// =====================================================
// UART READING (with CRC check)
// =====================================================

void brPoll() {

  static uint8_t st = 0;
  static uint8_t ptype = 0;
  static uint8_t pl[64];
  static uint16_t plen = 0;
  static uint16_t got = 0;

  while (Serial1.available()) {

    uint8_t b = Serial1.read();

    switch (st) {

      case 0:
        if (b == 0xAA) st = 1;
        break;

      case 1:
        st = (b == 0x55) ? 2 : (b == 0xAA ? 1 : 0);
        break;

      case 2:
        ptype = b;
        st = (b >= 0x10 && b <= 0x13) ? 3 : 0;
        break;

      case 3:
        plen = b;
        st = 4;
        break;

      case 4:
        plen |= (uint16_t)b << 8;
        got = 0;
        if (plen > sizeof(pl)) st = 0;
        else st = plen ? 5 : 6;
        break;

      case 5:
        pl[got++] = b;
        if (got >= plen) st = 6;
        break;

      case 6: {
        uint8_t h[3] = { ptype, (uint8_t)(plen & 0xFF), (uint8_t)(plen >> 8) };
        uint8_t c = brCrc8(brCrc8(0, h, 3), pl, plen);
        if (c == b) brHandle(ptype, pl, plen);
        else brMyCrcErr++;
        st = 0;
        break;
      }
    }
  }
}


// =====================================================
// START
// =====================================================

void brBegin() {
  if (brMux) return;
  brMux = xSemaphoreCreateMutex();
  Serial1.setRxBufferSize(2048);
  Serial1.begin(BR_BAUD, SERIAL_8N1, BR_RX, BR_TX);
}


// =====================================================
// CONNECT TO / RELEASE THE SAVED DEVICE
// =====================================================

bool brConnectSaved() {
  uint8_t mac[6];
  if (prefs.getBytes("spkM", mac, 6) != 6) {
    Serial.println("No saved speaker");
    return false;
  }
  memcpy(lastSelMac, mac, 6);
  lastSelMs = millis();
  brSend(8, mac, 6);
  delay(30);
  brSend(2, nullptr, 0);
  Serial.println("Connection request sent for the saved speaker");
  return true;
}

void brDisconnect() {
  brConnected = false;
  brSend(3, nullptr, 0);
}


// =====================================================
// AUDIO TRANSFER
// =====================================================

// New stream: announce the rate + clear the bridge buffer. ONCE per speech.
static volatile int brLeadMs = 300;    // send at most this far ahead to the bridge (engine sound: less = faster response)

void brStreamBegin(uint32_t rate) {
  brLeadMs = 300;
  brRate = rate;
  uint8_t r[2] = { (uint8_t)(rate & 0xFF), (uint8_t)(rate >> 8) };
  brSend(5, r, 2);
  brSend(6, nullptr, 0);
  brT0 = millis();
  brSent = 0;
}

// Sends at most 0.3 s ahead of real time (so the bridge buffer does not overflow)
void brStreamWrite(const int16_t *s, size_t n) {

  while (n && !ttsStop) {

    size_t c = n > 480 ? 480 : n;

    for (;;) {
      if (ttsStop) return;

      uint32_t played = (uint64_t)(millis() - brT0) * brRate / 1000;

      if (played > brSent) {               // catch up with the clock after a gap (download etc.)
        brT0 = millis() - (uint64_t)brSent * 1000 / brRate;
        played = brSent;
      }

      if (brSent - played < brRate * (uint32_t)brLeadMs / 1000) break;

      delay(2);
    }

    brSend(1, (const uint8_t *)s, c * 2);

    brSent += c;
    s += c;
    n -= c;
  }
}


// =====================================================
// CONNECTION / TEST SOUND
// =====================================================

void brPlayJingle() {

  const float notes[3] = { 659.25f, 783.99f, 1046.5f };
  int16_t chunk[480];
  float ph = 0;

  ttsStop = false;
  brStreamBegin(BR_OUT_RATE);

  for (int k = 0; k < 3 && !ttsStop; k++) {
    for (int part = 0; part < 5 && !ttsStop; part++) {
      for (int i = 0; i < 480; i++) {
        chunk[i] = (int16_t)(12000 * sinf(ph));
        ph += 2 * PI * notes[k] / BR_OUT_RATE;
        if (ph > 2 * PI) ph -= 2 * PI;
      }
      brStreamWrite(chunk, 480);
    }
  }
}


// Radio jingle (before a joke): three short notes
static void brRadioSting() {
  const float nf[3] = { 1318.5f, 987.8f, 1568.0f };
  int16_t chunk[480];
  int k = 0;
  for (int n = 0; n < 3 && !ttsStop; n++) {
    float ph = 0;
    int len = BR_OUT_RATE * 9 / 100;                 // 90 ms
    for (int i = 0; i < len; i++) {
      float env = expf(-(float)i / (len * 0.35f));
      chunk[k++] = (int16_t)(9000 * env * (sinf(ph) + 0.3f * sinf(2 * ph)));
      ph += 2 * PI * nf[n] / BR_OUT_RATE;
      if (ph > 2 * PI) ph -= 2 * PI;
      if (k == 480) { brStreamWrite(chunk, 480); k = 0; }
    }
  }
  for (int i = 0; i < BR_OUT_RATE / 6; i++) {        // short silence
    chunk[k++] = 0;
    if (k == 480) { brStreamWrite(chunk, 480); k = 0; }
  }
  if (k) brStreamWrite(chunk, k);
}

// DJ howl (after a joke): a tone that rises, wobbles and falls
static void brRadioHowl() {
  const float T = 1.15f;
  const int N = (int)(BR_OUT_RATE * T);
  int16_t chunk[480];
  int k = 0;
  float ph = 0;
  for (int i = 0; i < BR_OUT_RATE / 5; i++) {        // first a 0.2 s pause
    chunk[k++] = 0;
    if (k == 480) { brStreamWrite(chunk, 480); k = 0; }
  }
  for (int i = 0; i < N && !ttsStop; i++) {
    float t = (float)i / BR_OUT_RATE;
    float f;
    if (t < 0.22f)      f = 230 + (560 - 230) * (t / 0.22f);
    else if (t < 0.78f) f = 560 + 22 * sinf(2 * PI * 5.5f * t);
    else                f = 560 - (560 - 280) * ((t - 0.78f) / (T - 0.78f));
    ph += 2 * PI * f / BR_OUT_RATE;
    if (ph > 2 * PI) ph -= 2 * PI;
    float v = sinf(ph) + 0.55f * sinf(2 * ph) + 0.22f * sinf(3 * ph) + 0.08f * sinf(4 * ph);
    float env = t < 0.06f ? t / 0.06f : (t > T - 0.30f ? (T - t) / 0.30f : 1.0f);
    if (env < 0) env = 0;
    chunk[k++] = (int16_t)(env * 6500 * v);
    if (k == 480) { brStreamWrite(chunk, 480); k = 0; }
  }
  if (k) brStreamWrite(chunk, k);
}


// =====================================================
// SAMPLE RATE CONVERTER (MP3 rate -> 16 kHz, linear)
// =====================================================

static uint32_t rsIn = 0;          // rate of the MP3 (0: not known yet)
static float    rsPhase = 0;
static int16_t  rsPrev = 0;
static int16_t  rsOut[480];
static int      rsN = 0;

static void rsFlush() {
  if (rsN > 0) {
    brStreamWrite(rsOut, rsN);
    rsN = 0;
  }
}

static void rsPush(const int16_t *in, size_t n) {

  if (n == 0) return;

  if (rsIn == BR_OUT_RATE) {
    for (size_t i = 0; i < n; i++) {
      rsOut[rsN++] = in[i];
      if (rsN >= 480) rsFlush();
    }
    return;
  }

  float step = (float)rsIn / (float)BR_OUT_RATE;
  float p = rsPhase;                       // -1 = last sample of the previous block

  while (p <= (float)(n - 1)) {
    int i = (int)floorf(p);
    float fr = p - (float)i;
    int16_t a = (i < 0) ? rsPrev : in[i];
    int16_t b = (i + 1 < (int)n) ? in[i + 1] : a;
    rsOut[rsN++] = (int16_t)((float)a + (float)(b - a) * fr);
    if (rsN >= 480) rsFlush();
    p += step;
  }

  rsPhase = p - (float)n;
  rsPrev = in[n - 1];
}


// =====================================================
// TTS (Google Translate voice)
// =====================================================

static void ttsPcm(MP3FrameInfo &info, int16_t *pcm, size_t len, void *) {

  if (ttsStop || len == 0) return;

  if (info.nChans == 2) {                  // stereo -> mono (average)
    for (size_t i = 0; i < len / 2; i++) {
      pcm[i] = (int16_t)(((int32_t)pcm[2 * i] + pcm[2 * i + 1]) / 2);
    }
    len /= 2;
  }

  if ((uint32_t)info.samprate != rsIn) {
    rsIn = info.samprate;
    rsPhase = 0;
    rsPrev = pcm[0];
    Serial.printf("TTS mp3: %d Hz, %d channels -> %d Hz\n", info.samprate, info.nChans, BR_OUT_RATE);
  }

  rsPush(pcm, len);
}


static int ttsFetch(const String &part, const char *lang, uint8_t **outB, size_t *outN) {

  *outB = nullptr;
  *outN = 0;

  WiFiClientSecure tls;
  tls.setInsecure();

  HTTPClient http;
  http.useHTTP10(true);
  http.setTimeout(10000);
  http.setConnectTimeout(8000);

  String url =
    String("https://translate.google.com/translate_tts?ie=UTF-8&client=tw-ob&tl=")
    + lang + "&q=" + urlEnc(part);

  if (!http.begin(tls, url)) return -2;

  http.setUserAgent("Mozilla/5.0");
  http.addHeader("Referer", "https://translate.google.com/");

  int code = http.GET();

  Serial.printf("TTS %d (%s) heap %u biggest %u\n",
                code, http.errorToString(code).c_str(),
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());

  if (code != 200) {
    http.end();
    return code;
  }

  size_t CAP = 200000;
  uint8_t *mp3Buf = (uint8_t *)ps_malloc(CAP);
  if (!mp3Buf) {                           // small buffer if there is no PSRAM
    CAP = 60000;
    mp3Buf = (uint8_t *)malloc(CAP);
  }
  if (!mp3Buf) {
    Serial.println("TTS: out of memory!");
    http.end();
    return -3;
  }

  // 1) Download all of it
  WiFiClient *st = http.getStreamPtr();
  size_t n = 0;
  uint32_t last = millis();

  while (n < CAP && (st->connected() || st->available()) &&
         millis() - last < 5000 && !ttsStop) {
    int a = st->available();
    if (a > 0) {
      int r = st->read(mp3Buf + n, min((size_t)a, CAP - n));
      if (r > 0) { n += r; last = millis(); }
    } else {
      delay(2);
    }
  }

  http.end();                              // free the TLS memory before decoding

  if (ttsStop) {                           // stopped by the user: not an error
    free(mp3Buf);
    return 200;
  }

  // 2) Is it really MP3? (if not, do not decode: garbage data = noise)
  bool isMp3 = n > 64 &&
               ((mp3Buf[0] == 'I' && mp3Buf[1] == 'D' && mp3Buf[2] == '3') ||
                (mp3Buf[0] == 0xFF && (mp3Buf[1] & 0xE0) == 0xE0));

  if (!isMp3) {
    Serial.printf("TTS: received data is not MP3! %u bytes, first: %02X %02X %02X %02X\n",
                  (unsigned)n, n > 0 ? mp3Buf[0] : 0, n > 1 ? mp3Buf[1] : 0,
                  n > 2 ? mp3Buf[2] : 0, n > 3 ? mp3Buf[3] : 0);
    free(mp3Buf);
    return -4;
  }

  Serial.printf("TTS: %u bytes of MP3 downloaded\n", (unsigned)n);
  *outB = mp3Buf;                          // decoded later: all parts are downloaded first
  *outN = n;
  return 200;
}

// Decode the downloaded MP3 and send it to the bridge at 16 kHz
static void ttsPlayBuf(uint8_t *buf, size_t n) {
  MP3DecoderHelix mp3(ttsPcm);
  mp3.begin();
  rsIn = 0;
  rsN = 0;
  for (size_t i = 0; i < n && !ttsStop; i += 512) {
    mp3.write(buf + i, min((size_t)512, n - i));
  }
  mp3.end();
  rsFlush();
}


static uint8_t *ttsPart(const String &part, const char *lang, size_t *outN) {

  uint8_t *b = nullptr;
  *outN = 0;

  if (WiFi.status() != WL_CONNECTED) {
    strcpy(ttsErr, "TTS: NO WIFI");
    Serial.println("TTS: no WiFi connection, cannot generate speech");
    return nullptr;
  }

  int code = ttsFetch(part, lang, &b, outN);

  for (int r = 0; r < 3 && code != 200 && code != -3 && !ttsStop; r++) {   // on error: try 3 more times
    Serial.printf("TTS part error %d, retrying (%d)\n", code, r + 1);
    delay(700 + r * 500);
    code = ttsFetch(part, lang, &b, outN);
  }

  if (code == 200)      ttsErr[0] = 0;
  else if (code == -3)  strcpy(ttsErr, "TTS: NO MEMORY");
  else if (code == -4)  strcpy(ttsErr, "TTS: BAD AUDIO DATA");
  else                  snprintf(ttsErr, sizeof(ttsErr), "TTS ERROR %d", code);
  return b;
}


// Prepare the text for speech: remove control characters / markdown, limit the length
String ttsPrep(const String &in) {
  String o;
  o.reserve(in.length());
  for (size_t i = 0; i < in.length(); i++) {
    uint8_t c = (uint8_t)in[i];
    if (c < 32) c = ' ';
    if (c == '*' || c == '#' || c == '_' || c == '`' || c == '~' || c == '>' || c == '|') continue;
    if (c == ' ' && o.length() && o[o.length() - 1] == ' ') continue;
    o += (char)c;
  }
  o.trim();
  if (o.length() > 700) {
    int sp = o.lastIndexOf(' ', 700);
    o = o.substring(0, sp > 100 ? sp : 700);
  }
  return o;
}

// "tr" if there are Turkish letters or common Turkish words, otherwise "en"
static const char *ttsLang(const String &t) {
  for (size_t i = 0; i + 1 < t.length(); i++) {
    uint8_t c = (uint8_t)t[i], d = (uint8_t)t[i + 1];
    if ((c == 0xC4 && (d == 0x9F || d == 0x9E || d == 0xB1 || d == 0xB0)) ||   // g i I
        (c == 0xC5 && (d == 0x9F || d == 0x9E)) ||                               // s
        (c == 0xC3 && (d == 0xA7 || d == 0x87 || d == 0xB6 || d == 0x96 || d == 0xBC || d == 0x9C)))
      return "tr";
  }
  String l = " " + t + " ";
  l.toLowerCase();
  const char *w[] = { " ve ", " bir ", " bu ", " icin ", " ben ", " sen ", " merhaba",
                      " evet", " hayir", " nasil", " degil", " cok ", " ama " };
  for (size_t k = 0; k < sizeof(w) / sizeof(w[0]); k++) {
    if (l.indexOf(w[k]) >= 0) return "tr";
  }
  return "en";
}


static String ttsText;

// Split the text into parts (Google allows ~200 characters) and download them all. If even one
// part fails, everything is dropped (no incomplete speech).
static int ttsDownloadAll(const String &t, const char *lang, uint8_t **pb, size_t *pn, int maxp) {
  int np = 0, i = 0, n = t.length();
  while (i < n && !ttsStop) {
    while (i < n && t[i] == ' ') i++;
    if (i >= n) break;
    int end = min(i + 190, n);
    if (end < n) {
      int sp = t.lastIndexOf(' ', end);
      if (sp > i) end = sp;
      else { while (end > i + 1 && (((uint8_t)t[end]) & 0xC0) == 0x80) end--; }
    }
    size_t got = 0;
    uint8_t *b = ttsPart(t.substring(i, end), lang, &got);
    if (!b || np >= maxp) {
      if (b) free(b);
      Serial.println("TTS: a part could not be downloaded, speech cancelled");
      for (int k = 0; k < np; k++) free(pb[k]);
      return 0;
    }
    pb[np] = b; pn[np] = got; np++;
    i = end;
  }
  return np;
}

// Joke cache: the next joke is downloaded in advance and plays immediately when requested
#define TTS_MAXP 10
static String ttsCacheText = "";
static uint8_t *ttsCacheB[TTS_MAXP];
static size_t ttsCacheN[TTS_MAXP];
static int ttsCacheNp = 0;

void ttsCacheClear() {
  for (int k = 0; k < ttsCacheNp; k++) free(ttsCacheB[k]);
  ttsCacheNp = 0;
  ttsCacheText = "";
}

// Called from the joke task (while nothing is being spoken)
bool ttsCacheFill(const String &raw) {
  ttsCacheClear();
  if (ttsBusy) return false;
  ttsStop = false;
  String t = ttsPrep(raw);
  if (!t.length()) return false;
  int np = ttsDownloadAll(t, ttsLang(t), ttsCacheB, ttsCacheN, TTS_MAXP);
  if (np <= 0) return false;
  ttsCacheNp = np;
  ttsCacheText = t;
  return true;
}

static void ttsTask(void *) {

  const char *lang = ttsLang(ttsText);
  Serial.printf("TTS starting (%s): %s\n", lang, ttsText.c_str());

  // WiFi may come up a bit late: wait 15 s at most (auto-connect tries every 15 s)
  uint32_t w0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - w0 < 15000 && !ttsStop) delay(200);

  // 1) Download all parts FIRST (or take them from the cache)
  uint8_t *pb[TTS_MAXP];
  size_t pn[TTS_MAXP];
  int np = 0;
  if (ttsCacheNp > 0 && ttsText == ttsCacheText) {
    for (int k = 0; k < ttsCacheNp; k++) { pb[k] = ttsCacheB[k]; pn[k] = ttsCacheN[k]; }
    np = ttsCacheNp;
    ttsCacheNp = 0;                          // this task now owns the buffers
    ttsCacheText = "";
    Serial.println("TTS: playing the cached joke (no download)");
  } else {
    np = ttsDownloadAll(ttsText, lang, pb, pn, TTS_MAXP);
  }

  // 2) Play as one stream: jingle + speech + howl
  bool okAll = (np > 0);
  if (okAll && !ttsStop) {
    brStreamBegin(BR_OUT_RATE);
    if (ttsJoke) brRadioSting();
    for (int k = 0; k < np && !ttsStop; k++) ttsPlayBuf(pb[k], pn[k]);
    if (ttsJoke && !ttsStop) brRadioHowl();
  }
  for (int k = 0; k < np; k++) free(pb[k]);

  ttsJoke = false;
  jokeTtsOn = false;
  ttsBusy = false;
  vTaskDelete(NULL);
}


// =====================================================
// VOLUME BUTTONS ON THE AI SCREEN (bottom left)
// =====================================================

static void aiVolDraw() {

  uint16_t bg = rgb(6, 16, 26);
  uint16_t bd = rgb(0, 110, 160);

  tft.fillRoundRect(4, 192, 34, 18, 5, bg);
  tft.drawRoundRect(4, 192, 34, 18, 5, bd);
  tft.fillRoundRect(78, 192, 34, 18, 5, bg);
  tft.drawRoundRect(78, 192, 34, 18, 5, bd);

  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(0xFFFF, bg);
  tft.drawString("-", 21, 201, 2);
  tft.drawString("+", 95, 201, 2);

  tft.setTextPadding(38);
  tft.setTextColor(rgb(140, 190, 215), 0);
  tft.drawString(String(brVolGet()) + "%", 58, 201, 2);
  tft.setTextPadding(0);
}


// =====================================================
// AI MODE
// - Connects to the saved speaker automatically when AI is opened
// - With SPK_ALWAYS 0, releases it when AI is closed (so the phone can reconnect)
// =====================================================

void brAiMode(bool inAi) {

  static bool prev = false;
  static bool jingled = false;
  static bool wasSpeaking = false;
  static bool pending = false;

  static uint8_t autoTries = 0;
  static uint32_t autoAt = 0;
  static uint32_t volDrawMs = 0;

  static bool prevAi = false;

  brPoll();

  // The speaker also stays connected outside AI when joke mode is on
  bool want = SPK_ALWAYS || inAi || jokeKeepSpk();

  if (prevAi && !inAi) {                   // left AI: stop the AI speech (unless it is a joke)
    pending = false;
    if (ttsBusy && !jokeTtsOn) ttsStop = true;
  }
  prevAi = inAi;

  if (want != prev) {
    prev = want;
    jingled = false;
    if (want) {
      ttsStop = false;
      autoTries = 0;
      autoAt = millis() + 1500;
    } else {
      ttsStop = true;
      pending = false;
      brDisconnect();                      // neither AI nor jokes: release the speaker
    }
  }

  if (aiSpeaking && !wasSpeaking) pending = true;
  wasSpeaking = aiSpeaking;

  if (!want) return;

  // Joke: read it if the speaker is connected and nothing else is speaking
  if (jokeSayReq && brConnected && !ttsBusy && aiState != 1 && !micRec) {
    jokeSayReq = false;
    ttsText = ttsPrep(jokeSayText);
    if (ttsText.length()) {
      ttsBusy = true;
      ttsStop = false;
      ttsJoke = true;
      jokeTtsOn = true;
      ttsErr[0] = 0;
      if (xTaskCreatePinnedToCore(ttsTask, "tts", 16384, nullptr, 1, nullptr, 0) != pdPASS) {
        ttsBusy = false; ttsJoke = false; jokeTtsOn = false;
        strcpy(ttsErr, "TTS: NO TASK MEMORY");
      }
    }
  }

  // retry once a minute while not connected
  if (!brConnected && autoTries >= 3 && (int32_t)(millis() - autoAt) > 60000) autoTries = 0;

  if (inAi) {                             // touch + volume buttons only on the AI screen

    static bool wasT = false;
    uint16_t tx, ty;
    bool t = tft.getTouch(&tx, &ty);
    bool tap = t && !wasT;

    if (tap && kbMode == 0 && ty < 28 && tx < 46) {
      // Speaker selection page (BT button at the top left)
      ttsStop = true;
      spkPage();
      ttsStop = false;
      jingled = false;
      drawAIScreen();
      t = false;
    } else if (tap && kbMode == 0 && ty >= 190 && ty < 212 && tx < 116) {
      if (tx < 40) brSetVol(brVolGet() - 10);
      else if (tx >= 76) brSetVol(brVolGet() + 10);
      aiVolDraw();
    }

    wasT = t;

    if (kbMode == 0 && millis() - volDrawMs > 800) {
      volDrawMs = millis();
      aiVolDraw();
    }
  }

  // Connect to the saved speaker automatically (3 attempts at most, 20 s apart)
  if (!brConnected && !ttsBusy && autoTries < 3 &&
      (int32_t)(millis() - autoAt) > 0 &&
      brSeen != 0 && millis() - brSeen < 3000) {

    uint8_t m[6];
    if (prefs.getBytes("spkM", m, 6) == 6) {
      autoTries++;
      autoAt = millis() + 20000;
      memcpy(lastSelMac, m, 6);
      lastSelMs = millis();
      brSend(8, m, 6);
      delay(30);
      brSend(2, nullptr, 0);
      Serial.println("AI mode: connecting to the saved speaker automatically");
    } else {
      autoTries = 3;
    }
  }

  if (brConnected && !jingled && !ttsBusy) {
    jingled = true;
    if (inAi) brPlayJingle();
  }

  // A new reply arrived but the old speech is still playing: stop the old one
  if (pending && brConnected && ttsBusy) ttsStop = true;

  // Two internet (TLS) connections at once use up the memory -> crash.
  // Speech does not start until the AI request and the microphone recording are done.
  if (pending && brConnected && !ttsBusy && aiState != 1 && !micRec && !jokeNetBusy) {

    pending = false;

    ttsText = ttsPrep(ttsRaw.length() ? ttsRaw : aiReply);
    if (ttsText.length() == 0) return;

    ttsBusy = true;
    ttsStop = false;
    ttsErr[0] = 0;

    if (xTaskCreatePinnedToCore(ttsTask, "tts", 16384, nullptr, 1, nullptr, 0) != pdPASS) {
      ttsBusy = false;
      strcpy(ttsErr, "TTS: NO TASK MEMORY");
    }
  }
}


// =====================================================
// SPEAKER SELECTION PAGE
// =====================================================

static void spkBtn(int x, int y, int w, const String &t, uint16_t border) {
  tft.fillRoundRect(x, y, w, 24, 5, rgb(6, 16, 26));
  tft.drawRoundRect(x, y, w, 24, 5, border);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(0xFFFF, rgb(6, 16, 26));
  tft.drawString(t, x + w / 2, y + 12, 2);
}

#define SPK_SHOW 5

void spkPage() {

  nSpk = 0;
  brSend(7, nullptr, 0);

  String chosen = prefs.getString("spkN", "none");
  uint32_t scanEnd = millis() + 30000;
  uint32_t drawn = 0;
  bool was = true;

  tft.fillScreen(0);

  for (;;) {

    brPoll();

    if (millis() - drawn > 500) {

      drawn = millis();

      spkBtn(4, 2, 70, "BACK", rgb(200, 60, 60));
      spkBtn(246, 2, 70, "SCAN", rgb(0, 150, 210));
      spkBtn(125, 2, 70, "TEST", brConnected ? rgb(0, 200, 100) : rgb(60, 70, 80));

      tft.fillRect(0, 30, 320, 24, 0);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(rgb(0, 220, 255), 0);

      String st;
      if (brSeen == 0 || millis() - brSeen > 3000)                st = "NO BRIDGE - CHECK CABLE";
      else if (brConnected)                                       st = "CONNECTED: " + chosen;
      else if (lastSelMs != 0 && millis() - lastSelMs < 12000)    st = "CONNECTING: " + chosen;
      else if (nSpk == 0 && millis() < scanEnd)                   st = "SCANNING...";
      else                                                        st = "TAP A DEVICE (LAST: " + chosen + ")";
      tft.drawString(st, 160, 42, 2);

      // Device list
      tft.fillRect(0, 56, 320, 142, 0);
      for (int i = 0; i < nSpk && i < SPK_SHOW; i++) {
        spkBtn(8, 58 + i * 28, 304, String(spk[i].name) + "  " + String(spk[i].rssi), rgb(0, 70, 110));
      }

      // Volume row
      spkBtn(8, 198, 80, "VOL -", rgb(0, 110, 160));
      spkBtn(232, 198, 80, "VOL +", rgb(0, 110, 160));
      tft.setTextDatum(MC_DATUM);
      tft.setTextPadding(110);
      tft.setTextColor(rgb(140, 190, 215), 0);
      tft.drawString("VOLUME " + String(brVolGet()) + "%", 160, 210, 2);
      tft.setTextPadding(0);

      // Bottom row: a warning if there is one, otherwise the bridge statistics
      tft.fillRect(0, 224, 320, 16, 0);

      const char *warn = nullptr;
      if (brBoot == ESP_RST_BROWNOUT)  warn = "BRIDGE RESET: POWER DROP";
      else if (brBoot == ESP_RST_PANIC) warn = "BRIDGE RESET: CRASH";
      else if (brBoot == ESP_RST_INT_WDT || brBoot == ESP_RST_TASK_WDT || brBoot == ESP_RST_WDT)
        warn = "BRIDGE RESET: WATCHDOG";
      if (!warn && ttsErr[0]) warn = ttsErr;

      tft.setTextDatum(MC_DATUM);
      if (warn) {
        tft.setTextColor(rgb(255, 80, 60), 0);
        tft.drawString(warn, 160, 232, 2);
      } else {
        char info[64];
        snprintf(info, sizeof(info), "BRIDGE UP %lus  RST %d  DROP %u  CRC %u/%u  UNDER %u",
                 (unsigned long)brUp, brResets, brDrops, brCrcErr, brMyCrcErr, brUnder);
        tft.setTextColor(rgb(110, 140, 160), 0);
        tft.drawString(info, 160, 232, 1);
      }
    }

    uint16_t x, y;
    bool t = tft.getTouch(&x, &y);

    if (t && !was) {

      if (y < 30 && x < 90) break;          // BACK: keep the connection

      if (y < 30 && x > 230) {              // SCAN
        nSpk = 0;
        brDisconnect();
        delay(300);
        brSend(7, nullptr, 0);
        scanEnd = millis() + 30000;
        lastSelMs = 0;
        tft.fillScreen(0);
        drawn = 0;
      }

      if (y < 30 && x >= 120 && x < 200) {  // TEST
        if (brConnected && !ttsBusy) brPlayJingle();
      }

      if (y >= 198 && y < 224) {            // VOLUME
        if (x < 100)       { brSetVol(brVolGet() - 10); drawn = 0; }
        else if (x >= 220) { brSetVol(brVolGet() + 10); drawn = 0; }
      }

      int i = (y - 58) / 28;                 // DEVICE SELECTION
      if (y >= 58 && y < 198 && i >= 0 && i < nSpk && i < SPK_SHOW) {

        uint8_t selectedMac[6];
        memcpy(selectedMac, spk[i].mac, 6);
        String selectedName = spk[i].name;

        bool same = lastSelMs != 0 && memcmp(lastSelMac, selectedMac, 6) == 0;

        if (same && (brConnected || millis() - lastSelMs < 12000)) {
          Serial.println("Same device: request ignored");
        } else {
          memcpy(lastSelMac, selectedMac, 6);
          lastSelMs = millis();
          prefs.putBytes("spkM", selectedMac, 6);
          prefs.putString("spkN", selectedName);
          chosen = selectedName;
          Serial.print("Selected speaker: ");
          Serial.println(chosen);
          brDisconnect();
          delay(300);
          brSend(8, selectedMac, 6);
          delay(30);
          brSend(2, nullptr, 0);
        }
        drawn = 0;
      }
    }

    was = t;
    delay(20);
  }
  // BACK does not close the connection.
}