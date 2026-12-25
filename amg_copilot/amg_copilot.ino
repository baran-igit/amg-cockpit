#include <TFT_eSPI.h>
#include <math.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WiFiClientSecure.h>
#include <esp_system.h>
#include "esp_camera.h"            // ESP32-S3 camera (ships with the Arduino core)
#include "img_converters.h"        // JPEG -> RGB565 (preview)
#include <driver/i2s.h>            // (microphone is off, kept so the code compiles)
#include <WebServer.h>              // receives questions from the phone
#include <ESPmDNS.h>               // http://amg.local
#include <Wire.h>
#include "ui_fonts.h"               // UI fonts (Montserrat, smooth edges)
#include "RevEng_PAJ7620.h"        // hand gesture sensor (Library Manager: "RevEng PAJ7620")
#include "soc/usb_serial_jtag_reg.h" // used to free the GPIO19/20 USB pins
#include "mbedtls/base64.h"
#include "kopru.h"
#include <NimBLEDevice.h>      // Library Manager: "NimBLE-Arduino" (h2zero), 1.4.x or 2.x
#include <NimBLEHIDDevice.h>
#if __has_include(<NimBLEAttribute.h>)
  #define NIMBLE_V2 1          // version 2.x
#else
  #define NIMBLE_V2 0          // version 1.4.x
#endif

enum EngPhase { E_WAIT, E_CATCH, E_REV, E_HOLD, E_DROP, E_DONE };
enum Screen   { SCR_DASH, SCR_APPS, SCR_WEATHER, SCR_WIFI, SCR_KEYB, SCR_MUSIC, SCR_CAR, SCR_AI, SCR_BT, SCR_SET, SCR_ENG };
struct DtcInfo { const char *code; const char *text; };
#define BOLT_N      9
struct BoltPts { int16_t x[BOLT_N], y[BOLT_N]; };
struct Wing { float sx, sy, wx, wy, tx[4], ty[4]; };
struct AppDef { const char *name; void (*open)(); };
struct PBuf { char *p; size_t n, cap; };          // large buffer for AI requests
struct PinUse { int pin; const char *name; };
#if defined(SET_LOOP_TASK_STACK_SIZE)
SET_LOOP_TASK_STACK_SIZE(12 * 1024);
#endif
// ================== SETTINGS ==================
#define LIVE_MODE       0      // 0: startup demo, 1: real data (OBD)
#define KEEP_ENGINE     1      // 1: keep the engine view in the middle (pistons follow the real RPM)
#define RPM_MAX         8.0f   // end of the gauge scale (x1000). The demo revs up to this value
#define CAR_REDLINE     6.5f   // your car's redline (x1000): sets the red zone, shift lights and real engine sound
#define IDLE_VIS_RPM    0.8f   // without OBD, the engine in the middle idles at this RPM (x1000)
#define SND_FULL_RPM    3000.0f  // in a REAL CAR the engine sound reaches its peak at this RPM. The RPM on screen stays real.
                                 // If it always screams on the highway use 3500-4000, use 2500 to peak earlier
#define SPD_MAX         240.0f   // end of the speedometer scale (km/h)
#define IDLE_RPM        0.85f
#define AFTER_RPM       0.0f   // RPM on the road screen (0 = zero)

#define CALIBRATE_TOUCH 0      // set to 1 for touch calibration at startup, values are printed to Serial

// Weather location (fixed: Warsaw)
#define CITY_NAME  "WARSAW"
#define CITY_LAT   "52.23"
#define CITY_LON   "21.01"

#define BLE_NAME   "AMG Cockpit"   // name shown in the iPhone Bluetooth list

// ---------- SCREEN ORIENTATION ----------
#define SCREEN_FLIP 1          // 1: screen rotated 180 degrees (new mounting), 0: original orientation

// ---------- QUESTIONS FROM THE PHONE (iPhone Shortcuts / browser) ----------
// The phone must be on the same WiFi as the S3 (or the S3 connected to the phone's hotspot).
// Address: http://amg.local/ask   (if that fails, use the IP shown on screen: http://192.168.x.x/ask)
#define PHONE_HOST     "amg"    // http://amg.local
#define PHONE_TOKEN    ""       // optional password (for example "1234"); the Shortcut must then send key=1234
#define PHONE_AUTO_CAM 1        // 1: a question from the phone turns the camera on so the AI can see you

// ---------- AI KEY (needed for the camera) ----------
// Free key: https://enter.pollinations.ai  (starts with "sk_..."). If left empty,
// text chat still works without a key, but the camera and microphone features do not.
// API keys live in secrets.h (never uploaded to GitHub, see secrets_example.h)
#if __has_include("secrets.h")
  #include "secrets.h"             // your own keys
#else
  #include "secrets_example.h"     // no secrets.h yet: compiles and runs with empty keys
#endif
#ifndef WIFI_SSID
  #define WIFI_SSID     ""         // optional, WiFi can also be entered on the screen
#endif
#ifndef WIFI_PASSWORD
  #define WIFI_PASSWORD ""
#endif
// ---------- SEPARATE AI FOR JOKES (the camera AI still uses Pollinations) ----------
// Any OpenAI-compatible service works. Default: Groq (free, no card needed, console.groq.com)
// If the key is empty "", jokes come from Pollinations too.
#define JOKE_API_URL "https://api.groq.com/openai/v1/chat/completions"
#define JOKE_MODEL   "openai/gpt-oss-120b"           // Groq's large model (if you hit the limit: "openai/gpt-oss-20b")
#define JOKE_EXTRA   ",\"reasoning_effort\":\"low\""   // gpt-oss: think less, answer faster. Use "" for other models
#define BL_PIN     -1        // screen brightness: connect the LED wire to a GPIO (for example 20) and set it here. -1: off
#define AI_MODEL   "openai"        // vision-capable model (try "gemini" if it does not work)
#define STT_MODEL  "whisper-large-v3"

// ---------- CAMERA PINS (Freenove ESP32-S3 WROOM CAM / ESP32-S3-EYE) ----------
// If your board is different, enter its own pins. -1 = not used.
#define CAM_PWDN   -1
#define CAM_RESET  -1
#define CAM_XCLK   15
#define CAM_SIOD    4
#define CAM_SIOC    5
#define CAM_Y9     16
#define CAM_Y8     17
#define CAM_Y7     18
#define CAM_Y6     12
#define CAM_Y5     10
#define CAM_Y4      8
#define CAM_Y3      9
#define CAM_Y2     11
#define CAM_VSYNC   6
#define CAM_HREF    7
#define CAM_PCLK   13
#define CAM_HMIRROR 0          // the screen is flipped, so rotate 180 degrees: VFLIP 1 + HMIRROR 0 (stays selfie-like)
#define CAM_VFLIP   1          // switch between 0/1 if the image is upside down
// ---------- HAND GESTURES (with the camera, HAND button on the MUSIC screen) ----------
// ---------- HAND GESTURE SENSOR (PAJ7620) ----------
#define GS_ENABLE   0          // 0: no sensor, 1: PAJ7620 connected (takes over GPIO19/20, the native USB pins)
#define GS_SDA      19         // sensor SDA -> GPIO19
#define GS_SCL      20         // sensor SCL -> GPIO20  (do NOT use GPIO0: the board will not boot)
#define GS_PWR_PIN  45         // lets the code power-cycle a locked-up sensor: connect the sensor's VCC to this pin (for example 45). -1: powered from 3V3
#define GS_I2C_HZ   100000     // healthy sensor: 100 kHz. Try 20000 if there are problems
#define GS_LOCK_PLAY  2000     // ignore gestures for 2 s after play/pause or a joke (so you can pull your hand away)
#define GS_LOCK_SPIN  1000     // 1 s after a circle gesture
#define GS_LOCK_SWIPE 800      // 0.8 s after a swipe
#define GS_FLIP_X   0          // set to 1 if left/right (and clockwise) are reversed
#define GEST_FLIP_X 0          // set to 1 if left/right are reversed
#define GEST_FLIP_Y 0          // set to 1 if up/down are reversed
#define GEST_SENS   1          // 0: less sensitive (fewer false triggers), 1: normal, 2: very sensitive
#define CAM_BRIGHT  0          // camera brightness -2..2 (try 1 if the image is dark)
#define CAM_SWAP    1          // set to 0 if the colors look wrong (blue and orange mixed up)

// ---------- MICROPHONE (INMP441) ----------
//  VDD -> 3V3   GND -> GND   L/R -> GND
//  SCK -> GPIO14   WS -> GPIO41   SD -> GPIO42
//  (21 = screen MISO, 47 = touch CS: do NOT use those)
// Pins are chosen AUTOMATICALLY: the first 3 free pins NOT used by the screen
// (User_Setup.h), the camera or the bridge. They are shown on screen and on Serial at startup;
// wire the microphone to those pins. To set them by hand, use MIC_AUTO 0 and fill in the values below.
#define MIC_ENABLE 0          // 0: microphone module COMPLETELY off (its pins are not touched)
#define MIC_AUTO   1
#define MIC_SCK    14
#define MIC_WS     41
#define MIC_SD     42
#define MIC_I2S_PORT I2S_NUM_0
// =============================================

uint16_t calData[5] = { 275, 3620, 264, 3532, 1 };   // calibration values

// WiFi credentials (read from memory, entered on the screen)
Preferences prefs;
String pollKeyRt = POLL_KEY;   // AI key (saved from the settings / from the phone)

// ---- SETTINGS (persistent) ----
String cfgName = "boss";
bool cfgJokes = true, cfgReact = true;
int cfgEvery = 1, cfgSpd = 1, cfgRpm = 1, cfgDuck = 2, cfgBright = 4;
float obdVoltRaw = NAN;           // real battery voltage measured by the adapter
uint32_t obdVoltMs = 0;
extern volatile bool obdConnected;
extern volatile bool engSndOn, engRevHeld;   // engine sound (below)
extern volatile bool engActive;              // is the engine sound currently streaming to the speaker
extern volatile float engRealEq;
const int everyMin[5]  = { 3, 5, 10, 15, 30 };
const int spdTh[4]     = { 80, 100, 120, 150 };
const int rpmTh[4]     = { 3500, 4500, 5500, 6500 };
const int duckSteps[3] = { 0, 5, 10 };
const int brightPct[5] = { 20, 40, 60, 80, 100 };
void openSettings();
void openEngine();
void engTap(int tx, int ty);
volatile bool jokeNetBusy = false;   // a joke is using the internet in the background
String savedSsid = "", savedPass = "";

TFT_eSPI tft = TFT_eSPI();
TFT_eSprite roadSpr = TFT_eSprite(&tft);

// ONE sprite: the left gauge, the right gauge and the center scene take turns using it.
// Allocated once at startup and never deleted (so the engine/car never disappears).
bool spritesUp = false;
void spritesCreate();
void openApps();
void openAI();                 // AI app
void aiAskFromKeyboard();      // send the question typed on the keyboard to the AI
void setNameFromKeyboard();    // settings: driver name
void setTap(int tx, int ty);
int kbMode = 0;                // 0: WiFi password, 1: AI question, 2: driver name
bool camMode = false;          // AI screen: true = camera, false = face
int micSck = MIC_SCK, micWs = MIC_WS, micSd = MIC_SD;   // actual microphone pins
bool micPinsOk = true;         // if they conflict with the screen, the microphone is never started
volatile bool micRec = false;  // is the microphone recording
void openBt();                 // Bluetooth page (2nd page of the WiFi app)

#define C_BLACK 0x0000
#define C_WHITE 0xFFFF
#define C_CYAN  0x05FF
#define C_RED   0xF800

#define GW 96
#define GH 112
#define GCX 48
#define GCY 62
#define RW 104
#define RH 180
#define YH 12

#define ENG_HEAD 34
#define ENG_R    14
#define ENG_L    44
#define ENG_CY   104
#define CYL_B_OFFSET 180.0f   // the 2nd piston is half a turn apart: one up, one down

void spritesCreate() {
  if (spritesUp) return;
  roadSpr.setColorDepth(16);
  void *p = roadSpr.createSprite(RW, RH);
  if (!p) {                      // if there is no room, try 8 bit
    roadSpr.setColorDepth(8);
    p = roadSpr.createSprite(RW, RH);
  }
  spritesUp = (p != nullptr);
  if (!spritesUp) Serial.println("sprite create FAILED");
}

float liveRpm = 0;
float liveSpeed = 0;
volatile float liveRpmSlope = 0;    // how fast the RPM is rising (rpm/s): used to predict past the OBD delay
volatile uint32_t liveRpmMs = 0;    // time of the last RPM reading

Screen screen = SCR_DASH;

// ---------- color helpers ----------
uint16_t rgb(int r, int g, int b) {
  r = constrain(r, 0, 255);
  g = constrain(g, 0, 255);
  b = constrain(b, 0, 255);
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

uint16_t mix(int r1, int g1, int b1, int r2, int g2, int b2, float f) {
  f = constrain(f, 0.0f, 1.0f);
  return rgb(r1 + (r2 - r1) * f, g1 + (g2 - g1) * f, b1 + (b2 - b1) * f);
}

uint16_t glowColor(int r, int g, int b, float level) {
  return rgb(r * level, g * level, b * level);
}

float ease(float t) {
  t = constrain(t, 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

float cosT[271], sinT[271];
void initTables() {
  for (int i = 0; i <= 270; i++) {
    float a = (135 + i) * PI / 180.0f;
    cosT[i] = cosf(a);
    sinT[i] = sinf(a);
  }
}

void glowLine(int y) {
  for (int x = 10; x < 310; x++) {
    float f = 1.0f - fabsf((x - 160) / 150.0f);
    tft.drawPixel(x, y,     mix(0, 10, 20, 0, 220, 255, f));
    tft.drawPixel(x, y + 1, mix(0, 4, 10, 0, 90, 140, f));
  }
}

// ================== STARTUP LOGO ==================
#define LOGO_CX   160
#define LOGO_CY   114        // logo slightly lower: leaves room for Toothless above
#define LOGO_TXT  (LOGO_CY + 68)
#define LOGO_LINE (LOGO_CY + 86)

void drawStar(int cx, int cy, int r, uint16_t c) {
  tft.drawCircle(cx, cy, r, c);
  tft.drawCircle(cx, cy, r - 1, c);
  tft.drawCircle(cx, cy, r - 2, c);
  for (int k = 0; k < 3; k++) {
    float a = (-90 + 120 * k) * PI / 180.0f;
    float px = -sinf(a), py = cosf(a);
    int tx = cx + cosf(a) * (r - 1);
    int ty = cy + sinf(a) * (r - 1);
    tft.fillTriangle(tx, ty, cx + px * 4, cy + py * 4, cx - px * 4, cy - py * 4, c);
  }
}

void logoFadeOut() {
  tft.setTextDatum(MC_DATUM);
  for (int i = 24; i >= 1; i--) {
    float b = i / 24.0f;
    uint16_t c = glowColor(210, 230, 255, b);
    drawStar(LOGO_CX, LOGO_CY, 44, c);
    tft.setTextColor(c, C_BLACK);
    tft.drawString("M E R C E D E S", LOGO_CX, LOGO_TXT, 2);
    tft.drawFastHLine(50, LOGO_LINE, 221, glowColor(0, 200, 255, b));
    delay(30);
  }
  tft.fillScreen(C_BLACK);
  delay(250);
}

// Only fades the logo in. The Toothless scene (stormIntro) takes over after this.
void intro() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  delay(500);

  for (int i = 1; i <= 24; i++) {
    float b = i / 24.0f;
    uint16_t c = glowColor(210, 230, 255, b);
    drawStar(LOGO_CX, LOGO_CY, 44, c);
    tft.setTextColor(c, C_BLACK);
    tft.drawString("M E R C E D E S", LOGO_CX, LOGO_TXT, 2);
    int lw = (int)(110 * b);
    tft.drawFastHLine(LOGO_CX - lw, LOGO_LINE, 2 * lw + 1, glowColor(0, 200, 255, b));
    delay(55);
  }
}

// ================== TOOTHLESS (NIGHT FURY) SCENE ==================
// The logo stays in place. Clouds and Toothless appear only in the band ABOVE the logo.
// Toothless enters from the right, glides slowly over the logo, is hit by lightning,
// then speeds up and leaves the screen on the left.
#define STORM_INTRO 1        // set to 0 to skip Toothless, the logo then fades out normally
#define STORM_MS    3250     // length of the scene (milliseconds)
#define SB_H        66       // height of the scene band (just above the logo)
#define TILE_W      80       // the band is drawn in 4 tiles (to avoid flicker)
#define DRG_SC      0.80f    // size of Toothless (smaller: 0.7, larger: 0.9)
#define DRG_Y       42       // flight height

// generate jagged lightning points between two points
void makeBolt(BoltPts &b, int x0, int y0, int x1, int y1, int jit) {
  for (int i = 0; i < BOLT_N; i++) {
    int j = (i == 0 || i == BOLT_N - 1) ? 0 : (int)random(-jit, jit + 1);
    b.x[i] = x0 + (x1 - x0) * i / (BOLT_N - 1) + j;
    b.y[i] = y0 + (y1 - y0) * i / (BOLT_N - 1) + j / 2;
  }
}

void drawBolt(TFT_eSprite &s, const BoltPts &b, int ox, bool thick) {
  for (int i = 0; i < BOLT_N - 1; i++) {
    int ax = b.x[i] - ox, bx = b.x[i + 1] - ox;
    int ay = b.y[i], by = b.y[i + 1];
    if (thick) {
      s.drawLine(ax - 2, ay, bx - 2, by, rgb(50, 90, 220));
      s.drawLine(ax + 2, ay, bx + 2, by, rgb(50, 90, 220));
      s.drawLine(ax - 1, ay, bx - 1, by, rgb(130, 190, 255));
      s.drawLine(ax + 1, ay, bx + 1, by, rgb(130, 190, 255));
    }
    s.drawLine(ax, ay, bx, by, C_WHITE);
  }
}

// blue electric vein moving over the body
void drawVein(TFT_eSprite &s, const BoltPts &b, int ox, uint16_t col) {
  for (int i = 0; i < BOLT_N - 1; i++) {
    int ax = b.x[i] - ox, bx = b.x[i + 1] - ox;
    int ay = b.y[i], by = b.y[i + 1];
    s.drawLine(ax, ay, bx, by, col);
    s.drawLine(ax, ay + 1, bx, by + 1, col);
  }
}

// ---------- clouds (small, white-gray, above the logo) ----------
void drawCloudBank(TFT_eSprite &s, int ox, uint32_t el, float k, float flashAdd) {
  for (int i = 0; i < 16; i++) {
    int layer = i % 3;                                   // 0 far, 1 middle, 2 near
    float spd = 7.0f + layer * 9.0f;                     // px / s (drifts right while Toothless flies left)
    int cx = (int)fmodf(i * 47.0f + el * 0.001f * spd, 400.0f) - 40;
    int cy = 6 + (i * 13) % 44;
    int rw = 12 + (i * 7) % 14 + layer * 3;
    int rh = 4 + (i * 5) % 5 + layer;
    if (cx + rw < ox || cx - rw > ox + TILE_W) continue;
    float lv = k * (0.55f + 0.2f * layer);
    int bx = cx - ox;
    uint16_t cD = rgb((88 + flashAdd) * lv, (98 + flashAdd) * lv, (122 + flashAdd) * lv);
    uint16_t cM = rgb((150 + flashAdd) * lv, (160 + flashAdd) * lv, (182 + flashAdd) * lv);
    uint16_t cL = rgb((228 + flashAdd * 0.4f) * lv, (234 + flashAdd * 0.4f) * lv, (246 + flashAdd * 0.3f) * lv);
    s.fillEllipse(bx, cy + 2, rw, rh, cD);
    s.fillEllipse(bx - rw / 5, cy, rw * 3 / 4, rh, cM);
    s.fillEllipse(bx + rw / 6, cy - rh / 2, rw / 2, rh * 3 / 4, cL);
  }
}

// ---------- Toothless geometry (local coordinates: faces left, y points down) ----------
int gDX = 0, gDY = 0;     // current drawing center of Toothless (coordinates inside the tile)

int LX(float v) { return gDX + (int)floorf(v * DRG_SC + 0.5f); }
int LY(float v) { return gDY + (int)floorf(v * DRG_SC + 0.5f); }

void ltri(TFT_eSprite &s, float ax, float ay, float bx, float by, float cx, float cy, uint16_t c) {
  s.fillTriangle(LX(ax), LY(ay), LX(bx), LY(by), LX(cx), LY(cy), c);
}

void lline(TFT_eSprite &s, float ax, float ay, float bx, float by, uint16_t c) {
  s.drawLine(LX(ax), LY(ay), LX(bx), LY(by), c);
}

// fan fill from the center (for star-shaped polygons)
void lfan(TFT_eSprite &s, const float *p, int n, float cx, float cy, uint16_t c) {
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    ltri(s, cx, cy, p[2 * i], p[2 * i + 1], p[2 * j], p[2 * j + 1], c);
  }
}

const float BODY[] = { -24,-4, -15,-9, -3,-10, 9,-8, 19,-4, 29,-1, 29,1, 19,4, 9,7, -3,9, -15,8, -24,4 };
const float HEAD[] = { -41,0.5f, -38,-3, -33,-7, -27,-9, -22,-6, -20,-1, -22,4, -28,6, -35,5, -39,3 };
const float SPK[6][2] = { {-15,-9}, {-8,-10}, {-1,-10}, {6,-9}, {13,-6}, {20,-3} };

// wing: shoulder, wrist, 4 finger tips. flap +1 wing up, -1 wing down
void calcWing(Wing &w, float sx, float sy, float flap, float span) {
  float a = (-35.0f - 40.0f * flap) * PI / 180.0f;
  w.sx = sx; w.sy = sy;
  w.wx = sx + 17.0f * span * cosf(a);
  w.wy = sy + 17.0f * span * sinf(a);
  static const float dA[4] = { -0.30f, 0.15f, 0.58f, 1.02f };
  static const float dL[4] = { 32.0f, 35.0f, 31.0f, 22.0f };
  for (int k = 0; k < 4; k++) {
    w.tx[k] = w.wx + dL[k] * span * cosf(a + dA[k]);
    w.ty[k] = w.wy + dL[k] * span * sinf(a + dA[k]);
  }
}

// bat wing membrane (trailing edge curves inward)
void lwingFill(TFT_eSprite &s, const Wing &w, float hx, float hy, uint16_t col) {
  for (int k = 0; k < 3; k++) {
    float mx = (w.tx[k] + w.tx[k + 1]) * 0.5f, my = (w.ty[k] + w.ty[k + 1]) * 0.5f;
    mx += (w.wx - mx) * 0.26f;
    my += (w.wy - my) * 0.26f;
    ltri(s, w.wx, w.wy, w.tx[k], w.ty[k], mx, my, col);
    ltri(s, w.wx, w.wy, mx, my, w.tx[k + 1], w.ty[k + 1], col);
  }
  float mx = (w.tx[3] + hx) * 0.5f, my = (w.ty[3] + hy) * 0.5f;
  mx += (w.wx - mx) * 0.20f;
  my += (w.wy - my) * 0.20f;
  ltri(s, w.wx, w.wy, w.tx[3], w.ty[3], mx, my, col);
  ltri(s, w.wx, w.wy, mx, my, hx, hy, col);
  ltri(s, w.wx, w.wy, hx, hy, w.sx, w.sy, col);
}

void lbones(TFT_eSprite &s, const Wing &w, uint16_t c) {
  lline(s, w.sx, w.sy, w.wx, w.wy, c);
  s.drawLine(LX(w.sx), LY(w.sy) + 1, LX(w.wx), LY(w.wy) + 1, c);
  for (int k = 0; k < 4; k++) lline(s, w.wx, w.wy, w.tx[k], w.ty[k], c);
}

// tail point (waves, gets thinner toward the tip)
void tailPt(int i, float wave, float &x, float &y, float &th) {
  x = 26.0f + i * 7.0f;
  y = 1.0f + sinf(wave + i * 0.75f) * (0.4f + i * 0.9f);
  th = 3.6f - i * 0.55f;
}

// Toothless silhouette. Drawn in one color; called again with an offset for the rim light.
void dragonShape(TFT_eSprite &s, float flap, float wave, uint16_t body, uint16_t wing, uint16_t farWing) {
  Wing wf, wn;
  calcWing(wf, -4, -8, flap * 0.85f - 0.25f, 0.88f);   // the far wing lags slightly behind
  calcWing(wn, -9, -5, flap, 1.0f);

  lwingFill(s, wf, 20, -4, farWing);

  // tail + natural fin + silhouette part of the prosthetic fin
  float px[6], py[6], th[6];
  for (int i = 0; i < 6; i++) tailPt(i, wave, px[i], py[i], th[i]);
  for (int i = 0; i < 5; i++) {
    ltri(s, px[i], py[i] - th[i], px[i], py[i] + th[i], px[i + 1], py[i + 1] - th[i + 1], body);
    ltri(s, px[i], py[i] + th[i], px[i + 1], py[i + 1] - th[i + 1], px[i + 1], py[i + 1] + th[i + 1], body);
  }
  ltri(s, px[5] - 3, py[5], px[5] + 13, py[5] - 8, px[5] + 18, py[5] - 2, body);
  ltri(s, px[5] - 3, py[5], px[5] + 13, py[5] + 8, px[5] + 18, py[5] + 2, body);

  // legs (folded)
  ltri(s, 9, 6, 19, 4, 15, 14, body);
  ltri(s, -13, 6, -4, 8, -10, 15, body);

  // body, neck, head, ear plates
  lfan(s, BODY, 12, 0, 0, body);
  ltri(s, -27, -8, -13, -9, -14, 3, body);
  ltri(s, -27, -8, -14, 3, -25, 5, body);
  lfan(s, HEAD, 10, -30, -1, body);
  ltri(s, -27, -9, -21, -7, -6, -15, body);
  ltri(s, -28, -6, -22, -4, -8, -8, body);

  // back spikes
  for (int i = 0; i < 6; i++) {
    float x0 = SPK[i][0], y0 = SPK[i][1];
    ltri(s, x0 - 2.5f, y0 + 1, x0 + 2.5f, y0 + 1, x0 + 1, y0 - 4.5f, body);
  }

  lwingFill(s, wn, 19, 0, wing);                       // the near wing goes on top
}

void dragonDetails(TFT_eSprite &s, float flap, float wave, float glow) {
  Wing wf, wn;
  calcWing(wf, -4, -8, flap * 0.85f - 0.25f, 0.88f);
  calcWing(wn, -9, -5, flap, 1.0f);

  // wing bones
  lbones(s, wf, mix(24, 34, 60, 110, 160, 225, glow));
  lbones(s, wn, mix(52, 72, 110, 190, 230, 255, glow));

  // blue light at the tips of the back spikes
  uint16_t pc = mix(30, 70, 130, 170, 235, 255, glow);
  for (int i = 0; i < 6; i++) s.drawPixel(LX(SPK[i][0] + 1), LY(SPK[i][1] - 4), pc);

  // belly line, jaw line, nostril
  lline(s, -22, 5, 12, 6, rgb(26, 32, 48));
  lline(s, -40, 1.5f, -31, 2.8f, rgb(40, 46, 64));
  s.drawPixel(LX(-39), LY(-1.5f), rgb(60, 66, 84));

  // EYE: green, narrowed, angry look (rear corner raised)
  s.fillCircle(LX(-33), LY(-3.5f), 4, rgb(8, 30, 12));
  uint16_t e1 = mix(40, 170, 40, 150, 255, 200, glow);
  uint16_t e2 = mix(110, 255, 80, 255, 255, 255, glow);
  ltri(s, -38, -3.5f, -29, -6, -31.5f, -0.5f, e1);
  ltri(s, -36, -3.3f, -31, -5, -32, -1.8f, e2);
  lline(s, -33.5f, -5.2f, -33.5f, -1.4f, rgb(4, 10, 6));

  // RED prosthetic tail fin
  float px, py, th;
  tailPt(5, wave, px, py, th);
  ltri(s, px - 3, py, px + 13, py + 8, px + 18, py + 2, rgb(190, 28, 30));
  lline(s, px - 1, py + 1, px + 16, py + 4, rgb(70, 8, 10));
  lline(s, px - 3, py, px + 13, py + 8, rgb(255, 120, 100));
}

void drawDragon(TFT_eSprite &s, int x, int y, float flap, float wave, float glow) {
  uint16_t body = rgb(7, 9, 15), wing = rgb(9, 12, 22), farW = rgb(6, 8, 14);

  // blue halo around the body when lightning strikes
  if (glow > 0.30f) {
    uint16_t h = rgb(45 * glow, 105 * glow, 255 * glow);
    static const int8_t hd[4][2] = { {-2, 0}, {2, 0}, {0, -2}, {0, 2} };
    for (int i = 0; i < 4; i++) {
      gDX = x + hd[i][0]; gDY = y + hd[i][1];
      dragonShape(s, flap, wave, h, h, h);
    }
  }
  // dim bottom-right edge, bright top-left edge (light comes from above)
  gDX = x + 1; gDY = y + 1;
  dragonShape(s, flap, wave, rgb(22, 30, 52), rgb(22, 30, 52), rgb(22, 30, 52));
  uint16_t rim = mix(70, 100, 160, 210, 240, 255, glow);
  gDX = x - 1; gDY = y - 1;
  dragonShape(s, flap, wave, rim, rim, rim);

  // main body
  gDX = x; gDY = y;
  dragonShape(s, flap, wave, body, wing, farW);
  dragonDetails(s, flap, wave, glow);
}

void stormIntro() {
  if (!STORM_INTRO || !spritesUp) {
    delay(900);
    logoFadeOut();
    return;
  }
  TFT_eSprite &s = roadSpr;

  struct Strike { uint16_t a, b; float pw; };
  static const Strike ST[6] = { {650, 760, 0.5f}, {1250, 1380, 0.7f}, {1650, 1800, 0.85f},
                                {1950, 2120, 1.0f}, {2250, 2330, 0.8f}, {2400, 2700, 1.0f} };

  const float T1 = 2.3f;               // slow glide duration (s)
  uint32_t t0 = millis(), lastT = t0;
  float fph = 0, wph = 0, glowSm = 0;

  while (millis() - t0 < STORM_MS) {
    uint32_t nowT = millis();
    uint32_t el = nowT - t0;
    float tsec = el / 1000.0f;
    float dtf = (nowT - lastT) / 1000.0f;
    lastT = nowT;
    if (dtf > 0.05f) dtf = 0.05f;

    // first glides slowly over the logo, then speeds up and exits left
    float bx;
    bool fast = (tsec >= T1);
    if (!fast) bx = 380.0f - 96.0f * tsec;
    else {
      float tau = tsec - T1;
      bx = 159.2f - 96.0f * tau - 240.0f * tau * tau;
    }
    fph += dtf * (fast ? 13.0f : 6.0f);        // wing flap speed
    wph += dtf * (fast ? 12.0f : 6.5f);        // tail wave
    float flap = sinf(fph);
    int dX = (int)bx;
    int dY = DRG_Y + (int)(sinf(el * 0.0035f) * 2.0f + cosf(fph) * 1.5f);

    // lightning timing
    int wi = -1;
    float pw = 0;
    for (int i = 0; i < 6; i++) {
      if (el >= ST[i].a && el < ST[i].b) { wi = i; pw = ST[i].pw; }
    }
    bool strike = (wi >= 0) && (((el / 35) % 3) != 2);
    float target = 0.12f + 0.06f * sinf(el * 0.012f);
    if (strike) target = pw;
    glowSm = fmaxf(target, glowSm * 0.82f);
    float flash = glowSm * 50.0f;

    float fadeIn  = ease(el / 450.0f);
    float fadeOut = ease((float)((int)STORM_MS - (int)el) / 450.0f);
    float kCloud  = (fadeIn < fadeOut) ? fadeIn : fadeOut;

    // lightning from the sky (screen coordinates, computed once)
    BoltPts sk, br, a1, a2, a3, a4;
    int sparkX[10], sparkY[10];
    if (strike) {
      int srcX = dX + ((wi * 37) % 61) - 30;
      int hitX = dX + (int)(random(-8, 6) * DRG_SC);
      int hitY = dY - (int)(9 * DRG_SC);
      makeBolt(sk, srcX, 4, hitX, hitY, 7);
      int dir = random(0, 2) ? 1 : -1;
      makeBolt(br, sk.x[3], sk.y[3], sk.x[3] + dir * (int)random(14, 30), sk.y[3] + (int)random(12, 24), 5);
    }
    // electricity moving over the body and wings
    if (glowSm > 0.30f) {
      Wing wnS;
      calcWing(wnS, -9, -5, flap, 1.0f);
#define SXL(v) (dX + (int)((v) * DRG_SC))
#define SYL(v) (dY + (int)((v) * DRG_SC))
      makeBolt(a1, SXL(-40), SYL(-3), SXL(58), SYL(2), 3);
      makeBolt(a2, SXL(wnS.sx), SYL(wnS.sy), SXL(wnS.tx[0]), SYL(wnS.ty[0]), 4);
      makeBolt(a3, SXL(wnS.sx), SYL(wnS.sy), SXL(wnS.tx[2]), SYL(wnS.ty[2]), 4);
      makeBolt(a4, SXL(-30), SYL(4), SXL(26), SYL(3), 3);
      for (int i = 0; i < 10; i++) {
        sparkX[i] = dX + (int)random(-45, 70);
        sparkY[i] = dY + (int)random(-30, 30);
      }
    }

    for (int tile = 0; tile < 4; tile++) {
      int ox = tile * TILE_W;
      s.fillRect(0, 0, TILE_W, SB_H, C_BLACK);

      drawCloudBank(s, ox, el, kCloud, flash);

      bool vis = (dX + 95 >= ox) && (dX - 50 <= ox + TILE_W);
      if (vis) drawDragon(s, dX - ox, dY, flap, wph, glowSm);

      if (strike) {
        drawBolt(s, sk, ox, true);
        drawBolt(s, br, ox, false);
        int ix = sk.x[BOLT_N - 1] - ox, iy = sk.y[BOLT_N - 1];
        s.fillCircle(ix, iy, 3, C_WHITE);
        s.drawCircle(ix, iy, 6, rgb(130, 190, 255));
      }
      if (vis && glowSm > 0.30f) {
        uint16_t vc = rgb(110, 225, 255);
        drawVein(s, a1, ox, vc);  drawBolt(s, a1, ox, false);
        drawVein(s, a2, ox, vc);  drawBolt(s, a2, ox, false);
        drawVein(s, a3, ox, vc);  drawBolt(s, a3, ox, false);
        drawVein(s, a4, ox, vc);  drawBolt(s, a4, ox, false);
        for (int i = 0; i < 10; i++) {
          s.fillRect(sparkX[i] - ox, sparkY[i], 2, 2, (i & 1) ? C_WHITE : vc);
        }
      }

      s.pushSprite(ox, 0, 0, 0, TILE_W, SB_H);
    }
    delay(1);
  }

  tft.fillRect(0, 0, 320, SB_H, C_BLACK);
  delay(100);
  logoFadeOut();
}

uint16_t mix565(uint16_t a, uint16_t b, float t) {
  int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  int r = ar + (int)((br - ar) * t), g = ag + (int)((bg - ag) * t), bl = ab + (int)((bb - ab) * t);
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

uint16_t arcColor(float f, float red) {
  if (f < red) return mix(0, 120, 255, 0, 235, 255, f / red);
  return mix(255, 130, 30, 255, 20, 20, (f - red) / (1.0f - red + 0.0001f));
}


// ================== CAR (rear view, sports coupe) ==================
#define CAR_PLATE   "KRAL"   // plate text (5-6 letters at most)
#define SIGNAL_TEST 0        // set to 1 to blink the amber turn signals as a test

// TURN SIGNALS: off for now. They will be set true/false once connected to a real car.
// WARNING: do NOT connect the car's 12V signal wire DIRECTLY to the ESP32, the board will burn.
// An optocoupler (isolation) circuit is required in between.
bool sigLeft  = false;
bool sigRight = false;

// half width by height (interpolates between values)
int carProfile(int h, const int8_t *hs, const int8_t *ws, int n) {
  for (int i = 1; i < n; i++) {
    if (h <= hs[i]) return ws[i - 1] + (ws[i] - ws[i - 1]) * (h - hs[i - 1]) / (hs[i] - hs[i - 1]);
  }
  return ws[n - 1];
}

void drawCar(TFT_eSprite &s, int cx, int by, float tail, int flame) {
  // --- red neon reflection on the ground ---
  for (int i = 5; i >= 1; i--) {
    s.fillEllipse(cx, by, 36 + i * 3, 3 + i, rgb(78 - i * 12, 0, 4));
  }
  s.fillEllipse(cx, by, 38, 3, rgb(8, 0, 2));

  // --- wide rear tires ---
  for (int sd = -1; sd <= 1; sd += 2) {
    int x = (sd < 0) ? cx - 43 : cx + 30;
    s.fillRoundRect(x, by - 19, 14, 20, 3, rgb(12, 12, 14));
    for (int k = 3; k < 12; k += 4) s.drawFastVLine(x + k, by - 7, 7, rgb(34, 34, 38));
  }

  // --- roof and body (glossy black paint) ---
  static const int8_t hs[] = { 8, 11, 18, 27, 33, 36, 39, 42, 47, 52, 55, 57 };
  static const int8_t ws[] = { 36, 42, 44, 45, 43, 39, 32, 29, 25, 21, 18, 12 };
  for (int h = 8; h <= 57; h++) {
    int y = by - h;
    int hw = carProfile(h, hs, ws, 12);
    int v;                                   // brightness of the row
    if (h >= 54)      v = 70;                // roof light
    else if (h >= 39) v = 30;
    else if (h >= 35) v = 82 - (38 - h) * 6; // highlight on top of the trunk
    else if (h >= 25) v = 24;
    else if (h >= 17) v = 20 + (h - 17) * 2;
    else              v = 18;
    s.drawFastHLine(cx - hw, y, 2 * hw + 1, rgb(v / 2, v / 2, v * 2 / 3));
    if (hw > 6) s.drawFastHLine(cx - hw + 3, y, 2 * hw - 5, rgb(v, v + 2, v + 9));
    s.drawPixel(cx - hw, y, rgb(105, 22, 30));   // red neon reflection on the edge
    s.drawPixel(cx + hw, y, rgb(105, 22, 30));
  }

  // --- rear window ---
  for (int h = 40; h <= 52; h++) {
    int hw = carProfile(h, hs, ws, 12) - 5;
    int k = h - 40;
    s.drawFastHLine(cx - hw, by - h, 2 * hw + 1, rgb(4 + k, 8 + k * 2, 14 + k * 3));
  }
  s.drawLine(cx - 6, by - 51, cx - 16, by - 41, rgb(70, 90, 112));   // glass reflection
  s.drawLine(cx - 3, by - 51, cx - 13, by - 41, rgb(38, 52, 70));
  s.drawFastHLine(cx - 4, by - 54, 9, rgb(150 * tail, 0, 0));        // high brake light

  // --- side mirrors ---
  for (int sd = -1; sd <= 1; sd += 2) {
    s.fillRoundRect(cx + sd * 35 - 4, by - 43, 9, 5, 2, rgb(34, 36, 44));
    s.drawFastHLine(cx + sd * 35 - 3, by - 43, 7, rgb(135, 140, 155));
  }

  // --- spoiler lip ---
  s.drawFastHLine(cx - 33, by - 37, 67, rgb(165, 170, 188));
  s.drawFastHLine(cx - 34, by - 36, 69, rgb(8, 8, 12));

  // --- RED NEON tail light strip ---
  uint16_t halo2 = rgb(65 * tail, 0, 5 * tail);
  uint16_t halo1 = rgb(145 * tail, 0, 12 * tail);
  uint16_t neon  = rgb(255 * tail, 18 * tail, 30 * tail);
  uint16_t hot   = rgb(255 * tail, 150 * tail, 140 * tail);
  s.fillRect(cx - 41, by - 33, 83, 9, rgb(10, 4, 8));
  s.drawFastHLine(cx - 39, by - 32, 79, halo2);
  s.drawFastHLine(cx - 40, by - 31, 81, halo1);
  s.drawFastHLine(cx - 40, by - 30, 81, neon);       // thin center strip
  s.drawFastHLine(cx - 40, by - 29, 81, halo1);
  for (int sd = -1; sd <= 1; sd += 2) {
    int x = (sd < 0) ? cx - 40 : cx + 18;
    s.drawRoundRect(x - 1, by - 33, 25, 8, 3, halo1);
    s.fillRoundRect(x, by - 32, 23, 6, 2, rgb(105 * tail, 0, 8 * tail));
    s.drawFastHLine(x + 2, by - 31, 19, neon);
    s.drawFastHLine(x + 4, by - 30, 15, hot);
    s.drawFastHLine(x + 2, by - 28, 19, neon);
  }

  // --- AMBER turn signals (dark amber glass when off) ---
  bool blinkOn = ((millis() / 380) % 2) == 0;
  for (int sd = -1; sd <= 1; sd += 2) {
    bool active = SIGNAL_TEST || ((sd < 0) ? sigLeft : sigRight);
    bool lit = active && blinkOn;
    int x = (sd < 0) ? cx - 39 : cx + 27;
    if (lit) s.drawRoundRect(x - 2, by - 26, 17, 6, 2, rgb(150, 80, 0));
    s.fillRect(x, by - 24, 13, 2, lit ? rgb(255, 185, 0) : rgb(120, 78, 8));
    if (lit) s.drawFastHLine(x + 2, by - 24, 9, rgb(255, 235, 120));
  }

  // --- license plate ---
  uint16_t pl = rgb(215, 218, 226);
  s.fillRect(cx - 14, by - 23, 29, 9, pl);
  s.drawRect(cx - 15, by - 24, 31, 11, rgb(70, 74, 86));
  s.setTextDatum(MC_DATUM);
  s.setTextColor(rgb(12, 14, 22), pl);
  s.drawString(CAR_PLATE, cx + 1, by - 18, 1);

  // --- lower bumper, diffuser and chrome exhausts ---
  s.drawFastHLine(cx - 40, by - 13, 81, rgb(80, 84, 98));
  s.fillRect(cx - 34, by - 12, 69, 7, rgb(7, 7, 9));
  for (int k = -12; k <= 12; k += 6) s.drawLine(cx + k, by - 11, cx + k + k / 6, by - 5, rgb(52, 55, 66));
  for (int sd = -1; sd <= 1; sd += 2) {
    int x = (sd < 0) ? cx - 31 : cx + 16;
    s.fillRoundRect(x, by - 12, 16, 7, 3, rgb(150, 156, 170));
    s.drawFastHLine(x + 3, by - 12, 10, rgb(235, 238, 248));
    s.fillRoundRect(x + 2, by - 10, 12, 4, 2, rgb(4, 3, 4));
    if (flame > 0) s.fillCircle(x + 8, by - 8, 2 + random(0, 2), rgb(255, 140 + random(0, 100), 20));
  }
  s.drawFastHLine(cx - 30, by - 4, 61, rgb(170 * tail, 0, 14 * tail));   // lower neon
}

// ================== ROAD SCENE ==================
float roadZ = 0;

void drawRoadScene(int sway, float tail, int flame) {
  TFT_eSprite &s = roadSpr;
  float span = RH - 1 - YH;
  int mid = RW / 2;

  s.fillSprite(C_BLACK);

  for (int y = 0; y <= YH; y++) {
    s.drawFastHLine(0, y, RW, rgb(0, 30 * y / YH, 55 * y / YH));
  }
  for (int x = 0; x < RW; x += 4) {
    int h = 2 + ((x * 37) % 7);
    s.fillRect(x, YH - h, 4, h, rgb(4, 10, 18));
    if (((x * 13) % 5) == 0) s.drawPixel(x + 1, YH - h + 1, rgb(0, 140, 200));
  }

  for (int y = YH + 1; y < RH; y++) {
    int hw = mid * (y - YH) / (RH - 1 - YH);
    float f = (y - YH) / span;
    s.drawFastHLine(mid - hw, y, 2 * hw + 1, mix(6, 38, 60, 9, 11, 16, f * 2.5f));
  }

  s.drawLine(mid, YH, 0, RH - 1, C_CYAN);
  s.drawLine(mid, YH, RW - 1, RH - 1, C_CYAN);
  s.drawLine(mid, YH, 3, RH - 1, rgb(0, 80, 130));
  s.drawLine(mid, YH, RW - 4, RH - 1, rgb(0, 80, 130));

  for (int i = 0; i < 7; i++) {
    float d1 = fmodf(i / 7.0f + roadZ, 1.0f);
    float d2 = d1 + 0.07f; if (d2 > 1.0f) d2 = 1.0f;
    float y1 = YH + span * d1 * d1;
    float y2 = YH + span * d2 * d2;
    int dw = (int)(0.6f + 3.6f * d1 * d1);
    int h = (int)(y2 - y1); if (h < 1) h = 1;
    s.fillRect(mid - dw, (int)y1, dw * 2 + 1, h, mix(60, 90, 110, 255, 255, 255, d1));
  }

  for (int i = 0; i < 9; i++) {
    float d = fmodf(i / 9.0f + roadZ, 1.0f);
    float y = YH + span * d * d;
    float hw = mid * d * d;
    int r = 1 + (d > 0.5f) + (d > 0.8f);
    uint16_t col = mix(0, 60, 90, 120, 255, 255, d);
    s.fillCircle(mid - hw, (int)y, r, col);
    s.fillCircle(mid + hw, (int)y, r, col);
  }

  drawCar(s, mid + sway, RH - 8, tail, flame);
}

// ================== ENGINE ==================
float engCycle = 0;
bool  engFiring = false;
int   sparkA = 0, sparkB = 0;
float rpm = 0, speedKmh = 0, tail = 0.45f;
int   gear = 0;


void engineStep(float dt) {
  float visRps = (rpm > 0.01f) ? (0.35f + rpm * 0.55f) : 0.0f;
  float d = visRps * 360.0f * dt;
  if (d > 85.0f) d = 85.0f;

  float pa = engCycle;
  engCycle += d;
  if (engCycle >= 720.0f) engCycle -= 720.0f;

  if (engFiring) {
    if (pa < 360.0f && engCycle >= 360.0f && engCycle > pa) sparkA = 3;
    float pb0 = fmodf(pa + CYL_B_OFFSET, 720.0f);
    float pb1 = fmodf(engCycle + CYL_B_OFFSET, 720.0f);
    if (pb0 < 360.0f && pb1 >= 360.0f && pb1 > pb0) sparkB = 3;
  }
}



// ================== VEHICLE DATA (OBD) ==================
// The main screen shows ONLY the 2 most important values (coolant temperature + fuel) and the fault warning.
// Everything else is on the pages of the CAR app.
#define OBD_DEMO 0     // 1: fake vehicle data (no OBD device), 0: real OBD (Bluetooth adapter)

float cCoolant = NAN, cVolt = NAN, cFuel = NAN, cLoad = NAN, cThrottle = NAN, cIntake = NAN;
float tripKm = 0, tripMaxKmh = 0;
uint32_t tripMs = 0;
bool obdLive = false;          // is real OBD connected (always false in demo mode)

#define MAX_DTC 8
char dtc[MAX_DTC][6];          // fault codes, for example "P0301"
int  nDtc = 0;
bool dtcScanned = false;

char lastAlert[24] = "";
int  lastAlertKey = 0;
int  lastCoolShown = -9999, lastFuelShown = -9999;

uint32_t carLastMs = 0;

void carUpdate(uint32_t now) {
  if (now - carLastMs < 250) return;
  float dts = (now - carLastMs) / 1000.0f;
  if (dts > 1.0f) dts = 1.0f;
  carLastMs = now;

  // trip computer (speed comes from real data)
  if (speedKmh > 2.0f) {
    tripKm += speedKmh * dts / 3600.0f;
    tripMs += (uint32_t)(dts * 1000.0f);
  }
  if (speedKmh > tripMaxKmh) tripMaxKmh = speedKmh;

#if OBD_DEMO
  static float coolBase = 42.0f;                         // a cold engine warms up slowly
  if (coolBase < 88.0f) coolBase += 0.5f * dts;
  cCoolant  = coolBase + ((coolBase >= 88.0f) ? 1.2f * sinf(now / 4000.0f) : 0.0f);
  cVolt     = 14.1f + 0.12f * sinf(now / 3100.0f);
  cFuel     = 74.0f;
  cLoad     = 20.0f + 7.0f * sinf(now / 2500.0f);
  cThrottle = 13.0f + 5.0f * sinf(now / 1800.0f);
  cIntake   = 31.0f + 2.0f * sinf(now / 5200.0f);
#else
  // REAL OBD: the values are filled in by the OBD section below (obdHandlePid).
  // It sets cCoolant, cVolt, cFuel, cLoad, cThrottle and cIntake, and obdLive = true once connected.
  // Values the car does not support stay NAN and are shown as "--".
#endif
}

// Pick the most important warning (priority: engine hot > fault code > battery > fuel)
void computeAlert(char *buf, int n) {
  buf[0] = 0;
  if (!isnan(cCoolant) && cCoolant > 105.0f)      snprintf(buf, n, "! ENGINE HOT");
  else if (nDtc > 0)                              snprintf(buf, n, "! CHECK ENGINE (%d)", nDtc);
  else if (!isnan(cVolt) && (cVolt < 11.8f || cVolt > 15.2f)) snprintf(buf, n, "! BATTERY");
  else if (!isnan(cFuel) && cFuel < 10.0f)        snprintf(buf, n, "! LOW FUEL");
}



// ================== STATIC SCREEN ==================
void drawBar(int x, int y, int w, float f, uint16_t c1r, uint16_t c1g, uint16_t c1b) {
  tft.drawRoundRect(x, y, w, 7, 3, rgb(30, 60, 80));
  int fw = (int)((w - 4) * f);
  for (int px = 0; px < fw; px++) {
    tft.drawFastVLine(x + 2 + px, y + 2, 3, mix(c1r, c1g, c1b, 0, 255, 200, px / (float)(w - 4)));
  }
}


// Large APPS button (bottom right): 226..302 x 214..238


// =====================================================================
// =============== PREMIUM THEME: main screen (gauges + engine) ========
// =====================================================================
// Colors: champagne gold + platinum + ice blue light. Smooth (anti-aliased)
// drawing and the embedded Montserrat font (ui_fonts.h).
#define U_GOLD     rgb(206, 174, 112)
#define U_GOLD_L   rgb(244, 226, 186)
#define U_GOLD_D   rgb(110, 90, 54)
#define U_PLAT     rgb(236, 238, 242)
#define U_GREY     rgb(126, 130, 140)
#define U_DIM      rgb(46, 48, 54)
#define U_ICE      rgb(150, 214, 255)
#define U_ICE_D    rgb(34, 102, 228)
#define U_AMBER    rgb(255, 178, 44)
#define U_REDC     rgb(255, 50, 38)
#define U_FACE     rgb(9, 9, 12)
#define U_TRACK    rgb(30, 32, 38)

// Falls back to the built-in fonts if smooth fonts are off (SMOOTH_FONT disabled in User_Setup.h)
#ifdef SMOOTH_FONT
  #define UI_SMOOTH 1
#else
  #define UI_SMOOTH 0
#endif
#define FN_BIG   4      // fallback built-in font numbers
#define FN_MED   2
#define FN_SMALL 1

void uiFont(TFT_eSPI &d, const uint8_t *f) {
#if UI_SMOOTH
  if (d.fontLoaded) d.unloadFont();
  d.loadFont(f);
#endif
}
void uiFontOff(TFT_eSPI &d) {
#if UI_SMOOTH
  if (d.fontLoaded) d.unloadFont();
#endif
}

// thin gold line: fades out at the ends
void uiHair(int y, int x0, int x1) {
  int c = (x0 + x1) / 2, half = (x1 - x0) / 2;
  for (int x = x0; x < x1; x++) {
    float f = 1.0f - fabsf((x - c) / (float)half);
    f = f * f * (3.0f - 2.0f * f);
    tft.drawPixel(x, y, mix(0, 0, 0, 206, 174, 112, f * 0.9f));
  }
}

// ---------------- GAUGES ----------------
#define GW2 100
#define GH2 124
#define GC_X 50
#define GC_Y 62
TFT_eSprite gaugeSpr = TFT_eSprite(&tft);
TFT_eSprite gaugeBg0 = TFT_eSprite(&tft);
TFT_eSprite gaugeBg1 = TFT_eSprite(&tft);
bool gaugesUp = false;

static inline float gAng(float f) { return (135.0f + 270.0f * f) * PI / 180.0f; }   // screen angle (y points down)

// The static part of the dial is drawn once: chrome frame, face, scale, digits, labels
void uiDrawDial(TFT_eSprite &s, bool isRpm) {
  s.fillSprite(C_BLACK);
  // chrome frame: light from the top left
  for (int t = 0; t < 360; t += 4) {
    float th = (t + 92) * PI / 180.0f;                 // TFT angle -> screen angle
    float l = cosf(th - 225.0f * PI / 180.0f);
    float b = 0.18f + 0.82f * (l > 0 ? l * l : 0.0f);
    uint16_t c = mix(34, 35, 40, 226, 228, 234, b);
    s.drawArc(GC_X, GC_Y, 49, 46, t, t + 4, c, C_BLACK, true);
  }
  s.drawSmoothCircle(GC_X, GC_Y, 45, U_GOLD_D, C_BLACK);
  // face: slightly brighter in the center
  for (int r = 44; r >= 0; r -= 2) {
    float k = 1.0f - r / 44.0f;
    s.fillCircle(GC_X, GC_Y, r, mix(7, 7, 9, 20, 21, 26, k * k));
  }
  // track (empty arc) + red zone
  float red = isRpm ? (CAR_REDLINE / RPM_MAX) : 0.85f;
  s.drawSmoothArc(GC_X, GC_Y, 43, 40, 45, 315, U_TRACK, U_FACE, true);
  int redT = 45 + (int)(270 * red);
  s.drawArc(GC_X, GC_Y, 43, 40, redT, 315, rgb(70, 16, 14), U_TRACK, true);

  // scale ticks
  int majors = isRpm ? 8 : 6;                          // 0..8 thousand / 0..240 (steps of 40)
  int sub = 2;                                         // minor ticks: 500 rpm / 20 km/h
  for (int i = 0; i <= majors * sub; i++) {
    float f = i / (float)(majors * sub);
    float a = gAng(f), ca = cosf(a), sa = sinf(a);
    bool major = (i % sub == 0);
    bool inRed = f >= red - 0.001f;
    uint16_t col = inRed ? rgb(230, 60, 46) : (major ? U_PLAT : U_GREY);
    float r0 = major ? 35.0f : 36.5f;
    s.drawWideLine(GC_X + ca * r0, GC_Y + sa * r0, GC_X + ca * 38.0f, GC_Y + sa * 38.0f,
                   major ? 1.6f : 1.0f, col, rgb(12, 12, 15));
  }
  // digits
  uiFont(s, UI_F_SMALL);
  s.setTextDatum(MC_DATUM);
  int nNum = isRpm ? 9 : 4;                            // RPM: 0..8 / speed: 0, 80, 160, 240 (symmetric)
  for (int n = 0; n < nNum; n++) {
    int v = isRpm ? n : n * 80;
    float f = isRpm ? n / 8.0f : v / SPD_MAX;
    float a = gAng(f);
    float rr = isRpm ? 29.0f : 24.5f;
    char b[5];
    snprintf(b, sizeof(b), "%d", v);
    bool inRed = f >= red - 0.001f;
    s.setTextColor(inRed ? rgb(240, 80, 60) : rgb(196, 200, 208), rgb(16, 16, 20));
    s.drawString(b, GC_X + cosf(a) * rr, GC_Y + sinf(a) * rr + 1, FN_SMALL);
  }
  // unit: below the value
  s.setTextColor(U_GOLD, rgb(15, 15, 18));
  s.drawString(isRpm ? "RPM" : "KM/H", GC_X, GC_Y + 31, FN_SMALL);
  uiFontOff(s);
}

void uiGaugesCreate() {
  if (gaugesUp) return;
  gaugeSpr.setColorDepth(16);
  gaugeBg0.setColorDepth(16);
  gaugeBg1.setColorDepth(16);
  bool ok = gaugeSpr.createSprite(GW2, GH2) && gaugeBg0.createSprite(GW2, GH2) && gaugeBg1.createSprite(GW2, GH2);
  if (!ok) { Serial.println("gauge sprite FAILED"); return; }
  uiDrawDial(gaugeBg0, true);
  uiDrawDial(gaugeBg1, false);
  uiFont(gaugeSpr, UI_F_BIG);                          // the large digit font stays loaded in this sprite
  gaugesUp = true;
}

// Every frame: copy the static dial, draw the lit arc + needle + value, push to the screen
void uiGauge(bool isRpm, float ratio, const char *val, int sx, int sy) {
  TFT_eSprite &g = gaugeSpr;
  TFT_eSprite &bg = isRpm ? gaugeBg0 : gaugeBg1;
  memcpy(g.getPointer(), bg.getPointer(), GW2 * GH2 * 2);
  ratio = constrain(ratio, 0.0f, 1.0f);
  float red = isRpm ? (CAR_REDLINE / RPM_MAX) : 0.85f;

  // as the value rises, the whole arc turns yellow first, then red
  float y0 = red * 0.55f, y1 = red * 0.8f;
  float tY = constrain((ratio - y0) / (y1 - y0), 0.0f, 1.0f);
  float tR = constrain((ratio - y1) / (red - y1), 0.0f, 1.0f);
  int end = 45 + (int)(270 * ratio + 0.5f);
  uint16_t lastCol = U_ICE;
  for (int a = 45; a < end; a += 6) {
    int b = min(a + 6, end);
    float f = (a - 45) / 270.0f;
    uint16_t col = mix(34, 102, 228, 150, 214, 255, f / max(ratio, 0.05f));
    if (tY > 0) {                                      // warming up: goes white first, then amber (avoids beige)
      if (tY < 0.4f) col = mix565(col, rgb(255, 244, 228), tY / 0.4f);
      else col = mix565(rgb(255, 244, 228), U_AMBER, (tY - 0.4f) / 0.6f);
    }
    if (tR > 0) col = mix565(col, U_REDC, tR);
    g.drawArc(GC_X, GC_Y, 43, 40, a, b, col, U_TRACK, true);
    lastCol = col;
  }
  // needle: thin, pointed and bright, on the ring
  float an = gAng(ratio), ca = cosf(an), sa = sinf(an);
  g.drawWedgeLine(GC_X + ca * 31.0f, GC_Y + sa * 31.0f, GC_X + ca * 47.5f, GC_Y + sa * 47.5f,
                  2.6f, 0.8f, rgb(255, 92, 60), rgb(14, 14, 18));
  g.drawSpot(GC_X + ca * 41.5f, GC_Y + sa * 41.5f, 2.2f, U_PLAT, lastCol);
  // value
  g.setTextDatum(MC_DATUM);
  g.setTextColor(U_PLAT, rgb(20, 21, 26));
  g.drawString(val, GC_X, GC_Y + 2, FN_BIG);
  g.pushSprite(sx, sy);
}

// ---------------- ENGINE SCENE (center) ----------------
#define ENG_SH 164      // engine sprite height (the label below goes straight to the screen)

void drawCylinder(TFT_eSprite &s, int cx, float ph, int spark, float heat) {
  int stroke = (int)(ph / 180.0f);
  if (stroke > 3) stroke = 3;
  float sf = (ph - stroke * 180.0f) / 180.0f;
  float phi = ph;
  if (phi >= 360.0f) phi -= 360.0f;
  float rad = phi * PI / 180.0f;
  float sn = sinf(rad), cs = cosf(rad);

  float pinX = cx + ENG_R * sn;
  float pinY = ENG_CY - ENG_R * cs;
  float pyc  = pinY - sqrtf((float)(ENG_L * ENG_L) - (ENG_R * sn) * (ENG_R * sn));
  int pTop = (int)pyc - 6;
  int ivx = cx - 10, evx = cx + 10;
  bool hot = engFiring && stroke == 3;

  // cylinder head: brushed metal
  for (int y = 12; y < 34; y++) {
    float k = (y - 12) / 22.0f;
    s.drawFastHLine(cx - 21, y, 43, mix(92, 94, 102, 38, 39, 44, k));
  }
  s.drawFastHLine(cx - 21, 12, 43, rgb(170, 172, 180));
  s.drawFastHLine(cx - 21, 33, 43, rgb(150, 122, 72));          // gasket (gold)
  // intake / exhaust ports
  s.fillRect(ivx - 4, 0, 9, 34, rgb(6, 12, 22));
  s.fillRect(evx - 4, 0, 9, 34, hot ? rgb(80, 22, 6) : rgb(14, 10, 10));
  uint16_t ie = rgb(60, 90, 130), ee = hot ? rgb(230, 110, 30) : rgb(90, 74, 64);
  s.drawFastVLine(ivx - 5, 0, 34, ie); s.drawFastVLine(ivx + 5, 0, 34, ie);
  s.drawFastVLine(evx - 5, 0, 34, ee); s.drawFastVLine(evx + 5, 0, 34, ee);

  // cylinder: steel walls (turn orange as they heat up)
  s.fillRect(cx - 21, ENG_HEAD, 43, 54, rgb(8, 9, 12));
  uint16_t wl = mix(178, 182, 190, 255, 150, 60, heat), wd = mix(70, 72, 80, 150, 70, 20, heat);
  s.drawFastVLine(cx - 21, ENG_HEAD, 54, wd);
  s.drawFastVLine(cx - 20, ENG_HEAD, 54, wl);
  s.drawFastVLine(cx + 20, ENG_HEAD, 54, wd);
  s.drawFastVLine(cx + 21, ENG_HEAD, 54, mix(40, 41, 46, 90, 40, 12, heat));

  // combustion chamber gas
  int tr, tg, tb;
  if (stroke == 0) {                 // intake: cool blue mist
    tr = 10; tg = (int)(40 + 60 * sf); tb = (int)(90 + 100 * sf);
  } else if (stroke == 1) {          // compression: getting brighter
    tr = (int)(30 + 120 * sf); tg = (int)(100 + 110 * sf); tb = (int)(190 + 60 * sf);
  } else if (stroke == 2) {          // power: white -> gold -> dark red
    if (engFiring) {
      if (sf < 0.12f) { float k = sf / 0.12f; tr = 255; tg = (int)(250 - 50 * k); tb = (int)(235 - 175 * k); }
      else { float k = (sf - 0.12f) / 0.88f; tr = (int)(255 - 175 * k); tg = (int)(200 - 186 * k); tb = (int)(60 - 52 * k); }
    } else { float k = 1.0f - sf; tr = (int)(10 + 150 * k); tg = (int)(10 + 190 * k); tb = (int)(14 + 220 * k); }
  } else {                            // exhaust: smoke
    float k = 1.0f - sf;
    if (engFiring) { tr = (int)(16 + 70 * k); tg = (int)(14 + 40 * k); tb = (int)(14 + 30 * k); }
    else { tr = 6; tg = (int)(10 + 40 * k); tb = (int)(16 + 70 * k); }
  }
  int h = pTop - ENG_HEAD;
  if (h < 1) h = 1;
  for (int y = 0; y < h; y++) {
    float k = y / (float)h;
    s.drawFastHLine(cx - 19, ENG_HEAD + y, 39, mix(tr, tg, tb, tr * 0.4f, tg * 0.4f, tb * 0.4f, k));
  }

  // valves
  int iL = (stroke == 0) ? (int)(sinf(sf * PI) * 4.0f + 0.5f) : 0;
  int eL = (stroke == 3) ? (int)(sinf(sf * PI) * 4.0f + 0.5f) : 0;
  s.fillRect(ivx - 1, 4, 2, 30 + iL, rgb(186, 190, 200));
  s.fillRect(ivx - 4, 33 + iL, 9, 2, rgb(228, 230, 236));
  s.fillRect(evx - 1, 4, 2, 30 + eL, rgb(186, 190, 200));
  s.fillRect(evx - 4, 33 + eL, 9, 2, hot ? rgb(255, 190, 120) : rgb(228, 230, 236));
  s.fillRect(ivx - 3, 2, 7, 2, rgb(70, 150, 230));
  s.fillRect(evx - 3, 2, 7, 2, rgb(220, 120, 50));

  // spark plug: ceramic + gold tip
  s.fillRect(cx - 2, 0, 5, 26, rgb(238, 238, 232));
  s.fillRect(cx - 2, 0, 5, 3, rgb(160, 162, 170));
  s.fillRect(cx - 3, 24, 7, 6, rgb(198, 168, 104));
  s.drawFastVLine(cx, 30, 6, rgb(230, 230, 236));

  // intake / exhaust particles
  if (stroke == 0) {
    for (int i = 0; i < 4; i++) {
      int y = ((int)(ph * 0.45f) + i * 9) % 34;
      s.fillCircle(ivx + ((i & 2) ? 2 : -2), y, 1, (i & 1) ? rgb(160, 210, 255) : rgb(90, 160, 240));
    }
  }
  if (stroke == 3) {
    float e = ph - 540.0f;
    for (int i = 0; i < 4; i++) {
      int y = 33 - (((int)(e * 0.45f) + i * 9) % 34);
      uint16_t col = engFiring ? ((i & 1) ? rgb(255, 140, 40) : rgb(150, 146, 140)) : rgb(110, 150, 200);
      s.fillCircle(evx + ((i & 2) ? 2 : -2), y, 1, col);
    }
  }

  // crank: dark steel disc + gold ring + counterweight
  s.fillSmoothCircle(cx, ENG_CY, 18, rgb(26, 27, 32), C_BLACK);
  s.drawSmoothCircle(cx, ENG_CY, 18, rgb(140, 116, 72), C_BLACK);
  // counterweight: half moon exactly opposite the pin
  {
    int t = (int)(atan2f(-cs, sn) * 180.0f / PI) + 90;   // opposite the pin, TFT arc angle (0 = down)
    t = ((t % 360) + 360) % 360;
    int a0 = t - 65, a1 = t + 65;
    uint16_t cw = rgb(62, 64, 72);
    if (a0 < 0) { s.drawSmoothArc(cx, ENG_CY, 16, 5, a0 + 360, 360, cw, rgb(26, 27, 32)); s.drawSmoothArc(cx, ENG_CY, 16, 5, 0, a1, cw, rgb(26, 27, 32)); }
    else if (a1 > 360) { s.drawSmoothArc(cx, ENG_CY, 16, 5, a0, 360, cw, rgb(26, 27, 32)); s.drawSmoothArc(cx, ENG_CY, 16, 5, 0, a1 - 360, cw, rgb(26, 27, 32)); }
    else s.drawSmoothArc(cx, ENG_CY, 16, 5, a0, a1, cw, rgb(26, 27, 32));
  }

  // piston: chrome
  bool crownHot = engFiring && stroke == 2 && sf < 0.35f;
  static const uint8_t pr[12] = { 236, 214, 196, 120, 186, 110, 176, 160, 150, 136, 120, 96 };
  for (int i = 0; i < 12; i++) {
    uint8_t v = pr[i];
    uint16_t c = (i == 0 && crownHot) ? rgb(255, 180, 80) : rgb(v, v + 2, v + 8 > 255 ? 255 : v + 8);
    s.drawFastHLine(cx - 18, pTop + i, 37, c);
  }
  s.drawFastVLine(cx - 18, pTop, 12, rgb(90, 92, 100));
  s.drawFastVLine(cx + 18, pTop, 12, rgb(70, 72, 80));

  // connecting rod: polished steel
  s.drawWideLine(cx, pyc, pinX, pinY, 3.0f, rgb(196, 200, 210), rgb(8, 9, 12));
  s.fillSmoothCircle(cx, (int)pyc, 3, rgb(40, 42, 50), rgb(150, 154, 162));
  s.fillSmoothCircle(cx, ENG_CY, 4, rgb(150, 124, 76), rgb(26, 27, 32));
  s.fillSmoothCircle((int)pinX, (int)pinY, 3, rgb(240, 242, 248), rgb(26, 27, 32));

  if (spark > 0) {                    // spark
    s.fillSmoothCircle(cx, 37, 5, rgb(255, 236, 150), rgb(255, 250, 235));
    s.drawLine(cx, 35, cx - 4, 37, C_WHITE);
    s.drawLine(cx - 4, 37, cx + 4, 39, C_WHITE);
    s.drawLine(cx + 4, 39, cx - 1, 41, C_WHITE);
  }
}

int lastStrokeShown = -1;
void drawEngineScene(uint32_t now) {
  TFT_eSprite &s = roadSpr;
  // background: darkness that gets very slightly brighter toward the bottom
  for (int y = 0; y < ENG_SH; y++) s.drawFastHLine(0, y, RW, mix(0, 0, 0, 10, 11, 16, y / (float)ENG_SH));

  // crankcase: oil
  s.fillSmoothRoundRect(10, 126, 84, 36, 7, rgb(14, 14, 17), C_BLACK);
  s.drawSmoothRoundRect(10, 126, 7, 6, 84, 36, rgb(120, 98, 60), C_BLACK);
  for (int x = 14; x < 91; x++) {
    int y = 142 + (int)(sinf(x * 0.25f + now * 0.004f) * 1.5f);
    for (int yy = y; yy < 158; yy++) s.drawPixel(x, yy, mix(150, 96, 20, 60, 34, 6, (yy - y) / 16.0f));
    s.drawPixel(x, y, rgb(250, 200, 110));
  }
  // engine block
  s.fillRect(2, 86, 100, 42, rgb(16, 16, 20));
  s.drawFastHLine(2, 86, 100, rgb(90, 92, 100));
  s.drawFastHLine(2, 127, 100, rgb(40, 41, 46));

  float heat = engFiring ? constrain(rpm / RPM_MAX, 0.0f, 1.0f) : 0.0f;
  float phA = engCycle;
  float phB = fmodf(engCycle + CYL_B_OFFSET, 720.0f);
  drawCylinder(s, 26, phA, sparkA, heat);
  drawCylinder(s, 78, phB, sparkB, heat);
  if (sparkA > 0) sparkA--;
  if (sparkB > 0) sparkB--;

  // stroke label: goes straight to the screen, only when it changes
  int st = (int)(phA / 180.0f);
  if (st > 3) st = 3;
  if (st != lastStrokeShown) {
    lastStrokeShown = st;
    static const char *names[4] = { "INTAKE", "COMPRESSION", "POWER", "EXHAUST" };
    uint16_t cols[4] = { rgb(150, 200, 255), rgb(220, 230, 245), U_AMBER, rgb(170, 172, 180) };
    uiFont(tft, UI_F_SMALL);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(cols[st], C_BLACK, true);
    tft.setTextPadding(100);
    tft.drawString(names[st], 160, 208, FN_SMALL);
    tft.setTextPadding(0);
    uiFontOff(tft);
  }
}

// ---------------- TOP BAR: clock + title + internet ----------------
int lastNetShown = -1;
int lastClockMin = -2;

void uiDrawClock(bool force) {
  static uint32_t clkMs = 0;                           // checking once per second is enough
  if (!force && millis() - clkMs < 1000) return;
  clkMs = millis();
  time_t now = time(nullptr);                          // getLocalTime() blocks for 10 ms when there is no time yet, this does not
  struct tm ti;
  localtime_r(&now, &ti);
  char b[8];
  int m = -1;
  if (ti.tm_year > (2016 - 1900)) { m = ti.tm_hour * 60 + ti.tm_min; snprintf(b, sizeof(b), "%02d:%02d", ti.tm_hour, ti.tm_min); }
  else strcpy(b, "--:--");
  if (!force && m == lastClockMin) return;
  lastClockMin = m;
  uiFont(tft, UI_F_MED);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(U_PLAT, C_BLACK, true);
  tft.setTextPadding(54);
  tft.drawString(b, 10, 12, FN_MED);
  tft.setTextPadding(0);
  uiFontOff(tft);
}

void drawNetStatus(bool force) {
  uiDrawClock(force);
  int on = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
  if (!force && on == lastNetShown) return;
  lastNetShown = on;
  uint16_t col = on ? rgb(120, 220, 160) : rgb(255, 90, 70);
  tft.fillRect(250, 4, 66, 16, C_BLACK);
  tft.fillSmoothCircle(258, 12, 3, col, C_BLACK);
  uiFont(tft, UI_F_SMALL);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(on ? U_PLAT : col, C_BLACK, true);
  tft.drawString(on ? "ONLINE" : "OFFLINE", 265, 12, FN_SMALL);
  uiFontOff(tft);
}

// Top title: normally the brand text, blinks red when there is a warning
void uiHeaderText(const char *t, uint16_t col) {
  uiFont(tft, UI_F_TITLE);
  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(176);
  tft.setTextColor(col, C_BLACK, true);
  tft.drawString(t, 160, 12, FN_MED);
  tft.setTextPadding(0);
  uiFontOff(tft);
}

void updateAlert(uint32_t now) {
  char buf[24];
  computeAlert(buf, sizeof(buf));
  bool blink = ((now / 500) % 2) == 0;
  int key = buf[0] ? (blink ? 2 : 1) : 0;
  if (strcmp(buf, lastAlert) == 0 && key == lastAlertKey) return;
  strcpy(lastAlert, buf);
  lastAlertKey = key;
  if (buf[0]) uiHeaderText(buf, blink ? rgb(255, 60, 46) : rgb(120, 24, 18));
  else uiHeaderText("AMG DIGITAL COCKPIT", U_GOLD);
}

// ---------------- BOTTOM: coolant temperature + fuel ----------------
void drawMeter(int cx, const char *label, const char *val, float f, bool hot, bool na) {
  int x = cx - 46, w = 92;
  tft.fillRect(x - 2, 170, w + 4, 24, C_BLACK);
  uiFont(tft, UI_F_SMALL);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(U_GREY, C_BLACK, true);
  tft.drawString(label, x, 176, FN_SMALL);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(hot ? U_REDC : U_PLAT, C_BLACK, true);
  tft.drawString(val, x + w, 176, FN_SMALL);
  uiFontOff(tft);
  tft.fillSmoothRoundRect(x, 186, w, 4, 2, rgb(30, 32, 38), C_BLACK);
  int fw = na ? 0 : (int)(w * constrain(f, 0.0f, 1.0f));
  if (fw >= 4) {
    for (int px = 0; px < fw; px++) {
      float k = px / (float)w;
      uint16_t c = hot ? U_REDC : mix(110, 90, 54, 244, 226, 186, k);
      tft.drawFastVLine(x + px, 187, 2, c);
    }
    tft.fillSmoothCircle(x + fw - 1, 188, 2, hot ? U_REDC : U_GOLD_L, C_BLACK);
  }
}

void updateDashInfo(bool force) {
  char v[10];
  int c = isnan(cCoolant) ? -9998 : (int)roundf(cCoolant);
  if (force || c != lastCoolShown) {
    lastCoolShown = c;
    if (c == -9998) strcpy(v, "--"); else snprintf(v, sizeof(v), UI_SMOOTH ? "%d\xC2\xB0" : "%dC", c);
    drawMeter(54, "COOLANT", v, (c - 40) / 80.0f, c > 105, c == -9998);
  }
  int f = isnan(cFuel) ? -9998 : (int)roundf(cFuel);
  if (force || f != lastFuelShown) {
    lastFuelShown = f;
    if (f == -9998) strcpy(v, "--"); else snprintf(v, sizeof(v), "%d%%", f);
    drawMeter(266, "FUEL", v, f / 100.0f, (f >= 0 && f < 10), f == -9998);
  }
}

// ---------------- BOTTOM BAR ----------------
char lastStatus[16] = "";
void updateStatus(const char *t, uint16_t col) {
  if (strcmp(t, lastStatus) == 0) return;
  strncpy(lastStatus, t, sizeof(lastStatus) - 1);
  lastStatus[sizeof(lastStatus) - 1] = 0;
  uiFont(tft, UI_F_SMALL);
  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(64);
  tft.setTextColor(col, C_BLACK, true);
  tft.drawString(t, 180, 230, FN_SMALL);
  tft.setTextPadding(0);
  uiFontOff(tft);
}

// APPS button (bottom right): 226..302 x 216..238
void drawAppsButton() {
  int x = 226, y = 220, w = 76, h = 20;
  for (int i = 0; i < h; i++) tft.drawFastHLine(x + 3, y + i, w - 6, mix(40, 41, 47, 16, 16, 19, i / (float)h));
  tft.drawSmoothRoundRect(x, y, 10, 9, w, h, U_GOLD_D, C_BLACK);
  for (int r = 0; r < 2; r++)
    for (int c = 0; c < 2; c++)
      tft.fillSmoothRoundRect(237 + c * 6, 224 + r * 6, 4, 4, 1, U_GOLD, rgb(28, 29, 34));
  uiFont(tft, UI_F_MED);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(U_PLAT, rgb(28, 29, 34));
  tft.drawString("APPS", 278, 230, FN_MED);
  uiFontOff(tft);
}

void drawStatic() {
  tft.fillScreen(C_BLACK);
  uiGaugesCreate();
  lastAlert[0] = 0;
  lastAlertKey = 0;
  uiHeaderText("AMG DIGITAL COCKPIT", U_GOLD);
  uiHair(24, 12, 308);
  uiHair(216, 12, 308);

  updateDashInfo(true);

  uiFont(tft, UI_F_MED);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(U_GOLD, C_BLACK, true);
  tft.drawString("SPORT+", 54, 230, FN_MED);
  uiFontOff(tft);

  drawAppsButton();
  lastClockMin = -2;
  drawNetStatus(true);
  lastStatus[0] = 0;
  lastStrokeShown = -1;
}

// ================== SIMULATION ==================
EngPhase ep = E_WAIT;
uint32_t epT0 = 0, lastMs = 0;
bool brandPending = false;   // the engine startup is finished, Mercedes + Toothless are next
bool introDone    = false;   // touch is disabled until the startup finishes
bool  viewEngine = true;
float reveal = 1.0f;

void nextEp(EngPhase n, uint32_t now) { ep = n; epT0 = now; }

void setView(bool engine) {
  if (engine == viewEngine) return;
  viewEngine = engine;
  reveal = 0.0f;
}

// Demo (no OBD): when the sound engine is not running (no speaker / engine sound off / talking)
// the gauge revs by itself. Press and hold = throttle: climbs from idle to ~7.9 and bounces at the top
// like a rev limiter; drops back to idle on release. Same rates as the sound engine.
float demoRpm = 0;
uint32_t demoLimMs = 0;
float demoRevStep(float dt, uint32_t now) {
  const float top = RPM_MAX * 0.985f, idle = IDLE_VIS_RPM, span = top - idle;
  if (demoRpm < idle) demoRpm = idle;
  if (engRevHeld) {
    demoRpm = fminf(top, demoRpm + span * 0.85f * dt);
    if (demoRpm >= top * 0.995f && (int32_t)(now - demoLimMs) >= 0) {   // rev limiter
      demoRpm -= span * 0.06f;
      demoLimMs = now + 95;
    }
  } else {
    demoRpm = fmaxf(idle, demoRpm - span * 0.55f * dt);
  }
  return demoRpm;
}

void updateSim(uint32_t now, float dt) {
  uint16_t green = rgb(0, 255, 120);
  uint16_t amber = rgb(255, 190, 40);

  if (LIVE_MODE) {
    rpm = liveRpm;
    speedKmh = liveSpeed;
    engFiring = (rpm > 0.3f);
    gear = 0;
    tail = 0.45f;
    updateStatus(engFiring ? "READY" : "OFF", engFiring ? green : amber);
    return;
  }

  uint32_t t = now - epT0;

  switch (ep) {
    case E_WAIT:                                        // after the logo: gauge needle sweep
      rpm = 0; speedKmh = 0; engFiring = false;
      updateStatus("START", amber);
      if (t > 250) nextEp(E_CATCH, now);
      break;

    case E_CATCH:
      engFiring = true;
      rpm = 1.4f * ease(t / 220.0f);
      speedKmh = 0;
      updateStatus("IGNITION", rgb(255, 120, 30));
      if (t > 250) nextEp(E_REV, now);
      break;

    case E_REV: {
      engFiring = true;
      float k = constrain(t / 1400.0f, 0.0f, 1.0f);
      float e = k * (2.0f - k);
      rpm = 1.4f + (RPM_MAX - 1.4f) * e;
      speedKmh = SPD_MAX * e;
      tail = 0.45f + 0.55f * e;
      updateStatus("REV", rgb(255, 60, 40));
      if (k >= 1.0f) nextEp(E_HOLD, now);
      break;
    }

    case E_HOLD:
      engFiring = true;
      rpm = RPM_MAX - 0.25f - 0.25f * ((now / 45) % 2);
      speedKmh = SPD_MAX - 3.0f * ((now / 45) % 2);
      updateStatus("REDLINE", C_RED);
      if (t > 450) nextEp(E_DROP, now);
      break;

    case E_DROP: {
      float k = constrain(t / 1100.0f, 0.0f, 1.0f);
      float e = 1.0f - ease(k);
      engFiring = (k < 0.85f);
      rpm = RPM_MAX * e;
      speedKmh = SPD_MAX * e;
      tail = 0.45f + 0.55f * e;
      updateStatus("READY", green);
      if (k >= 1.0f) {
        rpm = AFTER_RPM; speedKmh = 0;
        nextEp(E_DONE, now);      // the logo was already shown at the start: go straight to live data
      }
      break;
    }

    case E_DONE:
      if (obdLive) {                         // real vehicle data
        rpm += (liveRpm - rpm) * fminf(1.0f, dt * 15.0f);   // the needle moves smoothly instead of in steps
        speedKmh = liveSpeed;
        engFiring = (rpm > 0.3f);
        tail = (speedKmh < 2.0f) ? 1.0f : 0.45f;
        updateStatus(engFiring ? "READY" : "OFF", engFiring ? green : amber);
      } else {                               // no OBD: demo (press and hold the engine in the middle = throttle)
        if (engSndOn && engActive) {         // the engine sound is playing: the gauge follows the sound
          rpm = engRealEq / 1000.0f;
          if (rpm < 0.3f) rpm = IDLE_VIS_RPM;
          demoRpm = rpm;
        } else {                             // no sound: the gauge revs by itself
          rpm = demoRevStep(dt, now);
        }
        speedKmh = 0;
        engFiring = true;
        tail = 1.0f;
        if (engRevHeld) updateStatus("REV", C_RED);
        else updateStatus(engSndOn ? "DEMO" : "READY", engSndOn ? amber : green);
      }
      break;
  }
}

// ================== SHIFT LIGHT + GEAR (premium) ==================
int lastLit = -1; bool lastBlink = false;
void updateShiftLights(uint32_t now) {
  const float lo = CAR_REDLINE * 0.6f, hi = CAR_REDLINE * 0.97f;   // the lights are relative to the redline
  int lit = (int)((rpm - lo) / (hi - lo) * 12.0f + 0.5f);
  lit = constrain(lit, 0, 12);
  bool redline = (rpm >= hi);
  bool blink = redline && ((now / 90) % 2 == 0);
  if (lit == lastLit && blink == lastBlink) return;
  lastLit = lit; lastBlink = blink;
  for (int i = 0; i < 12; i++) {
    uint16_t on = (i < 5) ? U_ICE : (i < 9 ? U_AMBER : U_REDC);
    uint16_t col = redline ? (blink ? U_REDC : rgb(50, 8, 6))
                           : ((i < lit) ? on : rgb(26, 27, 32));
    tft.fillSmoothRoundRect(55 + i * 18, 30, 14, 4, 2, col, C_BLACK);
  }
}

int lastGearShown = -1;
void updateGear() {
  int g = gear;
  if (g == 0 && speedKmh > 3.0f) g = 9;            // gear unknown but the car is moving: D
  if (g == lastGearShown) return;
  lastGearShown = g;
  char b[4];
  if (g == 0) snprintf(b, sizeof(b), "N");
  else if (g == 9) snprintf(b, sizeof(b), "D");
  else snprintf(b, sizeof(b), "D%d", g);
  uiFont(tft, UI_F_MED);
  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(34);
  tft.setTextColor(U_PLAT, C_BLACK, true);
  tft.drawString(b, 128, 230, FN_MED);
  tft.setTextPadding(0);
  uiFontOff(tft);
}

// ================== RENDER (main screen) ==================
void render(uint32_t now, float dt) {
  char buf[8];
  snprintf(buf, sizeof(buf), "%.1f", rpm);
  uiGauge(true, rpm / RPM_MAX, buf, 4, 44);
  snprintf(buf, sizeof(buf), "%d", (int)(speedKmh + 0.5f));
  uiGauge(false, speedKmh / SPD_MAX, buf, 216, 44);

  engineStep(dt);
  drawEngineScene(now);
  roadSpr.pushSprite(108, 40, 0, 0, RW, ENG_SH);

  updateShiftLights(now);
  updateGear();
}

// ================== BOTTOM NAVIGATION BAR ==================
void drawNav() {
  tft.fillRect(0, 212, 320, 28, C_BLACK);
  uiHair(212, 10, 310);
  uint16_t c = rgb(200, 204, 212);
  tft.drawWideLine(116, 220, 106, 226, 1.6f, c, C_BLACK);     // back
  tft.drawWideLine(106, 226, 116, 232, 1.6f, c, C_BLACK);
  tft.drawSmoothCircle(160, 226, 7, c, C_BLACK);               // home
  tft.drawSmoothRoundRect(208, 220, 3, 2, 12, 12, c, C_BLACK); // recent apps
}

// ================== WEATHER ICONS ==================
// type: 0 sun, 1 partly cloudy, 2 cloudy, 3 rain, 4 snow, 5 thunderstorm, 6 fog
int codeToIcon(int c) {
  if (c == 0) return 0;
  if (c == 1 || c == 2) return 1;
  if (c == 3) return 2;
  if (c == 45 || c == 48) return 6;
  if ((c >= 51 && c <= 67) || (c >= 80 && c <= 82)) return 3;
  if ((c >= 71 && c <= 77) || c == 85 || c == 86) return 4;
  if (c >= 95) return 5;
  return 2;
}

const char *codeText(int c) {
  if (c == 0) return "CLEAR SKY";
  if (c == 1) return "MOSTLY CLEAR";
  if (c == 2) return "PARTLY CLOUDY";
  if (c == 3) return "OVERCAST";
  if (c == 45 || c == 48) return "FOG";
  if (c >= 51 && c <= 57) return "DRIZZLE";
  if (c >= 61 && c <= 67) return "RAIN";
  if (c >= 71 && c <= 77) return "SNOW";
  if (c >= 80 && c <= 82) return "RAIN SHOWERS";
  if (c == 85 || c == 86) return "SNOW SHOWERS";
  if (c >= 95) return "THUNDERSTORM";
  return "CLOUDY";
}

void drawSun(int cx, int cy, int r) {
  uint16_t col = rgb(255, 200, 40);
  tft.fillCircle(cx, cy, (int)(r * 0.5f), col);
  tft.fillCircle(cx - r / 8, cy - r / 8, (int)(r * 0.3f), rgb(255, 235, 130));
  for (int k = 0; k < 8; k++) {
    float a = k * PI / 4.0f;
    tft.drawLine(cx + cosf(a) * r * 0.68f, cy + sinf(a) * r * 0.68f,
                 cx + cosf(a) * r * 0.95f, cy + sinf(a) * r * 0.95f, col);
  }
}

void drawCloud(int cx, int cy, int r, uint16_t col) {
  tft.fillCircle(cx - r * 4 / 10, cy + r / 10, r * 45 / 100, col);
  tft.fillCircle(cx + r / 10,     cy - r / 10, r * 55 / 100, col);
  tft.fillCircle(cx + r * 55 / 100, cy + r / 8, r * 38 / 100, col);
  tft.fillRect(cx - r * 4 / 10, cy + r / 10, r * 95 / 100, r * 45 / 100, col);
}

void drawWIcon(int type, int cx, int cy, int r) {
  uint16_t cloudL = rgb(205, 215, 230);
  uint16_t cloudD = rgb(120, 135, 155);
  switch (type) {
    case 0: drawSun(cx, cy, r); break;
    case 1:
      drawSun(cx - r * 3 / 10, cy - r * 3 / 10, r * 65 / 100);
      drawCloud(cx + r / 10, cy + r * 2 / 10, r * 80 / 100, cloudL);
      break;
    case 2: drawCloud(cx, cy, r, cloudL); break;
    case 3:
      drawCloud(cx, cy - r / 5, r, cloudD);
      for (int i = 0; i < 3; i++) {
        int x = cx - r * 35 / 100 + i * r * 35 / 100;
        tft.drawLine(x, cy + r * 55 / 100, x - 2, cy + r * 90 / 100, rgb(60, 160, 255));
        tft.drawLine(x + 1, cy + r * 55 / 100, x - 1, cy + r * 90 / 100, rgb(60, 160, 255));
      }
      break;
    case 4:
      drawCloud(cx, cy - r / 5, r, cloudL);
      for (int i = 0; i < 3; i++) {
        int x = cx - r * 35 / 100 + i * r * 35 / 100;
        tft.fillCircle(x, cy + r * 70 / 100 + (i & 1) * 3, max(1, r / 12), C_WHITE);
      }
      break;
    case 5:
      drawCloud(cx, cy - r / 5, r, rgb(85, 95, 115));
      tft.fillTriangle(cx + r / 8, cy + r * 35 / 100, cx - r * 25 / 100, cy + r * 75 / 100,
                       cx + r / 10, cy + r * 70 / 100, rgb(255, 215, 40));
      tft.fillTriangle(cx + r / 10, cy + r * 70 / 100, cx + r * 30 / 100, cy + r * 55 / 100,
                       cx - r / 8, cy + r * 100 / 100, rgb(255, 215, 40));
      break;
    case 6:
      drawCloud(cx, cy - r / 5, r, rgb(150, 160, 175));
      for (int i = 0; i < 3; i++) {
        tft.drawFastHLine(cx - r * 60 / 100, cy + r * 55 / 100 + i * (r / 4 + 1), r * 120 / 100, rgb(150, 165, 180));
      }
      break;
  }
}

// ================== WEATHER DATA ==================
float wTemp = 11.0f, wWind = 14.0f;
int   wCode = 2, wHum = 68;
float dMax[4] = {12, 10, 8, 9};
float dMin[4] = {5, 4, 2, 3};
int   dCode[4] = {2, 3, 61, 0};
char  dLbl[4][6] = {"TODAY", "D+1", "D+2", "D+3"};
bool  wOk = false;
bool  wStale = false;          // did the last refresh fail
bool  forceW = false;          // force a refresh
uint32_t lastWeatherMs = 0;

const char *dowName[7] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};

int dayOfWeek(int y, int m, int d) {
  static const int t[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (m < 3) y -= 1;
  return (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
}

float numAfter(const String &s, int from, const char *key) {
  int i = s.indexOf(key, from);
  if (i < 0) return NAN;
  return atof(s.c_str() + i + strlen(key));
}

bool arrAfter(const String &s, int from, const char *key, float *out, int n) {
  int i = s.indexOf(key, from);
  if (i < 0) return false;
  i = s.indexOf('[', i);
  if (i < 0) return false;
  i++;
  for (int k = 0; k < n; k++) {
    out[k] = atof(s.c_str() + i);
    int c = s.indexOf(',', i);
    if (c < 0) { return (k == n - 1); }
    i = c + 1;
  }
  return true;
}

char wErr[24] = "";

bool fetchWeather() {
  wErr[0] = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (savedSsid.length() == 0) { strcpy(wErr, "NO WIFI SAVED"); return false; }
    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_11dBm);
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(100);
    if (WiFi.status() != WL_CONNECTED) { strcpy(wErr, "WIFI FAIL"); return false; }
  }
  Serial.printf("weather: free heap %u\n", (unsigned)ESP.getFreeHeap());

  String path = String("api.open-meteo.com/v1/forecast?latitude=") + CITY_LAT +
                "&longitude=" + CITY_LON +
                "&current=temperature_2m,relative_humidity_2m,weather_code,wind_speed_10m" +
                "&daily=weather_code,temperature_2m_max,temperature_2m_min" +
                "&forecast_days=4&timezone=auto";

  String body;
  int code = -99;
  // attempts 1 and 3 use HTTP (less memory), attempt 2 uses HTTPS (fallback)
  for (int attempt = 0; attempt < 3; attempt++) {
    bool secure = (attempt == 1);
    if (secure && ESP.getMaxAllocHeap() < 45000) continue;

    WiFiClient plainClient;
    WiFiClientSecure tlsClient;
    tlsClient.setInsecure();
    HTTPClient http;
    http.setConnectTimeout(8000);
    http.setTimeout(8000);
    http.useHTTP10(true);            // avoids chunked encoding problems
    String url = String(secure ? "https://" : "http://") + path;
    bool begun = secure ? http.begin(tlsClient, url) : http.begin(plainClient, url);
    if (!begun) { strcpy(wErr, "BEGIN FAIL"); continue; }
    code = http.GET();
    if (code == 200) {
      body = http.getString();
      http.end();
      if (body.length() >= 50) break;
      code = -98;
      strcpy(wErr, "EMPTY REPLY");
    } else {
      snprintf(wErr, sizeof(wErr), "HTTP %d", code);
      http.end();
    }
    Serial.printf("weather try %d: %s\n", attempt + 1, wErr);
    delay(700);
  }
  if (code != 200) return false;

  int cur = body.indexOf("\"current\":{");
  int day = body.indexOf("\"daily\":{");
  if (cur < 0 || day < 0) { strcpy(wErr, "PARSE 1"); return false; }

  float t = numAfter(body, cur, "\"temperature_2m\":");
  float h = numAfter(body, cur, "\"relative_humidity_2m\":");
  float c = numAfter(body, cur, "\"weather_code\":");
  float w = numAfter(body, cur, "\"wind_speed_10m\":");
  if (isnan(t) || isnan(c)) { strcpy(wErr, "PARSE 2"); return false; }

  float codes[4], mx[4], mn[4];
  if (!arrAfter(body, day, "\"weather_code\":[", codes, 4) ||
      !arrAfter(body, day, "\"temperature_2m_max\":[", mx, 4) ||
      !arrAfter(body, day, "\"temperature_2m_min\":[", mn, 4)) {
    strcpy(wErr, "PARSE 3");
    return false;
  }

  wTemp = t; wHum = isnan(h) ? 0 : (int)h; wCode = (int)c; wWind = isnan(w) ? 0 : w;
  for (int i = 0; i < 4; i++) {
    dCode[i] = (int)codes[i]; dMax[i] = mx[i]; dMin[i] = mn[i];
  }

  int ti = body.indexOf("\"time\":[\"", day);
  if (ti >= 0) {
    int base = ti + 9;
    for (int i = 0; i < 4; i++) {
      const char *p = body.c_str() + base + i * 13;
      int y = atoi(p), m = atoi(p + 5), d = atoi(p + 8);
      if (m >= 1 && m <= 12) {
        strcpy(dLbl[i], i == 0 ? "TODAY" : dowName[dayOfWeek(y, m, d)]);
      }
    }
  }
  wErr[0] = 0;
  return true;
}

// ================== WEATHER SCREEN ==================
void drawWeatherScreen() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("WEATHER", 160, 12, 2);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(rgb(120, 170, 200), C_BLACK);
  tft.drawString(CITY_NAME, 12, 12, 2);
  tft.setTextDatum(MR_DATUM);
  bool live = wOk && !wStale;
  tft.setTextColor(live ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(live ? "LIVE" : "REFRESH", 308, 12, 2);
  glowLine(26);
  if (!wOk) {                    // do not show fake numbers when there is no real data
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(rgb(255, 190, 40), C_BLACK);
    tft.drawString("NO WEATHER DATA", 160, 90, 4);
    tft.setTextColor(rgb(200, 210, 225), C_BLACK);
    tft.drawString(WiFi.status() == WL_CONNECTED ? "Tap REFRESH to try again"
                                                 : "Connect to WiFi first", 160, 130, 2);
    tft.drawString(wErr, 160, 160, 2);
    char mem[32];
    snprintf(mem, sizeof(mem), "free memory %u", (unsigned)ESP.getFreeHeap());
    tft.drawString(mem, 160, 185, 1);
    drawNav();
    return;
  }
  if (wStale && wErr[0]) {
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(rgb(255, 120, 80), C_BLACK);
    tft.drawString(wErr, 308, 34, 1);
  }

  // large icon
  drawWIcon(codeToIcon(wCode), 62, 76, 30);

  // temperature
  char buf[24];
  snprintf(buf, sizeof(buf), "%d", (int)roundf(wTemp));
  tft.setTextDatum(TL_DATUM);
  tft.setTextSize(2);
  tft.setTextColor(C_WHITE, C_BLACK);
  int w = tft.drawString(buf, 118, 38, 4);
  tft.setTextSize(1);
  tft.drawCircle(118 + w + 8, 48, 4, C_WHITE);
  tft.drawCircle(118 + w + 8, 48, 3, C_WHITE);
  tft.setTextColor(C_WHITE, C_BLACK);
  tft.drawString("C", 118 + w + 16, 44, 4);

  // condition
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString(codeText(wCode), 118, 96, 2);

  // humidity + wind
  tft.setTextColor(rgb(140, 190, 215), C_BLACK);
  snprintf(buf, sizeof(buf), "HUM %d%%", wHum);
  tft.drawString(buf, 20, 120, 2);
  snprintf(buf, sizeof(buf), "WIND %d km/h", (int)roundf(wWind));
  tft.drawString(buf, 150, 120, 2);

  // 4-day forecast
  for (int i = 0; i < 4; i++) {
    int x = 8 + i * 78;
    tft.fillRoundRect(x, 146, 70, 62, 6, rgb(6, 16, 26));
    tft.drawRoundRect(x, 146, 70, 62, 6, rgb(0, 70, 110));
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(i == 0 ? C_CYAN : rgb(170, 200, 220), rgb(6, 16, 26));
    tft.drawString(dLbl[i], x + 35, 157, 2);
    drawWIcon(codeToIcon(dCode[i]), x + 35, 177, 10);
    snprintf(buf, sizeof(buf), "%d/%d", (int)roundf(dMax[i]), (int)roundf(dMin[i]));
    tft.setTextColor(C_WHITE, rgb(6, 16, 26));
    tft.drawString(buf, x + 35, 198, 2);
  }
  drawNav();
}

void openWeather() {
  screen = SCR_WEATHER;
  uint32_t now = millis();
  if (forceW || !wOk || now - lastWeatherMs > 600000UL) {
    forceW = false;
    if (savedSsid.length() > 0 || WiFi.status() == WL_CONNECTED) {
      tft.fillScreen(C_BLACK);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(C_CYAN, C_BLACK);
      tft.drawString("LOADING WEATHER...", 160, 110, 2);
      drawWIcon(1, 160, 150, 22);
      bool ok = fetchWeather();
      wStale = !ok;
      if (ok) { wOk = true; lastWeatherMs = millis(); }
    }
  }
  drawWeatherScreen();
}

// ================== WIFI ==================
#define MAX_NET 6
struct Net { char ssid[33]; int rssi; bool open; };
Net nets[MAX_NET];
int nNets = 0;
String selSsid = "";
bool selOpen = false;

// ---------- saved networks (5 at most, kept after a power loss) ----------
#define MAX_SAVED 5

int findSaved(const String &ssid) {
  for (int i = 0; i < MAX_SAVED; i++) {
    if (prefs.getString(("s" + String(i)).c_str(), "") == ssid) return i;
  }
  return -1;
}

String savedPassFor(int i) {
  return prefs.getString(("p" + String(i)).c_str(), "");
}

void rememberWifi(const String &ssid, const String &pass) {
  int slot = findSaved(ssid);
  if (slot < 0) slot = findSaved("");          // empty slot
  if (slot < 0) {                              // if full, overwrite in turn
    slot = prefs.getInt("next", 0) % MAX_SAVED;
    prefs.putInt("next", (slot + 1) % MAX_SAVED);
  }
  prefs.putString(("s" + String(slot)).c_str(), ssid);
  prefs.putString(("p" + String(slot)).c_str(), pass);
  prefs.putString("ssid", ssid);               // last used
  prefs.putString("pass", pass);
  savedSsid = ssid;
  savedPass = pass;
}

void forgetWifi(const String &ssid) {
  int i = findSaved(ssid);
  if (i >= 0) {
    prefs.putString(("s" + String(i)).c_str(), "");
    prefs.putString(("p" + String(i)).c_str(), "");
  }
  if (prefs.getString("ssid", "") == ssid) {
    prefs.putString("ssid", "");
    prefs.putString("pass", "");
    savedSsid = "";
    savedPass = "";
  }
}

// Turn the radio on with slightly reduced power (so a current spike does not reset the board)
void wifiRadioOn() {
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_11dBm);
}

// Retries in the background when there is no connection (does not freeze the screen)
uint32_t lastRetryMs = 0;
int retryIdx = -1;

void autoReconnect(uint32_t now) {
  if (screen == SCR_WIFI || (screen == SCR_KEYB && kbMode == 0)) return;
  if (WiFi.status() == WL_CONNECTED) { lastRetryMs = now; retryIdx = -1; return; }
  // In the car (OBD connected) a WiFi search slows Bluetooth down for seconds: try once every 2 minutes
  uint32_t gap = obdConnected ? 120000UL : 15000UL;
  if (now - lastRetryMs < gap) return;
  lastRetryMs = now;

  String ssid = "", pass = "";
  for (int k = 0; k < MAX_SAVED && ssid.length() == 0; k++) {
    retryIdx = (retryIdx + 1) % MAX_SAVED;
    ssid = prefs.getString(("s" + String(retryIdx)).c_str(), "");
    if (ssid.length() > 0) pass = savedPassFor(retryIdx);
  }
  if (ssid.length() == 0) return;
  WiFi.disconnect();
  WiFi.begin(ssid.c_str(), pass.c_str());
}

void drawWifiIcon(int cx, int cy, int r, uint16_t col) {
  for (int k = 1; k <= 3; k++) {
    int rr = r * k / 3;
    for (int a = 230; a <= 310; a++) {
      float rad = a * PI / 180.0f;
      int x = cx + cosf(rad) * rr;
      int y = cy + r / 2 + sinf(rad) * rr;
      tft.drawPixel(x, y, col);
      tft.drawPixel(x, y + 1, col);
    }
  }
  tft.fillCircle(cx, cy + r / 2, max(2, r / 9), col);
}

void drawBars(int x, int base, int rssi, uint16_t col) {
  int lvl = rssi > -55 ? 4 : (rssi > -65 ? 3 : (rssi > -75 ? 2 : 1));
  for (int i = 0; i < 4; i++) {
    int h = 3 + i * 3;
    tft.fillRect(x + i * 5, base - h, 3, h, (i < lvl) ? col : rgb(25, 40, 52));
  }
}

void scanWifi() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("SCANNING...", 160, 105, 4);
  drawWifiIcon(160, 150, 24, rgb(120, 220, 255));

  WiFi.mode(WIFI_STA);
  if (WiFi.status() != WL_CONNECTED) { WiFi.disconnect(); delay(100); }  // keeps the scan from hanging
  int n = WiFi.scanNetworks();
  nNets = 0;
  for (int i = 0; i < n && nNets < MAX_NET; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    bool dup = false;
    for (int j = 0; j < nNets; j++) if (s == nets[j].ssid) dup = true;
    if (dup) continue;
    strncpy(nets[nNets].ssid, s.c_str(), 32);
    nets[nNets].ssid[32] = 0;
    nets[nNets].rssi = WiFi.RSSI(i);
    nets[nNets].open = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
    nNets++;
  }
  WiFi.scanDelete();
}

void drawWifiScreen() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("WIFI", 160, 12, 2);

  // top left: connection status
  bool on = (WiFi.status() == WL_CONNECTED);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(on ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  if (on) {
    String s = WiFi.SSID();
    if (s.length() > 11) s = s.substring(0, 11);
    tft.drawString(s, 8, 12, 2);
  } else {
    tft.drawString("NOT CONNECTED", 8, 12, 2);
  }

  // top right: SCAN button
  tft.fillRoundRect(252, 3, 60, 20, 5, rgb(0, 28, 48));
  tft.drawRoundRect(252, 3, 60, 20, 5, rgb(0, 150, 210));
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_WHITE, rgb(0, 28, 48));
  tft.drawString("SCAN", 282, 13, 2);
  // button to switch to the BT page
  tft.fillRoundRect(190, 3, 56, 20, 5, rgb(0, 28, 48));
  tft.drawRoundRect(190, 3, 56, 20, 5, rgb(0, 150, 210));
  tft.setTextColor(C_WHITE, rgb(0, 28, 48));
  tft.drawString("BT >", 218, 13, 2);
  glowLine(26);

  if (nNets == 0) {
    tft.setTextColor(rgb(255, 190, 40), C_BLACK);
    tft.drawString("NO NETWORKS FOUND", 160, 110, 2);
  }

  for (int i = 0; i < nNets; i++) {
    int y = 32 + i * 26;
    bool cur = on && (WiFi.SSID() == String(nets[i].ssid));
    tft.fillRoundRect(8, y, 304, 24, 5, rgb(6, 16, 26));
    tft.drawRoundRect(8, y, 304, 24, 5, cur ? rgb(0, 200, 100) : rgb(0, 70, 110));

    String s = nets[i].ssid;
    if (s.length() > 24) s = s.substring(0, 24);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(cur ? rgb(0, 255, 120) : C_WHITE, rgb(6, 16, 26));
    tft.drawString(s, 16, y + 12, 2);

    if (findSaved(String(nets[i].ssid)) >= 0) {
      tft.setTextDatum(MR_DATUM);
      tft.setTextColor(rgb(0, 220, 255), rgb(6, 16, 26));
      tft.drawString("SAVED", 260, y + 12, 1);
    }

    // lock icon
    if (!nets[i].open) {
      uint16_t lc = rgb(255, 190, 40);
      tft.drawRoundRect(268, y + 4, 8, 9, 3, lc);
      tft.fillRect(266, y + 10, 12, 9, lc);
    }
    drawBars(284, y + 19, nets[i].rssi, rgb(0, 220, 255));
  }
  drawNav();
}

void openWifi() {
  screen = SCR_WIFI;
  scanWifi();
  drawWifiScreen();
}

// ================== KEYBOARD ==================
String kbText = "";
bool kbShift = false;
bool kbSym = false;

const char *rowsL[4] = { "1234567890", "qwertyuiop", "asdfghjkl", "zxcvbnm" };
const char *rowsS[4] = { "1234567890", "!@#$%^&*()", "-_=+[]{};", ".,?/:'\"~|`" };

int kbX0(int n) { return (320 - n * 32) / 2 + 1; }

void kbKey(int x, int y, int w, int h, const char *label, uint16_t fill, uint16_t border) {
  tft.fillRoundRect(x, y, w, h, 5, fill);
  tft.drawRoundRect(x, y, w, h, 5, border);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_WHITE, fill);
  tft.drawString(label, x + w / 2, y + h / 2, 2);
}

void kbDrawField() {
  uint16_t bg = rgb(6, 16, 26);
  tft.fillRoundRect(4, 24, 246, 28, 5, bg);
  tft.drawRoundRect(4, 24, 246, 28, 5, rgb(0, 150, 210));
  String shown = kbText;
  if (shown.length() > 24) shown = shown.substring(shown.length() - 24);
  shown += "_";
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(C_WHITE, bg);
  tft.drawString(shown, 10, 38, 2);
}

void drawKeyboard() {
  tft.fillScreen(C_BLACK);
  uint16_t keyBg = rgb(10, 28, 44), keyBd = rgb(0, 80, 120);
  uint16_t ctlBg = rgb(0, 40, 70),  ctlBd = rgb(0, 150, 210);

  // top: network name (in AI mode: question title)
  String s = selSsid;
  if (s.length() > 26) s = s.substring(0, 26);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString(kbMode == 1 ? String("ASK TOOTHLESS") : kbMode == 2 ? String("DRIVER NAME") : ("PASSWORD: " + s), 6, 11, 2);

  kbDrawField();
  kbKey(256, 24, 60, 28, "BACK", rgb(50, 16, 16), rgb(200, 60, 60));

  const char **rows = kbSym ? rowsS : rowsL;
  for (int r = 0; r < 4; r++) {
    int n = strlen(rows[r]);
    int x0 = kbX0(n);
    int y = 56 + r * 32;
    for (int i = 0; i < n; i++) {
      char ch = rows[r][i];
      if (!kbSym && kbShift && ch >= 'a' && ch <= 'z') ch -= 32;
      char lab[2] = { ch, 0 };
      kbKey(x0 + i * 32, y, 30, 30, lab, keyBg, keyBd);
    }
  }

  // bottom control row
  kbKey(2,   184, 50, 34, kbSym ? "abc" : "123", ctlBg, ctlBd);
  kbKey(56,  184, 56, 34, "SHIFT", kbShift ? rgb(0, 110, 160) : ctlBg, ctlBd);
  kbKey(116, 184, 96, 34, "SPACE", keyBg, keyBd);
  kbKey(216, 184, 46, 34, "DEL", rgb(50, 16, 16), rgb(200, 60, 60));
  kbKey(266, 184, 52, 34, "OK", rgb(0, 80, 40), rgb(0, 220, 110));
}

// Connect to WiFi. Returns true on success.
bool connectWifi(const String &ssid, const String &pass) {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("CONNECTING", 160, 70, 4);
  String s = ssid;
  if (s.length() > 26) s = s.substring(0, 26);
  tft.setTextColor(rgb(140, 190, 215), C_BLACK);
  tft.drawString(s, 160, 100, 2);
  drawWifiIcon(160, 150, 24, rgb(120, 220, 255));

  WiFi.disconnect();
  delay(100);
  wifiRadioOn();
  WiFi.begin(ssid.c_str(), pass.c_str());

  uint32_t t0 = millis();
  int dots = 0;
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(400);
    dots = (dots + 1) % 4;
    String d = "";
    for (int i = 0; i < dots; i++) d += ".";
    tft.setTextPadding(60);
    tft.setTextColor(C_WHITE, C_BLACK);
    tft.drawString(d, 160, 200, 4);
    tft.setTextPadding(0);
  }
  return WiFi.status() == WL_CONNECTED;
}

void doConnect() {
  // Save FIRST: the password is kept even if the board resets while connecting
  int before = findSaved(selSsid);
  String oldPass = before >= 0 ? savedPassFor(before) : String("");
  rememberWifi(selSsid, kbText);

  bool ok = connectWifi(selSsid, kbText);
  if (ok) {

    tft.fillScreen(C_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(rgb(0, 255, 120), C_BLACK);
    tft.drawString("CONNECTED!", 160, 120, 4);
    delay(1200);

    forceW = true;       // fetch fresh data when Weather is opened
    screen = SCR_WIFI;
    drawWifiScreen();
  } else {
    WiFi.disconnect();
    // could not connect: do not keep the wrong password
    if (before >= 0) rememberWifi(selSsid, oldPass);
    else forgetWifi(selSsid);
    tft.fillScreen(C_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_RED, C_BLACK);
    tft.drawString("FAILED", 160, 100, 4);
    tft.setTextColor(rgb(200, 210, 225), C_BLACK);
    tft.drawString("Wrong password or weak signal", 160, 140, 2);
    delay(1800);
    if (selOpen) {
      screen = SCR_WIFI;
      drawWifiScreen();
    } else {
      screen = SCR_KEYB;
      drawKeyboard();      // the password was not cleared, fix it and try again
    }
  }
}

void startKeyboard(int idx) {
  kbMode = 0;              // WiFi password mode
  selSsid = nets[idx].ssid;
  selOpen = nets[idx].open;
  kbText = "";
  kbShift = false;
  kbSym = false;

  // do not ask anything if already connected to this network
  if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == selSsid) return;

  // saved network: connect without asking for the password
  int k = findSaved(selSsid);
  if (k >= 0) {
    kbText = savedPassFor(k);
    screen = SCR_WIFI;
    doConnect();         // opens the keyboard if it fails
    return;
  }

  if (selOpen) {
    screen = SCR_WIFI;
    doConnect();
    return;
  }
  screen = SCR_KEYB;
  drawKeyboard();
}

void kbTap(int tx, int ty) {
  // BACK
  if (ty >= 24 && ty < 54 && tx >= 256) {
    if (kbMode == 1) { kbMode = 0; openAI(); return; }   // cancel the AI question
    if (kbMode == 2) { kbMode = 0; openSettings(); return; }
    screen = SCR_WIFI;
    drawWifiScreen();
    return;
  }

  int maxLen = (kbMode == 1) ? 120 : (kbMode == 2) ? 20 : 63;

  // letter / digit rows
  for (int r = 0; r < 4; r++) {
    int y = 56 + r * 32;
    if (ty >= y && ty < y + 32) {
      const char **rows = kbSym ? rowsS : rowsL;
      int n = strlen(rows[r]);
      int x0 = kbX0(n);
      if (tx < x0) return;
      int i = (tx - x0) / 32;
      if (i >= n) return;
      char ch = rows[r][i];
      if (!kbSym && kbShift && ch >= 'a' && ch <= 'z') ch -= 32;
      if ((int)kbText.length() < maxLen) kbText += ch;
      if (kbShift) {
        kbShift = false;
        drawKeyboard();
      } else {
        kbDrawField();
      }
      return;
    }
  }

  // control row
  if (ty >= 184 && ty < 220) {
    if (tx < 54) {                       // 123 / abc
      kbSym = !kbSym;
      drawKeyboard();
    } else if (tx < 114) {               // SHIFT
      kbShift = !kbShift;
      drawKeyboard();
    } else if (tx < 214) {               // SPACE
      if ((int)kbText.length() < maxLen) kbText += ' ';
      kbDrawField();
    } else if (tx < 264) {               // DEL
      if (kbText.length() > 0) kbText.remove(kbText.length() - 1);
      kbDrawField();
    } else {                             // OK
      if (kbMode == 1) aiAskFromKeyboard();
      else if (kbMode == 2) setNameFromKeyboard();
      else doConnect();
    }
  }
}

// ================== BLUETOOTH MUSIC (BLE HID media keys) ==================
// The ESP32 appears to the iPhone as a "Bluetooth media remote".
// Audio keeps playing through the car, the ESP32 only sends commands.
#define MK_NEXT   0x00B5
#define MK_PREV   0x00B6
#define MK_PLAY   0x00CD
#define MK_VOLUP  0x00E9
#define MK_VOLDN  0x00EA
#define MK_MUTE   0x00E2

NimBLEServer         *bleServer = nullptr;
NimBLEHIDDevice      *hidDev    = nullptr;
NimBLECharacteristic *mediaIn   = nullptr;
bool bleStarted = false;
volatile bool bleConnected = false;
volatile bool bleChanged   = false;

// Consumer Control HID descriptor (Report ID 1, 16-bit key code)
static const uint8_t hidMap[] = {
  0x05, 0x0C,        // Usage Page (Consumer)
  0x09, 0x01,        // Usage (Consumer Control)
  0xA1, 0x01,        // Collection (Application)
  0x85, 0x01,        //   Report ID (1)
  0x15, 0x00,        //   Logical Min (0)
  0x26, 0xFF, 0x03,  //   Logical Max (0x03FF)
  0x19, 0x00,        //   Usage Min (0)
  0x2A, 0xFF, 0x03,  //   Usage Max (0x03FF)
  0x75, 0x10,        //   Report Size (16)
  0x95, 0x01,        //   Report Count (1)
  0x81, 0x00,        //   Input (Data, Array)
  0xC0               // End Collection
};

// Called once at startup
bool startBle() {
  brBegin();                                 // bridge UART (speaker)
  if (bleStarted) return true;

  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setSecurityAuth(true, false, true);          // remember the pairing
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT); // do not ask for a PIN
  // also store the identity keys so the phone can be recognized again
  NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);

  bleServer = NimBLEDevice::createServer();
  bleServer->advertiseOnDisconnect(true);   // become visible again after a disconnect
  hidDev = new NimBLEHIDDevice(bleServer);

#if NIMBLE_V2
  mediaIn = hidDev->getInputReport(1);
  hidDev->setManufacturer("AMG");
  hidDev->setPnp(0x02, 0x02e5, 0x11a1, 0x0210);
  hidDev->setHidInfo(0x00, 0x01);
  hidDev->setReportMap((uint8_t *)hidMap, sizeof(hidMap));
  hidDev->setBatteryLevel(100);
  bleServer->start();
#else
  mediaIn = hidDev->inputReport(1);
  hidDev->manufacturer()->setValue(std::string("AMG"));
  hidDev->pnp(0x02, 0xe502, 0xa111, 0x0210);
  hidDev->hidInfo(0x00, 0x01);
  hidDev->reportMap((uint8_t *)hidMap, sizeof(hidMap));
  hidDev->startServices();
  hidDev->setBatteryLevel(100);
#endif

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setAppearance(HID_KEYBOARD);
#if NIMBLE_V2
  adv->addServiceUUID(hidDev->getHidService()->getUUID());
  adv->setName(BLE_NAME);
  adv->enableScanResponse(true);
#else
  adv->addServiceUUID(hidDev->hidService()->getUUID());
  adv->setScanResponse(true);
#endif

  bleStarted = adv->start();
  Serial.printf("BLE %s, free heap %u\n", bleStarted ? "ok" : "FAIL", (unsigned)ESP.getFreeHeap());
  return bleStarted;
}

// Check the connection state (works with both library versions)
uint32_t bleLinkMs = 0, bleAdvCheckMs = 0;
bool bleSecAsked = false;
bool bleAllowed = true;   // false in AI mode: phone connection is off

void pollBle() {
  if (!bleStarted) return;
  if (!bleAllowed) {                       // AI mode: leave the phone alone
    if (bleConnected) { bleConnected = false; bleChanged = true; }
    return;
  }
  uint32_t ms = millis();
  bool now = bleServer->getConnectedCount() > 0;
  if (now != bleConnected) {
    bleConnected = now;
    bleChanged = true;
    bleLinkMs = ms;
    bleSecAsked = false;
  }

  if (now) {
    // 1 s after connecting, request a secure link if it is not encrypted (uses the stored key)
    if (!bleSecAsked && ms - bleLinkMs > 1000) {
      bleSecAsked = true;
      NimBLEConnInfo info = bleServer->getPeerInfo((uint8_t)0);
      if (!info.isEncrypted()) NimBLEDevice::startSecurity(info.getConnHandle());
    }
  } else if (ms - bleAdvCheckMs > 3000) {
    // stay visible while disconnected so the phone reconnects by itself
    bleAdvCheckMs = ms;
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    if (!adv->isAdvertising()) adv->start();
  }
}

// Entering AI mode: drop the BLE link to the phone and become invisible (OBD stays connected)
void bleSuspend() {
  if (!bleStarted || !bleAllowed) return;
  bleAllowed = false;
  bleServer->advertiseOnDisconnect(false);
  NimBLEDevice::getAdvertising()->stop();
  std::vector<uint16_t> peers = bleServer->getPeerDevices();
  for (size_t i = 0; i < peers.size(); i++) bleServer->disconnect(peers[i]);
  bleConnected = false;
  bleChanged = true;
}

// Leaving AI mode: become visible again, the phone reconnects by itself
void bleResume() {
  if (!bleStarted || bleAllowed) return;
  bleAllowed = true;
  bleServer->advertiseOnDisconnect(true);
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv->isAdvertising()) adv->start();
  bleAdvCheckMs = millis();
}

void sendMedia(uint16_t code) {
  if (!bleConnected || mediaIn == nullptr) return;
  uint8_t d[2] = { (uint8_t)(code & 0xFF), (uint8_t)(code >> 8) };
  mediaIn->setValue(d, 2);
  mediaIn->notify();
  delay(25);
  d[0] = 0; d[1] = 0;
  mediaIn->setValue(d, 2);
  mediaIn->notify();
}

// ----- music screen -----
// button type: 0 previous, 1 play/pause, 2 next, 3 VOL-, 4 MUTE, 5 VOL+
void drawMediaBtn(int x, int y, int w, int h, int kind, bool pressed) {
  uint16_t bg = pressed ? rgb(0, 120, 180) : rgb(8, 30, 52);
  tft.fillRoundRect(x, y, w, h, 10, bg);
  tft.drawRoundRect(x, y, w, h, 10, rgb(0, 170, 230));
  int cx = x + w / 2, cy = y + h / 2;
  uint16_t c = C_WHITE;
  switch (kind) {
    case 0:   // previous
      tft.fillRect(cx - 16, cy - 14, 4, 28, c);
      tft.fillTriangle(cx + 14, cy - 14, cx + 14, cy + 14, cx - 8, cy, c);
      break;
    case 1:   // play/pause
      tft.fillTriangle(cx - 18, cy - 14, cx - 18, cy + 14, cx + 2, cy, c);
      tft.fillRect(cx + 7,  cy - 12, 5, 24, c);
      tft.fillRect(cx + 15, cy - 12, 5, 24, c);
      break;
    case 2:   // next
      tft.fillRect(cx + 12, cy - 14, 4, 28, c);
      tft.fillTriangle(cx - 14, cy - 14, cx - 14, cy + 14, cx + 8, cy, c);
      break;
    case 3:
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(c, bg);
      tft.drawString("VOL -", cx, cy, 2);
      break;
    case 4:
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(c, bg);
      tft.drawString("MUTE", cx, cy, 2);
      break;
    case 5:
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(c, bg);
      tft.drawString("VOL +", cx, cy, 2);
      break;
  }
}

const int mbX[3] = { 24, 120, 216 };
#define MB_W   80
#define MB1_Y  62
#define MB1_H  76
#define MB2_Y  150
#define MB2_H  44

void drawMusicStatus() {
  // top left: OBD status
  tft.fillRect(0, 0, 100, 24, C_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(obdLive ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(obdLive ? "OBD LIVE" : "OBD --", 8, 12, 2);

  // top right: phone status
  tft.fillRect(190, 0, 130, 24, C_BLACK);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(bleConnected ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(bleConnected ? "CONNECTED" : "WAITING", 308, 12, 2);

  tft.fillRect(0, 198, 320, 13, C_BLACK);
  if (!bleConnected) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(rgb(140, 190, 215), C_BLACK);
    tft.drawString("iPhone: Settings > Bluetooth > " BLE_NAME, 160, 204, 1);
  }
}

extern volatile bool gestOn;
void gestDrawBtn();
void gestDrawInfo();
void gestToggle();

void drawMusicScreen() {
  tft.fillScreen(C_BLACK);
  gestDrawBtn();                       // center: HAND ON/OFF (hand gestures)
  glowLine(26);
  gestDrawInfo();

  for (int i = 0; i < 3; i++) drawMediaBtn(mbX[i], MB1_Y, MB_W, MB1_H, i, false);
  for (int i = 0; i < 3; i++) drawMediaBtn(mbX[i], MB2_Y, MB_W, MB2_H, 3 + i, false);

  drawMusicStatus();
  drawNav();
}

void openMusic() {
  screen = SCR_MUSIC;
  if (!bleStarted) {
    tft.fillScreen(C_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_RED, C_BLACK);
    tft.drawString("BLUETOOTH OFF", 160, 105, 4);
    tft.setTextColor(rgb(200, 210, 225), C_BLACK);
    tft.drawString("Bluetooth failed to start", 160, 145, 2);
    delay(2000);
    openApps();
    return;
  }
  drawMusicScreen();
}

void musicTap(int tx, int ty) {
  if (ty < 28 && tx >= 100 && tx < 190) { gestToggle(); return; }   // HAND button
  int row = -1, col = -1;
  if (ty >= MB1_Y && ty < MB1_Y + MB1_H) row = 0;
  else if (ty >= MB2_Y && ty < MB2_Y + MB2_H) row = 1;
  if (row < 0) return;
  for (int i = 0; i < 3; i++) {
    if (tx >= mbX[i] && tx < mbX[i] + MB_W) col = i;
  }
  if (col < 0) return;

  static const uint16_t codes[6] = { MK_PREV, MK_PLAY, MK_NEXT, MK_VOLDN, MK_MUTE, MK_VOLUP };
  int kind = row * 3 + col;
  int y = row == 0 ? MB1_Y : MB2_Y;
  int h = row == 0 ? MB1_H : MB2_H;

  drawMediaBtn(mbX[col], y, MB_W, h, kind, true);
  sendMedia(codes[kind]);
  delay(70);
  drawMediaBtn(mbX[col], y, MB_W, h, kind, false);
}

// Holding a volume key repeats it (turns the volume all the way up / down)
int musicKindAt(int tx, int ty) {
  int row = -1, col = -1;
  if (ty >= MB1_Y && ty < MB1_Y + MB1_H) row = 0;
  else if (ty >= MB2_Y && ty < MB2_Y + MB2_H) row = 1;
  if (row < 0) return -1;
  for (int i = 0; i < 3; i++) if (tx >= mbX[i] && tx < mbX[i] + MB_W) col = i;
  if (col < 0) return -1;
  return row * 3 + col;
}

int mHoldKind = -1;
bool mHoldOn = false;
uint32_t mHoldStart = 0, mHoldLast = 0;

void musicHold(bool touched, int tx, int ty, uint32_t now) {
  int kind = touched ? musicKindAt(tx, ty) : -1;
  if (kind != 3 && kind != 5) kind = -1;                 // only VOL- and VOL+
  if (kind != mHoldKind) {
    if (mHoldOn && mHoldKind >= 0) drawMediaBtn(mbX[mHoldKind - 3], MB2_Y, MB_W, MB2_H, mHoldKind, false);
    mHoldOn = false;
    mHoldKind = kind;
    mHoldStart = now;
    mHoldLast = now;
    return;
  }
  if (kind < 0) return;
  if (now - mHoldStart > 500 && now - mHoldLast > 80) {  // repeat quickly after holding for 0.5 s
    if (!mHoldOn) { mHoldOn = true; drawMediaBtn(mbX[kind - 3], MB2_Y, MB_W, MB2_H, kind, true); }
    sendMedia(kind == 3 ? MK_VOLDN : MK_VOLUP);
    mHoldLast = millis();
  }
}

// Refreshes the top labels when the phone / OBD status changes while the music screen is open
void musicTick(uint32_t now) {
  static uint32_t ms = 0;
  static int last = -1;
  if (now - ms < 500) return;
  ms = now;
  int k = (bleConnected ? 1 : 0) | (obdLive ? 2 : 0);
  if (k != last) { last = k; drawMusicStatus(); }
}

// ================== OBD (ELM327 BLUETOOTH LE ADAPTER) ==================
// The ESP32 connects to the adapter over Bluetooth LE like a phone and reads data with ELM327 commands.
// NOTE: only BLE (Bluetooth 4.0) adapters work. Classic Bluetooth ELM327 adapters do not show up in the list.
extern volatile int aiState;

NimBLEClient *obdClient = nullptr;
NimBLERemoteCharacteristic *obdWr = nullptr;
bool obdWrResp = false;
volatile bool obdConnected = false;
volatile bool obdTaskBusy = false;
const char *obdStatus = "NO OBD";
String obdSavedAddr = "", obdSavedName = "";
bool obdAutoWanted = true;
uint32_t obdLastTryMs = 0;

char obdRx[320];
volatile int obdRxLen = 0;
volatile bool obdRxDone = false;

int obdState = 0, obdStep = 0, obdCur = 0, obdSched = 0, obdFail = 0, obdCurPid = 0;
bool obdWaiting = false, obdCan = false;
bool obdWantDtc = false, obdWantClear = false, obdDtcDone = false, obdClearDone = false;
uint32_t obdWaitStart = 0, obdTimeoutMs = 2000, obdNextAt = 0;
uint8_t obdDead[5] = { 0, 0, 0, 0, 0 };

static const char *OBD_INIT[] = { "ATZ", "ATE0", "ATL0", "ATH0", "ATS1", "ATAT2", "ATSP0", "0100", "ATDPN" };
#define OBD_INIT_N 9
// RPM in every second request, throttle (0x11) often: keeps the engine sound responsive
static const int16_t OBD_SCH[] = { 0x0C, 0x11, 0x0C, 0x0D, 0x0C, 0x11, 0x0C, 0x05, 0x0C, 0x11, 0x0C, 0x0D,
                                   0x0C, 0x11, 0x0C, 0x04, 0x0C, 0x11, 0x0C, 0x0F, 0x0C, 0x0D, 0x0C, 0x2F, -1 };
#define OBD_SCH_N ((int)(sizeof(OBD_SCH) / sizeof(OBD_SCH[0])))
bool obdFast = true;
uint32_t obdReqMs = 0;          // when the last request was sent (used to measure the reply time)
uint32_t obdStatMs = 0, obdStatRpm = 0, obdStatSum = 0, obdStatN = 0;            // obdFast sends "010C1": the adapter returns right after the first reply instead of waiting. Turned off if unsupported

// data chunks from the adapter (20 bytes at most) collect here, '>' marks the end of the reply
void obdNotifyCb(NimBLERemoteCharacteristic *c, uint8_t *d, size_t n, bool isNotify) {
  for (size_t i = 0; i < n; i++) {
    char ch = (char)d[i];
    if (ch == '>') { obdRxDone = true; continue; }
    if (obdRxLen < (int)sizeof(obdRx) - 1) obdRx[obdRxLen++] = ch;
  }
  obdRx[obdRxLen] = 0;
}

void obdClean(char *out, int n) {
  int k = 0;
  for (int i = 0; i < obdRxLen && k < n - 1; i++) {
    char c = obdRx[i];
    if (isalnum((unsigned char)c)) out[k++] = (char)toupper(c);
  }
  out[k] = 0;
}

int obdHex2(const char *p) {
  char b[3] = { p[0], p[1], 0 };
  return (int)strtol(b, NULL, 16);
}

int obdSlot(int pid) {
  switch (pid) {
    case 0x05: return 0;
    case 0x04: return 1;
    case 0x11: return 2;
    case 0x0F: return 3;
    case 0x2F: return 4;
  }
  return -1;
}

void obdClearData() {
  cCoolant = NAN; cVolt = NAN; cFuel = NAN; cLoad = NAN; cThrottle = NAN; cIntake = NAN;
  liveRpm = 0; liveSpeed = 0;
}

void obdDropLink(const char *why) {
  if (obdClient && obdClient->isConnected()) obdClient->disconnect();
  obdConnected = false;
  obdLive = false;
  obdWaiting = false;
  obdStatus = why;
  obdClearData();
}

bool obdSameAddr(const char *a, const char *b) { return strcasecmp(a, b) == 0; }

bool obdSkipSvc(const std::string &u) {
  std::string s = u;
  for (size_t i = 0; i < s.size(); i++) s[i] = (char)tolower(s[i]);
  std::string sh;
  if (s.size() <= 6) sh = s;
  else if (s.compare(0, 4, "0000") == 0 && s.find("-0000-1000-8000-00805f9b34fb") != std::string::npos) sh = s.substr(4, 4);
  const char *skip[5] = { "1800", "1801", "180a", "180f", "1812" };
  for (int k = 0; k < 5; k++) if (sh.find(skip[k]) != std::string::npos) return true;
  return false;
}

// Connecting runs in a separate task (so the screen does not freeze): scan, find, connect, pick the serial characteristic
void obdConnTask(void *) {
  obdStatus = "SCANNING";
  NimBLEScan *sc = NimBLEDevice::getScan();
  sc->setActiveScan(true);
  NimBLEAddress *found = nullptr;
#if NIMBLE_V2
  NimBLEScanResults r = sc->getResults(4000, false);
  for (int i = 0; i < (int)r.getCount() && !found; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    std::string a = d->getAddress().toString();
    if (obdSameAddr(a.c_str(), obdSavedAddr.c_str())) found = new NimBLEAddress(d->getAddress());
  }
#else
  NimBLEScanResults r = sc->start(4, false);
  for (int i = 0; i < (int)r.getCount() && !found; i++) {
    NimBLEAdvertisedDevice d = r.getDevice(i);
    std::string a = d.getAddress().toString();
    if (obdSameAddr(a.c_str(), obdSavedAddr.c_str())) found = new NimBLEAddress(d.getAddress());
  }
#endif
  sc->clearResults();

  const char *err = nullptr;
  NimBLERemoteCharacteristic *nch = nullptr, *wch = nullptr;
  if (!found) {
    err = "NOT FOUND";
  } else {
    obdStatus = "CONNECTING";
    if (!obdClient) obdClient = NimBLEDevice::createClient();
    if (obdClient->isConnected()) obdClient->disconnect();
    bool ok = obdClient->connect(*found);
    delete found;
    if (!ok) {
      err = "CONNECT FAIL";
    } else {
#if NIMBLE_V2
      const std::vector<NimBLERemoteService *> &svcs = obdClient->getServices(true);
#else
      std::vector<NimBLERemoteService *> &svcs = *obdClient->getServices(true);
#endif
      for (size_t i = 0; i < svcs.size() && !(nch && wch); i++) {
        NimBLERemoteService *sv = svcs[i];
        if (obdSkipSvc(sv->getUUID().toString())) continue;
        NimBLERemoteCharacteristic *n2 = nullptr, *w2 = nullptr;
#if NIMBLE_V2
        const std::vector<NimBLERemoteCharacteristic *> &chs = sv->getCharacteristics(true);
#else
        std::vector<NimBLERemoteCharacteristic *> &chs = *sv->getCharacteristics(true);
#endif
        for (size_t k = 0; k < chs.size(); k++) {
          NimBLERemoteCharacteristic *c = chs[k];
          if (!n2 && (c->canNotify() || c->canIndicate())) n2 = c;
          if (c->canWrite() || c->canWriteNoResponse()) {
            if (!w2 || (c != n2 && !c->canNotify())) w2 = c;
          }
        }
        if (n2 && w2) { nch = n2; wch = w2; }
      }
      if (!nch || !wch) err = "NO SERIAL";
      else {
        bool sub = nch->canNotify() ? nch->subscribe(true, obdNotifyCb) : nch->subscribe(false, obdNotifyCb);
        if (!sub) err = "NO NOTIFY";
      }
    }
  }

  if (err) {
    obdStatus = err;
    if (obdClient && obdClient->isConnected()) obdClient->disconnect();
  } else {
    obdWr = wch;
    obdWrResp = !wch->canWriteNoResponse();
    obdRxLen = 0; obdRx[0] = 0; obdRxDone = false;
    obdWaiting = false; obdState = 0; obdStep = 0; obdFail = 0; obdSched = 0;
    for (int i = 0; i < 5; i++) obdDead[i] = 0;
    obdNextAt = millis() + 300;
    obdLive = false;
    obdStatus = "INIT";
    obdConnected = true;
  }
  obdTaskBusy = false;
  vTaskDelete(NULL);
}

// OBD runs continuously in its own task (does not wait for screen drawing -> less delay)
static void obdLoopTask(void *) {
  for (;;) {
    obdTick(millis());
    vTaskDelay(pdMS_TO_TICKS(3));
  }
}
void obdTaskStart() {
  static bool up = false;
  if (up) return;
  up = xTaskCreatePinnedToCore(obdLoopTask, "obdLoop", 6144, nullptr, 2, nullptr, 1) == pdPASS;
  Serial.printf("OBD task %s\n", up ? "started" : "NOT STARTED");
}

void obdStartConnect() {
  if (obdTaskBusy || obdSavedAddr.length() == 0) return;
  obdTaskBusy = true;
  obdStatus = "SCANNING";
  if (xTaskCreatePinnedToCore(obdConnTask, "obdConn", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
    obdTaskBusy = false;
    obdStatus = "NO MEMORY";
  }
}

void obdForget() {
  obdAutoWanted = false;
  obdDropLink("NO OBD");
  obdSavedAddr = "";
  obdSavedName = "";
  prefs.putString("obdA", "");
  prefs.putString("obdN", "");
}

bool obdSend(const char *cmd, uint32_t tmo) {
  if (!obdWr || !obdConnected) return false;
  obdRxLen = 0; obdRx[0] = 0; obdRxDone = false;
  char b[20];
  int n = snprintf(b, sizeof(b), "%s\r", cmd);
  if (!obdWr->writeValue((uint8_t *)b, n, obdWrResp)) return false;
  obdWaitStart = millis();
  obdTimeoutMs = tmo;
  obdWaiting = true;
  return true;
}

// ---------- reply handlers ----------
void obdHandleInit() {
  char c[200];
  obdClean(c, sizeof(c));
  if (obdStep == 7) {                                  // 0100: can we talk to the ECU?
    if (strstr(c, "4100")) { obdStep = 8; obdNextAt = 0; obdStatus = "INIT"; }
    else { obdStatus = "WAITING ECU"; obdNextAt = millis() + 3000; }
    return;
  }
  if (obdStep == 8) {                                  // ATDPN: protocol (is it CAN?)
    char p = 0;
    for (const char *q = c; *q; q++) {
      if (q == c && *q == 'A') continue;
      p = *q;
      break;
    }
    obdCan = (p >= '6' && p <= '9') || p == 'A' || p == 'B' || p == 'C';
    obdState = 1;
    obdLive = true;
    obdStatus = "LIVE";
    obdWantDtc = true;                                 // read the fault codes once after connecting
    obdFail = 0;
    return;
  }
  obdStep++;
}

void obdHandlePid() {
  if (obdCurPid < 0) {                                 // ATRV: battery voltage
    const char *p = obdRx;
    while (*p && !isdigit((unsigned char)*p)) p++;
    float v = atof(p);
    if (v > 5.0f && v < 20.0f) { cVolt = v; obdVoltRaw = v; obdVoltMs = millis(); }
    return;
  }
  if (obdFast && strchr(obdRx, '?')) {               // the adapter did not understand the "1" suffix: switch to normal mode
    obdFast = false;
    Serial.println("OBD: fast mode not supported, switched to normal mode");
    return;
  }
  char c[200];
  obdClean(c, sizeof(c));
  char key[6];
  snprintf(key, sizeof(key), "41%02X", obdCurPid);
  char *f = strstr(c, key);
  int sl = obdSlot(obdCurPid);
  if (!f || strlen(f) < 6) {
    if (sl >= 0 && obdDead[sl] < 10) obdDead[sl]++;    // the car does not provide this value
    if (obdCurPid == 0x0C) { liveRpm = 0; liveRpmSlope = 0; }   // engine off
    if (obdCurPid == 0x0D) { liveSpeed = 0; if (introDone) speedKmh = 0; }
    return;
  }
  if (sl >= 0) obdDead[sl] = 0;
  int A = obdHex2(f + 4);
  int B = (strlen(f) >= 8) ? obdHex2(f + 6) : 0;
  switch (obdCurPid) {
    case 0x0C: {
      float v = ((A * 256 + B) / 4.0f) / 1000.0f;
      uint32_t t = millis();
      float dts = (t - liveRpmMs) / 1000.0f;
      if (liveRpmMs && dts > 0.02f && dts < 1.5f)
        liveRpmSlope = liveRpmSlope * 0.35f + ((v - liveRpm) * 1000.0f / dts) * 0.65f;
      else liveRpmSlope = 0;
      liveRpm = v;
      liveRpmMs = t;
      break;
    }
    case 0x0D: liveSpeed = (float)A; if (introDone) speedKmh = (float)A; break;
    case 0x05: cCoolant = A - 40.0f; break;
    case 0x04: cLoad = A * 100.0f / 255.0f; break;
    case 0x11: cThrottle = A * 100.0f / 255.0f; break;
    case 0x0F: cIntake = A - 40.0f; break;
    case 0x2F: cFuel = A * 100.0f / 255.0f; break;
  }
}

void obdHandleDtc() {
  uint8_t bytes[80];
  int nb = 0;
  char buf[sizeof(obdRx)];
  strncpy(buf, (const char *)obdRx, sizeof(buf));
  buf[sizeof(buf) - 1] = 0;
  char *save1 = nullptr;
  for (char *line = strtok_r(buf, "\r\n", &save1); line; line = strtok_r(NULL, "\r\n", &save1)) {
    char *toks[20];
    int nt = 0;
    char *save2 = nullptr;
    for (char *tk = strtok_r(line, " ", &save2); tk && nt < 20; tk = strtok_r(NULL, " ", &save2)) toks[nt++] = tk;
    if (nt == 0) continue;
    int start = 0, idx = -1;
    bool hasIdx = false;
    size_t l0 = strlen(toks[0]);
    if (toks[0][l0 - 1] == ':') { hasIdx = true; idx = atoi(toks[0]); start = 1; }
    else if (nt == 1 && l0 == 3) continue;             // "00A" length line
    uint8_t lb[16];
    int nl = 0;
    bool bad = false;
    for (int i = start; i < nt && nl < 16; i++) {
      if (strlen(toks[i]) == 2 && isxdigit((unsigned char)toks[i][0]) && isxdigit((unsigned char)toks[i][1]))
        lb[nl++] = (uint8_t)strtol(toks[i], NULL, 16);
      else { bad = true; break; }
    }
    if (bad || nl == 0) continue;
    int s = 0;
    if (lb[0] == 0x43 && (!hasIdx || idx == 0)) { s = 1; if (obdCan && s < nl) s = 2; }
    for (int i = s; i < nl && nb < 80; i++) bytes[nb++] = lb[i];
  }
  nDtc = 0;
  for (int i = 0; i + 1 < nb && nDtc < MAX_DTC; i += 2) {
    uint8_t a = bytes[i], b = bytes[i + 1];
    if (a == 0 && b == 0) continue;
    snprintf(dtc[nDtc], 6, "%c%d%X%02X", "PCBU"[a >> 6], (a >> 4) & 3, a & 0xF, b);
    nDtc++;
  }
  dtcScanned = true;
}

void obdHandleResponse() {
  if (obdCur == 0) obdHandleInit();
  else if (obdCur == 1) obdHandlePid();
  else if (obdCur == 2) { obdHandleDtc(); obdWantDtc = false; obdDtcDone = true; }
  else if (obdCur == 3) {
    char c[200];
    obdClean(c, sizeof(c));
    if (strstr(c, "44")) { nDtc = 0; dtcScanned = true; }
    obdWantClear = false;
    obdClearDone = true;
  }
}

void obdHandleTimeout() {
  obdFail++;
  if (obdCur == 2) { obdWantDtc = false; obdDtcDone = true; }
  if (obdCur == 3) { obdWantClear = false; obdClearDone = true; }
  if (obdCur == 0 && obdStep == 7) { obdStatus = "WAITING ECU"; obdNextAt = millis() + 3000; obdFail = 0; return; }
  if (obdState == 0 && obdFail >= 3) { obdDropLink("NO REPLY"); return; }
  if (obdState == 1 && obdFail >= 5) {                  // no reply: start over
    obdState = 0; obdStep = 0; obdLive = false; obdStatus = "INIT"; obdFail = 0;
    obdClearData();
  }
}

// Called continuously. Does not block.
void obdTick(uint32_t now) {
  if (obdConnected && (!obdClient || !obdClient->isConnected())) obdDropLink("LINK LOST");

  if (!obdConnected) {
    if (obdAutoWanted && !obdTaskBusy && obdSavedAddr.length() > 0 && now - obdLastTryMs > 20000UL &&
        aiState != 1 && !ttsBusy && !micRec && screen != SCR_KEYB && screen != SCR_BT) {
      obdLastTryMs = now;
      obdStartConnect();
    }
    return;
  }

  if (obdWaiting) {
    if (obdRxDone) {
      obdWaiting = false;
      obdFail = 0;
      if (obdCur == 1) { obdStatSum += now - obdReqMs; obdStatN++; if (obdCurPid == 0x0C) obdStatRpm++; }
      obdHandleResponse();
      if (now - obdStatMs >= 5000) {                   // every 5 s: how fast is OBD?
        if (obdStatN) Serial.printf("OBD SPEED: RPM %.1f times per second, average reply %u ms%s\n",
                                    obdStatRpm * 1000.0f / (now - obdStatMs), (unsigned)(obdStatSum / obdStatN),
                                    obdFast ? " (fast mode)" : "");
        obdStatMs = now; obdStatRpm = 0; obdStatSum = 0; obdStatN = 0;
      }
    } else if (now - obdWaitStart > obdTimeoutMs) {
      obdWaiting = false;
      obdHandleTimeout();
    }
    return;
  }

  if ((int32_t)(now - obdNextAt) < 0) return;

  if (obdState == 0) {
    static bool voltTurn = false;                      // watch the voltage even with the ignition off (has the engine started?)
    if (obdStep == 7 && voltTurn) { voltTurn = false; obdCur = 1; obdCurPid = -1; obdSend("ATRV", 1500); return; }
    if (obdStep == 7) voltTurn = true;
    obdCur = 0;
    uint32_t tmo = (obdStep == 0) ? 3500 : (obdStep == 7 ? 12000 : 2000);
    if (!obdSend(OBD_INIT[obdStep], tmo)) obdDropLink("WRITE FAIL");
    return;
  }

  if (obdWantClear) { obdCur = 3; obdSend("04", 4000); return; }
  if (obdWantDtc)   { obdCur = 2; obdSend("03", 5000); return; }

  // FOCUS MODE: unless the CAR app is open, only the values needed for the engine sound (RPM, throttle, speed) are requested.
  // Coolant temperature, fuel etc. are squeezed in once every 4 s. With CAR open, everything is requested as usual.
  static const int16_t FOCUS[] = { 0x0C, 0x11, 0x0C, 0x0C, 0x11, 0x0C, 0x0D };
  static const int16_t SLOW[]  = { 0x05, 0x2F, 0x04, 0x0F, -1 };
  static uint8_t fi = 0, si = 0;
  static uint32_t slowMs = 0;
  if (screen != SCR_CAR) {
    int pid = FOCUS[fi];
    fi = (fi + 1) % (sizeof(FOCUS) / sizeof(FOCUS[0]));
    if (now - slowMs > 4000) {                         // one of the slow values every now and then
      slowMs = now;
      for (int t = 0; t < 5; t++) {
        int c = SLOW[si]; si = (si + 1) % 5;
        int sl2 = (c > 0) ? obdSlot(c) : -1;
        if (sl2 >= 0 && obdDead[sl2] >= 3) continue;
        pid = c;
        break;
      }
    }
    int sl = (pid > 0) ? obdSlot(pid) : -1;
    if (sl >= 0 && obdDead[sl] >= 3) pid = 0x0C;       // if unsupported, ask for RPM instead
    obdCurPid = pid;
    obdCur = 1;
    obdReqMs = now;
    if (pid < 0) obdSend("ATRV", 1500);
    else {
      char cmd[8];
      snprintf(cmd, sizeof(cmd), "01%02X%s", pid, obdFast ? "1" : "");
      obdSend(cmd, 800);
    }
    return;
  }

  for (int k = 0; k < OBD_SCH_N; k++) {
    int pid = OBD_SCH[obdSched];
    obdSched = (obdSched + 1) % OBD_SCH_N;
    int sl = (pid > 0) ? obdSlot(pid) : -1;
    if (sl >= 0 && obdDead[sl] >= 3) continue;           // skip unsupported values
    obdReqMs = now;
    obdCurPid = pid;
    obdCur = 1;
    if (pid < 0) obdSend("ATRV", 1500);
    else {
      char cmd[8];
      snprintf(cmd, sizeof(cmd), "01%02X%s", pid, obdFast ? "1" : "");
      obdSend(cmd, 800);
    }
    return;
  }
}

// ================== BLUETOOTH PAGE (2nd page of the WiFi app) ==================
struct BtDev { char name[22]; char addr[20]; int rssi; };
BtDev btList[4];
int nBt = 0;
uint32_t btTickMs = 0;
uint32_t btKey = 0;

bool btLooksObd(const char *nm) {
  char u[24];
  int i = 0;
  for (; nm[i] && i < 23; i++) u[i] = (char)toupper((unsigned char)nm[i]);
  u[i] = 0;
  const char *kw[14] = { "OBD", "ELM", "VGATE", "ICAR", "VEEPEAK", "VLINK", "V-LINK", "VIECAR",
                         "KONNWEI", "CARISTA", "LELINK", "IOS-", "ANDROID-", "FIXD" };
  for (int k = 0; k < 14; k++) if (strstr(u, kw[k])) return true;
  return false;
}

struct BtTmp { char name[22]; char addr[20]; int rssi; bool obd; };

void btScanNow() {
  if (obdTaskBusy) return;
  tft.fillRect(0, 84, 320, 126, C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("SCANNING...", 160, 130, 4);

  obdTaskBusy = true;                                   // keep auto-connect from interfering during the scan
  BtTmp tmp[12];
  int nt = 0;
  NimBLEScan *sc = NimBLEDevice::getScan();
  sc->setActiveScan(true);
#if NIMBLE_V2
  NimBLEScanResults r = sc->getResults(5000, false);
  for (int i = 0; i < (int)r.getCount() && nt < 12; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    std::string nm = d->getName();
    std::string ad = d->getAddress().toString();
    int rs = d->getRSSI();
#else
  NimBLEScanResults r = sc->start(5, false);
  for (int i = 0; i < (int)r.getCount() && nt < 12; i++) {
    NimBLEAdvertisedDevice d = r.getDevice(i);
    std::string nm = d.getName();
    std::string ad = d.getAddress().toString();
    int rs = d.getRSSI();
#endif
    if (nm.empty()) continue;
    bool dup = false;
    for (int j = 0; j < nt; j++) if (strcmp(tmp[j].addr, ad.c_str()) == 0) dup = true;
    if (dup) continue;
    strncpy(tmp[nt].name, nm.c_str(), 21); tmp[nt].name[21] = 0;
    strncpy(tmp[nt].addr, ad.c_str(), 19); tmp[nt].addr[19] = 0;
    tmp[nt].rssi = rs;
    tmp[nt].obd = btLooksObd(tmp[nt].name);
    nt++;
  }
  sc->clearResults();
  obdTaskBusy = false;

  // devices that look like OBD first, then by signal strength
  nBt = 0;
  bool used[12] = { false };
  while (nBt < 4) {
    int best = -1, bestScore = -100000;
    for (int j = 0; j < nt; j++) {
      if (used[j]) continue;
      int sc2 = (tmp[j].obd ? 1000 : 0) + (tmp[j].rssi + 120);
      if (sc2 > bestScore) { bestScore = sc2; best = j; }
    }
    if (best < 0) break;
    used[best] = true;
    strcpy(btList[nBt].name, tmp[best].name);
    strcpy(btList[nBt].addr, tmp[best].addr);
    btList[nBt].rssi = tmp[best].rssi;
    nBt++;
  }
}

uint16_t obdStatusColor() {
  if (strcmp(obdStatus, "LIVE") == 0) return rgb(0, 255, 120);
  if (strstr(obdStatus, "FAIL") || strstr(obdStatus, "NOT FOUND") || strstr(obdStatus, "LOST") ||
      strstr(obdStatus, "NO ") == obdStatus) return rgb(255, 90, 70);
  return rgb(255, 190, 40);
}

void btDrawRows() {
  uint16_t bg = rgb(6, 16, 26);
  // row 1: phone
  tft.fillRoundRect(8, 32, 304, 22, 5, bg);
  tft.drawRoundRect(8, 32, 304, 22, 5, rgb(0, 70, 110));
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(C_WHITE, bg);
  tft.drawString("PHONE", 16, 43, 2);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(bleConnected ? rgb(0, 255, 120) : rgb(255, 190, 40), bg);
  tft.drawString(bleConnected ? "CONNECTED" : "WAITING", 304, 43, 2);

  // row 2: OBD adapter
  tft.fillRoundRect(8, 58, 304, 22, 5, bg);
  tft.drawRoundRect(8, 58, 304, 22, 5, obdConnected ? rgb(0, 200, 100) : rgb(0, 70, 110));
  String nm = obdSavedName.length() ? obdSavedName : String("OBD: none");
  if (nm.length() > 11) nm = nm.substring(0, 11);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(C_WHITE, bg);
  tft.drawString(nm, 16, 69, 2);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(obdStatusColor(), bg);
  tft.drawString(obdStatus, obdSavedAddr.length() ? 240 : 304, 69, 2);
  if (obdSavedAddr.length()) kbKey(246, 59, 64, 20, "FORGET", rgb(50, 16, 16), rgb(200, 60, 60));
}

void btDrawList() {
  tft.fillRect(0, 84, 320, 124, C_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(rgb(140, 190, 215), C_BLACK);
  tft.drawString(nBt ? "TAP YOUR OBD ADAPTER:" : "NO DEVICES - TAP SCAN", 10, 90, 1);
  for (int i = 0; i < nBt; i++) {
    int y = 98 + i * 23;
    bool cur = obdSavedAddr.length() && obdSameAddr(btList[i].addr, obdSavedAddr.c_str());
    tft.fillRoundRect(8, y, 304, 21, 5, rgb(6, 16, 26));
    tft.drawRoundRect(8, y, 304, 21, 5, cur ? rgb(0, 200, 100) : rgb(0, 70, 110));
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(cur ? rgb(0, 255, 120) : C_WHITE, rgb(6, 16, 26));
    String s = btList[i].name;
    if (s.length() > 22) s = s.substring(0, 22);
    tft.drawString(s, 16, y + 11, 2);
    drawBars(284, y + 17, btList[i].rssi, rgb(0, 220, 255));
  }
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(rgb(100, 140, 165), C_BLACK);
  tft.drawString("iPhone: Settings > Bluetooth > " BLE_NAME, 160, 203, 1);
}

void drawBtScreen() {
  tft.fillScreen(C_BLACK);
  tft.fillRoundRect(3, 3, 62, 20, 5, rgb(0, 28, 48));
  tft.drawRoundRect(3, 3, 62, 20, 5, rgb(0, 150, 210));
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_WHITE, rgb(0, 28, 48));
  tft.drawString("< WIFI", 34, 13, 2);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("BLUETOOTH", 160, 12, 2);
  tft.fillRoundRect(252, 3, 60, 20, 5, rgb(0, 28, 48));
  tft.drawRoundRect(252, 3, 60, 20, 5, rgb(0, 150, 210));
  tft.setTextColor(C_WHITE, rgb(0, 28, 48));
  tft.drawString("SCAN", 282, 13, 2);
  glowLine(26);
  btDrawRows();
  btDrawList();
  drawNav();
}

void openBt() {
  screen = SCR_BT;
  drawBtScreen();
  if (nBt == 0 && !obdTaskBusy) {         // scan automatically the first time
    btScanNow();
    drawBtScreen();
  }
}

void btTap(int tx, int ty) {
  if (ty < 26) {
    if (tx < 70) { openWifi(); return; }
    if (tx >= 250) { btScanNow(); drawBtScreen(); }
    return;
  }
  if (ty >= 58 && ty < 82 && tx >= 244 && obdSavedAddr.length()) {
    obdForget();
    btDrawRows();
    btDrawList();
    return;
  }
  if (ty >= 98 && ty < 190) {
    int i = (ty - 98) / 23;
    if (i >= 0 && i < nBt) {
      if (obdConnected) obdDropLink("SCANNING");
      obdSavedAddr = btList[i].addr;
      obdSavedName = btList[i].name;
      prefs.putString("obdA", obdSavedAddr);
      prefs.putString("obdN", obdSavedName);
      obdAutoWanted = true;
      obdLastTryMs = millis();
      obdStartConnect();
      btDrawRows();
      btDrawList();
    }
  }
}

void btTick(uint32_t now) {
  if (now - btTickMs < 600) return;
  btTickMs = now;
  uint32_t key = (bleConnected ? 1 : 0) | (obdConnected ? 2 : 0) | (obdTaskBusy ? 4 : 0) |
                 ((uint32_t)(uintptr_t)obdStatus << 3);
  if (key != btKey) {
    btKey = key;
    btDrawRows();
  }
}

// ================== VEHICLE APP (CAR) ==================
// 3 tabs: LIVE (live data), TRIP (trip computer), CODES (fault codes)
int carPage = 0;
int tileLast[6] = { -99999, -99999, -99999, -99999, -99999, -99999 };
uint32_t carTickMs = 0, clearArmedMs = 0;

// Most common fault codes (unknown codes are shown as "See repair manual")
const DtcInfo DTC_TAB[] = {
  {"P0016", "Crank/cam correlation"}, {"P0087", "Fuel rail pressure low"},
  {"P0101", "Air flow sensor range"}, {"P0102", "Air flow sensor low"},
  {"P0103", "Air flow sensor high"},  {"P0105", "MAP sensor circuit"},
  {"P0110", "Intake temp sensor"},    {"P0115", "Coolant temp sensor"},
  {"P0117", "Coolant temp low input"},{"P0118", "Coolant temp high input"},
  {"P0120", "Throttle sensor circuit"},{"P0130", "O2 sensor B1S1 circuit"},
  {"P0135", "O2 heater B1S1 circuit"},{"P0171", "Mixture too lean"},
  {"P0172", "Mixture too rich"},      {"P0201", "Injector 1 circuit"},
  {"P0234", "Turbo overboost"},       {"P0299", "Turbo underboost"},
  {"P0300", "Random misfire"},        {"P0301", "Cylinder 1 misfire"},
  {"P0302", "Cylinder 2 misfire"},    {"P0303", "Cylinder 3 misfire"},
  {"P0304", "Cylinder 4 misfire"},    {"P0335", "Crank sensor circuit"},
  {"P0340", "Camshaft sensor circuit"},{"P0380", "Glow plug circuit"},
  {"P0400", "EGR flow problem"},      {"P0401", "EGR flow insufficient"},
  {"P0420", "Catalyst efficiency low"},{"P0442", "EVAP small leak"},
  {"P0455", "EVAP large leak"},       {"P0500", "Vehicle speed sensor"},
  {"P0505", "Idle control problem"},  {"P0562", "System voltage low"},
  {"P0563", "System voltage high"},
};
const int N_DTC_TAB = sizeof(DTC_TAB) / sizeof(DTC_TAB[0]);

const char *dtcText(const char *c) {
  for (int i = 0; i < N_DTC_TAB; i++) {
    if (strcmp(DTC_TAB[i].code, c) == 0) return DTC_TAB[i].text;
  }
  if (c[0] == 'P' && c[1] == '1') return "Manufacturer-specific code";
  return "See repair manual";
}

// Info tile: label, large value, unit, progress bar (no bar if f < 0)
void drawTile(int x, int y, int w, int h, const char *label, const char *val, const char *unit,
              float f, bool warn, bool na) {
  uint16_t bg = rgb(6, 16, 26);
  tft.fillRoundRect(x, y, w, h, 6, bg);
  tft.drawRoundRect(x, y, w, h, 6, warn ? rgb(220, 50, 40) : rgb(0, 70, 110));
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(rgb(120, 170, 200), bg);
  tft.drawString(label, x + 7, y + 6, 1);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(na ? rgb(90, 100, 110) : (warn ? rgb(255, 70, 60) : C_WHITE), bg);
  tft.drawString(val, x + w / 2, y + h / 2 - 5, 4);
  tft.setTextColor(rgb(120, 170, 200), bg);
  tft.drawString(unit, x + w / 2, y + h - 18, 1);
  if (f >= 0.0f && !na) {
    int bw = w - 16;
    int fw = (int)(bw * constrain(f, 0.0f, 1.0f));
    tft.fillRect(x + 8, y + h - 9, bw, 4, rgb(16, 24, 34));
    for (int px = 0; px < fw; px++) {
      uint16_t col = warn ? rgb(255, 60, 40) : mix(0, 120, 255, 0, 235, 255, px / (float)bw);
      tft.drawFastVLine(x + 8 + px, y + h - 9, 4, col);
    }
  }
}

void carLiveDraw(bool full) {
  const char *lab[6]  = { "COOLANT", "BATTERY", "FUEL", "ENGINE LOAD", "THROTTLE", "INTAKE AIR" };
  const char *unit[6] = { "C", "V", "%", "%", "%", "C" };
  float val[6] = { cCoolant, cVolt, cFuel, cLoad, cThrottle, cIntake };
  float lo[6]  = { 40, 10, 0, 0, 0, -10 };
  float hi[6]  = { 120, 16, 100, 100, 100, 80 };
  for (int i = 0; i < 6; i++) {
    bool na = isnan(val[i]);
    int key = na ? -9999 : (int)roundf(val[i] * 10.0f);
    if (!full && key == tileLast[i]) continue;
    tileLast[i] = key;
    bool warn = false;
    if (!na) {
      if (i == 0) warn = val[i] > 105.0f;
      if (i == 1) warn = (val[i] < 11.8f || val[i] > 15.2f);
      if (i == 2) warn = val[i] < 10.0f;
    }
    char buf[12];
    if (na) strcpy(buf, "--");
    else if (i == 1) snprintf(buf, sizeof(buf), "%.1f", val[i]);
    else snprintf(buf, sizeof(buf), "%d", (int)roundf(val[i]));
    drawTile(6 + (i % 3) * 104, 58 + (i / 3) * 74, 98, 70, lab[i], buf, unit[i],
             (val[i] - lo[i]) / (hi[i] - lo[i]), warn, na);
  }
}

void carTripDraw(bool full) {
  static int l1 = -1, l2 = -1, l3 = -1;
  int k1 = (int)(tripKm * 10.0f), k2 = (int)(tripMs / 1000UL), k3 = (int)tripMaxKmh;
  if (!full && k1 == l1 && k2 == l2 && k3 == l3) return;
  l1 = k1; l2 = k2; l3 = k3;

  char b[16];
  int secs = k2;
  float avg = (tripMs > 0) ? tripKm / (tripMs / 3600000.0f) : 0.0f;

  snprintf(b, sizeof(b), "%.1f", tripKm);
  drawTile(8, 58, 148, 62, "DISTANCE", b, "km", tripKm / 100.0f, false, false);
  snprintf(b, sizeof(b), "%d:%02d", secs / 3600, (secs / 60) % 60);
  drawTile(164, 58, 148, 62, "DRIVE TIME", b, "h:min", -1.0f, false, false);
  snprintf(b, sizeof(b), "%d", (int)roundf(avg));
  drawTile(8, 124, 148, 62, "AVERAGE SPEED", b, "km/h", avg / 150.0f, false, false);
  snprintf(b, sizeof(b), "%d", k3);
  drawTile(164, 124, 148, 62, "MAX SPEED", b, "km/h", tripMaxKmh / SPD_MAX, false, false);

  if (full) kbKey(100, 190, 120, 20, "RESET TRIP", rgb(50, 16, 16), rgb(200, 60, 60));
}

void carMessage(const char *t, uint16_t col) {
  tft.fillRect(0, 86, 320, 124, C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(col, C_BLACK);
  tft.drawString(t, 160, 130, 4);
}

void carCodesDraw() {
  bool armed = (clearArmedMs != 0) && (millis() - clearArmedMs < 3000);
  kbKey(8, 58, 100, 24, "READ", rgb(0, 50, 90), rgb(0, 170, 230));
  kbKey(114, 58, 100, 24, armed ? "SURE?" : "CLEAR",
        armed ? rgb(120, 20, 20) : rgb(50, 16, 16), rgb(200, 60, 60));

  tft.fillRect(220, 58, 100, 24, C_BLACK);
  if (dtcScanned) {
    char b[16];
    snprintf(b, sizeof(b), "%d CODE%s", nDtc, nDtc == 1 ? "" : "S");
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(nDtc ? rgb(255, 90, 70) : rgb(0, 255, 120), C_BLACK);
    tft.drawString(b, 312, 70, 2);
  }

  tft.fillRect(0, 86, 320, 124, C_BLACK);
  tft.setTextDatum(MC_DATUM);
  if (!dtcScanned) {
    tft.setTextColor(rgb(140, 190, 215), C_BLACK);
    tft.drawString("Tap READ to scan for", 160, 125, 2);
    tft.drawString("fault codes", 160, 145, 2);
    return;
  }
  if (nDtc == 0) {
    tft.setTextColor(rgb(0, 255, 120), C_BLACK);
    tft.drawString("NO FAULT CODES", 160, 130, 4);
    return;
  }
  int shown = nDtc < 4 ? nDtc : 4;
  for (int i = 0; i < shown; i++) {
    int y = 86 + i * 26;
    tft.fillRoundRect(8, y, 304, 24, 5, rgb(30, 10, 12));
    tft.drawRoundRect(8, y, 304, 24, 5, rgb(200, 60, 60));
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(rgb(255, 90, 70), rgb(30, 10, 12));
    tft.drawString(dtc[i], 16, y + 12, 2);
    tft.setTextColor(C_WHITE, rgb(30, 10, 12));
    tft.drawString(dtcText(dtc[i]), 74, y + 12, 2);
  }
  if (nDtc > 4) {
    char b[16];
    snprintf(b, sizeof(b), "+%d more", nDtc - 4);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(rgb(140, 190, 215), C_BLACK);
    tft.drawString(b, 160, 196, 1);
  }
}

void carReadCodes() {
  carMessage("READING...", C_CYAN);
#if OBD_DEMO
  delay(700);
  nDtc = 2;
  strcpy(dtc[0], "P0301");
  strcpy(dtc[1], "P0420");
  dtcScanned = true;
#else
  if (!obdLive) {
    carMessage("NO OBD ADAPTER", rgb(255, 190, 40));
    delay(1200);
  } else {
    obdDtcDone = false;
    obdWantDtc = true;
    uint32_t t0 = millis();
    while (!obdDtcDone && millis() - t0 < 8000) delay(10);      // the OBD task does the reading
    obdWantDtc = false;
  }
#endif
  carCodesDraw();
}

void carClearCodes() {
#if OBD_DEMO
  nDtc = 0;
  dtcScanned = true;
#else
  if (!obdLive) {
    carMessage("NO OBD ADAPTER", rgb(255, 190, 40));
    delay(1200);
  } else {
    obdClearDone = false;
    obdWantClear = true;
    uint32_t t0 = millis();
    while (!obdClearDone && millis() - t0 < 8000) delay(10);
    obdWantClear = false;
  }
#endif
}

void drawCarScreen() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("CAR", 160, 12, 2);
  tft.setTextDatum(MR_DATUM);
#if OBD_DEMO
  tft.setTextColor(rgb(255, 190, 40), C_BLACK);
  tft.drawString("DEMO", 308, 12, 2);
#else
  tft.setTextColor(obdLive ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(obdLive ? "LIVE" : obdStatus, 308, 12, 2);
#endif
  glowLine(26);

  const char *tabs[3] = { "LIVE", "TRIP", "CODES" };
  for (int i = 0; i < 3; i++) {
    bool on = (i == carPage);
    uint16_t bg = on ? rgb(0, 70, 110) : rgb(6, 16, 26);
    tft.fillRoundRect(8 + i * 104, 30, 100, 22, 5, bg);
    tft.drawRoundRect(8 + i * 104, 30, 100, 22, 5, on ? rgb(0, 200, 255) : rgb(0, 60, 90));
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(on ? C_WHITE : rgb(140, 190, 215), bg);
    tft.drawString(tabs[i], 58 + i * 104, 41, 2);
  }

  if (carPage == 0) carLiveDraw(true);
  else if (carPage == 1) carTripDraw(true);
  else carCodesDraw();
  drawNav();
}

void openCar() {
  screen = SCR_CAR;
  drawCarScreen();
}

void carTap(int tx, int ty) {
  if (ty >= 28 && ty < 54) {                       // tabs
    int p = (tx - 8) / 104;
    if (p < 0) p = 0;
    if (p > 2) p = 2;
    if (p != carPage) {
      carPage = p;
      clearArmedMs = 0;
      drawCarScreen();
    }
    return;
  }
  if (carPage == 1) {                              // reset the trip
    if (ty >= 190 && ty < 212 && tx >= 100 && tx < 220) {
      tripKm = 0; tripMs = 0; tripMaxKmh = 0;
      carTripDraw(true);
    }
    return;
  }
  if (carPage == 2 && ty >= 58 && ty < 84) {
    if (tx < 110) {
      clearArmedMs = 0;
      carReadCodes();
    } else if (tx < 216) {                         // press twice to clear
      if (clearArmedMs != 0 && millis() - clearArmedMs < 3000) {
        clearArmedMs = 0;
        carClearCodes();
        carCodesDraw();
      } else {
        clearArmedMs = millis();
        carCodesDraw();
      }
    }
  }
}

// Refreshes the values twice per second while the CAR screen is open
void carTick(uint32_t now) {
  if (now - carTickMs < 500) return;
  carTickMs = now;
  if (carPage == 0) carLiveDraw(false);
  else if (carPage == 1) carTripDraw(false);
  else if (clearArmedMs != 0 && now - clearArmedMs > 3000) {
    clearArmedMs = 0;
    carCodesDraw();
  }
}

// ================== AI CHAT (CAMERA + MICROPHONE) ==================
// Two modes:
//  - FACE: face animation, typed question (ASK) or spoken question (MIC)
//  - CAM : live view from the S3 camera. The current frame is sent to the AI with every question,
//          so it can answer things like "what color is my t-shirt?".
// The camera and microphone need a free Pollinations API key (POLL_KEY).
// Without a key, text chat still works through the keyless API.
#define AI_URL_BASE   "text.pollinations.ai/"      // keyless (classic) API
#define AI_LANG       "English"   // reply language: "English" or "Turkish" (Turkish letters are shown in plain form on screen: s, g, i...)
#define AI_SYSTEM     "You are Toothless the Night Fury, the friendly AI copilot of a Mercedes AMG car. The user may speak Turkish or English, but you ALWAYS reply only in " AI_LANG ", never in any other language. Maximum 3 short sentences. Plain text only, no emoji, no markdown."
#define AI_SYSTEM_CAM " You are in a video call with the user: the attached photo is what the car's camera sees right now. Use it to answer questions about the user and their surroundings (colors, objects, clothes). Do not mention that it is a photo unless asked. If the image is dark or blurry, still give your best guess (for example: it looks dark blue or black) instead of refusing."
#define AI_MAX_REPLY  700
#define AI_PAGE_LINES 8
#define AI_MAX_LINES  96
#define AI_FACE_W     104
#define AI_FACE_H     156

volatile int aiState = 0;            // 0 idle, 1 waiting, 2 reply received, 3 error
String aiQuestion = "", aiReply = "", aiLastQ = "", aiLastA = "";
String aiQRaw = "";                  // original (UTF-8) version of the question
String aiHeard = "";                 // sentence understood from the microphone (shown on screen)
volatile bool aiVoiceReq = false;    // did this request come from a voice recording
TaskHandle_t aiTaskH = nullptr;
int  aiLineStart[AI_MAX_LINES], aiLineLen[AI_MAX_LINES];
int  aiNLines = 0, aiPage = 0, aiNPages = 0, aiDots = 0;
bool aiSpeaking = false, aiGreeted = false;
uint32_t aiSpeakMs = 0, aiPageMs = 0, aiFrameMs = 0, aiDotMs = 0, aiNextBlink = 0, aiBlinkT0 = 0;
float aiMouth = 0;
char aiHdrKey[32] = "";

// Text area: wide in FACE mode, narrow next to the video in CAM mode
int aiTX()    { return camMode ? 172 : 116; }
int aiWrapW() { return camMode ? 140 : 188; }

// UTF-8 -> ASCII (the screen font has no Turkish letters)
String asciiFy(const String &in) {
  String out;
  out.reserve(in.length());
  int n = in.length();
  for (int i = 0; i < n;) {
    uint8_t c = in[i];
    if (c < 0x80) {
      char ch = (c < 32) ? ' ' : (char)c;
      if (!(ch == ' ' && out.length() && out[out.length() - 1] == ' ')) out += ch;
      i++;
      continue;
    }
    int len = (c >= 0xF0) ? 4 : (c >= 0xE0) ? 3 : (c >= 0xC0) ? 2 : 1;
    uint8_t d = (i + 1 < n) ? (uint8_t)in[i + 1] : 0;
    uint8_t e = (i + 2 < n) ? (uint8_t)in[i + 2] : 0;
    char r = 0;
    if (c == 0xC3) {
      switch (d) {
        case 0xA7: r = 'c'; break; case 0x87: r = 'C'; break;
        case 0xB6: r = 'o'; break; case 0x96: r = 'O'; break;
        case 0xBC: r = 'u'; break; case 0x9C: r = 'U'; break;
        case 0xA9: case 0xA8: case 0xAA: r = 'e'; break;
        case 0xA0: case 0xA1: case 0xA2: case 0xA4: r = 'a'; break;
        case 0xAE: case 0xAD: case 0xAC: r = 'i'; break;
        case 0xB3: case 0xB2: case 0xB4: r = 'o'; break;
      }
    } else if (c == 0xC4) {
      switch (d) {
        case 0x9F: r = 'g'; break; case 0x9E: r = 'G'; break;
        case 0xB1: r = 'i'; break; case 0xB0: r = 'I'; break;
      }
    } else if (c == 0xC5) {
      if (d == 0x9F) r = 's'; else if (d == 0x9E) r = 'S';
    } else if (c == 0xE2 && d == 0x80) {
      if (e == 0x93 || e == 0x94) r = '-';
      else if (e == 0x98 || e == 0x99) r = '\'';
      else if (e == 0x9C || e == 0x9D) r = '"';
    }
    if (r) out += r;
    i += len;
  }
  out.trim();
  return out;
}

String urlEnc(const String &s) {
  String o;
  o.reserve(s.length() * 3);
  const char *hex = "0123456789ABCDEF";
  for (size_t i = 0; i < s.length(); i++) {
    uint8_t c = s[i];
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') o += (char)c;
    else { o += '%'; o += hex[c >> 4]; o += hex[c & 15]; }
  }
  return o;
}

// ---------- chat memory: last 4 questions and answers (lost when the board powers off) ----------
#define AI_HIST 4
#define AI_GAP_MS 46000UL            // keyless API: at least 45 s between two questions
String aiHQ[AI_HIST], aiHA[AI_HIST];
int aiHN = 0;
volatile int aiWaitSec = 0;
uint32_t aiLastReqMs = 0;
bool aiPreferTls = true;
String aiErrBody = "";

void aiHistPush(const String &q, const String &a) {
  if (aiHN == AI_HIST) {
    for (int i = 0; i < AI_HIST - 1; i++) { aiHQ[i] = aiHQ[i + 1]; aiHA[i] = aiHA[i + 1]; }
    aiHN--;
  }
  aiHQ[aiHN] = q.substring(0, 100);
  aiHA[aiHN] = a.substring(0, 150);
  aiHN++;
}

void aiWaitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    aiWaitSec = (int)((ms - (millis() - t0) + 999) / 1000);
    vTaskDelay(250 / portTICK_PERIOD_MS);
  }
  aiWaitSec = 0;
}

bool aiHasKey() { return pollKeyRt.length() > 0; }

// =====================================================================
// CAMERA (OV2640 / OV3660, ESP32-S3 + PSRAM)
// =====================================================================
#define CAM_X 6                      // video position on screen (160x120)
#define CAM_Y 32
#define CAM_IMG_MAX 160000           // maximum size in bytes of the JPEG sent to the AI

bool camReady = false;
char camErr[40] = "";
uint8_t *camRgb = nullptr;           // 160x120 RGB565 preview
uint8_t *aiImg = nullptr;            // copy of the JPEG sent to the AI
volatile size_t aiImgLen = 0;
uint32_t camFrameMs = 0, camFlashMs = 0;
int camFps = 0, camFrames = 0;
uint32_t camFpsMs = 0;

bool camInit() {
  if (camReady) return true;
  if (!psramFound()) {
    strcpy(camErr, "NO PSRAM: Tools>PSRAM>OPI");
    return false;
  }
  camera_config_t c;
  memset(&c, 0, sizeof(c));
  c.pin_pwdn  = CAM_PWDN;
  c.pin_reset = CAM_RESET;
  c.pin_xclk  = CAM_XCLK;
  c.pin_sccb_sda = CAM_SIOD;
  c.pin_sccb_scl = CAM_SIOC;
  c.pin_d7 = CAM_Y9; c.pin_d6 = CAM_Y8; c.pin_d5 = CAM_Y7; c.pin_d4 = CAM_Y6;
  c.pin_d3 = CAM_Y5; c.pin_d2 = CAM_Y4; c.pin_d1 = CAM_Y3; c.pin_d0 = CAM_Y2;
  c.pin_vsync = CAM_VSYNC;
  c.pin_href  = CAM_HREF;
  c.pin_pclk  = CAM_PCLK;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer   = LEDC_TIMER_3;      // last timer, so it does not clash with the screen backlight
  c.ledc_channel = LEDC_CHANNEL_7;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = FRAMESIZE_VGA;     // 640x480: a clearer image for the AI (the preview is 1/4 scale)
  c.jpeg_quality = 10;
  c.fb_count     = 2;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  c.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t e = esp_camera_init(&c);
  if (e != ESP_OK) {
    snprintf(camErr, sizeof(camErr), "CAMERA INIT 0x%X", (unsigned)e);
    Serial.printf("Camera init failed: 0x%X (check the pins)\n", (unsigned)e);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_hmirror(s, CAM_HMIRROR);
    s->set_vflip(s, CAM_VFLIP);
    s->set_brightness(s, CAM_BRIGHT);  // -2..2 (use 1 if it is dark)
  }
  if (!camRgb) camRgb = (uint8_t *)ps_malloc(160 * 120 * 2);
  if (!aiImg)  aiImg  = (uint8_t *)ps_malloc(CAM_IMG_MAX);
  if (!camRgb || !aiImg) {
    strcpy(camErr, "CAMERA: NO MEMORY");
    return false;
  }
  camReady = true;
  camErr[0] = 0;
  Serial.println("Camera ready (VGA JPEG)");
  return true;
}

// Camera resolution: VGA for the AI (sharp), QVGA for hand gestures (fast)
void camSetSize(framesize_t fs) {
  sensor_t *s = esp_camera_sensor_get();
  if (s && s->status.framesize != fs) s->set_framesize(s, fs);
}

// Copy the current frame for the AI (when a question is asked)
bool camSnapshot() {
  aiImgLen = 0;
  if (!camReady) return false;
  camSetSize(FRAMESIZE_VGA);
  camera_fb_t *fb = esp_camera_fb_get();         // drop the old frame
  if (fb && fb->width != 640) {                  // if the size has just changed, drop a few more frames
    esp_camera_fb_return(fb);
    for (int i = 0; i < 3; i++) { fb = esp_camera_fb_get(); if (fb && fb->width == 640) break; if (fb) esp_camera_fb_return(fb); fb = nullptr; }
  }
  if (fb) esp_camera_fb_return(fb);
  fb = esp_camera_fb_get();
  if (!fb) return false;
  if (fb->len <= CAM_IMG_MAX) {
    memcpy(aiImg, fb->buf, fb->len);
    aiImgLen = fb->len;
  }
  esp_camera_fb_return(fb);
  camFlashMs = millis();                         // white flash frame on screen
  Serial.printf("Frame captured for AI: %u bytes\n", (unsigned)aiImgLen);
  return aiImgLen > 0;
}

void camInfoDraw() {
  tft.fillRect(4, 156, 166, 30, C_BLACK);
  tft.setTextDatum(ML_DATUM);
  if (!camReady) {
    tft.setTextColor(rgb(255, 90, 70), C_BLACK);
    tft.drawString(camErr[0] ? camErr : "CAMERA OFF", 6, 166, 1);
    return;
  }
  tft.fillCircle(10, 166, 3, ((millis() / 500) % 2) ? rgb(255, 40, 40) : rgb(90, 10, 10));
  tft.setTextColor(rgb(140, 190, 215), C_BLACK);
  char b[40];
  snprintf(b, sizeof(b), "LIVE  %d fps   AI sees this", camFps);
  tft.drawString(b, 18, 166, 1);
  tft.setTextColor(rgb(90, 120, 140), C_BLACK);
  tft.drawString(aiHasKey() ? "Ask with ASK or MIC" : "Needs POLL_KEY for vision", 6, 180, 1);
}

// Live preview (~10 fps while the AI screen is in CAM mode)
void camPreview(uint32_t now) {
  if (now - camFrameMs < 90) return;
  camFrameMs = now;
  if (!camReady) return;

  camSetSize(FRAMESIZE_VGA);
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  if (fb->width != 640) { esp_camera_fb_return(fb); return; }      // the size is changing, wait for the next frame
  bool ok = jpg2rgb565(fb->buf, fb->len, camRgb, JPG_SCALE_4X);   // 640x480 -> 160x120
  esp_camera_fb_return(fb);
  if (!ok) return;

  bool sw = tft.getSwapBytes();
  tft.setSwapBytes(CAM_SWAP);
  tft.pushImage(CAM_X, CAM_Y, 160, 120, (uint16_t *)camRgb);
  tft.setSwapBytes(sw);

  // short white flash when a question is sent, blinking frame while thinking
  uint16_t fr;
  if (now - camFlashMs < 250) fr = C_WHITE;
  else if (aiState == 1) fr = ((now / 300) % 2) ? rgb(255, 190, 40) : rgb(60, 40, 0);
  else fr = rgb(0, 150, 210);
  tft.drawRect(CAM_X - 2, CAM_Y - 2, 164, 124, fr);
  tft.drawRect(CAM_X - 1, CAM_Y - 1, 162, 122, fr);

  camFrames++;
  if (now - camFpsMs >= 1000) {
    camFps = camFrames;
    camFrames = 0;
    camFpsMs = now;
    camInfoDraw();
  }
}

// =====================================================================
// MICROPHONE (INMP441, I2S)
// =====================================================================
#define MIC_RATE      16000
#define MIC_MAX_SEC   6
#define MIC_SHIFT     14             // use 13 if the sound is too quiet, 15 if it crackles/clips

bool micReady = false;
int16_t *micBuf = nullptr;
volatile size_t micLen = 0;
volatile bool micStopReq = false, micDone = false;
volatile int micLevel = 0;
uint32_t micStartMs = 0, micUiMs = 0;

bool micInit() {
  if (!MIC_ENABLE) return false;           // microphone is off
  if (micReady) return true;
  if (!micPinsOk) {                        // do not touch a screen pin: the screen would go white
    Serial.println("Microphone NOT STARTED: its pins conflict with the screen");
    return false;
  }
  i2s_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = MIC_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;   // read both channels, pick the one with data
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;

  i2s_pin_config_t pins;
  memset(&pins, 0, sizeof(pins));
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = micSck;
  pins.ws_io_num = micWs;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = micSd;

  if (i2s_driver_install(MIC_I2S_PORT, &cfg, 0, NULL) != ESP_OK) return false;
  if (i2s_set_pin(MIC_I2S_PORT, &pins) != ESP_OK) {
    i2s_driver_uninstall(MIC_I2S_PORT);
    return false;
  }
  if (!micBuf) micBuf = (int16_t *)ps_malloc(MIC_RATE * MIC_MAX_SEC * 2);
  if (!micBuf) return false;
  micReady = true;
  Serial.println("Microphone ready (I2S)");
  return true;
}

void micTask(void *) {
  static int32_t raw[512];                 // 256 stereo samples
  const size_t maxS = (size_t)MIC_RATE * MIC_MAX_SEC;
  int ch = -1;                             // which channel has sound (automatic)
  int micPeakMax = 0;
  int64_t e0 = 0, e1 = 0;
  float hpX = 0, hpY = 0;                  // DC removal (high-pass filter)
  uint32_t t0 = millis();

  micLen = 0;
  i2s_zero_dma_buffer(MIC_I2S_PORT);

  while (!micStopReq && micLen < maxS) {
    size_t br = 0;
    i2s_read(MIC_I2S_PORT, raw, sizeof(raw), &br, 100 / portTICK_PERIOD_MS);
    int n = br / 8;                        // number of stereo pairs
    if (n <= 0) continue;

    static bool shown = false;
    if (!shown) {                          // test: raw data from the microphone
      shown = true;
      Serial.printf("Mic raw data: %08lX %08lX %08lX %08lX %08lX %08lX\n",
                    (unsigned long)raw[0], (unsigned long)raw[1], (unsigned long)raw[2],
                    (unsigned long)raw[3], (unsigned long)raw[4], (unsigned long)raw[5]);
    }
    if (ch < 0) {                          // first 150 ms: find the channel with data
      for (int i = 0; i < n; i++) {
        e0 += llabs((int64_t)(raw[2 * i] >> 16));
        e1 += llabs((int64_t)(raw[2 * i + 1] >> 16));
      }
      if (millis() - t0 > 150) {
        ch = (e1 > e0) ? 1 : 0;
        Serial.printf("Microphone channel: %s (energy %lld / %lld)\n", ch ? "R" : "L", e0, e1);
      }
      continue;                            // do not record the startup noise
    }

    int peak = 0;
    for (int i = 0; i < n && micLen < maxS; i++) {
      float x = (float)(raw[2 * i + ch] >> MIC_SHIFT);
      float y = x - hpX + 0.995f * hpY;
      hpX = x;
      hpY = y;
      int v = (int)y;
      if (v > 32767) v = 32767;
      if (v < -32768) v = -32768;
      micBuf[micLen++] = (int16_t)v;
      if (abs(v) > peak) peak = abs(v);
    }
    micLevel = peak;
    if (peak > micPeakMax) micPeakMax = peak;
  }
  Serial.printf("Recording level: peak %d (silence ~<300, speech ~2000-20000)\n", micPeakMax);

  micRec = false;
  micDone = true;
  vTaskDelete(NULL);
}

bool micStart() {
  if (micRec) return true;
  if (!micInit()) return false;
  ttsStop = true;                          // stop talking so it does not record its own voice
  aiSpeaking = false;
  micStopReq = false;
  micDone = false;
  micLevel = 0;
  micRec = true;
  micStartMs = millis();
  if (xTaskCreatePinnedToCore(micTask, "mic", 6144, nullptr, 2, nullptr, 0) != pdPASS) {
    micRec = false;
    return false;
  }
  return true;
}

// =====================================================================
// HTTP HELPERS (JSON / base64 / large body)
// =====================================================================

bool pbInit(PBuf &b, size_t cap) {
  b.p = (char *)ps_malloc(cap);
  if (!b.p) b.p = (char *)malloc(cap);
  b.n = 0;
  b.cap = b.p ? cap : 0;
  return b.p != nullptr;
}
void pbAdd(PBuf &b, const char *s, size_t len) {
  if (b.n + len >= b.cap) return;
  memcpy(b.p + b.n, s, len);
  b.n += len;
}
void pbAdd(PBuf &b, const char *s) { pbAdd(b, s, strlen(s)); }
void pbJson(PBuf &b, const String &s) {            // quoted and escaped JSON text
  pbAdd(b, "\"");
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    char t[8];
    if (c == '"')       pbAdd(b, "\\\"");
    else if (c == '\\') pbAdd(b, "\\\\");
    else if (c == '\n') pbAdd(b, "\\n");
    else if ((uint8_t)c < 0x20) { snprintf(t, sizeof(t), "\\u%04x", (uint8_t)c); pbAdd(b, t); }
    else pbAdd(b, &c, 1);
  }
  pbAdd(b, "\"");
}

static void utf8Add(String &o, uint32_t cp) {
  if (cp < 0x80) o += (char)cp;
  else if (cp < 0x800) { o += (char)(0xC0 | (cp >> 6)); o += (char)(0x80 | (cp & 0x3F)); }
  else if (cp < 0x10000) { o += (char)(0xE0 | (cp >> 12)); o += (char)(0x80 | ((cp >> 6) & 0x3F)); o += (char)(0x80 | (cp & 0x3F)); }
  else { o += (char)(0xF0 | (cp >> 18)); o += (char)(0x80 | ((cp >> 12) & 0x3F)); o += (char)(0x80 | ((cp >> 6) & 0x3F)); o += (char)(0x80 | (cp & 0x3F)); }
}

// decodes the "key": "..." value found after 'from' in body
bool jsonStr(const String &s, int from, const char *key, String &out) {
  int k = s.indexOf(key, from);
  if (k < 0) return false;
  int n = s.length();
  int i = k + strlen(key);
  while (i < n && (s[i] == ' ' || s[i] == ':' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) i++;
  if (i >= n || s[i] != '"') return false;
  i++;
  out = "";
  while (i < n) {
    char c = s[i++];
    if (c == '"') return true;
    if (c != '\\' || i >= n) { out += c; continue; }
    char e = s[i++];
    switch (e) {
      case 'n': out += ' '; break;
      case 't': out += ' '; break;
      case 'r': break;
      case 'b': case 'f': break;
      case 'u': {
        if (i + 4 > n) return false;
        uint32_t cp = strtoul(s.substring(i, i + 4).c_str(), NULL, 16);
        i += 4;
        if (cp >= 0xD800 && cp < 0xDC00 && i + 6 <= n && s[i] == '\\' && s[i + 1] == 'u') {
          uint32_t lo = strtoul(s.substring(i + 2, i + 6).c_str(), NULL, 16);
          if (lo >= 0xDC00 && lo < 0xE000) { cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00); i += 6; }
        }
        utf8Add(out, cp);
        break;
      }
      default: out += e; break;
    }
  }
  return false;
}

static String apiErrText(int code) {
  if (code == 401 || code == 403) return "API key rejected. Check POLL_KEY.";
  if (code == 402) return "The API key has no pollen left for today. Try later.";
  if (code == 429) return "Too many requests. Wait a few seconds.";
  return "Connection problem (" + String(code) + "). " + aiErrBody + " Check WiFi and try again.";
}

// ---------- Speech -> text (Whisper) ----------
static void wavHeader(uint8_t *h, uint32_t samples) {
  uint32_t dataLen = samples * 2, rate = MIC_RATE, br = MIC_RATE * 2;
  memcpy(h, "RIFF", 4);
  uint32_t v = 36 + dataLen; memcpy(h + 4, &v, 4);
  memcpy(h + 8, "WAVEfmt ", 8);
  v = 16; memcpy(h + 16, &v, 4);
  uint16_t s = 1; memcpy(h + 20, &s, 2);        // PCM
  s = 1; memcpy(h + 22, &s, 2);                 // mono
  memcpy(h + 24, &rate, 4);
  memcpy(h + 28, &br, 4);
  s = 2; memcpy(h + 32, &s, 2);
  s = 16; memcpy(h + 34, &s, 2);
  memcpy(h + 36, "data", 4);
  memcpy(h + 40, &dataLen, 4);
}

String sttTranscribe(int &code) {
  code = -1;
  size_t n = micLen;
  const char *B = "amgcockpit7d1f";
  String pre = String("--") + B + "\r\nContent-Disposition: form-data; name=\"model\"\r\n\r\n" STT_MODEL "\r\n--" + B +
               "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"mic.wav\"\r\nContent-Type: audio/wav\r\n\r\n";
  String post = String("\r\n--") + B + "--\r\n";
  size_t total = pre.length() + 44 + n * 2 + post.length();

  uint8_t *buf = (uint8_t *)ps_malloc(total);
  if (!buf) buf = (uint8_t *)malloc(total);
  if (!buf) { code = -3; return ""; }

  size_t o = 0;
  memcpy(buf, pre.c_str(), pre.length()); o += pre.length();
  wavHeader(buf + o, n); o += 44;
  memcpy(buf + o, micBuf, n * 2); o += n * 2;
  memcpy(buf + o, post.c_str(), post.length()); o += post.length();

  WiFiClientSecure tls;
  tls.setInsecure();
  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(30000);
  http.useHTTP10(true);
  String res = "";
  if (http.begin(tls, "https://gen.pollinations.ai/v1/audio/transcriptions")) {
    http.addHeader("Authorization", String("Bearer ") + pollKeyRt);
    http.addHeader("Content-Type", String("multipart/form-data; boundary=") + B);
    code = http.POST(buf, o);
    String body = (code > 0) ? http.getString() : String("");
    Serial.printf("STT %d (%u bytes of audio): %s\n", code, (unsigned)(n * 2), body.substring(0, 200).c_str());
    if (code == 200) {
      if (!jsonStr(body, 0, "\"text\"", res)) res = "";
    } else if (code > 0) {
      aiErrBody = asciiFy(body).substring(0, 70);
    }
    http.end();
  }
  free(buf);
  return res;
}

// ---------- API with a key: chat (+ camera frame) ----------
static int aiGen(String &out) {
  size_t imgB64 = aiImgLen ? ((aiImgLen + 2) / 3) * 4 + 1 : 0;
  PBuf b;
  if (!pbInit(b, 12000 + imgB64)) return -3;

  String sys = String(AI_SYSTEM) + (aiImgLen ? AI_SYSTEM_CAM : "");
  pbAdd(b, "{\"model\":\"" AI_MODEL "\",\"messages\":[{\"role\":\"system\",\"content\":");
  pbJson(b, sys);
  pbAdd(b, "}");
  for (int i = 0; i < aiHN; i++) {
    pbAdd(b, ",{\"role\":\"user\",\"content\":");      pbJson(b, aiHQ[i]); pbAdd(b, "}");
    pbAdd(b, ",{\"role\":\"assistant\",\"content\":"); pbJson(b, aiHA[i]); pbAdd(b, "}");
  }
  pbAdd(b, ",{\"role\":\"user\",\"content\":");
  if (aiImgLen) {
    pbAdd(b, "[{\"type\":\"text\",\"text\":");
    pbJson(b, aiQRaw);
    pbAdd(b, "},{\"type\":\"image_url\",\"image_url\":{\"url\":\"data:image/jpeg;base64,");
    size_t olen = 0;
    if (b.n + imgB64 < b.cap &&
        mbedtls_base64_encode((unsigned char *)b.p + b.n, b.cap - b.n, &olen, aiImg, aiImgLen) == 0) {
      b.n += olen;
    }
    pbAdd(b, "\"}}]");
  } else {
    pbJson(b, aiQRaw);
  }
  pbAdd(b, "}]}");

  int code = -1;
  for (int attempt = 0; attempt < 2 && code != 200; attempt++) {
    WiFiClientSecure tls;
    tls.setInsecure();
    HTTPClient http;
    http.setConnectTimeout(10000);
    http.setTimeout(40000);
    http.useHTTP10(true);
    if (!http.begin(tls, "https://gen.pollinations.ai/v1/chat/completions")) { vTaskDelay(500); continue; }
    http.addHeader("Authorization", String("Bearer ") + pollKeyRt);
    http.addHeader("Content-Type", "application/json");
    code = http.POST((uint8_t *)b.p, b.n);
    String body = (code > 0) ? http.getString() : String("");
    Serial.printf("AI(gen) try %d code %d, sent %u bytes (image %u), heap %u\n",
                  attempt + 1, code, (unsigned)b.n, (unsigned)aiImgLen, (unsigned)ESP.getFreeHeap());
    if (code == 200) {
      int ch = body.indexOf("\"choices\"");
      if (ch < 0 || !jsonStr(body, ch, "\"content\"", out)) {
        Serial.println(body.substring(0, 300));
        out = "";
      }
    } else if (code > 0) {
      aiErrBody = asciiFy(body).substring(0, 70);
      Serial.println(body.substring(0, 300));
    }
    http.end();
    if (code == 401 || code == 402 || code == 403) break;
    if (code != 200) vTaskDelay(800);
  }
  free(b.p);
  return code;
}

// ---------- Keyless (classic) API: text only ----------
static int aiClassic(String &body) {
  String prompt = aiQuestion;
  if (aiHN > 0) {
    prompt = "Conversation so far:\n";
    for (int i = 0; i < aiHN; i++) prompt += "User: " + aiHQ[i] + "\nToothless: " + aiHA[i] + "\n";
    prompt += "Reply to the new message below.\nUser: " + aiQuestion;
  }
  String path = String(AI_URL_BASE) + urlEnc(prompt) + "?model=openai&system=" + urlEnc(AI_SYSTEM);

  if (aiLastReqMs != 0) {
    uint32_t el = millis() - aiLastReqMs;
    if (el < AI_GAP_MS) aiWaitMs(AI_GAP_MS - el);
  }

  body = "";
  int code = -1;
  bool secure = aiPreferTls;
  for (int attempt = 0; attempt < 4 && code != 200; attempt++) {
    WiFiClient plain;
    WiFiClientSecure tls;
    tls.setInsecure();
    HTTPClient http;
    http.setConnectTimeout(10000);
    http.setTimeout(30000);
    http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
    http.useHTTP10(true);
    const char *hk[] = { "Retry-After" };
    http.collectHeaders(hk, 1);
    String url = String(secure ? "https://" : "http://") + path;
    bool begun = secure ? http.begin(tls, url) : http.begin(plain, url);
    if (!begun) { secure = !secure; vTaskDelay(500); continue; }
    code = http.GET();
    aiLastReqMs = millis();
    uint32_t waitMs = AI_GAP_MS;
    if (code == 200) {
      body = http.getString();
      aiPreferTls = secure;
    } else {
      int ra = http.header("Retry-After").toInt();
      if (ra > 0) waitMs = (uint32_t)constrain(ra, 5, 60) * 1000UL;
      if (code > 0) aiErrBody = asciiFy(http.getString()).substring(0, 70);
    }
    http.end();
    Serial.printf("AI try %d code %d tls %d heap %u\n", attempt + 1, code, secure, (unsigned)ESP.getFreeHeap());
    if (code == 200) break;
    if (code == 402 || code == 429) aiWaitMs(waitMs);
    else { secure = !secure; vTaskDelay(700); }
  }
  return code;
}

static void aiSetErr(const String &m) {
  aiReply = m;
  ttsRaw = m;
  aiState = 3;
}

static void aiTaskBody() {
  aiErrBody = "";
  for (int w = 0; w < 200 && jokeNetBusy; w++) vTaskDelay(pdMS_TO_TICKS(100));   // let the background joke finish (memory)

  // 1) Spoken question: convert it to text first
  if (aiVoiceReq) {
    aiHeard = "";
    int c = 0;
    String t = sttTranscribe(c);
    t.trim();
    if (c != 200) { aiSetErr(c == -3 ? String("Not enough memory for audio.") : apiErrText(c)); return; }
    if (t.length() == 0) { aiSetErr("I could not hear you. Speak closer to the microphone."); return; }
    aiQRaw = t;
    aiQuestion = asciiFy(t);
    aiHeard = aiQuestion;
  }

  // 2) Reply
  if (aiHasKey()) {
    String content;
    int code = aiGen(content);
    content.trim();
    if (code == -3) { aiSetErr("Not enough memory for the request."); return; }
    if (code != 200) { aiSetErr(apiErrText(code)); return; }
    if (content.length() == 0) { aiSetErr("Empty answer. Please try again."); return; }
    String txt = asciiFy(content);
    if ((int)txt.length() > AI_MAX_REPLY) txt = txt.substring(0, AI_MAX_REPLY) + "...";
    ttsRaw = content;
    aiReply = txt;
    aiState = 2;
    return;
  }

  String body;
  int code = aiClassic(body);
  String txt = asciiFy(body);
  if (code == 402 || code == 429) {
    aiSetErr("Free API limit reached. Wait about 45 seconds between questions and try again.");
  } else if (code != 200) {
    aiSetErr("Connection problem (" + String(code) + ", mem " + String((unsigned)(ESP.getFreeHeap() / 1000)) +
             "k). " + aiErrBody + " Check WiFi and try again.");
  } else if (txt.length() == 0) {
    aiSetErr("Empty answer. Please try again.");
  } else if (txt[0] == '{') {
    aiReply = "API error: " + txt.substring(0, 100);
    ttsRaw = "API error.";
    aiState = 3;
  } else {
    if ((int)txt.length() > AI_MAX_REPLY) txt = txt.substring(0, AI_MAX_REPLY) + "...";
    ttsRaw = body;
    aiReply = txt;
    aiState = 2;
  }
}

// The internet request runs in a separate task, so the screen animation does not freeze
void aiTask(void *) {
  aiTaskBody();
  aiTaskH = nullptr;
  vTaskDelete(NULL);
}

// Split the text into lines that fit the text area
void aiWrap() {
  aiNLines = 0;
  const int maxW = aiWrapW();
  int n = aiReply.length();
  int i = 0;
  while (i < n && aiNLines < AI_MAX_LINES) {
    while (i < n && aiReply[i] == ' ') i++;
    if (i >= n) break;
    int ls = i, end = i, p = i;
    while (p < n) {
      int we = p;
      while (we < n && aiReply[we] != ' ') we++;
      if (tft.textWidth(aiReply.substring(ls, we), 2) > maxW) {
        if (end == ls) end = we;
        break;
      }
      end = we;
      p = we;
      while (p < n && aiReply[p] == ' ') p++;
    }
    if (end <= ls) end = n;
    aiLineStart[aiNLines] = ls;
    aiLineLen[aiNLines] = end - ls;
    aiNLines++;
    i = end;
  }
  aiNPages = (aiNLines + AI_PAGE_LINES - 1) / AI_PAGE_LINES;
  if (aiPage >= aiNPages) aiPage = aiNPages > 0 ? aiNPages - 1 : 0;
}

uint32_t aiPageDur() {
  int first = aiPage * AI_PAGE_LINES, chars = 0;
  for (int r = 0; r < AI_PAGE_LINES && first + r < aiNLines; r++) chars += aiLineLen[first + r];
  return 1800 + (uint32_t)chars * 65;
}

// Bottom row: ASK | MIC | < | > (or AGAIN)
void aiDrawButtons() {
  bool busy = (aiState == 1);
  bool hasPrev = (aiPage > 0) && !busy && !micRec;
  bool last = (aiPage >= aiNPages - 1);
  kbKey(118, 188, 48, 22, busy ? "..." : "ASK", rgb(0, 50, 90), rgb(0, 170, 230));
  if (!MIC_ENABLE) kbKey(170, 188, 48, 22, "PHONE", rgb(0, 60, 40), rgb(0, 220, 110));
  else if (micRec) kbKey(170, 188, 48, 22, "STOP", rgb(140, 20, 20), rgb(255, 80, 60));
  else        kbKey(170, 188, 48, 22, "MIC", rgb(0, 60, 40), rgb(0, 220, 110));
  kbKey(222, 188, 40, 22, "<", hasPrev ? rgb(10, 28, 44) : rgb(4, 8, 12),
        hasPrev ? rgb(0, 110, 160) : rgb(14, 30, 40));
  kbKey(266, 188, 48, 22, last ? "AGAIN" : ">", rgb(10, 28, 44), rgb(0, 110, 160));
}

// While recording: time left + sound level bar
void aiDrawMic() {
  int x0 = aiTX();
  int w = 320 - x0 - 12;
  int left = MIC_MAX_SEC - (int)((millis() - micStartMs) / 1000);
  if (left < 0) left = 0;
  char b[24];
  snprintf(b, sizeof(b), "%d s left", left);
  tft.setTextDatum(TL_DATUM);
  tft.setTextPadding(w);
  tft.setTextColor(rgb(200, 210, 225), C_BLACK);
  tft.drawString(b, x0 + 6, 80, 2);
  tft.setTextPadding(0);
  int lv = constrain(micLevel * w / 12000, 0, w);
  tft.drawRect(x0 + 6, 104, w, 12, rgb(0, 110, 160));
  tft.fillRect(x0 + 7, 105, lv > 2 ? lv - 2 : 0, 10, lv > w * 3 / 4 ? rgb(255, 80, 60) : rgb(0, 230, 120));
  tft.fillRect(x0 + 7 + (lv > 2 ? lv - 2 : 0), 105, w - 2 - (lv > 2 ? lv - 2 : 0), 10, C_BLACK);
}

void aiDrawText() {
  if (screen != SCR_AI) return;
  bool busy = (aiState == 1);
  int x0 = aiTX();
  tft.fillRect(x0, 30, 320 - x0, 156, C_BLACK);
  tft.setTextDatum(TL_DATUM);
  int big = camMode ? 2 : 4;
  if (micRec) {
    tft.setTextColor(rgb(255, 80, 60), C_BLACK);
    tft.drawString("Listening...", x0 + 6, 40, big);
    tft.setTextColor(rgb(140, 190, 215), C_BLACK);
    tft.drawString("Talk now, tap STOP", x0 + 6, 130, 2);
    tft.drawString("when you finish.", x0 + 6, 148, 2);
    aiDrawMic();
  } else if (busy) {
    String t = (aiVoiceReq && aiHeard.length() == 0) ? "Hearing" : "Thinking";
    for (int i = 0; i < aiDots; i++) t += ".";
    tft.setTextColor(C_CYAN, C_BLACK);
    tft.drawString(t, x0 + 6, 40, big);
    int y = camMode ? 64 : 84;
    if (aiHeard.length()) {
      String h = "You: " + aiHeard;
      int maxC = camMode ? 20 : 27;
      for (int r = 0; r < 3 && h.length(); r++) {
        tft.setTextColor(rgb(140, 190, 215), C_BLACK);
        tft.drawString(h.substring(0, maxC), x0 + 6, y, 2);
        h = h.length() > (unsigned)maxC ? h.substring(maxC) : String("");
        y += 18;
      }
    }
    if (aiWaitSec > 0) {
      char w[32];
      snprintf(w, sizeof(w), "Free API limit: %ds", (int)aiWaitSec);
      tft.setTextColor(rgb(255, 190, 40), C_BLACK);
      tft.drawString(w, x0 + 6, y + 4, 2);
      tft.drawString("(1 question / 45 sec)", x0 + 6, y + 24, 2);
    }
  } else {
    tft.setTextColor(C_WHITE, C_BLACK);
    int first = aiPage * AI_PAGE_LINES;
    for (int r = 0; r < AI_PAGE_LINES && first + r < aiNLines; r++) {
      tft.drawString(aiReply.substring(aiLineStart[first + r], aiLineStart[first + r] + aiLineLen[first + r]),
                     x0 + 4, 34 + r * 18, 2);
    }
  }
  aiDrawButtons();
}

void aiReplyReady(bool speak) {
  aiWrap();
  aiPage = 0;
  aiSpeaking = speak && aiNPages > 0;
  aiPageMs = millis();
  aiSpeakMs = aiPageMs;
  aiDrawText();
}

// Top header: status (left), title (center), page + CAM/FACE button (right)
void aiHeader(bool force) {
  char st[12], pg[10] = "";
  uint16_t col;
  if (micRec)            { strcpy(st, "LISTEN"); col = rgb(255, 80, 60); }
  else if (aiState == 1) { strcpy(st, "THINK");  col = rgb(255, 190, 40); }
  else if (aiSpeaking)   { strcpy(st, "TALK");   col = rgb(0, 255, 120); }
  else                   { strcpy(st, "READY");  col = rgb(120, 220, 255); }
  if (aiNPages > 1 && aiState != 1 && !micRec) snprintf(pg, sizeof(pg), "%d/%d", aiPage + 1, aiNPages);

  char key[32];
  snprintf(key, sizeof(key), "%s|%s|%d", st, pg, camMode ? 1 : 0);
  if (!force && strcmp(key, aiHdrKey) == 0) return;
  strcpy(aiHdrKey, key);

  tft.fillRect(0, 0, 320, 25, C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString(camMode ? "AI CAMERA" : "TOOTHLESS AI", 160, 12, 2);
  kbKey(2, 2, 40, 21, "BT", rgb(0, 30, 80), rgb(60, 140, 255));   // speaker selection
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(col, C_BLACK);
  tft.drawString(st, 48, 12, 2);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(rgb(140, 190, 215), C_BLACK);
  tft.drawString(pg, 248, 12, 2);
  kbKey(254, 2, 62, 21, camMode ? "FACE" : "CAM", camMode ? rgb(60, 30, 0) : rgb(0, 40, 70),
        camMode ? rgb(255, 170, 40) : rgb(0, 170, 230));
}

// ---------- Toothless face (portrait, 3D look with layered shading) ----------
void drawToothless(uint32_t now) {
  TFT_eSprite &s = roadSpr;
  const int cx = AI_FACE_W / 2;

  // background: blue glow in the center
  s.fillRect(0, 0, AI_FACE_W, AI_FACE_H, rgb(2, 5, 10));
  for (int r = 66; r >= 18; r -= 8) {
    float f = (66 - r) / 48.0f;
    s.fillCircle(cx, 80, r, rgb(0, 5 + 14 * f, 10 + 30 * f));
  }

  // blinking
  float blink = 0;
  if (aiBlinkT0 == 0 && now >= aiNextBlink) aiBlinkT0 = now;
  if (aiBlinkT0 != 0) {
    uint32_t b = now - aiBlinkT0;
    if (b < 180) blink = (b < 90) ? (b / 90.0f) : ((180 - b) / 90.0f);
    else { aiBlinkT0 = 0; aiNextBlink = now + 1800 + random(0, 2600); }
  }

  // gaze direction: looks sideways while thinking
  float lookX, lookY;
  if (aiState == 1) { lookX = sinf(now * 0.0022f); lookY = -0.4f; }
  else { lookX = sinf(now * 0.0007f) * 0.4f; lookY = cosf(now * 0.0005f) * 0.3f; }

  float open = aiMouth;
  int hx = cx + (int)(sinf(now * 0.0016f) * 2.5f);
  int hy = 82 + (int)(open * 2.0f);

  uint16_t base = rgb(16, 20, 30), dark = rgb(8, 10, 16);
  uint16_t rim = mix(60, 110, 180, 130, 215, 255, open);

  // rear ear plates
  for (int sd = -1; sd <= 1; sd += 2) {
    s.fillTriangle(hx + sd * 30, hy - 22, hx + sd * 52, hy - 64, hx + sd * 8, hy - 36, dark);
    s.drawLine(hx + sd * 30, hy - 22, hx + sd * 52, hy - 64, rim);
    s.fillTriangle(hx + sd * 16, hy - 34, hx + sd * 24, hy - 58, hx + sd * 3, hy - 38, rgb(12, 15, 24));
    s.drawLine(hx + sd * 16, hy - 34, hx + sd * 24, hy - 58, mix(40, 70, 120, 90, 150, 210, open));
    // cheek fins
    s.fillTriangle(hx + sd * 40, hy - 2, hx + sd * 58, hy + 10, hx + sd * 38, hy + 20, dark);
    s.drawLine(hx + sd * 40, hy - 2, hx + sd * 58, hy + 10, rim);
  }

  // head: shadow, rim light, body, lower shading, top highlight
  s.fillEllipse(hx + 2, hy + 4, 46, 38, rgb(3, 5, 9));
  s.fillEllipse(hx - 1, hy - 1, 45, 38, rim);
  s.fillEllipse(hx, hy, 44, 37, base);
  s.fillEllipse(hx + 3, hy + 9, 36, 26, rgb(11, 14, 22));
  s.fillEllipse(hx - 8, hy - 14, 24, 14, rgb(30, 38, 56));
  s.fillEllipse(hx - 12, hy - 18, 12, 6, rgb(54, 68, 98));

  // forehead plate
  s.fillTriangle(hx - 7, hy - 33, hx, hy - 47, hx + 7, hy - 33, rgb(24, 30, 44));
  s.drawLine(hx - 7, hy - 33, hx, hy - 47, rim);

  // muzzle
  s.fillEllipse(hx, hy + 22, 28, 16, rgb(20, 25, 36));
  s.fillEllipse(hx - 4, hy + 17, 14, 6, rgb(36, 44, 62));
  s.fillEllipse(hx - 9, hy + 16, 3, 2, rgb(4, 5, 8));
  s.fillEllipse(hx + 9, hy + 16, 3, 2, rgb(4, 5, 8));

  // MOUTH (toothless: no teeth, only tongue and gums)
  int my = hy + 30;
  int oh = (int)(open * 11.0f);
  if (oh > 1) {
    s.fillEllipse(hx, my + oh / 2, 19, 1 + oh / 2 + 1, rgb(52, 6, 16));
    if (oh > 4) s.fillEllipse(hx, my + oh - 1, 10, oh / 3 + 1, rgb(195, 62, 84));
  }
  s.fillEllipse(hx, my + oh + 3, 21, 6, rgb(13, 16, 25));              // lower jaw
  s.drawFastHLine(hx - 14, my + oh + 8, 28, mix(30, 40, 60, 90, 130, 190, open));
  for (int dx = -26; dx <= 26; dx++) {                                 // upper lip (slight smile)
    int y = my - 1 - (dx * dx) / 340;
    s.drawPixel(hx + dx, y, rgb(5, 7, 11));
    s.drawPixel(hx + dx, y + 1, rgb(5, 7, 11));
  }

  // EYES
  for (int sd = -1; sd <= 1; sd += 2) {
    int ex = hx + sd * 21, ey = hy - 5;
    int ew = 13, eh = 14;
    int eh2 = max(1, (int)(eh * (1.0f - blink)));
    s.fillEllipse(ex, ey, ew + 3, eh + 3, rgb(6, 8, 13));
    s.fillEllipse(ex, ey, ew, eh2, rgb(70, 200, 50));
    if (eh2 > 5) s.fillEllipse(ex, ey - 1, ew - 3, eh2 - 3, rgb(150, 250, 90));
    int px = ex + (int)(lookX * 4.0f);
    int py = ey + (int)(lookY * 3.0f);
    int pw = 2 + (int)(open * 2.0f) + (aiState == 1 ? 2 : 0);
    s.fillEllipse(px, py, pw, max(1, eh2 - 2), rgb(4, 10, 4));
    if (eh2 > 6) {
      s.fillCircle(px - 3, py - 4, 2, C_WHITE);
      s.fillCircle(px + 3, py + 4, 1, rgb(210, 255, 210));
    }
    // brow line (inner end slightly higher: friendly look)
    int bx0 = ex - sd * ew, by0 = ey - eh - 1;
    int bx1 = ex + sd * ew, by1 = ey - eh - 5;
    s.drawLine(bx0, by0, bx1, by1, rgb(44, 58, 86));
    s.drawLine(bx0, by0 + 1, bx1, by1 + 1, rgb(44, 58, 86));
  }

  s.pushSprite(6, 32, 0, 0, AI_FACE_W, AI_FACE_H);
}


void drawAIScreen() {
  tft.fillScreen(C_BLACK);
  aiHdrKey[0] = 0;
  aiHeader(true);
  glowLine(26);
  if (camMode) {
    tft.drawRect(CAM_X - 2, CAM_Y - 2, 164, 124, rgb(0, 150, 210));
    camInfoDraw();
  } else {
    tft.drawRoundRect(4, 30, 108, 160, 8, rgb(0, 70, 110));
  }
  aiDrawText();
  drawNav();
}

// CAM / FACE switch
void aiSetCam(bool on) {
  if (on && !camInit()) {
    camMode = false;
    aiReply = String("Camera error: ") + camErr + ". Check camera pins and PSRAM.";
    ttsRaw = "Camera error.";
    aiWrap();
    aiPage = 0;
    drawAIScreen();
    return;
  }
  camMode = on;
  camFpsMs = millis();
  camFrames = 0;
  aiWrap();
  drawAIScreen();
}


// ================== HAND GESTURES (CAMERA) ==================
// The camera image is reduced to 80x60 grayscale, the difference between frames is found
// and the center of the motion is tracked. A quick swipe = a command.
//   left  -> previous track    right  -> next track
//   up    -> volume +          down   -> volume -
//   cover the camera with your palm (1 s) -> play / pause
#define GEW 80
#define GEH 60
volatile bool gestOn = false;
volatile int  gestEvt = -1;
volatile int  gestReps = 0;            // 0: default number of steps. gestEvt: 0 PREV 1 PLAY 2 NEXT 3 VOL- 5 VOL+ (music button numbers)
volatile int  gestMot = 0;             // small motion indicator on screen (0..100)
volatile bool gestRun = false;
uint8_t *gCur = nullptr, *gPrev = nullptr, *gRgb = nullptr;
uint32_t gestShowMs = 0;
int gestShowKind = -1;

static const int gMinPix[3] = { 260, 180, 110 };  // minimum pixels to count as a hand (out of 4800)
static const int gDx[3]     = { 24, 17, 12 };     // horizontal swipe threshold (out of 80 pixels)
static const int gDy[3]     = { 18, 13, 9 };      // vertical swipe threshold (out of 60 pixels)
int16_t *gBg = nullptr;                           // background model (x8)

// Method: the background (you and the room) is learned slowly. The area that differs
// from the background = the hand. Its center is found in every frame, and the distance
// between where it entered and where it left is measured.
static void gestTask(void *) {
  int bgState = 0;                                // 0: no background yet, >0: number of frames learned
  bool seg = false;
  int fx = 0, fy = 0, lx = 0, ly = 0, minX = 99, maxX = -1, minY = 99, maxY = -1, segN = 0, idle = 0;
  uint32_t segT0 = 0, coolUntil = 0, coverSince = 0, fpsT = millis();
  int fpsN = 0;
  float normStd = -1;

  for (;;) {
    bool allowed = gestOn && camReady && !ttsBusy && screen != SCR_AI && !(screen == SCR_KEYB && kbMode == 1);
    if (!allowed) { bgState = 0; seg = false; gestMot = 0; vTaskDelay(pdMS_TO_TICKS(150)); continue; }

    camSetSize(FRAMESIZE_QVGA);
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    if (fb->width != 320) { esp_camera_fb_return(fb); continue; }   // the size is changing
    bool ok = jpg2rgb565(fb->buf, fb->len, gRgb, JPG_SCALE_4X);     // 320x240 -> 80x60
    esp_camera_fb_return(fb);
    if (!ok) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

    uint32_t sum = 0, sum2 = 0;
    for (int i = 0; i < GEW * GEH; i++) {
      uint16_t v = CAM_SWAP ? (uint16_t)((gRgb[2 * i] << 8) | gRgb[2 * i + 1])
                            : (uint16_t)((gRgb[2 * i + 1] << 8) | gRgb[2 * i]);
      int r = (v >> 11) << 3, g = ((v >> 5) & 63) << 2, b = (v & 31) << 3;
      uint8_t y = (uint8_t)((r * 2 + g * 5 + b) >> 3);
      gCur[i] = y;
      sum += y; sum2 += (uint32_t)y * y;
    }
    float mean = sum / (float)(GEW * GEH);
    float sd = sqrtf(fmaxf(0, sum2 / (float)(GEW * GEH) - mean * mean));
    uint32_t now = millis();
    fpsN++;
    if (now - fpsT >= 5000) { Serial.printf("HAND: camera %.1f fps, light %d, texture %d\n", fpsN * 1000.0f / (now - fpsT), (int)mean, (int)sd); fpsT = now; fpsN = 0; }

    // --- covering with the palm: the image goes flat (texture disappears) ---
    if (normStd < 0) normStd = sd;
    bool covered = sd < 14 && sd < normStd * 0.4f;
    if (covered) {
      if (!coverSince) coverSince = now;
      if (now - coverSince > 700 && now > coolUntil) {
        Serial.println("HAND: camera covered -> PLAY/PAUSE");
        gestEvt = 1; coolUntil = now + 2000; seg = false;
      }
    } else {
      coverSince = 0;
      normStd = normStd * 0.95f + sd * 0.05f;
    }

    if (bgState == 0) {                           // first frame: background = this frame
      for (int i = 0; i < GEW * GEH; i++) gBg[i] = gCur[i] << 3;
      bgState = 1;
      continue;
    }

    // --- pixels that differ from the background ---
    int n = 0;
    uint32_t sx = 0, sy = 0;
    for (int y = 0; y < GEH; y++) {
      for (int x = 0; x < GEW; x++) {
        int i = y * GEW + x;
        int c = gCur[i] << 3;
        int d = c - gBg[i];
        bool fg = (d > 30 * 8 || d < -30 * 8);
        if (fg) { n++; sx += x; sy += y; }
        // update the background: things that stay still (you, the seat) become background within a few seconds
        gBg[i] += fg ? (d >> 6) : (d >> 3);
      }
    }
    if (bgState < 8) { bgState++; continue; }     // let the background settle at startup
    gestMot = n * 100 / (GEW * GEH);

    bool global = n > (GEW * GEH) * 72 / 100;       // the light changed / the camera was covered
    if (global) {                                 // relearn the background quickly
      for (int i = 0; i < GEW * GEH; i++) gBg[i] += ((gCur[i] << 3) - gBg[i]) >> 1;
      seg = false;
      continue;
    }
    bool active = n >= gMinPix[GEST_SENS];

    if (now < coolUntil || covered) {
      seg = false;
    } else if (active) {
      int cx = sx / n, cy = sy / n;
      if (!seg) { seg = true; fx = cx; fy = cy; segT0 = now; segN = 0; minX = maxX = cx; minY = maxY = cy; }
      lx = cx; ly = cy; segN++; idle = 0;
      if (cx < minX) minX = cx; if (cx > maxX) maxX = cx;
      if (cy < minY) minY = cy; if (cy > maxY) maxY = cy;
      if (now - segT0 > 1500) seg = false;        // the hand stopped or is too slow: ignore it
    } else if (seg) {
      if (++idle >= 1) {
        uint32_t dur = now - segT0;
        int dx = lx - fx, dy = ly - fy;
        // fast hand crossing in one frame: distance from min/max, direction from start to end
        if (abs(dx) < maxX - minX) dx = (dx >= 0 ? 1 : -1) * (maxX - minX);
        if (abs(dy) < maxY - minY) dy = (dy >= 0 ? 1 : -1) * (maxY - minY);
        if (GEST_FLIP_X) dx = -dx;
        if (GEST_FLIP_Y) dy = -dy;
        int adx = abs(dx), ady = abs(dy);
        int kind = -1;
        if (segN >= 2 && dur < 1200) {
          if (adx >= gDx[GEST_SENS] && adx * 10 > ady * 13) kind = dx > 0 ? 2 : 0;
          else if (ady >= gDy[GEST_SENS] && ady * 10 > adx * 13) kind = dy < 0 ? 5 : 3;
        }
        Serial.printf("HAND: dx=%d dy=%d time=%ums frames=%d hand=%dpx -> %s\n", dx, dy, (unsigned)dur, segN, n,
                      kind == 0 ? "PREV" : kind == 2 ? "NEXT" : kind == 5 ? "VOL+" : kind == 3 ? "VOL-" : "none");
        if (kind >= 0) { gestEvt = kind; coolUntil = now + 900; }
        seg = false;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

bool gestStart() {
  if (!camInit()) return false;
  if (!gCur)  gCur  = (uint8_t *)ps_malloc(GEW * GEH);
  if (!gPrev) gPrev = (uint8_t *)ps_malloc(GEW * GEH);
  if (!gRgb)  gRgb  = (uint8_t *)ps_malloc(GEW * GEH * 2);
  if (!gBg)   gBg   = (int16_t *)ps_malloc(GEW * GEH * 2);
  if (!gCur || !gPrev || !gRgb || !gBg) return false;
  if (!gestRun) {
    if (xTaskCreatePinnedToCore(gestTask, "gest", 6144, nullptr, 1, nullptr, 0) != pdPASS) return false;
    gestRun = true;
  }
  return true;
}

void gestDrawBtn() {
  if (gestOn) kbKey(103, 2, 84, 22, "HAND: ON", rgb(0, 70, 40), rgb(0, 255, 120));
  else        kbKey(103, 2, 84, 22, "HAND: OFF", rgb(10, 28, 44), rgb(0, 110, 160));
}

// Info line between the buttons and the line (y 30..58)
void gestDrawInfo() {
  tft.fillRect(0, 29, 320, 31, C_BLACK);
  tft.setTextDatum(MC_DATUM);
  if (gestShowKind >= 0) {
    static const char *nm[6] = { "<<  PREV", "PLAY / PAUSE", "NEXT  >>", "VOL  -", "", "VOL  +" };
    tft.setTextColor(rgb(0, 255, 140), C_BLACK);
    tft.drawString(nm[gestShowKind], 160, 44, 4);
    return;
  }
  tft.setTextColor(rgb(90, 130, 150), C_BLACK);
  if (!gestOn) tft.drawString("Tap HAND to control music with your hand", 160, 44, 1);
  else if (!camReady) { tft.setTextColor(rgb(255, 90, 70), C_BLACK); tft.drawString(camErr[0] ? camErr : "CAMERA ERROR", 160, 44, 1); }
  else {
    tft.drawString("Swipe < > track   ^ v volume   cover = play", 160, 38, 1);
    tft.drawRect(110, 49, 100, 6, rgb(30, 60, 80));                 // motion bar
  }
}

void gestToggle() {
  gestOn = !gestOn;
  if (gestOn && !gestStart()) gestOn = false;
  gestShowKind = -1;
  gestDrawBtn();
  gestDrawInfo();
  Serial.printf("HAND GESTURES: %s\n", gestOn ? "ON" : "OFF");
}

// From loop(): send the detected gesture to the phone and show it on screen
void gestLoop(uint32_t now) {
  int k = gestEvt;
  if (k >= 0) {
    gestEvt = -1;
    static const uint16_t codes[6] = { MK_PREV, MK_PLAY, MK_NEXT, MK_VOLDN, MK_MUTE, MK_VOLUP };
    int reps = (k == 3 || k == 5) ? 3 : 1;          // volume: 3 steps at once
    if (gestReps > 0) { reps = gestReps; gestReps = 0; }
    for (int i = 0; i < reps; i++) { sendMedia(codes[k]); if (reps > 1) delay(40); }
    Serial.printf("HAND COMMAND: %d %s\n", k, bleConnected ? "(sent to phone)" : "(phone not connected!)");
    if (screen == SCR_MUSIC) {
      gestShowKind = k;
      gestShowMs = now;
      int row = k / 3, col = k % 3;
      drawMediaBtn(mbX[col], row ? MB2_Y : MB1_Y, MB_W, row ? MB2_H : MB1_H, k, true);
      gestDrawInfo();
    }
  }
  if (screen != SCR_MUSIC) return;
  if (gestShowKind >= 0 && now - gestShowMs > 900) {
    int kk = gestShowKind, row = kk / 3, col = kk % 3;
    gestShowKind = -1;
    drawMediaBtn(mbX[col], row ? MB2_Y : MB1_Y, MB_W, row ? MB2_H : MB1_H, kk, false);
    gestDrawInfo();
  }
  static uint32_t barMs = 0;
  if (gestOn && camReady && gestShowKind < 0 && now - barMs > 120) {    // live motion bar
    barMs = now;
    int w = gestMot * 98 / 30; if (w > 98) w = 98;
    tft.fillRect(111, 50, 98, 4, C_BLACK);
    if (w > 0) tft.fillRect(111, 50, w, 4, w > 30 ? rgb(0, 255, 140) : rgb(0, 140, 200));
  }
}

void setDrawStatus();
void drawKeyboard();
extern volatile bool phonePending;
// ================== ENGINE SOUND (SPEAKER) ==================
// Engine sound is generated in real time from the RPM (OBD) and sent to the speaker through the bridge.
// Without OBD: hold REV on the engine sound screen or the engine on the gauge screen = throttle.
#define ENG_FS     16000
#define REAL_IDLE  750.0f     // idle RPM of your car
#define REAL_RED   (CAR_REDLINE * 1000.0f)   // redline (CAR_REDLINE at the top)
#define ENG_NP     4

static const char *ENG_NAME[ENG_NP] = { "AMG V8", "FERRARI V12", "LAMBO V10", "BMW M I6" };
static const int   ENG_CYL[ENG_NP]  = { 8, 12, 10, 6 };
static const float ENG_IDLE[ENG_NP] = { 700, 1000, 950, 850 };
static const float ENG_RED[ENG_NP]  = { 6800, 9000, 8700, 7600 };
static const float ENG_F1[ENG_NP]   = { 95, 250, 185, 150 };     // body resonance (Hz)
static const float ENG_Q1[ENG_NP]   = { 1.6f, 2.4f, 2.0f, 2.0f };
static const float ENG_F2[ENG_NP]   = { 300, 820, 600, 470 };    // exhaust scream (Hz)
static const float ENG_Q2[ENG_NP]   = { 2.4f, 4.0f, 3.0f, 3.2f };
static const float ENG_SAT[ENG_NP]  = { 2.8f, 1.5f, 2.1f, 1.8f };  // muffled tone / growl
static const float ENG_NOISE[ENG_NP] = { 0.22f, 0.12f, 0.28f, 0.18f };
static const float ENG_POP[ENG_NP]  = { 0.35f, 0.12f, 0.30f, 0.18f };  // pops when lifting off the throttle
static const float ENG_AMP[ENG_NP][12] = {
  { 1, .62f, .95f, .74f, 1, .58f, .9f, .7f },                         // cross-plane V8: uneven = "burble"
  { 1, .95f, 1, .97f, 1, .94f, 1, .96f, 1, .95f, 1, .97f },           // V12: smooth
  { 1, .78f, .97f, .8f, 1, .76f, .95f, .82f, 1, .79f },               // V10: harsh
  { 1, .92f, .98f, .94f, 1, .93f },                                   // inline 6: balanced
};
static const float ENG_OFF[ENG_NP][12] = {                             // firing timing offset
  { 0, .08f, -.05f, .10f, 0, -.07f, .05f, -.09f },
  { 0 },
  { 0, .18f, 0, .18f, 0, .18f, 0, .18f, 0, .18f },
  { 0 },
};

volatile bool engSndOn = false;
volatile int  engProf = 0;
volatile bool engRevHeld = false;
volatile bool engActive = false;       // the sound engine is running (the gauge follows it). engRevHeld = throttle by touch (without OBD)
volatile float engRealEq = 0;          // RPM on screen (on your car's scale)
bool engTaskUp = false;

static float eRpm = 0, eLoad = 0, ePhase = 0, ePulseA = 0, eMaster = 0;
static int eNext = 0, ePulseI = 99, ePulseN = 18, eBangN = 0, eBangGap = 0;
static float eBq1[5], eBq2[5], eS1[2], eS2[2], eDc = 0, eDcPrev = 0;
static uint32_t eRng = 0x1234567;
static uint32_t ePopUntil = 0;
static uint32_t eCutUntil = 0, eLimNext = 0;          // rev limiter
static float ePrevLoadT = 0, ePrevReal = 0;

static inline float eNoise() {
  eRng ^= eRng << 13; eRng ^= eRng >> 17; eRng ^= eRng << 5;
  return (int32_t)eRng / 2147483648.0f;
}

static void eBandpass(float *c, float f, float q) {
  float w0 = 2 * PI * f / ENG_FS, al = sinf(w0) / (2 * q), a0 = 1 + al;
  c[0] = al / a0; c[1] = 0; c[2] = -al / a0; c[3] = -2 * cosf(w0) / a0; c[4] = (1 - al) / a0;
}

static inline float eBiquad(const float *c, float *z, float x) {
  float y = c[0] * x + z[0];
  z[0] = c[1] * x - c[3] * y + z[1];
  z[1] = c[2] * x - c[4] * y;
  return y;
}

// Every 10 ms: target RPM + load (throttle)
static void engControl(float dt) {
  int p = engProf;
  float idle = ENG_IDLE[p], red = ENG_RED[p];
  float target, loadT;
  bool running = true;
  float real = 0;
  if (obdLive) {                                       // OBD data arrives late: estimate the current RPM from the last slope
    real = liveRpm * 1000.0f;
    if (real > 300) {
      float age = fminf((millis() - liveRpmMs) / 1000.0f, 0.25f);
      real = constrain(real + liveRpmSlope * age, 500.0f, 9000.0f);
    }
  }

  if (obdLive && real > 300) {                         // real car
    // SOUND SCALE: idle -> SND_FULL_RPM maps to the sound's own idle -> redline.
    // So the sound already screams at 3000 rpm without straining the car.
    float rn = constrain((real - REAL_IDLE) / (SND_FULL_RPM - REAL_IDLE), 0.0f, 1.0f);
    target = idle + rn * (red - idle);
    float slopeLoad = constrain(0.15f + liveRpmSlope / 1200.0f, 0.0f, 1.0f);   // RPM rising fast = throttle
    float thrLoad = isnan(cThrottle) ? 0.0f : constrain((cThrottle - 12.0f) / 45.0f, 0.0f, 1.0f);
    loadT = fmaxf(slopeLoad, thrLoad);
    ePrevReal = real;
  } else if (obdLive) {                                // ignition on, engine off: silent
    target = 0; loadT = 0; running = false;
  } else {                                             // demo: throttle by touch (up to the redline)
    target = engRevHeld ? red : idle;
    loadT = engRevHeld ? 1.0f : 0.12f;
  }

  // RPM: realistic rise / fall rate
  if (!running) eRpm = fmaxf(0, eRpm - 4000 * dt);
  else {
    if (eRpm < idle * 0.5f) eRpm = idle * 0.5f;        // starter: jump straight to idle
    float k = obdLive ? 3.0f : 1.0f;                  // in a real car the sound should follow quickly
    float up = (red - idle) * 0.85f * k * dt, dn = (red - idle) * 0.55f * k * dt;
    float d = target - eRpm;
    eRpm += (d > 0) ? fminf(d, up) : fmaxf(d, -dn);
    // rev limiter: bounces at the top (like in a real car)
    if (loadT > (obdLive ? 0.55f : 0.9f) && eRpm >= red * 0.995f && (int32_t)(millis() - eLimNext) >= 0) {
      eRpm -= (red - idle) * 0.06f;
      eCutUntil = millis() + 38;
      eLimNext = millis() + 95;
    }
  }
  // throttle released + high RPM = pops
  if (ePrevLoadT > 0.6f && loadT < 0.3f && eRpm > idle + 0.35f * (red - idle)) ePopUntil = millis() + 900;
  ePrevLoadT = loadT;
  eLoad += (loadT - eLoad) * 0.25f;
  eMaster += ((running ? 1.0f : 0.0f) - eMaster) * 0.08f;

  float rn = constrain((eRpm - idle) / (red - idle), 0.0f, 1.0f);
  // RPM on the gauge: your car's redline in a real car, the end of the gauge (8) in the demo
  float topEq = RPM_MAX * 1000.0f * 0.985f;
  if (obdLive) engRealEq = liveRpm * 1000.0f;          // in a real car the screen shows the real RPM
  else engRealEq = (eRpm < 100) ? 0 : REAL_IDLE + rn * (topEq - REAL_IDLE);
  eBandpass(eBq1, ENG_F1[p] * (0.85f + 0.5f * rn), ENG_Q1[p]);
  eBandpass(eBq2, ENG_F2[p] * (0.9f + 0.6f * rn), ENG_Q2[p]);
}

static void engSynth(int16_t *out, int n) {
  int p = engProf, cyl = ENG_CYL[p];
  float sat = ENG_SAT[p], tsat = tanhf(sat), nz = ENG_NOISE[p];
  float fc = eRpm / 120.0f;                            // 4-stroke: one cycle every 2 revolutions
  bool popOn = millis() < ePopUntil;
  bool cut = (int32_t)(millis() - eCutUntil) < 0;      // is the rev limiter active (for this block)
  for (int i = 0; i < n; i++) {
    float y = 0;
    if (eRpm > 150) {
      ePhase += fc * cyl / ENG_FS;
      float fireAt = eNext + ENG_OFF[p][eNext];
      if (ePhase >= fireAt && cut) {                   // limiter: skip this firing
        if (++eNext >= cyl) { eNext = 0; ePhase -= cyl; }
      } else if (ePhase >= fireAt) {                   // the cylinder fired
        ePulseA = ENG_AMP[p][eNext] * (0.45f + 0.55f * eLoad);
        ePulseI = 0;
        ePulseN = constrain((int)(ENG_FS / (fc * cyl) * 0.35f), 6, 28);
        if (popOn && eBangGap <= 0 && (eNoise() * 0.5f + 0.5f) < ENG_POP[p]) {   // occasional pops
          eBangN = ENG_FS * 15 / 1000;
          eBangGap = ENG_FS * (60 + (eRng % 110)) / 1000;
        }
        if (++eNext >= cyl) { eNext = 0; ePhase -= cyl; }
      }
    }
    float x = 0;
    if (ePulseI < ePulseN) { x = ePulseA * sinf(PI * ePulseI / ePulseN); }
    if (eBangGap > 0) eBangGap--;
    if (eBangN > 0) { x += eNoise() * 1.8f * eBangN / (ENG_FS * 0.015f); eBangN--; }   // pop: goes through the resonator (a deep "thump")
    if (ePulseI < 100000) ePulseI++;
    float b1 = eBiquad(eBq1, eS1, x), b2 = eBiquad(eBq2, eS2, x);
    float gate = (ePulseI < ePulseN * 3) ? 1.0f : 0.3f;
    y = 1.3f * b1 + 0.8f * b2 + 0.25f * x + eNoise() * nz * (0.3f + 0.7f * eLoad) * gate * 0.22f;
    y *= (0.8f + 0.4f * eLoad);
    y = tanhf(y * sat) / tsat;
    float o = y - eDcPrev + 0.995f * eDc;              // remove DC
    eDcPrev = y; eDc = o;
    int v = (int)(o * eMaster * 15000.0f);
    out[i] = (int16_t)constrain(v, -32000, 32000);
  }
}

static void engTask(void *) {
  int16_t buf[160];
  bool streaming = false;
  uint32_t lastCtl = millis();
  for (;;) {
    bool active = engSndOn && brConnected && !ttsBusy && screen != SCR_AI && !micRec;
    engActive = active;
    if (!active) {
      streaming = false; eRpm = 0; eMaster = 0;
      vTaskDelay(pdMS_TO_TICKS(40));
      continue;
    }
    if (!streaming) {
      ttsStop = false;
      brStreamBegin(BR_OUT_RATE);
      brLeadMs = 160;                                  // faster response
      streaming = true;
      lastCtl = millis();
    }
    uint32_t now = millis();
    float dt = (now - lastCtl) / 1000.0f;
    if (dt > 0.1f) dt = 0.1f;
    lastCtl = now;
    engControl(dt > 0 ? dt : 0.005f);
    engSynth(buf, 160);
    if (ttsStop && !ttsBusy) ttsStop = false;
    brStreamWrite(buf, 160);
    if (ttsBusy) streaming = false;                    // speech started: restart the stream afterwards
  }
}

void engStart() {
  if (engTaskUp) return;
  if (xTaskCreatePinnedToCore(engTask, "engsnd", 6144, nullptr, 1, nullptr, 0) == pdPASS) engTaskUp = true;
}

// ---------- ENGINE SOUND SCREEN ----------
void engDrawStatus() {
  tft.fillRect(120, 2, 116, 22, C_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(brConnected ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(brConnected ? "JBL CONNECTED" : "JBL: tap SPEAKER", 122, 8, 1);
  tft.setTextColor(obdLive ? rgb(0, 255, 120) : rgb(150, 170, 190), C_BLACK);
  tft.drawString(obdLive ? "OBD: REAL RPM" : "DEMO: hold REV", 122, 19, 1);
}

void engDrawButtons() {
  for (int i = 0; i < ENG_NP; i++) {
    int x = 8 + (i % 2) * 156, y = 32 + (i / 2) * 40;
    bool sel = (i == engProf);
    kbKey(x, y, 148, 34, ENG_NAME[i], sel ? rgb(70, 10, 10) : rgb(10, 24, 36), sel ? rgb(255, 60, 40) : rgb(0, 100, 150));
  }
  if (engSndOn) kbKey(8, 116, 100, 28, "SOUND ON", rgb(0, 70, 40), rgb(0, 255, 120));
  else          kbKey(8, 116, 100, 28, "SOUND OFF", rgb(30, 30, 36), rgb(100, 110, 120));
  kbKey(120, 116, 36, 28, "-", rgb(10, 24, 36), rgb(0, 110, 160));
  kbKey(206, 116, 36, 28, "+", rgb(10, 24, 36), rgb(0, 110, 160));
  tft.fillRect(158, 116, 46, 28, C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_WHITE, C_BLACK);
  tft.drawString(String(brVolGet()) + "%", 181, 130, 2);
}

void engDrawRev(bool held) {
  uint16_t bg = held ? rgb(90, 10, 10) : rgb(24, 8, 8), bd = held ? rgb(255, 60, 40) : rgb(120, 30, 20);
  tft.fillRoundRect(8, 150, 304, 56, 8, bg);
  tft.drawRoundRect(8, 150, 304, 56, 8, bd);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_WHITE, bg);
  tft.drawString(obdLive ? "LIVE: FOLLOWS YOUR ENGINE" : "HOLD TO REV", 160, 168, 2);
}

void engDrawRpm() {
  int w = (int)(constrain(engRealEq / (RPM_MAX * 1000.0f), 0.0f, 1.0f) * 284);
  tft.fillRect(18, 190, 284, 8, rgb(30, 10, 10));
  if (w > 0) tft.fillRect(18, 190, w, 8, w > 230 ? rgb(255, 30, 30) : w > 170 ? rgb(255, 190, 40) : rgb(0, 220, 120));
  tft.fillRect(250, 116, 64, 28, C_BLACK);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(rgb(255, 120, 80), C_BLACK);
  tft.drawString(String((int)engRealEq), 312, 124, 2);
  tft.setTextColor(rgb(120, 130, 140), C_BLACK);
  tft.drawString("RPM", 312, 138, 1);
}

void drawEngScreen() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("ENGINE SOUND", 8, 12, 2);
  kbKey(240, 2, 76, 22, "SPEAKER", rgb(10, 24, 36), rgb(0, 110, 160));
  glowLine(26);
  engDrawStatus();
  engDrawButtons();
  engDrawRev(false);
  engDrawRpm();
  drawNav();
}

void openEngine() {
  screen = SCR_ENG;
  drawEngScreen();
}

void engSave() { prefs.putInt("eProf", engProf); prefs.putBool("eOn", engSndOn); }

void engTap(int tx, int ty) {
  if (ty < 26 && tx >= 236) {                          // speaker selection
    spkPage();
    drawEngScreen();
    return;
  }
  if (ty >= 32 && ty < 112) {
    int col = tx < 160 ? 0 : 1, row = ty < 72 ? 0 : 1;
    engProf = row * 2 + col;
    engSave();
    engDrawButtons();
    return;
  }
  if (ty >= 116 && ty < 146) {
    if (tx < 110) { engSndOn = !engSndOn; if (engSndOn) engStart(); engSave(); }
    else if (tx >= 118 && tx < 158) brSetVol(brVolGet() - 10);
    else if (tx >= 204 && tx < 244) brSetVol(brVolGet() + 10);
    engDrawButtons();
    return;
  }
}

// loop: is REV held + refresh the screen
void engScreenTick(uint32_t now) {
  static uint32_t ms = 0, stMs = 0;
  static bool wasHeld = false;
  uint16_t x, y;
  bool t = tft.getTouch(&x, &y);
  bool held = t && y >= 150 && y < 206 && !obdLive;
  engRevHeld = held;
  if (held != wasHeld) { wasHeld = held; engDrawRev(held); }
  if (now - ms > 80) { ms = now; engDrawRpm(); }
  if (now - stMs > 1000) { stMs = now; engDrawStatus(); }
}

// ================== SETTINGS ==================
void cfgApplyBright() {
#if BL_PIN >= 0
  static bool init = false;
  if (!init) { ledcSetup(4, 5000, 8); ledcAttachPin(BL_PIN, 4); init = true; }
  ledcWrite(4, brightPct[cfgBright] * 255 / 100);
#endif
}

void cfgLoad() {
  cfgName  = prefs.getString("cName", "boss");
  cfgJokes = prefs.getBool("cJoke", true);
  cfgReact = prefs.getBool("cReact", true);
  cfgEvery = constrain(prefs.getInt("cEvery", 1), 0, 4);
  cfgSpd   = constrain(prefs.getInt("cSpd", 1), 0, 3);
  cfgRpm   = constrain(prefs.getInt("cRpm", 1), 0, 3);
  cfgDuck  = constrain(prefs.getInt("cDuck", 2), 0, 2);
  cfgBright = constrain(prefs.getInt("cBri", 4), 0, 4);
  engProf = constrain(prefs.getInt("eProf", 0), 0, ENG_NP - 1);
  engSndOn = prefs.getBool("eOn", false);
  if (engSndOn) engStart();
  String k = prefs.getString("pkey", "");
  if (k.length()) pollKeyRt = k;
  cfgApplyBright();
  Serial.printf("SETTINGS: driver=%s jokes=%d every %d min, reactions=%d, AI key %s\n", cfgName.c_str(), cfgJokes,
                everyMin[cfgEvery], cfgReact, aiHasKey() ? "SET" : "MISSING");
}

void cfgSave() {
  prefs.putString("cName", cfgName);
  prefs.putBool("cJoke", cfgJokes);
  prefs.putBool("cReact", cfgReact);
  prefs.putInt("cEvery", cfgEvery);
  prefs.putInt("cSpd", cfgSpd);
  prefs.putInt("cRpm", cfgRpm);
  prefs.putInt("cDuck", cfgDuck);
  prefs.putInt("cBri", cfgBright);
}

// ================== TOOTHLESS FM (JOKES) ==================
// During a joke the phone's music is turned down, the joke is read on the speaker, then the volume is restored.
enum JokeKind { JK_PERIODIC, JK_START, JK_SPEED, JK_RPM, JK_COLD, JK_BRAKE, JK_STOP, JK_NKIND };
volatile bool jokeSayReq = false;
String jokeSayText = "";
int jokeState = 0;                     // 0 idle, 1 AI is writing, 2 ready, 3 volume lowered, 4 waiting to be read, 5 being read, 6 finishing
uint32_t jokeT = 0, lastJokeMs = 0, jokeCool[JK_NKIND] = { 0 };
int jokeKind = 0, jokeDucked = 0;
bool jokeTestReq = false;
String jokeLastLine = "";
String jokeRecent[6];
volatile bool jkPrefetching = false, jkReady = false;
String jkReadyText = "";
int jkMode = 0;                        // 0: needed right now, 1: prepare the next joke in advance
volatile bool jkDone = false;
String jkSys, jkUser, jkOut;
uint32_t driveStartMs = 0;

bool jokeKeepSpk() { return cfgJokes || jokeState != 0 || engSndOn; }   // should the speaker stay connected

static const char *JK_PER[] = {
  "My bank account and I have a lot in common. We are both empty and we both cry at night.",
  "What's the difference between a car loan and your ex? The car loan still wants to hear from you every month.",
  "Riding alone again, {N}? Girl, guy, inflatable doll, Toothless FM does not judge.",
  "I asked my wallet for advice. It said nothing. Same as my dad.",
  "Scientists say laughing adds years to your life. Great. More years of this shit.",
  "Breaking news: local man reads the terms and conditions. He now legally belongs to a toaster company.",
  "Your horoscope, {N}: money is coming your way. Just kidding. Nothing is coming. Not even her.",
  "Life advice: if at first you don't succeed, lower your standards. It worked for everyone who ever dated you.",
  "They say money can't buy happiness. Yeah, but it can buy a car, and that's basically the same thing with airbags.",
  "My gym membership and my relationships have one thing in common. I pay for them and I never show up.",
  "What's the difference between a pizza and your opinion, {N}? I asked for the pizza.",
  "Why do they call it rush hour when nobody is moving? Fucking liars.",
  "I'm not saying you're ugly, {N}. I'm just saying the selfie camera files a complaint every time.",
  "Dating apps: where you swipe right on a model and end up meeting her uncle.",
};
static const char *JK_START_L[] = {
  "Good to see you, {N}. Engine's on, dignity's off. This is Toothless FM, let's ruin the day together.",
  "Welcome back, {N}. The car missed you. I didn't. Buckle up, it's Toothless FM.",
};
static const char *JK_SPEED_L[] = {
  "Whoa, {N}, over a hundred already? Your insurance company just felt a disturbance in the force. Ease off, hero, the afterlife has terrible parking.",
  "Speed is a drug, {N}, and you clearly skipped rehab. Slow down before a speed camera puts your face on its wall of fame.",
  "Look at you breaking the limit. Very impressive. You know what else goes fast? Hospital bills. Easy on the pedal, Schumacher.",
};
static const char *JK_RPM_L[] = {
  "Do you even have a license, {N}? That engine is screaming like it just saw your search history. Shift, for fuck's sake.",
  "Revving it that hard won't fix your life, {N}. It'll just buy your mechanic a new swimming pool.",
};
static const char *JK_COLD_L[] = {
  "Revving a cold engine, {N}? Bold. Stupid, but bold. Your pistons are filing a complaint as we speak.",
};
static const char *JK_BRAKE_L[] = {
  "Holy shit, {N}! Was that a cat or did your whole life just flash before your eyes? Mine did. It was mostly loading screens.",
  "Easy on the brakes, {N}! I'm an AI and I still almost shit myself.",
};
static const char *JK_STOP_L[] = {
  "We've been sitting here so long I've started aging, {N}. Somewhere a tortoise just overtook us and flipped us off.",
  "Traffic update: nothing is moving, nobody is happy, and {N} is reconsidering every decision that led to this moment.",
};

#define JK_N(a) (sizeof(a) / sizeof(a[0]))

static String jokeFallback(int k) {
  const char *const *L = JK_PER; int n = JK_N(JK_PER);
  if (k == JK_START) { L = JK_START_L; n = JK_N(JK_START_L); }
  if (k == JK_SPEED) { L = JK_SPEED_L; n = JK_N(JK_SPEED_L); }
  if (k == JK_RPM)   { L = JK_RPM_L;   n = JK_N(JK_RPM_L); }
  if (k == JK_COLD)  { L = JK_COLD_L;  n = JK_N(JK_COLD_L); }
  if (k == JK_BRAKE) { L = JK_BRAKE_L; n = JK_N(JK_BRAKE_L); }
  if (k == JK_STOP)  { L = JK_STOP_L;  n = JK_N(JK_STOP_L); }
  static int lastIdx[JK_NKIND] = { -1, -1, -1, -1, -1, -1, -1 };
  int idx = esp_random() % n;
  if (n > 1 && idx == lastIdx[k]) idx = (idx + 1 + esp_random() % (n - 1)) % n;
  lastIdx[k] = idx;
  String t = L[idx];
  t.replace("{N}", cfgName);
  return t;
}

#define JOKE_SYS "You are the DJ of 'Toothless FM', a fake radio station in the car of {N}, like a sarcastic GTA radio host. " \
  "You tell SHORT, simple, dark, savage jokes. One joke only: 1 to 3 short sentences, MAX 30 words. " \
  "Simple words, a clear setup and a punchline at the very end. No long stories, no rambling, no tongue twisters, " \
  "no intro, no sign-off, no explanation. Swearing is fine. Sexual innuendo is fine. " \
  "Never use slurs or jokes about race, religion or ethnicity, nothing about suicide, no real named people. " \
  "Brutal, offensive roasts of the driver himself are welcome: his looks, his love life, his money, his intelligence, his driving. " \
  "English only. No emojis, no quotes. Style examples (do NOT repeat them, write NEW ones like them): " \
  "'There is love without sex, there is sex without love, and then there is you, {N}, without both.' | " \
  "'Horror movies start like this: the phone rings. It is your mom. She says there is a problem with the computer.' | " \
  "'Someone saw a bug in a bed and called it a bed bug. Fine. But who the hell named cockroaches?' | " \
  "'In a bikini you show 90 percent of your body, and men are such gentlemen, they only look at the other 10.' | " \
  "'My bank account and I have something in common. We are both empty and we both cry at night.'"


// Random radio segments (so every joke has a different style)
static const char *JK_SEGS[] = {
  "Tell one short dark one-liner joke.",
  "Tell one short dark one-liner joke.",
  "Tell one short dark one-liner joke.",
  "Tell one short joke in the format 'What's the difference between X and Y?' with a savage punchline.",
  "Tell one short observational joke about something stupid in everyday life, like the bed bug and cockroach joke.",
  "Roast the driver's love life in one or two short sentences: alone again? a girl next to him? maybe a guy? Toothless FM does not judge.",
  "Roast the driver in one or two short sentences: his life choices, his bank account or his screen time.",
  "Insult the driver brutally in one or two short sentences, like a savage roast battle. Be mean and creative.",
  "Roast the driver's looks or intelligence in one or two short sentences. Savage, no mercy.",
  "Do a 2-sentence fake radio ad for an absurd, cynical product.",
  "Read a 2-sentence fake breaking news about something absurd.",
  "Tell one short joke about cars, traffic or other drivers.",
};

static const char *JK_TOPICS[] = {
  "dating apps", "exes", "landlords", "taxes", "the gym", "coffee", "Mondays", "being an adult", "group chats",
  "self-checkout machines", "influencers", "your boss", "the news", "crypto bros", "motivational quotes",
  "online shopping", "phone battery", "meal prep", "IKEA furniture", "university", "family dinners",
  "social media", "weddings", "therapy", "your mom's Facebook posts", "AI taking jobs", "winter", "rent prices",
  "fast food", "sleep", "birthdays", "LinkedIn", "job interviews", "neighbors", "airlines", "hangovers",
};

static void jokeBuild(int k) {
  jkSys = JOKE_SYS;
  jkSys.replace("{N}", cfgName);
  bool carBit = (k != JK_PERIODIC);
  String sit;
  switch (k) {
    case JK_START: sit = "The driver just started the engine. Welcome him on air and roast him a little."; break;
    case JK_SPEED: sit = "The driver just went over " + String(spdTh[cfgSpd]) + " km/h. Roast him for speeding and tell him to calm down."; break;
    case JK_RPM:   sit = "The engine is screaming at " + String((int)(liveRpm * 1000)) + " rpm. Ask if he even has a license and roast his driving."; break;
    case JK_COLD:  sit = "The driver is revving hard while the engine is still cold (coolant " + String((int)cCoolant) + " C). Roast him for it."; break;
    case JK_BRAKE: sit = "The driver just slammed the brakes hard. React like it scared the shit out of you."; break;
    case JK_STOP:  sit = "The car has been standing still for minutes, stuck in traffic or at a red light. Do a bored, cynical bit about waiting."; break;
    default: {
      int nCar = (int)JK_N(JK_SEGS) - 1;               // last segment = car segment
      int seg = (esp_random() % 20 == 0) ? nCar : (int)(esp_random() % nCar);   // car jokes are rare
      sit = JK_SEGS[seg];
      if (seg == nCar) carBit = true;
      else if (seg < 5 || seg == 9 || seg == 10) sit += String(" Possible topic (optional): ") + JK_TOPICS[esp_random() % JK_N(JK_TOPICS)] + ".";
      break;
    }
  }
  String ctx = " The driver's name is " + cfgName + ".";
  // time and car info only sometimes (so it does not keep saying the same things)
  struct tm ti;
  bool haveT = getLocalTime(&ti, 0);
  if (haveT && ti.tm_hour < 5 && (esp_random() % 3 == 0)) ctx += " It is the middle of the night.";
  if (carBit && obdLive) ctx += " Current speed " + String((int)liveSpeed) + " km/h.";
  ctx += " Do NOT mention the time of day";
  ctx += carBit ? "." : ", the car or driving.";
  jkUser = sit + ctx;
  bool any = false;
  for (int i = 0; i < 6; i++) if (jokeRecent[i].length()) {
    if (!any) { jkUser += " Do not repeat or resemble these earlier bits:"; any = true; }
    jkUser += " [" + jokeRecent[i] + "]";
  }
}

void ttsCacheClear();
bool ttsCacheFill(const String &raw);

void jokeRemember(const String &t) {
  for (int i = 5; i > 0; i--) jokeRecent[i] = jokeRecent[i - 1];
  jokeRecent[0] = t.substring(0, 60);
}

// Separate joke AI (OpenAI-compatible). Falls back to Pollinations if it fails.
static int veniceJoke(String &out) {
  int code = -1;
  PBuf b;
  if (!pbInit(b, 6000)) return -1;
  pbAdd(b, "{\"model\":\"" JOKE_MODEL "\",\"max_tokens\":700,\"temperature\":1.0" JOKE_EXTRA ","
           "\"messages\":[{\"role\":\"system\",\"content\":");
  pbJson(b, jkSys);
  pbAdd(b, "},{\"role\":\"user\",\"content\":");
  pbJson(b, jkUser);
  pbAdd(b, "}]}");
  WiFiClientSecure tls;
  tls.setInsecure();
  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(25000);
  http.useHTTP10(true);
  if (http.begin(tls, JOKE_API_URL)) {
    http.addHeader("Authorization", "Bearer " JOKE_API_KEY);
    http.addHeader("Content-Type", "application/json");
    code = http.POST((uint8_t *)b.p, b.n);
    String body = http.getString();
    if (code == 200) {
      int ch = body.indexOf("\"choices\"");
      if (ch < 0 || !jsonStr(body, ch, "\"content\"", out)) out = "";
    } else {
      Serial.printf("JOKE AI ERROR %d: %s\n", code, body.substring(0, 160).c_str());
    }
    http.end();
  }
  free(b.p);
  return code;
}

static void jokeTask(void *) {
  jokeNetBusy = true;
  int mode = jkMode;
  String out;
  int code = -1;
  if (strlen(JOKE_API_KEY) > 0) {
    code = veniceJoke(out);
    Serial.printf("JOKE AI (Groq): code %d\n", code);
  }
  if (out.length()) {
    // the separate AI wrote it, Pollinations is not needed
  } else if (aiHasKey()) {
    PBuf b;
    if (pbInit(b, 6000)) {
      pbAdd(b, "{\"model\":\"" AI_MODEL "\",\"messages\":[{\"role\":\"system\",\"content\":");
      pbJson(b, jkSys);
      pbAdd(b, "},{\"role\":\"user\",\"content\":");
      pbJson(b, jkUser);
      pbAdd(b, "}]}");
      WiFiClientSecure tls;
      tls.setInsecure();
      HTTPClient http;
      http.setConnectTimeout(10000);
      http.setTimeout(30000);
      http.useHTTP10(true);
      if (http.begin(tls, "https://gen.pollinations.ai/v1/chat/completions")) {
        http.addHeader("Authorization", String("Bearer ") + pollKeyRt);
        http.addHeader("Content-Type", "application/json");
        code = http.POST((uint8_t *)b.p, b.n);
        if (code == 200) {
          String body = http.getString();
          int ch = body.indexOf("\"choices\"");
          if (ch < 0 || !jsonStr(body, ch, "\"content\"", out)) out = "";
        }
        http.end();
      }
      free(b.p);
    }
  } else {
    if (aiLastReqMs && millis() - aiLastReqMs < AI_GAP_MS) vTaskDelay(pdMS_TO_TICKS(AI_GAP_MS - (millis() - aiLastReqMs)));
    WiFiClientSecure tls;
    tls.setInsecure();
    HTTPClient http;
    http.setConnectTimeout(10000);
    http.setTimeout(30000);
    http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
    http.useHTTP10(true);
    String url = String("https://") + AI_URL_BASE + urlEnc(jkUser) + "?model=openai&system=" + urlEnc(jkSys);
    if (http.begin(tls, url)) {
      code = http.GET();
      aiLastReqMs = millis();
      if (code == 200) out = http.getString();
      http.end();
    }
  }
  Serial.printf("JOKE AI: code %d, heap %u\n", code, (unsigned)ESP.getFreeHeap());
  // clean up: quotes, asterisks, line breaks
  out.replace("\n", " "); out.replace("\r", " "); out.replace("*", ""); out.replace("\"", "");
  out.trim();
  if (out.length() < 15 || out[0] == '{' || out.length() > 600) out = "";
  if (out.length() > 230) {                          // if it is too long: cut after the first sentences
    int cut = -1;
    for (int i = 60; i < 230 && i < (int)out.length(); i++) if (out[i] == '.' || out[i] == '?' || out[i] == '!') cut = i;
    out = cut > 0 ? out.substring(0, cut + 1) : out.substring(0, 230);
  }
  if (mode == 1) {                                   // next joke: text + audio ready in advance
    String t = out.length() ? out : jokeFallback(JK_PERIODIC);
    if (ttsCacheFill(t)) {
      jkReadyText = t;
      jkReady = true;
      jokeRemember(t);
      Serial.printf("JOKE READY (next): %s\n", t.c_str());
    } else Serial.println("JOKE: could not prepare the next joke, will retry later");
    jkPrefetching = false;
  } else {
    jkOut = out;
    jkDone = true;
  }
  jokeNetBusy = false;
  vTaskDelete(NULL);
}

// phone music volume: lower / restore (BLE media keys)
static void jokeDuck(bool down) {
  int n = down ? duckSteps[cfgDuck] : jokeDucked;
  if (n <= 0 || !bleConnected) { if (down) jokeDucked = 0; return; }
  for (int i = 0; i < n; i++) { sendMedia(down ? MK_VOLDN : MK_VOLUP); delay(30); }
  jokeDucked = down ? n : 0;
}

static void jokeStart(int k) {
  jokeKind = k;
  jokeCool[k] = millis();
  jokeT = millis();
  if (k == JK_PERIODIC && jkReady) {                 // a joke is ready: use it right away
    jkReady = false;
    jokeLastLine = jkReadyText;
    Serial.printf("JOKE (from cache): %s\n", jokeLastLine.c_str());
    jokeState = 2;
    return;
  }
  jokeBuild(k);
  jkDone = false;
  jkMode = 0;
  jokeState = 1;
  Serial.printf("JOKE STARTING (type %d)\n", k);
  if (WiFi.status() != WL_CONNECTED || jkPrefetching ||
      xTaskCreatePinnedToCore(jokeTask, "joke", 16384, nullptr, 1, nullptr, 0) != pdPASS) {
    jkOut = "";
    jkDone = true;
  }
}

// Prepare the next periodic joke in the background (text + audio)
static void jokePrefetch() {
  jokeBuild(JK_PERIODIC);
  jkMode = 1;
  jkPrefetching = true;
  if (xTaskCreatePinnedToCore(jokeTask, "jokeP", 16384, nullptr, 1, nullptr, 0) != pdPASS) jkPrefetching = false;
}

// Checks the state of the car: which event happened?
static int jokeEvent(uint32_t now) {
  static bool wasLive = false, spdArmed = true, stopFired = false;
  static uint32_t rpmSince = 0, stopSince = 0, histMs = 0;
  static float hist[5] = { 0 };
  int ev = -1;
  if (!obdLive) { wasLive = false; driveStartMs = 0; return -1; }
  float sp = liveSpeed, r = liveRpm * 1000.0f;

  static bool engOn = false;
  if (!wasLive) { wasLive = true; driveStartMs = now; }
  if (!engOn && r > 450) { engOn = true; ev = JK_START; }   // the engine started: greeting
  if (engOn && r < 100) engOn = false;

  // speed threshold (fires once when crossed, re-arms 10 km/h below)
  if (sp < spdTh[cfgSpd] - 10) spdArmed = true;
  if (spdArmed && sp >= spdTh[cfgSpd]) { spdArmed = false; if (ev < 0) ev = JK_SPEED; }

  // RPM: above the threshold for 0.6 s
  if (r >= rpmTh[cfgRpm] || (!isnan(cCoolant) && cCoolant < 55 && r > 3200)) {
    if (!rpmSince) rpmSince = now;
    if (now - rpmSince > 600 && ev < 0) ev = (!isnan(cCoolant) && cCoolant < 55) ? JK_COLD : JK_RPM;
  } else rpmSince = 0;

  // hard braking: a drop of more than 30 km/h within 2.5 s
  if (now - histMs >= 500) {
    histMs = now;
    for (int i = 4; i > 0; i--) hist[i] = hist[i - 1];
    hist[0] = sp;
    float mx = 0;
    for (int i = 1; i < 5; i++) mx = fmaxf(mx, hist[i]);
    if (mx - sp >= 30 && ev < 0) ev = JK_BRAKE;
  }

  // long wait: engine running, standing still for 2 minutes
  if (sp < 2 && r > 300) {
    if (!stopSince) stopSince = now;
    if (!stopFired && now - stopSince > 120000) { stopFired = true; if (ev < 0) ev = JK_STOP; }
  } else if (sp > 10) { stopSince = 0; stopFired = false; }
  return ev;
}

void jokeLoop(uint32_t now) {
  static int pendEv = -1;
  static uint32_t pendAt = 0;
  int e0 = jokeEvent(now);                       // always keep track of events
  if (e0 >= 0) { pendEv = e0; pendAt = now; }    // an event can wait 15 s (so it is not lost while busy)
  if (pendEv >= 0 && now - pendAt > 15000) pendEv = -1;
  int ev = pendEv;
  static uint32_t bootMs = 0;
  if (!bootMs) { bootMs = now; lastJokeMs = now; }

  switch (jokeState) {
    case 0: {
      bool busy = aiState == 1 || ttsBusy || screen == SCR_AI || phonePending ||
                  (screen == SCR_KEYB && kbMode == 1) || WiFi.status() != WL_CONNECTED;
      if (busy) return;
      if (jokeTestReq && !jkPrefetching) { jokeTestReq = false; jokeStart(JK_PERIODIC); return; }
      if (!cfgJokes) return;
      if (jkPrefetching) return;                                   // the next joke is being prepared (a few seconds)
      static uint32_t pfAt = 0;
      if (!jkReady && now - lastJokeMs > 3000 && (pfAt == 0 || now - pfAt > 30000)) { pfAt = now; jokePrefetch(); return; }
      if (now - lastJokeMs < 40000) return;      // at least 40 s between two jokes
      if (ev >= 0 && cfgReact) {
        uint32_t cd = (ev == JK_START) ? 1200000UL : (ev == JK_STOP) ? 300000UL : 150000UL;
        pendEv = -1;
        if (jokeCool[ev] == 0 || now - jokeCool[ev] > cd) { jokeStart(ev); return; }
      }
      if (now - lastJokeMs >= (uint32_t)everyMin[cfgEvery] * 60000UL) jokeStart(JK_PERIODIC);
      return;
    }
    case 1:                                      // the AI is writing
      if (!jkDone) { if (now - jokeT > 45000) { jkOut = ""; jkDone = true; } return; }
      jokeLastLine = jkOut.length() ? jkOut : jokeFallback(jokeKind);
      if (!jkOut.length()) Serial.println("JOKE: no reply from the AI, using a fallback joke");
      jokeRemember(jokeLastLine);
      Serial.printf("JOKE: %s\n", jokeLastLine.c_str());
      jokeState = 2;
      return;
    case 2:                                      // turn the music down
      jokeDuck(true);
      jokeT = now;
      jokeState = 3;
      return;
    case 3:
      if (now - jokeT < 400) return;
      jokeSayText = jokeLastLine;
      jokeSayReq = true;
      jokeT = now;
      jokeState = 4;
      return;
    case 4:                                      // wait for the speaker to connect / for the reading to start
      if (jokeTtsOn) { jokeState = 5; return; }
      if (now - jokeT > 25000) {
        Serial.println("JOKE: speaker not connected, joke cancelled");
        jokeSayReq = false;
        jokeDuck(false);
        lastJokeMs = now;
        jokeState = 0;
      }
      return;
    case 5:                                      // being read
      if (!jokeTtsOn) { jokeT = now; jokeState = 6; }
      return;
    case 6:                                      // let the bridge buffer finish, then restore the volume
      if (now - jokeT < 1800) return;
      jokeDuck(false);
      lastJokeMs = now;
      jokeState = 0;
      if (screen == SCR_SET) setDrawStatus();
      return;
  }
}

// ---------- SETTINGS SCREEN ----------
#define SET_Y0 30
#define SET_RH 22
#define SET_N  8

static String setVal(int i) {
  switch (i) {
    case 0: return cfgName;
    case 1: return cfgJokes ? "ON" : "OFF";
    case 2: return String(everyMin[cfgEvery]) + " MIN";
    case 3: return cfgReact ? "ON" : "OFF";
    case 4: return "> " + String(spdTh[cfgSpd]) + " KM/H";
    case 5: return "> " + String(rpmTh[cfgRpm]) + " RPM";
    case 6: return cfgDuck == 0 ? "NO CHANGE" : cfgDuck == 1 ? "LOWER" : "ALMOST OFF";
    case 7: return BL_PIN >= 0 ? String(brightPct[cfgBright]) + "%" : String("NEEDS WIRE");
  }
  return "";
}

static void setDrawRow(int i) {
  static const char *lb[SET_N] = { "DRIVER", "JOKES", "JOKE EVERY", "CAR REACTIONS", "SPEED JOKE", "RPM JOKE", "MUSIC IN JOKE", "BRIGHTNESS" };
  int y = SET_Y0 + i * SET_RH;
  tft.fillRect(0, y, 320, SET_RH, C_BLACK);
  tft.setTextDatum(ML_DATUM);
  bool dim = (i >= 2 && i <= 6 && !cfgJokes) || (i >= 4 && i <= 5 && !cfgReact) || (i == 7 && BL_PIN < 0);
  tft.setTextColor(dim ? rgb(60, 80, 95) : rgb(150, 200, 225), C_BLACK);
  tft.drawString(lb[i], 10, y + 10, 2);
  bool on = (i == 1 && cfgJokes) || (i == 3 && cfgReact);
  kbKey(184, y + 1, 130, SET_RH - 3, setVal(i).c_str(),
        on ? rgb(0, 70, 40) : rgb(10, 28, 44), on ? rgb(0, 255, 120) : dim ? rgb(20, 45, 60) : rgb(0, 110, 160));
}

void setDrawStatus() {
  tft.fillRect(92, 2, 140, 22, C_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(brConnected ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(brConnected ? "JBL OK" : "JBL --", 96, 8, 1);
  tft.setTextColor(aiHasKey() ? rgb(0, 255, 120) : rgb(255, 190, 40), C_BLACK);
  tft.drawString(aiHasKey() ? "AI KEY OK" : "AI KEY --", 96, 19, 1);
  const char *st = jokeState == 1 ? "WRITING" : jokeState >= 5 ? "ON AIR" : jokeState > 0 ? "WAIT JBL" :
                   jkPrefetching ? "PREPARING" : jkReady ? "JOKE READY" : "";
  tft.setTextColor(rgb(255, 120, 200), C_BLACK);
  tft.drawString(st, 160, 13, 1);
}

void drawSettings() {
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("SETTINGS", 8, 12, 2);
  kbKey(240, 2, 76, 22, "TEST JOKE", rgb(60, 10, 50), rgb(255, 80, 200));
  glowLine(26);
  for (int i = 0; i < SET_N; i++) setDrawRow(i);
  setDrawStatus();
  drawNav();
}

void openSettings() {
  screen = SCR_SET;
  drawSettings();
}

void setNameFromKeyboard() {
  String n = kbText;
  n.trim();
  if (n.length()) { cfgName = n; cfgSave(); }
  kbMode = 0;
  openSettings();
}

void setTap(int tx, int ty) {
  if (ty < 26 && tx >= 236) {                      // TEST JOKE
    jokeTestReq = true;
    kbKey(240, 2, 76, 22, "...", rgb(60, 10, 50), rgb(255, 80, 200));
    delay(150);
    kbKey(240, 2, 76, 22, "TEST JOKE", rgb(60, 10, 50), rgb(255, 80, 200));
    return;
  }
  if (ty < SET_Y0 || ty >= SET_Y0 + SET_N * SET_RH) return;
  int i = (ty - SET_Y0) / SET_RH;
  switch (i) {
    case 0:                                        // driver name: keyboard
      kbMode = 2; kbText = cfgName; kbShift = false; kbSym = false;
      screen = SCR_KEYB; drawKeyboard();
      return;
    case 1: cfgJokes = !cfgJokes; if (cfgJokes) lastJokeMs = millis(); break;
    case 2: cfgEvery = (cfgEvery + 1) % 5; lastJokeMs = millis(); break;
    case 3: cfgReact = !cfgReact; break;
    case 4: cfgSpd = (cfgSpd + 1) % 4; break;
    case 5: cfgRpm = (cfgRpm + 1) % 4; break;
    case 6: cfgDuck = (cfgDuck + 1) % 3; break;
    case 7: if (BL_PIN < 0) return; cfgBright = (cfgBright + 1) % 5; cfgApplyBright(); break;
  }
  cfgSave();
  for (int r = 0; r < SET_N; r++) setDrawRow(r);   // dimmed/bright rows may change
}

void setTick(uint32_t now) {
  static uint32_t ms = 0;
  if (now - ms < 700) return;
  ms = now;
  setDrawStatus();
}

// ================== HAND GESTURE SENSOR (PAJ7620) ==================
// The sensor works on every screen (except the keyboard). Move your hand 5-15 cm above it.
//   left / right           -> previous / next track
//   up / down              -> volume + / - (3 steps)
//   finger clockwise       -> volume + (2 steps)   counterclockwise -> volume - (2 steps)
//   push toward the sensor -> play / pause
//   wave                   -> Toothless tells a joke right away
RevEng_PAJ7620 gsSens = RevEng_PAJ7620();
volatile bool gsOk = false;
volatile int gsPending = -1;           // gesture found by the sensor task (handled in loop)
uint32_t gsToastUntil = 0;

// Start the sensor (only called from the sensor task)
static int gsSdaPin = GS_SDA, gsSclPin = GS_SCL;
static bool gsWireUp = false;

static void gsWireStart(int sda, int scl) {
  if (gsWireUp) { Wire.end(); gsWireUp = false; delay(5); }
  Wire.setPins(sda, scl);
  Wire.begin(sda, scl, GS_I2C_HZ);
  Wire.setTimeOut(40);
  gpio_pullup_en((gpio_num_t)sda);     // internal pull-ups are on too: helps if the module's resistor is weak/broken
  gpio_pullup_en((gpio_num_t)scl);
  gsWireUp = true;
  delay(20);
}

// Who is on the bus? (prints the addresses found, 0x73 = gesture sensor)
static bool gsScan(int sda, int scl) {
  bool has = false;
  int n = 0;
  Serial.printf("I2C SCAN (SDA %d, SCL %d): ", sda, scl);
  for (int r = 0; r < 3 && !has; r++) {          // only the sensor's address (0x73), 3 attempts
    Wire.beginTransmission(0x73);
    if (Wire.endTransmission() == 0) { Serial.print("0x73 "); n++; has = true; }
    else delay(20);
  }
  Serial.println(n ? "" : "no devices found");
  return has;
}

// Once at startup: check the line levels and scan for the sensor
static void gsDiagnose() {
  if (gsWireUp) { Wire.end(); gsWireUp = false; }
  pinMode(GS_SDA, INPUT); pinMode(GS_SCL, INPUT);
  delay(5);
  int a = digitalRead(GS_SDA), b = digitalRead(GS_SCL);
  pinMode(GS_SDA, INPUT_PULLUP); pinMode(GS_SCL, INPUT_PULLUP);
  delay(5);
  int a2 = digitalRead(GS_SDA), b2 = digitalRead(GS_SCL);
  Serial.printf("HAND SENSOR DIAGNOSIS: GPIO%d=%d(%d)  GPIO%d=%d(%d)  (in brackets: with internal pull-up)\n", GS_SDA, a, a2, GS_SCL, b, b2);
  if ((!a && a2) || (!b && b2)) Serial.println("  -> 0(1): pull-up resistor missing/broken on that line (floating). Trying the internal pull-up; best fix is a 4.7k resistor from that line to 3V3");
  if (!a2 || !b2) Serial.println("  -> 0(0): the line is shorted (GND / INT) or the wire is in the wrong place");
  gsWireStart(GS_SDA, GS_SCL);
  if (gsScan(GS_SDA, GS_SCL)) { gsSdaPin = GS_SDA; gsSclPin = GS_SCL; return; }
  // (the swapped-pin test was removed: it sent meaningless signals to the sensor and locked it up)
}

// If the bus hangs (the sensor holds SDA at 0), I2C stops working: 9 clock pulses + STOP fix it
static void gsBusClear() {
  if (gsWireUp) { Wire.end(); gsWireUp = false; }
  pinMode(gsSdaPin, INPUT_PULLUP);
  pinMode(gsSclPin, OUTPUT_OPEN_DRAIN);
  digitalWrite(gsSclPin, HIGH);
  delayMicroseconds(10);
  int clk = 0;
  for (; clk < 9 && digitalRead(gsSdaPin) == LOW; clk++) {
    digitalWrite(gsSclPin, LOW);  delayMicroseconds(10);
    digitalWrite(gsSclPin, HIGH); delayMicroseconds(10);
  }
  pinMode(gsSdaPin, OUTPUT_OPEN_DRAIN);                // STOP: SDA 0 -> 1 while SCL is 1
  digitalWrite(gsSdaPin, LOW);  delayMicroseconds(10);
  digitalWrite(gsSclPin, HIGH); delayMicroseconds(10);
  digitalWrite(gsSdaPin, HIGH); delayMicroseconds(10);
  pinMode(gsSdaPin, INPUT_PULLUP);
  pinMode(gsSclPin, INPUT_PULLUP);
  delayMicroseconds(20);
  Serial.printf("HAND SENSOR: bus cleared (%d pulses), SDA=%d SCL=%d (both should be 1)\n",
                clk, digitalRead(gsSdaPin), digitalRead(gsSclPin));
}

// The only sure fix for a locked-up sensor: power it off and on (if GS_PWR_PIN is set)
static void gsPowerCycle() {
  if (GS_PWR_PIN < 0) return;
  if (gsWireUp) { Wire.end(); gsWireUp = false; }
  pinMode(gsSdaPin, INPUT);                            // do not power the sensor through the data lines
  pinMode(gsSclPin, INPUT);
  digitalWrite(GS_PWR_PIN, LOW);
  delay(400);
  digitalWrite(GS_PWR_PIN, HIGH);
  delay(150);                                          // let the sensor start
  Serial.println("HAND SENSOR: power-cycled (unlocked)");
}

static bool gsBeginOnce() {
  static bool diagDone = false;
  if (!diagDone) { diagDone = true; gsDiagnose(); }
  else { gsBusClear(); gsWireStart(gsSdaPin, gsSclPin); }   // restart I2C from scratch on every retry
  if (GS_PWR_PIN >= 0 && digitalRead(gsSclPin) == LOW) {    // the sensor is holding SCL: power-cycle it
    gsPowerCycle();
    gsWireStart(gsSdaPin, gsSclPin);
  }
  for (int i = 0; i < 4; i++) {
    if (gsSens.begin(&Wire)) {
      gsSens.setGestureEntryTime(0);
      gsSens.setGestureExitTime(200);
      if (GS_FLIP_X) gsSens.invertXAxis();
      return true;
    }
    delay(100);
  }
  return false;
}

// The sensor is read in a separate task: the screen does not freeze even if I2C hangs
static void gsTask(void *) {
  int fails = 0, tries = 0;
  uint32_t hc = 0, lastGes = 0, gsLockUntil = 0;
  for (;;) {
    if (gsUsbPadOff()) {                              // WiFi/BT connected USB back to the pins: disconnect it
      static int padCnt = 0;
      if (++padCnt <= 5) Serial.println("HAND SENSOR: USB hardware had taken pins 19/20 back -> disconnected");
    }
    if (!gsOk) {
      gsOk = gsBeginOnce();
      tries++;
      if (tries == 1 || gsOk || tries % 6 == 0)
        Serial.printf("HAND SENSOR (PAJ7620): %s\n", gsOk ? "READY" :
                      "NOT FOUND - add a 2.2k-4.7k resistor between SCL and 3V3. Retrying every 5 s");
      if (!gsOk) { vTaskDelay(pdMS_TO_TICKS(5000)); continue; }
      fails = 0;
    }
    // health check: a real register read (the empty "are you there" message gave false alarms).
    // every 5 s, not right after a gesture; restarts after 4 failed reads in a row (~20 s).
    if (millis() - hc > 5000 && millis() - lastGes > 3000) {
      hc = millis();
      bool ok = false;
      int err = 0;
      for (int r = 0; r < 3 && !ok; r++) {
        Wire.beginTransmission(0x73);
        Wire.write(0x00);                            // chip ID register (reading it does not clear the gesture)
        err = Wire.endTransmission(true);          // normal STOP (the library reads this way too)
        if (err == 0) {
          delayMicroseconds(200);
          int got = Wire.requestFrom((uint8_t)0x73, (uint8_t)1);
          if (got == 1) { Wire.read(); ok = true; }
          else err = 100 + got;                      // 100: the address is fine but the read came back empty
        }
        if (!ok) delay(5);
      }
      if (!ok) {
        // error code: 2 = the sensor did not answer (cable/contact/power), 5 = the bus hung (timeout)
        Serial.printf("HAND SENSOR: health check failed (%d/4), I2C error %d\n", fails + 1, err);
        if (++fails >= 4) {
          Serial.println("HAND SENSOR: no answer for 20 s -> restarting");
          gsOk = false;
          continue;
        }
      } else fails = 0;
    }
    Gesture g = gsSens.readGesture();
    if (g != GES_NONE && g != GES_BACKWARD) {
      // Lock: the sensor ignores new gestures for a while after a command (so pulling your hand back does not send a second one)
      if ((int32_t)(millis() - gsLockUntil) >= 0 && gsPending < 0) {
        gsPending = (int)g;
        uint32_t lock = (g == GES_FORWARD || g == GES_WAVE) ? GS_LOCK_PLAY
                      : (g == GES_CLOCKWISE || g == GES_ANTICLOCKWISE) ? GS_LOCK_SPIN : GS_LOCK_SWIPE;
        gsLockUntil = millis() + lock;
      } else {
        Serial.printf("HAND SENSOR: locked, gesture ignored (%d)\n", (int)g);
      }
      lastGes = millis();
    }
    vTaskDelay(pdMS_TO_TICKS(40));
  }
}

void gsInit() {
  if (!GS_ENABLE) return;
  // GPIO19/20 = USB pins of the S3. The USB hardware holds these pins (D+ pull-up) -> I2C does not work.
  // Turn it off: the board can still be programmed through the separate USB-serial chip.
  gsUsbPadOff();
  xTaskCreatePinnedToCore(gsTask, "gsens", 4096, nullptr, 1, nullptr, 0);
}

// Short text at the top of the gauge screen
static void gsToast(const char *t) {
  if (screen != SCR_DASH) return;
  uiHeaderText(t, U_ICE);                              // briefly in the top title, premium font
  gsToastUntil = millis() + 1100;
}

// loop: apply the gesture found by the sensor task (screen updates happen here)
void gsTick(uint32_t now) {
  if (gsToastUntil && (int32_t)(now - gsToastUntil) > 0) {    // restore the text at the top
    gsToastUntil = 0;
    lastAlert[0] = 0x7f; lastAlert[1] = 0;
  }
  int gi = gsPending;
  if (gi < 0) return;
  gsPending = -1;
  if (screen == SCR_KEYB) return;
  Gesture g = (Gesture)gi;
  const char *name = "";
  switch (g) {
    case GES_LEFT:          gestEvt = 0; name = "<<  PREV"; break;
    case GES_RIGHT:         gestEvt = 2; name = "NEXT  >>"; break;
    case GES_UP:            gestEvt = 5; name = "VOL  +"; break;
    case GES_DOWN:          gestEvt = 3; name = "VOL  -"; break;
    case GES_CLOCKWISE:     gestReps = 2; gestEvt = 5; name = "VOL  + (spin)"; break;
    case GES_ANTICLOCKWISE: gestReps = 2; gestEvt = 3; name = "VOL  - (spin)"; break;
    case GES_FORWARD:       gestEvt = 1; name = "PLAY / PAUSE"; break;
    case GES_WAVE:
      jokeTestReq = true;
      name = "TOOTHLESS FM";
      break;
    default: return;                                 // pulling back etc.: left empty on purpose (it was triggered by accident when moving the hand away)
  }
  Serial.printf("HAND SENSOR: %s\n", name);
  gsToast(name);
}

// ================== QUESTIONS FROM THE PHONE (WiFi HTTP) ==================
// iPhone Shortcuts: "Dictate Text" -> "Get Contents of URL" (POST, form: q = text)
// Or open http://amg.local in the browser of any phone.
WebServer phoneSrv(80);
bool phoneSrvUp = false;
volatile bool phonePending = false;
String phoneQ = "";
uint32_t phoneDueMs = 0;

String phoneLinkText() {
  if (WiFi.status() != WL_CONNECTED) return "Phone: connect WiFi first (APPS > WiFi). Phone and screen must be on the same WiFi or hotspot.";
  return String("Phone: http://") + PHONE_HOST + ".local/ask  or  http://" + WiFi.localIP().toString() + "/ask   (POST form field: q)";
}

static void phoneRoot() {
  String ip = WiFi.localIP().toString();
  String h = F("<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
               "<title>AMG AI</title><style>body{font-family:-apple-system,sans-serif;background:#05101a;color:#dff;padding:20px}"
               "input{width:100%;font-size:20px;padding:12px;border-radius:10px;border:1px solid #0af;background:#0b2233;color:#fff}"
               "button{margin-top:12px;width:100%;font-size:20px;padding:12px;border-radius:10px;border:0;background:#0af;color:#002}"
               "p{color:#8ab}</style></head><body><h2>AMG AI</h2>"
               "<form action='/ask' method='post'><input name='q' placeholder='Type your question or tap the keyboard microphone' autofocus>");
  if (PHONE_TOKEN[0]) h += F("<input type='hidden' name='key' value='" PHONE_TOKEN "'>");
  h += F("<button>Ask</button></form><p>The answer appears on the car screen and speaker.</p><p>IP: ");
  h += ip;
  h += F("</p></body></html>");
  phoneSrv.send(200, "text/html; charset=utf-8", h);
}

static void phoneAsk() {
  if (PHONE_TOKEN[0] && phoneSrv.arg("key") != PHONE_TOKEN) {
    phoneSrv.send(403, "text/plain; charset=utf-8", "Wrong password (key)");
    return;
  }
  String q = phoneSrv.arg("q");
  if (!q.length()) q = phoneSrv.arg("plain");          // also accept a raw text POST
  q.trim();
  if (!q.length()) { phoneSrv.send(400, "text/plain; charset=utf-8", "Empty question"); return; }
  if (aiState == 1 || phonePending) {
    phoneSrv.send(409, "text/plain; charset=utf-8", "Busy, still thinking about the previous question.");
    return;
  }
  phoneQ = q.substring(0, 300);
  phonePending = true;
  Serial.printf("PHONE QUESTION: %s\n", phoneQ.c_str());
  bool wantsForm = phoneSrv.hasArg("q") && phoneSrv.method() == HTTP_POST && phoneSrv.header("User-Agent").indexOf("Mozilla") >= 0;
  if (wantsForm) {                                      // go back to the form if it came from a browser
    phoneSrv.sendHeader("Location", "/");
    phoneSrv.send(303);
  } else {
    phoneSrv.send(200, "text/plain; charset=utf-8", "OK, thinking. The answer will come from the speaker.");
  }
}

// Settings from the phone: driver name + AI key (the key is never shown on the page)
static void phoneSettings() {
  if (PHONE_TOKEN[0] && phoneSrv.method() == HTTP_POST && phoneSrv.arg("key") != PHONE_TOKEN) {
    phoneSrv.send(403, "text/plain; charset=utf-8", "Wrong password (key)");
    return;
  }
  String msg = "";
  if (phoneSrv.method() == HTTP_POST) {
    String n = phoneSrv.arg("name"); n.trim();
    String k = phoneSrv.arg("pkey"); k.trim();
    if (n.length()) { cfgName = n.substring(0, 20); }
    if (k.length()) { pollKeyRt = k; prefs.putString("pkey", k); }
    if (phoneSrv.hasArg("clearkey")) { pollKeyRt = POLL_KEY; prefs.putString("pkey", ""); }
    cfgSave();
    msg = "<p style='color:#0f8'>Saved.</p>";
    if (screen == SCR_SET) drawSettings();
  }
  String h = F("<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
               "<title>AMG Settings</title><style>body{font-family:-apple-system,sans-serif;background:#05101a;color:#dff;padding:20px}"
               "input{width:100%;font-size:18px;padding:10px;border-radius:10px;border:1px solid #0af;background:#0b2233;color:#fff;margin:6px 0 14px}"
               "button{width:100%;font-size:20px;padding:12px;border-radius:10px;border:0;background:#0af;color:#002}"
               "label{color:#8ab}</style></head><body><h2>AMG Settings</h2>");
  h += msg;
  h += F("<form method='post' action='/settings'><label>Driver name</label><input name='name' value='");
  h += cfgName;
  h += F("'><label>Pollinations AI key (");
  h += aiHasKey() ? F("saved, enter a new one to replace it") : F("MISSING");
  h += F(")</label><input name='pkey' type='password' placeholder='sk_...' autocomplete='off'>");
  if (PHONE_TOKEN[0]) h += F("<input type='hidden' name='key' value='" PHONE_TOKEN "'>");
  h += F("<button>Save</button></form><p><a style='color:#0af' href='/'>Question page</a></p></body></html>");
  phoneSrv.send(200, "text/html; charset=utf-8", h);
}

// Called from loop(): starts the server and handles incoming questions
void openAI();
void aiSetCam(bool on);
void aiStartRequest(const String &q, bool voice);

void phoneTick(uint32_t now) {
  if (!phoneSrvUp && WiFi.status() == WL_CONNECTED) {
    const char *hk[] = { "User-Agent" };
    phoneSrv.collectHeaders(hk, 1);
    phoneSrv.on("/", phoneRoot);
    phoneSrv.on("/ask", phoneAsk);
    phoneSrv.on("/settings", phoneSettings);
    phoneSrv.onNotFound([]() { phoneSrv.send(404, "text/plain", "AMG: use /ask"); });
    phoneSrv.begin();
    if (MDNS.begin(PHONE_HOST)) MDNS.addService("http", "tcp", 80);
    phoneSrvUp = true;
    configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.google.com");   // clock (for the jokes)
    Serial.printf("PHONE ADDRESS: http://%s.local/ask  or  http://%s/ask\n",
                  PHONE_HOST, WiFi.localIP().toString().c_str());
  }
  if (phoneSrvUp) phoneSrv.handleClient();

  if (!phonePending) return;
  if (phoneDueMs == 0) {
    // switch to the AI screen and turn the camera on (wait 1.5 s for the exposure to settle)
    if (screen == SCR_KEYB) kbMode = 0;
    if (screen != SCR_AI) openAI();
    if (PHONE_AUTO_CAM && !camMode) {
      aiSetCam(true);
      phoneDueMs = now + (camMode ? 1500 : 1);
      return;
    }
    phoneDueMs = now;
  }
  if ((int32_t)(now - phoneDueMs) < 0) return;
  phonePending = false;
  phoneDueMs = 0;
  aiStartRequest(phoneQ, false);
}

void openAI() {
  screen = SCR_AI;
  spritesCreate();
  if (!aiGreeted) {
    aiGreeted = true;
    aiReply = "Hi! I am Toothless, your AMG copilot. Ask from your phone, tap ASK to type, CAM to show me.";
    ttsRaw = aiReply;
    aiState = 0;
    aiWrap();
    aiPage = 0;
    aiSpeaking = true;
  }
  aiWrap();
  aiPageMs = millis();
  if (aiSpeaking) aiSpeakMs = aiPageMs;
  drawAIScreen();
}

// Send a question (typed or spoken). In camera mode the current frame is sent too.
void aiStartRequest(const String &q, bool voice) {
  screen = SCR_AI;

  if (WiFi.status() != WL_CONNECTED) {
    aiReply = "No internet. Open APPS, then WiFi, and connect first.";
    ttsRaw = aiReply;
    aiState = 0;
    drawAIScreen();
    aiReplyReady(true);
    aiHeader(false);
    return;
  }

  if ((voice || camMode) && !aiHasKey()) {
    aiReply = "Camera and microphone need a free Pollinations key. Get one at enter.pollinations.ai and put it in POLL_KEY.";
    ttsRaw = aiReply;
    aiState = 0;
    drawAIScreen();
    aiReplyReady(true);
    aiHeader(false);
    return;
  }

  aiVoiceReq = voice;
  aiHeard = voice ? String("") : asciiFy(q).substring(0, 80);   // "You: ..." on screen
  aiQRaw = q;
  aiQuestion = voice ? String("") : asciiFy(q);
  aiImgLen = 0;
  if (camMode) camSnapshot();

  aiReply = "";
  aiNLines = 0; aiNPages = 0; aiPage = 0;
  aiSpeaking = false;
  aiDots = 0;
  aiState = 1;
  drawAIScreen();

  BaseType_t ok = xTaskCreatePinnedToCore(aiTask, "aiTask", 16384, nullptr, 1, &aiTaskH, 0);
  if (ok != pdPASS) {
    aiReply = "Could not start the request (low memory).";
    ttsRaw = aiReply;
    aiState = 3;
  }
}

// Called when OK is pressed on the keyboard
void aiAskFromKeyboard() {
  String q = kbText;
  q.trim();
  kbMode = 0;
  screen = SCR_AI;
  if (q.length() == 0) { openAI(); return; }
  aiStartRequest(q, false);
}

void aiNextPage() {
  if (aiPage < aiNPages - 1) {
    aiPage++;
    aiPageMs = millis();
    aiDrawText();
    aiHeader(false);
  }
}

void aiPrevPage() {
  if (aiPage > 0) {
    aiPage--;
    aiPageMs = millis();
    aiDrawText();
    aiHeader(false);
  }
}

void aiTap(int tx, int ty) {
  if (ty < 26 && tx >= 252) {                          // CAM / FACE
    if (micRec || aiState == 1) return;
    aiSetCam(!camMode);
    return;
  }
  if (ty >= 188 && ty < 212) {
    if (tx >= 118 && tx < 168) {                       // ASK (keyboard)
      if (aiState == 1 || micRec) return;
      kbMode = 1;
      kbText = "";
      kbShift = false;
      kbSym = false;
      selSsid = "";
      screen = SCR_KEYB;
      drawKeyboard();
    } else if (tx >= 168 && tx < 220) {                // PHONE (or MIC / STOP)
      if (!MIC_ENABLE) {
        if (aiState == 1) return;
        aiReply = phoneLinkText();
        ttsRaw = "";
        aiReplyReady(false);
        aiHeader(false);
        return;
      }
      if (micRec) { micStopReq = true; return; }
      if (aiState == 1) return;
      if (!micStart()) {
        aiReply = "Microphone error. Check wiring (SCK, WS, SD, L/R to GND, VDD 3.3V).";
        ttsRaw = "Microphone error.";
        aiReplyReady(false);
        aiHeader(false);
        return;
      }
      aiDrawText();
      aiHeader(false);
    } else if (tx >= 220 && tx < 264) {                // PREV
      if (aiState == 1 || micRec) return;
      aiPrevPage();
    } else if (tx >= 264) {                            // NEXT / AGAIN
      if (aiNPages == 0 || aiState == 1 || micRec) return;
      if (aiPage >= aiNPages - 1) {
        aiPage = 0;
        aiSpeaking = true;
        aiPageMs = millis();
        aiSpeakMs = aiPageMs;
        aiDrawText();
        aiHeader(false);
      } else {
        aiNextPage();
      }
    }
    return;
  }
  if (ty >= 30 && ty < 188 && tx >= aiTX() && !micRec) aiNextPage();   // tap the text = next page
}

// While the AI screen is open: animation / camera, recording, catching the reply
void aiTick(uint32_t now) {
  if (now - aiFrameMs < 45) return;
  aiFrameMs = now;

  // has the reply arrived?
  if (aiState == 2 || aiState == 3) {
    bool ok = (aiState == 2);
    aiState = 0;
    if (ok) aiHistPush(aiQuestion, aiReply);
    aiReplyReady(true);
  }

  // has the recording finished? (STOP or 6 s elapsed)
  if (micDone) {
    micDone = false;
    if (micLen < MIC_RATE / 3) {                        // shorter than 0.3 s
      aiReply = "Too short. Hold on a bit longer and speak after tapping MIC.";
      ttsRaw = aiReply;
      aiReplyReady(false);
    } else {
      Serial.printf("Recording finished: %.1f s\n", micLen / (float)MIC_RATE);
      aiStartRequest("", true);
    }
  }

  if (micRec && now - micUiMs > 150) {
    micUiMs = now;
    aiDrawMic();
  }

  if (aiState == 1 && now - aiDotMs > 400) {
    aiDotMs = now;
    aiDots = (aiDots + 1) % 4;
    aiDrawText();
  }

  if (aiSpeaking && aiState == 0 && aiNPages > 0) {
    int32_t total = 1800 + (int32_t)aiReply.length() * 65;
    if ((int32_t)(now - aiSpeakMs) > total) aiSpeaking = false;
  }

  float tgt = 0;
  if (aiSpeaking && aiState == 0) {
    tgt = 0.25f + 0.75f * fabsf(sinf(now * 0.0115f)) * (0.55f + 0.45f * fabsf(sinf(now * 0.0043f)));
  }
  aiMouth += (tgt - aiMouth) * 0.5f;

  if (camMode) camPreview(now);
  else if (spritesUp) drawToothless(now);
  aiHeader(false);
}

// ================== APPS SCREEN ==================
// To add a new app: add {"Name", function} to the apps[] list
AppDef apps[] = {
  { "Weather", openWeather },
  { "WiFi",    openWifi },
  { "Music",   openMusic },
  { "Car",     openCar },
  { "AI",      openAI },
  { "Settings", openSettings },
  { "Engine",  openEngine },
};
const int NAPPS = sizeof(apps) / sizeof(apps[0]);

int slotX(int i) { return 19 + (i % 4) * 74; }
int slotY(int i) { return (i / 4 == 0) ? 40 : 128; }

void drawCarIcon(int cx, int cy) {          // sports car from the side
  uint16_t c = C_WHITE, dark = rgb(14, 44, 86);
  tft.fillRoundRect(cx - 22, cy - 2, 44, 12, 4, c);                       // body
  tft.fillTriangle(cx - 13, cy - 2, cx - 7, cy - 11, cx + 7, cy - 11, c); // cabin
  tft.fillTriangle(cx - 13, cy - 2, cx + 7, cy - 11, cx + 15, cy - 2, c);
  tft.fillTriangle(cx - 9, cy - 3, cx - 5, cy - 9, cx - 1, cy - 9, dark); // windows
  tft.fillTriangle(cx - 9, cy - 3, cx - 1, cy - 9, cx - 1, cy - 3, dark);
  tft.fillTriangle(cx + 1, cy - 3, cx + 1, cy - 9, cx + 6, cy - 9, dark);
  tft.fillTriangle(cx + 1, cy - 3, cx + 6, cy - 9, cx + 11, cy - 3, dark);
  for (int sd = -1; sd <= 1; sd += 2) {                                   // wheels
    tft.fillCircle(cx + sd * 12, cy + 10, 5, dark);
    tft.drawCircle(cx + sd * 12, cy + 10, 5, c);
    tft.drawCircle(cx + sd * 12, cy + 10, 4, c);
  }
}

void drawMusicIcon(int cx, int cy) {
  uint16_t c = C_WHITE;
  tft.fillCircle(cx - 7, cy + 11, 6, c);
  tft.fillCircle(cx + 9, cy + 7, 6, c);
  tft.fillRect(cx - 3, cy - 13, 3, 25, c);
  tft.fillRect(cx + 13, cy - 17, 3, 25, c);
  tft.fillTriangle(cx - 3, cy - 13, cx + 16, cy - 17, cx + 16, cy - 10, c);
  tft.fillTriangle(cx - 3, cy - 13, cx + 16, cy - 10, cx - 3, cy - 7, c);
}

void drawAIIcon(int cx, int cy) {           // Toothless eyes
  tft.fillRoundRect(cx - 22, cy - 16, 44, 32, 12, rgb(8, 10, 18));
  tft.drawRoundRect(cx - 22, cy - 16, 44, 32, 12, rgb(90, 150, 220));
  for (int sd = -1; sd <= 1; sd += 2) {
    int ex = cx + sd * 10;
    tft.fillEllipse(ex, cy - 2, 7, 9, rgb(110, 235, 70));
    tft.fillEllipse(ex, cy - 2, 2, 8, rgb(4, 10, 4));
    tft.fillCircle(ex - 2, cy - 5, 1, C_WHITE);
  }
  tft.drawFastHLine(cx - 8, cy + 11, 16, rgb(70, 90, 130));
}

void drawGearIcon(int cx, int cy) {           // settings: gear
  for (int k = 0; k < 8; k++) {
    float a = k * PI / 4;
    int x = cx + (int)(15 * cosf(a)), y = cy + (int)(15 * sinf(a));
    tft.fillCircle(x, y, 4, C_WHITE);
  }
  tft.fillCircle(cx, cy, 13, C_WHITE);
  tft.fillCircle(cx, cy, 6, rgb(14, 50, 110));
}

void drawPistonIcon(int cx, int cy) {         // engine sound: piston + spark
  tft.fillRoundRect(cx - 12, cy - 16, 24, 16, 3, C_WHITE);
  tft.drawFastHLine(cx - 12, cy - 11, 24, rgb(14, 50, 110));
  tft.drawFastHLine(cx - 12, cy - 7, 24, rgb(14, 50, 110));
  tft.fillRect(cx - 3, cy, 6, 14, C_WHITE);
  tft.fillCircle(cx, cy + 15, 5, C_WHITE);
  tft.fillTriangle(cx - 4, cy - 26, cx + 4, cy - 26, cx, cy - 18, rgb(255, 160, 40));
}


// ================== APPS SCREEN (premium) ==================
#define TILE_TOP rgb(40, 41, 47)
#define TILE_BOT rgb(15, 15, 18)

// glass-like tile: darkens from top to bottom, soft corners, thin gold edge
void uiTile(int x, int y, int w, int h, int r) {
  for (int i = 0; i < h; i++) {
    int inset = 0;
    if (i < r) { float d = r - i - 0.5f; inset = r - (int)sqrtf(fmaxf(0, r * r - d * d)); }
    else if (i >= h - r) { float d = i - (h - r) + 0.5f; inset = r - (int)sqrtf(fmaxf(0, r * r - d * d)); }
    tft.drawFastHLine(x + inset, y + i, w - 2 * inset, mix(40, 41, 47, 15, 15, 18, i / (float)h));
  }
  tft.drawSmoothRoundRect(x, y, r, r - 1, w, h, rgb(120, 100, 64), C_BLACK);
  tft.drawFastHLine(x + r, y + 1, w - 2 * r, rgb(78, 80, 88));    // top highlight
}

// ---- icons: single color, thin, smooth lines ----
void uiIconWeather(int cx, int cy) {
  uint16_t sun = U_GOLD, bg = rgb(30, 31, 36);
  tft.fillSmoothCircle(cx - 6, cy - 6, 7, sun, bg);
  for (int k = 0; k < 8; k++) {
    float a = k * PI / 4.0f;
    tft.drawWideLine(cx - 6 + cosf(a) * 10, cy - 6 + sinf(a) * 10, cx - 6 + cosf(a) * 13, cy - 6 + sinf(a) * 13, 1.6f, sun, bg);
  }
  uint16_t cl = U_PLAT, cbg = rgb(26, 27, 32);
  tft.fillSmoothCircle(cx + 1, cy + 6, 7, cl, cbg);
  tft.fillSmoothCircle(cx + 9, cy + 3, 8, cl, cbg);
  tft.fillSmoothCircle(cx + 16, cy + 8, 5, cl, cbg);
  tft.fillSmoothRoundRect(cx - 5, cy + 6, 26, 8, 4, cl, cbg);
}

void uiIconWifi(int cx, int cy) {
  uint16_t c = U_GOLD, bg = rgb(28, 29, 34);
  int by = cy + 11;
  tft.drawSmoothArc(cx, by, 24, 21, 135, 225, c, bg, true);
  tft.drawSmoothArc(cx, by, 17, 14, 135, 225, c, bg, true);
  tft.drawSmoothArc(cx, by, 10, 7, 135, 225, c, bg, true);
  tft.fillSmoothCircle(cx, by, 3, U_PLAT, bg);
}

void uiIconMusic(int cx, int cy) {
  uint16_t c = U_GOLD, bg = rgb(28, 29, 34);
  tft.fillSmoothCircle(cx - 9, cy + 10, 5, c, bg);
  tft.fillSmoothCircle(cx + 9, cy + 6, 5, c, bg);
  tft.drawWideLine(cx - 5, cy + 10, cx - 5, cy - 12, 2.2f, c, bg);
  tft.drawWideLine(cx + 13, cy + 6, cx + 13, cy - 16, 2.2f, c, bg);
  tft.drawWedgeLine(cx - 5, cy - 11, cx + 13, cy - 15, 3.5f, 3.5f, c, bg);
}

void uiIconCar(int cx, int cy) {
  uint16_t c = U_PLAT, bg = rgb(28, 29, 34);
  float p[][2] = { {-22, 6}, {-22, 0}, {-17, -2}, {-9, -10}, {6, -10}, {14, -2}, {21, 0}, {22, 6} };
  for (int i = 0; i < 7; i++)
    tft.drawWideLine(cx + p[i][0], cy + p[i][1], cx + p[i + 1][0], cy + p[i + 1][1], 1.8f, c, bg);
  tft.drawWideLine(cx - 22, cy + 6, cx + 22, cy + 6, 1.8f, c, bg);
  tft.drawWideLine(cx - 2, cy - 9, cx - 2, cy - 2, 1.4f, c, bg);
  for (int sd = -1; sd <= 1; sd += 2) {
    tft.fillSmoothCircle(cx + sd * 12, cy + 7, 5, rgb(22, 22, 26), bg);
    tft.drawSmoothCircle(cx + sd * 12, cy + 7, 5, U_GOLD, bg);
    tft.fillSmoothCircle(cx + sd * 12, cy + 7, 1, U_GOLD, rgb(22, 22, 26));
  }
}

void uiIconAI(int cx, int cy) {                // Toothless eyes
  tft.fillSmoothRoundRect(cx - 21, cy - 14, 42, 28, 12, rgb(6, 8, 12), rgb(28, 29, 34));
  for (int sd = -1; sd <= 1; sd += 2) {
    int ex = cx + sd * 10;
    tft.fillEllipse(ex, cy - 1, 6, 8, rgb(120, 236, 80));
    tft.fillEllipse(ex, cy - 1, 1, 7, rgb(4, 10, 4));
    tft.fillCircle(ex - 2, cy - 4, 1, C_WHITE);
  }
}

void uiIconGear(int cx, int cy) {
  uint16_t c = U_GOLD, bg = rgb(28, 29, 34);
  for (int k = 0; k < 8; k++) {                        // trapezoid teeth
    float a = k * PI / 4.0f, w0 = 0.30f, w1 = 0.20f;
    float x0 = cx + cosf(a - w0) * 12, y0 = cy + sinf(a - w0) * 12;
    float x1 = cx + cosf(a + w0) * 12, y1 = cy + sinf(a + w0) * 12;
    float x2 = cx + cosf(a + w1) * 17, y2 = cy + sinf(a + w1) * 17;
    float x3 = cx + cosf(a - w1) * 17, y3 = cy + sinf(a - w1) * 17;
    tft.fillTriangle(x0, y0, x1, y1, x2, y2, c);
    tft.fillTriangle(x0, y0, x2, y2, x3, y3, c);
    tft.drawWideLine(x3, y3, x2, y2, 1.0f, c, bg);
  }
  tft.fillSmoothCircle(cx, cy, 13, c, bg);
  tft.fillSmoothCircle(cx, cy, 5, rgb(28, 29, 34), c);
}

void uiIconEngine(int cx, int cy) {                   // piston + sound waves
  uint16_t c = U_PLAT, bg = rgb(28, 29, 34);
  int px = cx - 7;
  tft.fillSmoothRoundRect(px - 9, cy - 16, 18, 13, 3, c, bg);
  tft.drawFastHLine(px - 8, cy - 12, 16, rgb(40, 41, 47));
  tft.drawFastHLine(px - 8, cy - 9, 16, rgb(40, 41, 47));
  tft.drawWideLine(px, cy - 3, px, cy + 9, 3.0f, c, bg);
  tft.drawSmoothCircle(px, cy + 13, 5, U_GOLD, bg);
  tft.fillSmoothCircle(px, cy + 13, 2, U_GOLD, bg);
  tft.drawSmoothArc(cx + 4, cy - 2, 10, 8, 220, 320, U_GOLD, bg, true);
  tft.drawSmoothArc(cx + 4, cy - 2, 16, 14, 220, 320, U_GOLD, bg, true);
}

void drawAppsScreen() {
  tft.fillScreen(C_BLACK);
  uiHeaderText("MENU", U_GOLD);
  uiHair(24, 12, 308);
  lastClockMin = -2;
  lastNetShown = -1;
  drawNetStatus(true);

  for (int i = 0; i < 8; i++) {
    int x = slotX(i), y = slotY(i);
    if (i < NAPPS) {
      uiTile(x, y, 60, 60, 14);
      int cx = x + 30, cy = y + 30;
      if (i == 0) uiIconWeather(cx - 4, cy);
      if (i == 1) uiIconWifi(cx, cy - 2);
      if (i == 2) uiIconMusic(cx - 2, cy);
      if (i == 3) uiIconCar(cx, cy + 1);
      if (i == 4) uiIconAI(cx, cy);
      if (i == 5) uiIconGear(cx, cy);
      if (i == 6) uiIconEngine(cx, cy + 2);
      uiFont(tft, UI_F_SMALL);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(U_PLAT, C_BLACK, true);
      char nm[16];
      int k = 0;
      for (const char *p = apps[i].name; *p && k < 15; p++) nm[k++] = toupper(*p);
      nm[k] = 0;
      tft.drawString(nm, x + 30, y + 72, FN_SMALL);
      uiFontOff(tft);
    } else {
      tft.drawSmoothRoundRect(x, y, 14, 13, 60, 60, rgb(30, 31, 36), C_BLACK);
      tft.drawWideLine(x + 25, y + 30, x + 35, y + 30, 1.2f, rgb(44, 46, 52), C_BLACK);
      tft.drawWideLine(x + 30, y + 25, x + 30, y + 35, 1.2f, rgb(44, 46, 52), C_BLACK);
    }
  }
  drawNav();
}

// ================== SCREEN CHANGES + TOUCH ==================
void enterDash() {
  screen = SCR_DASH;
  spritesCreate();
  drawStatic();
  lastLit = -1;
  lastGearShown = -1;
  lastBlink = false;
}

void openApps() {
  screen = SCR_APPS;
  drawAppsScreen();
}

void goBack() {
  if (screen == SCR_WEATHER || screen == SCR_WIFI || screen == SCR_MUSIC || screen == SCR_CAR || screen == SCR_AI || screen == SCR_BT || screen == SCR_SET || screen == SCR_ENG) openApps();
  else if (screen == SCR_APPS) enterDash();
}

void navTap(int tx) {
  if (tx < 135) goBack();
  else if (tx < 185) enterDash();
}

void onTap(int tx, int ty) {
  if (screen == SCR_KEYB) { kbTap(tx, ty); return; }

  if (screen == SCR_DASH) {
    if (tx >= 212 && ty >= 204) { openApps(); return; }      // large touch area
    if (ty < 26 && tx > 60 && tx < 252 && lastAlert[0]) {    // tap the warning = fault codes
      carPage = 2;
      openCar();
    }
    return;
  }
  if (ty >= 212) { navTap(tx); return; }

  if (screen == SCR_APPS) {
    for (int i = 0; i < NAPPS; i++) {
      int x = slotX(i), y = slotY(i);
      if (tx >= x - 4 && tx <= x + 64 && ty >= y - 4 && ty <= y + 82) {
        apps[i].open();
        return;
      }
    }
    return;
  }

  if (screen == SCR_WEATHER) {
    // tap the top right corner (LIVE/REFRESH) = refresh
    if (ty < 30 && tx > 240) {
      forceW = true;
      openWeather();
    }
    return;
  }

  if (screen == SCR_WIFI) {
    if (ty < 26 && tx >= 188 && tx < 248) { openBt(); return; }   // BT page
    if (ty < 26 && tx >= 250) { openWifi(); return; }     // SCAN
    if (ty >= 32) {
      int idx = (ty - 32) / 26;
      if (idx >= 0 && idx < nNets) startKeyboard(idx);
    }
    return;
  }

  if (screen == SCR_MUSIC) {
    musicTap(tx, ty);
    return;
  }

  if (screen == SCR_SET) {
    setTap(tx, ty);
    return;
  }

  if (screen == SCR_ENG) {
    engTap(tx, ty);
    return;
  }

  if (screen == SCR_CAR) {
    carTap(tx, ty);
    return;
  }

  if (screen == SCR_BT) {
    btTap(tx, ty);
    return;
  }

  if (screen == SCR_AI) {
    aiTap(tx, ty);
    return;
  }
}

bool wasTouched = false;
uint32_t lastTouchMs = 0;

void handleTouch(uint32_t now) {
  uint16_t tx = 0, ty = 0;
  bool t = tft.getTouch(&tx, &ty);
  if (t && !wasTouched && now - lastTouchMs > 120) {
    lastTouchMs = now;
    onTap(tx, ty);
  }
  if (screen == SCR_MUSIC) musicHold(t, tx, ty, now);   // hold a VOL key = repeat
  wasTouched = t;
}

// ================== SETUP / LOOP ==================
// If the board reset by itself, show the reason on screen
void showResetReason() {
  esp_reset_reason_t r = esp_reset_reason();
  const char *rs[] = { "UNKNOWN", "POWERON", "EXT", "SW", "PANIC (CODE CRASHED)", "INT_WDT", "TASK_WDT",
                       "WDT", "DEEPSLEEP", "BROWNOUT (NOT ENOUGH POWER)", "SDIO" };
  Serial.printf("\n=== RESET REASON: %s (%d) ===\n", (r >= 0 && r <= 10) ? rs[r] : "?", (int)r);
  const char *why = nullptr;
  if (r == ESP_RST_BROWNOUT) why = "BROWNOUT (weak power)";
  else if (r == ESP_RST_PANIC) why = "CRASH (software/memory)";
  else if (r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) why = "WATCHDOG (frozen)";
  if (!why) return;
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_RED, C_BLACK);
  tft.drawString("LAST RESET:", 160, 95, 4);
  tft.setTextColor(C_WHITE, C_BLACK);
  tft.drawString(why, 160, 135, 2);
  delay(5000);
}

// When the engine and gauges are done: Mercedes logo + Toothless, then the road + car screen
void brandSequence() {
  brandPending = false;
  intro();                 // the Mercedes logo fades in
  stormIntro();            // Toothless flies over the logo, the logo fades out
  introDone = true;
  enterDash();             // redraws the gauge frame
  if (!KEEP_ENGINE) {      // center area: road + car instead of the engine (with a wipe effect)
    viewEngine = false;
    reveal = 0.0f;
  }
  lastMs = millis();
}

// ================== PIN CONFLICT CHECK ==================
// If the camera, microphone, bridge and screen share a GPIO, a warning is shown at startup.
// Is this pin used by the screen / camera / bridge?
bool pinTaken(int p) {
  int used[] = {
    0, 43, 44, BR_TX, BR_RX,                                    // boot, USB serial, bridge
    CAM_PWDN, CAM_RESET, CAM_XCLK, CAM_SIOD, CAM_SIOC, CAM_Y9, CAM_Y8, CAM_Y7, CAM_Y6,
    CAM_Y5, CAM_Y4, CAM_Y3, CAM_Y2, CAM_VSYNC, CAM_HREF, CAM_PCLK,
#ifdef TFT_MOSI
    TFT_MOSI,
#endif
#ifdef TFT_MISO
    TFT_MISO,
#endif
#ifdef TFT_SCLK
    TFT_SCLK,
#endif
#ifdef TFT_CS
    TFT_CS,
#endif
#ifdef TFT_DC
    TFT_DC,
#endif
#ifdef TFT_RST
    TFT_RST,
#endif
#ifdef TOUCH_CS
    TOUCH_CS,
#endif
#ifdef TFT_BL
    TFT_BL,
#endif
    -1
  };
  if (p >= 26 && p <= 37) return true;                          // flash / PSRAM
  for (size_t i = 0; i < sizeof(used) / sizeof(used[0]); i++) if (used[i] == p) return true;
  return false;
}

void pickMicPins() {
  if (!MIC_ENABLE) {                       // microphone off: do not touch any pin
    micSck = micWs = micSd = -1;
    micPinsOk = false;
    return;
  }
#if MIC_AUTO
  const int cand[] = { 14, 3, 46, 38, 39, 40, 41, 42, 21, 47 };   // 48 = on-board LED, 45 = flash voltage pin: do not use
  int got[3], n = 0;
  for (size_t i = 0; i < sizeof(cand) / sizeof(cand[0]) && n < 3; i++) {
    if (!pinTaken(cand[i])) got[n++] = cand[i];
  }
  if (n == 3) { micSck = got[0]; micWs = got[1]; micSd = got[2]; }
#endif
  micPinsOk = !pinTaken(micSck) && !pinTaken(micWs) && !pinTaken(micSd) &&
              micSck != micWs && micWs != micSd && micSck != micSd;

  Serial.printf("MICROPHONE PINS -> SCK=GPIO%d  WS=GPIO%d  SD=GPIO%d  %s\n",
                micSck, micWs, micSd, micPinsOk ? "(no conflict with the screen)" : "(CONFLICT! microphone off)");

  // show on screen for 5 s: wire the microphone accordingly
  tft.fillScreen(C_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_CYAN, C_BLACK);
  tft.drawString("MICROPHONE WIRING", 10, 10, 4);
  tft.setTextColor(C_WHITE, C_BLACK);
  char b[40];
  snprintf(b, sizeof(b), "SCK -> GPIO %d", micSck); tft.drawString(b, 20, 50, 4);
  snprintf(b, sizeof(b), "WS  -> GPIO %d", micWs);  tft.drawString(b, 20, 85, 4);
  snprintf(b, sizeof(b), "SD  -> GPIO %d", micSd);  tft.drawString(b, 20, 120, 4);
  tft.setTextColor(rgb(140, 190, 215), C_BLACK);
  tft.drawString("VDD -> 3V3   GND -> GND   L/R -> GND", 20, 160, 2);
  tft.setTextColor(micPinsOk ? rgb(0, 255, 120) : C_RED, C_BLACK);
  tft.drawString(micPinsOk ? "OK: no conflict with screen" : "NO FREE PINS - send me the log", 20, 190, 2);
  delay(5000);
}

void checkPins() {
  pickMicPins();
  PinUse mine[] = {
    { BR_TX, "BRIDGE TX" }, { BR_RX, "BRIDGE RX" },
    { micSck, "MIC SCK" }, { micWs, "MIC WS" }, { micSd, "MIC SD" },
    { CAM_PWDN, "CAM PWDN" }, { CAM_RESET, "CAM RESET" }, { CAM_XCLK, "CAM XCLK" },
    { CAM_SIOD, "CAM SIOD" }, { CAM_SIOC, "CAM SIOC" }, { CAM_Y9, "CAM Y9" }, { CAM_Y8, "CAM Y8" },
    { CAM_Y7, "CAM Y7" }, { CAM_Y6, "CAM Y6" }, { CAM_Y5, "CAM Y5" }, { CAM_Y4, "CAM Y4" },
    { CAM_Y3, "CAM Y3" }, { CAM_Y2, "CAM Y2" }, { CAM_VSYNC, "CAM VSYNC" }, { CAM_HREF, "CAM HREF" },
    { CAM_PCLK, "CAM PCLK" },
  };
  PinUse scr[] = {
#ifdef TFT_MOSI
    { TFT_MOSI, "TFT_MOSI" },
#endif
#ifdef TFT_MISO
    { TFT_MISO, "TFT_MISO" },
#endif
#ifdef TFT_SCLK
    { TFT_SCLK, "TFT_SCLK" },
#endif
#ifdef TFT_CS
    { TFT_CS, "TFT_CS" },
#endif
#ifdef TFT_DC
    { TFT_DC, "TFT_DC" },
#endif
#ifdef TFT_RST
    { TFT_RST, "TFT_RST" },
#endif
#ifdef TOUCH_CS
    { TOUCH_CS, "TOUCH_CS" },
#endif
#ifdef TFT_BL
    { TFT_BL, "TFT_BL" },
#endif
    { -1, "" }
  };
  const int nm = sizeof(mine) / sizeof(mine[0]);
  const int ns = sizeof(scr) / sizeof(scr[0]);
  char lines[8][48];
  int nl = 0;

  for (int i = 0; i < nm; i++) {
    int p = mine[i].pin;
    if (p < 0) continue;
    for (int j = 0; j < ns; j++) {
      if (scr[j].pin == p && nl < 8) snprintf(lines[nl++], 48, "GPIO%d: %s = %s", p, mine[i].name, scr[j].name);
    }
    for (int j = i + 1; j < nm; j++) {
      if (mine[j].pin == p && nl < 8) snprintf(lines[nl++], 48, "GPIO%d: %s = %s", p, mine[i].name, mine[j].name);
    }
    if (((p >= 26 && p <= 32) || (p >= 33 && p <= 37)) && nl < 8)
      snprintf(lines[nl++], 48, "GPIO%d (%s): FLASH/PSRAM PIN!", p, mine[i].name);
  }

  Serial.printf("Pins: bridge TX%d RX%d | mic SCK%d WS%d SD%d | camera XCLK%d\n",
                BR_TX, BR_RX, micSck, micWs, micSd, CAM_XCLK);
  Serial.print("Screen pins:");
  for (int j = 0; j < ns; j++) if (scr[j].pin >= 0) Serial.printf(" %s=%d", scr[j].name, scr[j].pin);
  Serial.println();
  if (nl == 0) return;

  tft.fillScreen(C_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_RED, C_BLACK);
  tft.drawString("PIN CONFLICT!", 10, 10, 4);
  tft.setTextColor(C_WHITE, C_BLACK);
  for (int i = 0; i < nl; i++) {
    tft.drawString(lines[i], 10, 50 + i * 20, 2);
    Serial.printf("PIN CONFLICT: %s\n", lines[i]);
  }
  tft.setTextColor(rgb(255, 190, 40), C_BLACK);
  tft.drawString("Change pins at top of the .ino", 10, 215, 2);
  delay(8000);
}

// GPIO19/20 = USB pins of the S3. While WiFi / Bluetooth starts (or WiFi reconnects),
// the system can connect the USB hardware BACK to these pins -> SCL is pulled to 0 and the sensor "disappears".
// This function disconnects USB from the pins; returns true if it was on.
bool gsUsbPadOff() {
  if (!(GS_SDA == 19 || GS_SDA == 20 || GS_SCL == 19 || GS_SCL == 20)) return false;
  bool was = false;
#ifdef USB_SERIAL_JTAG_USB_PAD_ENABLE
  was = (REG_READ(USB_SERIAL_JTAG_CONF0_REG) & USB_SERIAL_JTAG_USB_PAD_ENABLE) != 0;
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
#endif
#ifdef USB_SERIAL_JTAG_PAD_PULL_OVERRIDE
  SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PAD_PULL_OVERRIDE);   // USB resistors: all off
#endif
#ifdef USB_SERIAL_JTAG_DP_PULLUP
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
#endif
#ifdef USB_SERIAL_JTAG_DP_PULLDOWN
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLDOWN);
#endif
#ifdef USB_SERIAL_JTAG_DM_PULLUP
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DM_PULLUP);
#endif
#ifdef USB_SERIAL_JTAG_DM_PULLDOWN
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DM_PULLDOWN);
#endif
  return was;
}

void gsReleaseUsbPins() {
  if (!GS_ENABLE) return;
  if (GS_SDA == 19 || GS_SDA == 20 || GS_SCL == 19 || GS_SCL == 20) {
    gsUsbPadOff();
    pinMode(GS_SDA, INPUT_PULLUP);
    pinMode(GS_SCL, INPUT_PULLUP);
  }
  if (GS_PWR_PIN >= 0) {                               // the sensor is powered from this pin
    pinMode(GS_PWR_PIN, OUTPUT);
    gpio_set_drive_capability((gpio_num_t)GS_PWR_PIN, GPIO_DRIVE_CAP_3);
    digitalWrite(GS_PWR_PIN, HIGH);
  }
}

void setup() {
  gsReleaseUsbPins();          // FIRST: take GPIO19/20 back from USB (so the sensor sees no mixed signals at startup)
  Serial.begin(115200);
  tft.init();
  tft.setRotation(SCREEN_FLIP ? 3 : 1);        // 3 = landscape rotated 180 degrees
  initTables();

#if CALIBRATE_TOUCH
  tft.fillScreen(C_BLACK);
  tft.calibrateTouch(calData, 0xF81F, C_BLACK, 15);
  Serial.printf("uint16_t calData[5] = { %u, %u, %u, %u, %u };\n",
                calData[0], calData[1], calData[2], calData[3], calData[4]);
#endif
#if SCREEN_FLIP && !CALIBRATE_TOUCH
  calData[4] ^= 0x06;          // rotate the touch by 180 degrees too (flip x and y)
#endif
  tft.setTouch(calData);
  checkPins();                 // any camera / microphone / screen pin conflicts?

  // Allocate the screen memory FIRST (for the engine, car, RPM and speed)
  spritesCreate();

  // If the board reset by itself, show the reason (nothing appears on a normal start)
  showResetReason();

  // Startup order:
  // show something as soon as power arrives, then start everything else
  // Mercedes logo -> wait 1.5 s -> fades out -> gauge screen (needle sweep + engine)
  intro();
  delay(1500);
  logoFadeOut();
  introDone = true;
  drawStatic();
  screen = SCR_DASH;

  // then Bluetooth (so the iPhone can see it right away)
  startBle();

  // read the saved WiFi and start connecting in the background if there is one
  prefs.begin("cockpit", false);
  savedSsid = prefs.getString("ssid", "");
  savedPass = prefs.getString("pass", "");
  obdSavedAddr = prefs.getString("obdA", "");     // saved OBD adapter
  obdSavedName = prefs.getString("obdN", "");
  cfgLoad();                                       // settings + AI key
  gsInit();                                        // hand gesture sensor
  obdLastTryMs = millis() - 12000;                // try to connect automatically after ~8 s
  obdTaskStart();                                  // OBD in its own task (no delay)
  wifiRadioOn();
  // first start: use the network from secrets.h if nothing is saved yet
  if (savedSsid.length() == 0 && strlen(WIFI_SSID) > 0) rememberWifi(WIFI_SSID, WIFI_PASSWORD);
  // move a network saved by an older version to the new list
  if (savedSsid.length() > 0 && findSaved(savedSsid) < 0) rememberWifi(savedSsid, savedPass);
  if (savedSsid.length() > 0) WiFi.begin(savedSsid.c_str(), savedPass.c_str());

  lastRetryMs = millis();

  ep = E_WAIT;
  epT0 = millis();
  lastMs = epT0;
}

// If a voltage spike resets the screen (white screen), it is set up again
void displayWatchdog(uint32_t now) {
  static uint32_t ms = 0;
  static int8_t ok = -1;
  if (now - ms < 2000) return;
  ms = now;
  uint8_t pm = tft.readcommand8(0x0A);
  if (ok < 0) {
    ok = (pm == 0x9C) ? 1 : 0;
    Serial.printf("Screen watchdog: %s (0x%02X)\n", ok ? "ACTIVE" : "OFF (cannot read the screen)", pm);
    return;
  }
  if (!ok || pm == 0x9C) return;
  Serial.printf("SCREEN WAS RESET (0x%02X) -> setting it up again\n", pm);
  uint8_t rot = tft.getRotation();
  tft.init();
  tft.setRotation(rot);
  if (screen == SCR_AI) drawAIScreen();
  else if (screen == SCR_APPS) openApps();
  else enterDash();
}

void loop() {
  uint32_t now = millis();
  float dt = (now - lastMs) / 1000.0f;
  lastMs = now;
  if (dt > 0.1f) dt = 0.1f;

  if (introDone) handleTouch(now);     // touch is disabled until the startup finishes

  // In AI mode the phone's BLE link is closed (OBD stays open), it reopens on exit
  bool inAi = (screen == SCR_AI) || (screen == SCR_KEYB && kbMode == 1);
  if (inAi) bleSuspend(); else bleResume();
  brAiMode(inAi);                      // speaker bridge + speech (kopru.h)

  pollBle();
  carUpdate(now);                      // vehicle data (runs 4 times per second internally)
  autoReconnect(millis());
  phoneTick(millis());                 // questions from the phone (http://amg.local/ask)
  gestLoop(millis());                  // hand gestures with the camera (MUSIC > HAND)
  jokeLoop(millis());                  // Toothless FM: jokes + reactions to the car
  gsTick(millis());                    // hand gesture sensor (PAJ7620)
  if (introDone) displayWatchdog(millis());
  if (screen == SCR_DASH || screen == SCR_APPS) drawNetStatus(false);

  if (screen == SCR_DASH) {
    if (!spritesUp) spritesCreate();
    if (spritesUp) {
      if (!obdLive && introDone) {               // demo: press and hold the engine in the middle = throttle
        uint16_t hx, hy;
        bool ht = tft.getTouch(&hx, &hy);
        engRevHeld = ht && hx >= 100 && hx < 220 && hy >= 40 && hy < 200;
      }
      updateSim(now, dt);
      render(now, dt);
      if (brandPending) brandSequence();
      if (screen == SCR_DASH) {
        static uint32_t dashInfoMs = 0;
        if (now - dashInfoMs > 500) {
          dashInfoMs = now;
          updateDashInfo(false);
        }
        updateAlert(now);
      }
    }
  } else {
    if (screen != SCR_ENG) engRevHeld = false;   // release the throttle when leaving the main screen
    if (bleChanged) {
      bleChanged = false;
      if (screen == SCR_MUSIC) drawMusicStatus();
    }
    if (screen == SCR_CAR) carTick(now);
    if (screen == SCR_MUSIC) musicTick(now);
    if (screen == SCR_SET) setTick(now);
    if (screen == SCR_ENG) engScreenTick(now);
    if (screen == SCR_AI) aiTick(now);
    if (screen == SCR_BT) btTick(now);
    delay(20);
  }
}