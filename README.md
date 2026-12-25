# AMG Cockpit

**An ESP32-S3 car dashboard with live OBD data, real-time engine sound and an AI copilot that sees through a camera and answers out loud.**

![AMG Cockpit dashboard running on the prototype](images/hero.jpeg)

<!-- Demo video: replace YOUR_LINK and move this line out of the comment
**[Watch the demo video](YOUR_LINK)**
-->

## What it does

- **Live car data:** RPM, speed, coolant temperature, fuel, engine load, throttle and battery voltage from a Bluetooth LE OBD adapter.
- **Fault codes:** reads and clears engine fault codes, with short explanations for the common ones.
- **AI copilot:** ask a question from an iPhone Shortcut or any phone browser and hear the answer on the speaker.
- **Camera vision:** the current camera frame is sent with the question, so the AI can answer about what it sees.
- **Engine sound:** a synthesizer generates V8, V12, V10 or inline-6 sound that follows the real RPM.
- **Phone music control:** play, pause, skip and volume over Bluetooth.
- **Weather, WiFi and settings** pages on a touch screen.
- **Demo mode:** works on a desk without a car. Hold the engine on the screen to rev it.

## How it works

```mermaid
flowchart LR
    Car[Car] --> OBD[OBD adapter]
    OBD -- "Bluetooth LE" --> S3[ESP32-S3]
    Phone[Phone] -- "question over WiFi" --> S3
    S3 -- "media keys over Bluetooth LE" --> Phone
    Camera[Camera] --> S3
    S3 --> Screen[Touch screen]
    S3 <-- "HTTPS" --> AI[AI and speech services]
    S3 -- "audio over UART" --> Bridge[Classic ESP32]
    Bridge -- "Bluetooth A2DP" --> Speaker[Speaker]
```

The ESP32-S3 has no classic Bluetooth, so it cannot stream music-quality audio to a speaker. A second, classic ESP32 receives the audio over UART and forwards it. Every packet carries a CRC8 checksum, so a damaged packet is dropped instead of turning into noise.

## Gallery

| AI copilot | AI camera |
|---|---|
| ![AI copilot screen](images/ai-copilot.jpeg) | ![AI camera screen with the live view](images/ai-camera.jpeg) |

| Engine sound | Settings |
|---|---|
| ![Engine sound screen](images/engine-sound.jpeg) | ![Settings screen](images/settings.jpeg) |

**App menu, with the ESP32-S3, the camera and the Bluetooth bridge**

![App menu and wiring of the prototype](images/menu.jpeg)

## Hardware

| Module | Used for |
|---|---|
| ESP32-S3 board with OV2640/OV3660 camera and PSRAM (Freenove ESP32-S3 WROOM CAM pinout) | Main controller: screen, camera, WiFi, OBD, AI |
| Classic ESP32 board (WROOM / DevKit V1) | Bluetooth audio bridge to the speaker |
| 2.8" 320x240 SPI touch screen, 14-pin (marked TPM408-2.8) | Dashboard and touch input |
| ELM327 OBD adapter with **Bluetooth LE** | Car data (classic Bluetooth adapters will not show up) |
| Bluetooth speaker (tested with a JBL) | AI voice and engine sound |
| Breadboards and jumper wires | Connections |
| PAJ7620U2 gesture sensor (optional) | Hand gestures, turned off by default |

## Wiring

All boards must share a common **GND**.

### ESP32-S3 to classic ESP32 (audio bridge)

| ESP32-S3 | Classic ESP32 |
|---|---|
| GPIO 1 (TX) | GPIO 16 (RX) |
| GPIO 2 (RX) | GPIO 17 (TX) |
| GND | GND |

### ESP32-S3 to touch screen

| Screen pin | ESP32-S3 | Name in TFT_eSPI `User_Setup.h` |
|---|---|---|
| CS | GPIO 14 | `TFT_CS` |
| DC / RS | GPIO 3 | `TFT_DC` |
| SDO (MISO) and T_DO | GPIO 21 | `TFT_MISO` |
| T_CS | GPIO 47 | `TOUCH_CS` |
| SDI (MOSI) and T_DIN | any free GPIO | `TFT_MOSI` |
| SCK and T_CLK | any free GPIO | `TFT_SCLK` |
| RESET | any free GPIO | `TFT_RST` |
| GND | GND | |

The screen and the touch controller share the same SPI bus, so each data line goes to two screen pins. Power VCC and LED as your screen's datasheet says.

**Pins you must not use for the screen:** 0, 1, 2, 4 to 13 and 15 to 18 (boot, bridge, camera), 26 to 37 (flash and PSRAM), 43 and 44 (USB serial). The program checks for conflicts at startup and shows them on the screen.

### Camera (already connected on the board)

| Signal | GPIO | Signal | GPIO |
|---|---|---|---|
| XCLK | 15 | Y9 | 16 |
| SIOD (SDA) | 4 | Y8 | 17 |
| SIOC (SCL) | 5 | Y7 | 18 |
| VSYNC | 6 | Y6 | 12 |
| HREF | 7 | Y5 | 10 |
| PCLK | 13 | Y4 | 8 |
| | | Y3 | 9 |
| | | Y2 | 11 |

If your board uses different camera pins, change the `CAM_` values at the top of `amg_copilot.ino`.

### Optional gesture sensor (PAJ7620U2)

| Sensor | ESP32-S3 |
|---|---|
| VCC | GPIO 45 (lets the code restart a stuck sensor) |
| SDA | GPIO 19 |
| SCL | GPIO 20 |
| GND | GND |

Set `GS_ENABLE` to 1 to use it. GPIO 19 and 20 are the native USB pins, so upload through the board's separate USB-serial port.

## Getting started

1. Install the ESP32 boards package in the Arduino IDE.
2. Install these libraries: `TFT_eSPI`, `NimBLE-Arduino`, `RevEng PAJ7620`, [`arduino-libhelix`](https://github.com/pschatzmann/arduino-libhelix) and [`ESP32-A2DP`](https://github.com/pschatzmann/ESP32-A2DP).
3. Edit `User_Setup.h` in the TFT_eSPI library for your screen and pins. Set `TOUCH_CS` and keep `SMOOTH_FONT` enabled.
4. Open `bluetooth_bridge/bluetooth_bridge.ino` and upload it to the classic ESP32.
5. Open `amg_copilot/amg_copilot.ino`, select your ESP32-S3 board, enable PSRAM, choose a partition scheme with a large app partition and upload it.
6. On the screen, open **APPS > WiFi** and choose your network. Tap **BT >** on that page to select the OBD adapter.
7. Open **APPS > Engine > SPEAKER** and select your speaker.

If touches land in the wrong place, set `CALIBRATE_TOUCH` to 1 once and copy the printed values into `calData`.

### API keys: use your own

No keys are included in this repository. To add yours:

1. Copy `amg_copilot/secrets_example.h` and name the copy `secrets.h`.
2. Fill in your values and upload the sketch again.

| Setting | Needed for | Where to get it | If left empty |
|---|---|---|---|
| `POLL_KEY` | Camera questions | [enter.pollinations.ai](https://enter.pollinations.ai) | Typed and phone questions work with the camera off, camera questions do not |
| `JOKE_API_KEY` | AI-written jokes | [console.groq.com](https://console.groq.com) | Jokes come from Pollinations or the built-in list |
| `WIFI_SSID`, `WIFI_PASSWORD` | Automatic WiFi on first start | Your own network | Pick the network on the touch screen |

A question from the phone turns the camera on automatically. If you have no `POLL_KEY`, set `PHONE_AUTO_CAM` to 0.

Git ignores `secrets.h`, so your keys stay on your computer.

> The built-in radio jokes contain strong language. Turn them off under **APPS > Settings > JOKES**.

### Asking from the phone

The phone and the ESP32-S3 must be on the same WiFi network or hotspot. Open `http://amg.local` in a browser, or create an iPhone Shortcut:

1. **Dictate Text**
2. **Get Contents of URL:** `http://amg.local/ask`, method POST, form field `q` = the dictated text

## Problems I solved

**White screen.** GPIO 41 and 42 on my board appeared to be damaged. Moving the screen's CS line to GPIO 14 and DC to GPIO 3 fixed it.

**Voice input without a microphone module.** I use the iPhone's own dictation through a Shortcut, which means less wiring and no extra cost.

**Late RPM data.** OBD replies arrive with a delay, so the engine sound predicts the current RPM from the last slope.

**Gesture control that did not make the cut.** I tried hand gestures with the camera and with a PAJ7620U2 sensor. The camera was not reliable enough and two sensor modules failed. The sensor code is still included but turned off (`GS_ENABLE`).

## Safety

This is a personal prototype. Do not operate or configure it while driving.

---

*Personal, non-commercial project. Not affiliated with or endorsed by Mercedes-AMG or DreamWorks. The UI font is Montserrat (SIL Open Font License 1.1).*
