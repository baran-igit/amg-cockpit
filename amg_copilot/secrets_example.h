#pragma once
// Copy this file, name the copy "secrets.h" and fill in your own values.
// secrets.h is listed in .gitignore, so it is never uploaded to GitHub.
// Everything is optional: the project also compiles and runs with empty values.

// WiFi (2.4 GHz). Leave empty to pick a network on the touch screen: APPS > WiFi
#define WIFI_SSID     ""
#define WIFI_PASSWORD ""

// Pollinations key, needed for camera questions. Free: https://enter.pollinations.ai ("sk_...")
// Empty: typed chat still works, camera vision does not.
#define POLL_KEY      ""

// Groq key for the jokes. Free: https://console.groq.com
// Empty: jokes come from Pollinations or from the built-in list.
#define JOKE_API_KEY  ""
