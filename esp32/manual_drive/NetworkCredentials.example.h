#ifndef ACAR_NETWORK_CREDENTIALS_H
#define ACAR_NETWORK_CREDENTIALS_H
// build.ps1 generates an ignored NetworkCredentials.h with a unique password.
#define ACAR_WIFI_SSID "A-CAR"
#define ACAR_WIFI_PASSWORD "replace-this-password"
// Optional boot-time STA-first profile. Empty SSID preserves direct A-CAR AP.
// A phone hotspot or router must provide a 2.4 GHz network. Credentials stay local.
#define ACAR_WIFI_STA_SSID ""
#define ACAR_WIFI_STA_PASSWORD ""
#define ACAR_WIFI_STA_TIMEOUT_MS 8000
// If STA cannot obtain an IP during startup, use the protected direct AP.
// No AP/STA mode switching is performed while driving.
#define ACAR_WIFI_AP_CHANNEL 6
#endif
