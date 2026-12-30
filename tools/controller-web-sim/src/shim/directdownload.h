// Web-sim shim for ESP32_SHARED_LIBS/src/directdownload.h. The settings screen includes it for
// the UPDATE_STATUS enum and talks to WiFi/ESP directly; those are emulated no-ops here.
#pragma once

#include "Arduino.h"

#ifndef FIRMWARE_RELEASE_NAME
#define FIRMWARE_RELEASE_NAME "controller_ws3p5"
#endif

enum UPDATE_STATUS
{
    UPDATE_STATUS_NONE,
    UPDATE_STATUS_SUCCESS,
    UPDATE_STATUS_FAIL_WIFI_CONNECTION,
    UPDATE_STATUS_FAIL_VERSION_REQUEST,
    UPDATE_STATUS_FAIL_FILE_REQUEST,
    UPDATE_STATUS_FAIL_GENERIC,
    UPDATE_STATUS_FAIL_ALREADY_UP_TO_DATE
};

enum
{
    WIFI_OFF = 0,
    WIFI_STA = 1
};

#define WIFI_SCAN_FAILED (-2) // same value as the Arduino core
struct WiFiClass
{
    void mode(int) {}
    // Async scan: report zero networks on the next loop (settings then shows "No networks found!").
    void scanNetworks(bool = true, bool = false) {}
    int scanComplete() { return 0; }
    String SSID(int) { return String(""); }
    void scanDelete() {}
};
extern WiFiClass WiFi;

struct EspClass
{
    void restart() {}
};
extern EspClass ESP;
