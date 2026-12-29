// Web-sim shim for NimBLEDevice.h: only the address type used by ui_scrSettings.h's
// authblacklist declaration. BLE itself is replaced by the harness transports.
#pragma once

#include <stdint.h>

typedef struct {
    uint8_t val[6];
} ble_addr_t;
