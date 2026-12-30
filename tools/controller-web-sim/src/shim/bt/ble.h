// Web-sim shim for bt/ble.h: NimBLE is replaced by the harness transports (fake car / Web Bluetooth).
#pragma once

#include <Arduino.h>
#include <BTOas.h>
#include <VehicleStatus.h>
#include <user_defines.h>
#include <NimBLEDevice.h>

bool isConnectedToManifold();
bool getVehicleStatus(VehicleStatus &out);
const char *ble_getMAC();
void requestPasskeyChange(uint32_t newPasskey);
