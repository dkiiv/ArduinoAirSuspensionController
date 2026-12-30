#ifndef ble_h
#define ble_h

#include "Arduino.h"

// #include "BLEDevice.h"
#include "NimBLEDevice.h"
// #include "BLEScan.h"

#include <stack>
#include <iostream>

#include <BTOas.h>
#include <VehicleStatus.h>
#include <user_defines.h>

#include "utils/util.h"

bool connectCharacteristic(BLERemoteService *pRemoteService, BLERemoteCharacteristic *l_BLERemoteChar);
void ble_setup();
void ble_loop();
void disconnect(bool showDialogOnDisconnect = true);
const char *ble_getMAC();
// Ask the manifold to rotate the BLE passkey; only committed once the manifold gets UPDATEKEY.
void requestPasskeyChange(uint32_t newPasskey);
// Latest vehicle status from the manifold; safe from any task. false if the link is down, the
// manifold sends no status block, or the last status packet is older than 1 s.
bool getVehicleStatus(VehicleStatus &out);
#endif