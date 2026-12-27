// Web-sim shim for bt/ble.h: NimBLE is replaced by the fake car in harness.cpp.
#pragma once

#include <Arduino.h>
#include <BTOas.h>
#include <VehicleStatus.h>
#include <user_defines.h>

bool isConnectedToManifold();
bool getVehicleStatus(VehicleStatus &out);
