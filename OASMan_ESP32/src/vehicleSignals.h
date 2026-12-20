#pragma once

// Vehicle state from the ESP32-DualCAN CAN bridge (BLE CANREPORT packets). Thread-safe snapshot for the
// vehicle-on / accessory loop and diagnostics.

#include <stdint.h>

#include "CanBridgeProtocol.h"

#define CAN_BRIDGE_REPORT_STALE_MS 1000u // bridge sends every 100 ms; older than this = no data

struct VehicleSignals
{
    bool awake;      // car awake (live CAN traffic reported by the bridge)
    bool bus0Alive;  // VehicleCAN frames seen recently
    bool bus1Alive;  // ChassisCAN frames seen recently
    bool speedValid;
    float speedMs;
    bool gearValid;
    uint8_t gear; // CAN_GEAR_* (1=P 2=R 3=N 4=D)
    bool steerValid;
    float steerDeg; // DBC SCCM_steeringAngle sign
    bool latAccelValid; // bridge derived it from speed + steering + car geometry
    float latAccelMs2;  // kinematic bicycle model; advisory/expected value
    uint32_t ageMs; // report age at snapshot time
    uint32_t seq;
};

// ---- BLE side (ble.cpp)
void vehicleSignalsSetBridgeConnected(bool connected);
bool vehicleSignalsBridgeConnected();
void vehicleSignalsOnReport(const can_bridge_report_t &r, uint32_t nowMs);
void vehicleSignalsOnBridgeDisconnect(uint32_t nowMs);

// ---- Any task
// true = a fresh report is available (age <= CAN_BRIDGE_REPORT_STALE_MS); fills *out.
bool vehicleSignalsGet(VehicleSignals &out);
// true = bridge connected, fresh report, car awake.
bool vehicleSignalsAwake();
