#pragma once

// Vehicle state from the ESP32-DualCAN CAN bridge (BLE CANREPORT packets). Thread-safe snapshot for the
// vehicle-on / accessory loop and diagnostics.

#include <stdint.h>

#include "CanBridgeProtocol.h"

#define CAN_BRIDGE_REPORT_STALE_MS 1000u // bridge sends every 100 ms; older than this = no data
#define CAN_BRIDGE_MOTION_SLEEP_CLEAR_MS 30000u // sustained fresh reports with CAN asleep clear the motion latch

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
    uint32_t ageMs; // end-to-end age (report age + bridge sample age) at snapshot time
    uint16_t sampleAgeMs; // age of the oldest CAN sample inside the report
    uint32_t seq;
};

// ---- BLE side (ble.cpp)
void vehicleSignalsSetBridgeConnected(bool connected);
bool vehicleSignalsBridgeConnected();
// Feed one CANREPORT from the bridge. Returns true only when the report advanced the sequence and
// its oldest source sample was fresh (i.e. it updated healthy history/state). Non-advancing/older
// reports are ignored completely and do not overwrite the cached snapshot or refresh liveness.
bool vehicleSignalsOnReport(const can_bridge_report_t &r, uint32_t nowMs);
void vehicleSignalsOnBridgeDisconnect(uint32_t nowMs);

// ---- Any task
// true = a fresh report is available from the connected bridge (age <= CAN_BRIDGE_REPORT_STALE_MS
// and the report sequence is still advancing); fills *out.
bool vehicleSignalsGet(VehicleSignals &out);
// true = bridge connected, fresh report, car awake.
bool vehicleSignalsAwake();
// Side-of-caution flag for automatic control: true once a CAN bridge has been seen and its data
// can no longer be trusted (link lost/disconnected, report stale or sequence frozen, or the car is
// CAN-awake but the speed signal is invalid). False when no bridge is present on this car at all.
bool vehicleSignalsCanCaution();
// true = a bridge authenticated or reported within the last withinMs (used to keep the manifold
// from treating a brief link drop as "vehicle off").
bool vehicleSignalsBridgeSeenRecently(uint32_t withinMs);
// True once a bridge has ever authenticated or reported (no time bound).
bool vehicleSignalsBridgeEverSeen();
// true = the car was last seen moving / not in P and has not since reported a healthy parked state
// (speed ~0, gear P while awake). Cleared by a fresh valid parked report, or after sustained fresh
// reports with AWAKE=0 (CAN asleep) for CAN_BRIDGE_MOTION_SLEEP_CLEAR_MS (car shut down/slept); a
// bridge disconnect / stale link does not clear it.
bool vehicleSignalsMotionUnresolved();
