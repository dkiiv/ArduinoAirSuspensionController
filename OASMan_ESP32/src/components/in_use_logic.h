#pragma once

// Vehicle-in-use decision for automatic air movement / compressor (pure, host-testable).
// Mirrors isVehicleInUse() in airSuspensionUtil.cpp.
//
// A fresh CAN bridge report with awake=0 (car asleep/off) makes the vehicle NOT in use for automatic
// air movement even when a phone app stays connected or the ACC wire is on; explicit user commands
// still work separately. The motion-unresolved latch keeps it in use until clear. Bridgeless builds
// fall back to phone/ACC behavior as before.

#include <stdbool.h>
#include <stdint.h>

#include "CanBridgeProtocol.h"

struct InUseInputs
{
    bool motionUnresolved;
    bool haveBridge;      // fresh valid bridge report available
    bool bridgeAwake;     // report AWAKE flag
    bool bridgeGearValid;
    uint8_t bridgeGear;   // CAN_GEAR_*
    bool bridgeSpeedValid;
    float bridgeSpeedMs;
    int bleClientCount;   // phone/UI clients (bridge role excluded)
    bool btOnlyBoard;     // BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON
    bool accBoard;        // ACCESSORY_WIRE_FUNCTIONALITY
    bool accWireOn;       // isVehicleOn() (ACC-wire builds only)
};

static inline bool computeVehicleInUse(const InUseInputs &in)
{
    if (in.motionUnresolved)
        return true;
    if (in.haveBridge && !in.bridgeAwake)
        return false; // fresh bridge report says CAN asleep/off
    if (in.bleClientCount > 0)
        return true;
    if (in.haveBridge)
    {
        if (in.bridgeGearValid && in.bridgeGear != CAN_GEAR_P)
            return true;
        if (in.bridgeSpeedValid && in.bridgeSpeedMs > 0.2f)
            return true;
    }
    if (in.btOnlyBoard)
        return false;
    if (in.accBoard)
        return in.accWireOn;
    return false;
}
