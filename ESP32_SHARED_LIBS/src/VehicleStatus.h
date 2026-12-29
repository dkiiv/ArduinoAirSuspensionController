#pragma once

// Vehicle status block the manifold adds to StatusPacket args[16..24] for UI clients.
// Pure C++ (no Arduino) so it is host-testable. Byte table: OASMan_ESP32/docs/can-bridge.md.

#include <stddef.h>
#include <stdint.h>

#include "CanBridgeProtocol.h"

#define VEHICLE_STATUS_VERSION 1

// args[] offsets. Multi-byte values are little-endian.
#define VEHICLE_STATUS_OFF_VERSION 16 // 0 = manifold firmware without this block
#define VEHICLE_STATUS_OFF_FLAGS 17
#define VEHICLE_STATUS_OFF_GEAR 18
#define VEHICLE_STATUS_OFF_PRESET 19
#define VEHICLE_STATUS_OFF_SPEED_MS10 20 // u16, 0.01 m/s
#define VEHICLE_STATUS_OFF_AGE_MS 22     // u16
#define VEHICLE_STATUS_OFF_STANCE 24
#define VEHICLE_STATUS_END 25

#define VEHICLE_STATUS_FLAG_FRESH 1
#define VEHICLE_STATUS_FLAG_AWAKE 2
#define VEHICLE_STATUS_FLAG_SPEED_VALID 4
#define VEHICLE_STATUS_FLAG_GEAR_VALID 8
#define VEHICLE_STATUS_FLAG_CAN_CAUTION 16

struct VehicleStatus
{
    bool fresh; // CAN bridge data is current; awake, speed, gear and age are zero otherwise
    bool awake;
    bool speedValid;
    bool gearValid;
    bool canCaution;
    uint8_t gear;        // CAN_GEAR_*
    uint8_t presetIndex; // active preset, 0-based
    float speedMs;
    uint32_t ageMs; // age of the CAN data when the manifold sent it
    uint8_t stance; // 0 none, 1 air out, 2 cheetah, 3 axle lift. Live value from stanceGet().
};

static inline bool vehicleStatusGearKnown(uint8_t gear)
{
    return gear >= CAN_GEAR_P && gear <= CAN_GEAR_D;
}

// Writes args[16..24] only.
static inline void encodeVehicleStatus(uint8_t *args, const VehicleStatus &v)
{
    const bool speedValid = v.fresh && v.speedValid;
    const bool gearValid = v.fresh && v.gearValid && vehicleStatusGearKnown(v.gear);
    uint16_t speed = 0;
    if (speedValid && v.speedMs > 0.0f)
        speed = v.speedMs < 655.35f ? (uint16_t)(v.speedMs * 100.0f + 0.5f) : 0xFFFF;
    const uint32_t age = v.fresh ? v.ageMs : 0;

    args[VEHICLE_STATUS_OFF_VERSION] = VEHICLE_STATUS_VERSION;
    args[VEHICLE_STATUS_OFF_FLAGS] = (uint8_t)((v.fresh ? VEHICLE_STATUS_FLAG_FRESH : 0) |
                                               (v.fresh && v.awake ? VEHICLE_STATUS_FLAG_AWAKE : 0) |
                                               (speedValid ? VEHICLE_STATUS_FLAG_SPEED_VALID : 0) |
                                               (gearValid ? VEHICLE_STATUS_FLAG_GEAR_VALID : 0) |
                                               (v.canCaution ? VEHICLE_STATUS_FLAG_CAN_CAUTION : 0));
    args[VEHICLE_STATUS_OFF_GEAR] = gearValid ? v.gear : (uint8_t)CAN_GEAR_UNKNOWN;
    args[VEHICLE_STATUS_OFF_PRESET] = v.presetIndex;
    can_bridge_put_le16(args + VEHICLE_STATUS_OFF_SPEED_MS10, speed);
    can_bridge_put_le16(args + VEHICLE_STATUS_OFF_AGE_MS, (uint16_t)(age < 0xFFFF ? age : 0xFFFF));
    args[VEHICLE_STATUS_OFF_STANCE] = v.stance;
}

// Stance byte range: 0 none, 1 air out, 2 cheetah, 3 axle lift. Anything above 3 is unknown.
static inline bool vehicleStatusStanceKnown(uint8_t stance) { return stance <= 3; }

// false (and out zeroed) if the buffer is too short, carries no block of a known version,
// or carries an unknown stance byte (>3: rejected rather than silently treated as None).
static inline bool decodeVehicleStatus(const uint8_t *args, size_t len, VehicleStatus &out)
{
    out = VehicleStatus();
    if (len < VEHICLE_STATUS_END || args[VEHICLE_STATUS_OFF_VERSION] != VEHICLE_STATUS_VERSION ||
        !vehicleStatusStanceKnown(args[VEHICLE_STATUS_OFF_STANCE]))
        return false;
    const uint8_t flags = args[VEHICLE_STATUS_OFF_FLAGS];
    const uint8_t gear = args[VEHICLE_STATUS_OFF_GEAR];
    out.fresh = (flags & VEHICLE_STATUS_FLAG_FRESH) != 0;
    out.awake = out.fresh && (flags & VEHICLE_STATUS_FLAG_AWAKE) != 0;
    out.speedValid = out.fresh && (flags & VEHICLE_STATUS_FLAG_SPEED_VALID) != 0;
    out.gearValid = out.fresh && (flags & VEHICLE_STATUS_FLAG_GEAR_VALID) != 0 && vehicleStatusGearKnown(gear);
    out.canCaution = (flags & VEHICLE_STATUS_FLAG_CAN_CAUTION) != 0;
    if (out.gearValid)
        out.gear = gear;
    out.presetIndex = args[VEHICLE_STATUS_OFF_PRESET];
    if (out.speedValid)
        out.speedMs = can_bridge_get_le16(args + VEHICLE_STATUS_OFF_SPEED_MS10) / 100.0f;
    if (out.fresh)
        out.ageMs = can_bridge_get_le16(args + VEHICLE_STATUS_OFF_AGE_MS);
    out.stance = args[VEHICLE_STATUS_OFF_STANCE];
    return true;
}
