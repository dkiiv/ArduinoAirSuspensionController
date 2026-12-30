// Host tests for the StatusPacket vehicle status block (VehicleStatus.h).
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "VehicleStatus.h"

static int g_fail = 0, g_checks = 0;
static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
    else
    {
        printf("  [PASS] %s\n", what);
    }
}

static VehicleStatus sample()
{
    VehicleStatus v = {};
    v.fresh = v.awake = v.speedValid = v.gearValid = v.canCaution = true;
    v.gear = CAN_GEAR_D;
    v.presetIndex = 3;
    v.speedMs = 12.34f;
    v.ageMs = 300;
    v.stance = 2;
    return v;
}

// Nothing about speed or gear survives decoding.
static bool noMotionData(const VehicleStatus &v)
{
    return !v.speedValid && !v.gearValid && v.speedMs == 0.0f && v.gear == CAN_GEAR_UNKNOWN;
}

int main(void)
{
    printf("vehicle status block\n");
    uint8_t args[100];
    VehicleStatus out;

    memset(args, 0xAA, sizeof(args));
    encodeVehicleStatus(args, sample());
    const uint8_t wire[9] = {1, 31, CAN_GEAR_D, 3, 0xD2, 0x04, 0x2C, 0x01, 2}; // 1234, 300
    check(memcmp(args + 16, wire, sizeof(wire)) == 0, "byte layout at args[16..24], little-endian");
    bool untouched = true;
    for (size_t i = 0; i < sizeof(args); i++)
        if ((i < 16 || i > 24) && args[i] != 0xAA)
            untouched = false;
    check(untouched, "encode writes nothing outside args[16..24]");

    check(decodeVehicleStatus(args, sizeof(args), out), "round trip decodes");
    check(out.fresh && out.awake && out.speedValid && out.gearValid && out.canCaution, "round trip: flags");
    check(out.gear == CAN_GEAR_D && out.presetIndex == 3 && out.stance == 2, "round trip: gear, preset, stance");
    check(out.speedMs == 1234 / 100.0f && out.ageMs == 300, "round trip: speed, age");

    int mismatches = 0;
    for (uint32_t raw = 0; raw <= 0xFFFF; raw++)
    {
        VehicleStatus v = sample();
        v.speedMs = raw / 100.0f; // as vehicleSignals produces it
        encodeVehicleStatus(args, v);
        if (can_bridge_get_le16(args + VEHICLE_STATUS_OFF_SPEED_MS10) != raw)
            mismatches++;
    }
    check(mismatches == 0, "every bridge speed value is re-encoded exactly");

    memset(args, 0, sizeof(args));
    out = sample();
    check(!decodeVehicleStatus(args, sizeof(args), out), "all-zero packet (older manifold) is no data");
    check(!out.fresh && !out.canCaution && noMotionData(out), "rejected decode leaves output zeroed");
    args[VEHICLE_STATUS_OFF_VERSION] = 2;
    check(!decodeVehicleStatus(args, sizeof(args), out), "unknown block version rejected");

    encodeVehicleStatus(args, sample());
    check(!decodeVehicleStatus(args, 24, out), "buffer ending before byte 24 rejected");
    check(decodeVehicleStatus(args, 25, out), "25-byte buffer accepted");

    VehicleStatus v = sample();
    v.speedMs = 10000.0f;
    v.ageMs = 100000;
    encodeVehicleStatus(args, v);
    decodeVehicleStatus(args, sizeof(args), out);
    check(out.speedMs == 65535 / 100.0f, "speed clamps high");
    check(out.ageMs == 65535, "age clamps high");
    v.speedMs = -5.0f;
    encodeVehicleStatus(args, v);
    decodeVehicleStatus(args, sizeof(args), out);
    check(out.speedMs == 0.0f, "negative speed clamps to 0");
    v.speedMs = NAN;
    encodeVehicleStatus(args, v);
    decodeVehicleStatus(args, sizeof(args), out);
    check(out.speedMs == 0.0f, "NaN speed encodes as 0");

    v = sample();
    v.fresh = false;
    encodeVehicleStatus(args, v);
    const uint8_t stale[9] = {1, VEHICLE_STATUS_FLAG_CAN_CAUTION, 0, 3, 0, 0, 0, 0, 2};
    check(memcmp(args + 16, stale, sizeof(stale)) == 0, "not fresh: no speed, gear, awake or age on the wire");

    encodeVehicleStatus(args, sample());
    args[VEHICLE_STATUS_OFF_FLAGS] &= (uint8_t)~VEHICLE_STATUS_FLAG_FRESH; // leftovers with valid bits set
    check(decodeVehicleStatus(args, sizeof(args), out), "not-fresh block still decodes");
    check(!out.fresh && !out.awake && out.ageMs == 0 && noMotionData(out), "not fresh: decoder drops leftovers");

    v = sample();
    v.speedValid = v.gearValid = false;
    encodeVehicleStatus(args, v);
    check(args[18] == 0 && args[20] == 0 && args[21] == 0, "fresh but invalid signals send 0");
    decodeVehicleStatus(args, sizeof(args), out);
    check(out.fresh && noMotionData(out), "fresh but invalid signals decode as no speed/gear");

    v = sample();
    v.gear = 9;
    encodeVehicleStatus(args, v);
    decodeVehicleStatus(args, sizeof(args), out);
    check(args[18] == 0 && !out.gearValid && out.gear == CAN_GEAR_UNKNOWN, "out-of-range gear is unknown");

    // Stance byte validation: 0..3 accepted, >3 rejected (not silently mapped to None).
    for (uint8_t st = 0; st <= 3; st++)
    {
        v = sample(); v.stance = st;
        encodeVehicleStatus(args, v);
        check(decodeVehicleStatus(args, sizeof(args), out) && out.stance == st, "stance 0..3 decodes");
    }
    encodeVehicleStatus(args, sample());
    args[VEHICLE_STATUS_OFF_STANCE] = 4;
    check(!decodeVehicleStatus(args, sizeof(args), out) && out.stance == 0, "stance 4 rejected, output zeroed");
    args[VEHICLE_STATUS_OFF_STANCE] = 255;
    check(!decodeVehicleStatus(args, sizeof(args), out), "stance 255 rejected");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
