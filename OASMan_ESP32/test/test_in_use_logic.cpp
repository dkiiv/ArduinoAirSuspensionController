// Host tests for the vehicle-in-use decision (pure header).
#include <stdio.h>
#include <string.h>

#include "../src/components/in_use_logic.h"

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

static InUseInputs bridge_awake_parked(void)
{
    InUseInputs in;
    memset(&in, 0, sizeof(in));
    in.haveBridge = true;
    in.bridgeAwake = true;
    in.bridgeGearValid = true;
    in.bridgeGear = CAN_GEAR_P;
    in.bridgeSpeedValid = true;
    in.bridgeSpeedMs = 0.0f;
    in.btOnlyBoard = true;
    return in;
}

int main(void)
{
    printf("vehicle-in-use logic\n");

    InUseInputs in = bridge_awake_parked();
    check(!computeVehicleInUse(in), "awake parked bridge, no phone -> not in use");

    in.bleClientCount = 1;
    check(computeVehicleInUse(in), "awake parked bridge + phone -> in use");

    // Sleep-clear: fresh bridge report awake=0 wins over a connected phone / ACC wire.
    in.bridgeAwake = false;
    check(!computeVehicleInUse(in), "fresh bridge awake=0 + phone -> not in use (asleep)");

    in = bridge_awake_parked();
    in.accBoard = true;
    in.btOnlyBoard = false;
    in.accWireOn = true;
    check(computeVehicleInUse(in), "ACC wire on -> in use");
    in.bridgeAwake = false;
    check(!computeVehicleInUse(in), "fresh bridge awake=0 overrides ACC wire too");

    // Motion latch keeps it in use even while bridge says asleep (until latch clears).
    in = bridge_awake_parked();
    in.bridgeAwake = false;
    in.motionUnresolved = true;
    check(computeVehicleInUse(in), "motion latch + awake=0 stays in use (CAUTION)");

    in = bridge_awake_parked();
    in.bridgeGear = CAN_GEAR_D;
    check(computeVehicleInUse(in), "bridge gear D -> in use");
    in = bridge_awake_parked();
    in.bridgeSpeedValid = true;
    in.bridgeSpeedMs = 0.3f;
    check(computeVehicleInUse(in), "bridge speed > 0.2 -> in use");
    in.bridgeSpeedMs = 0.2f;
    check(!computeVehicleInUse(in), "bridge speed at 0.2 boundary -> not in use");
    in.bridgeSpeedValid = false;
    in.bridgeGearValid = false;
    in.bleClientCount = 0;
    check(!computeVehicleInUse(in), "awake bridge with invalid gear/speed and no phone -> not in use");

    // Bridgeless phone-only (BT board) still works.
    memset(&in, 0, sizeof(in));
    in.btOnlyBoard = true;
    in.bleClientCount = 1;
    check(computeVehicleInUse(in), "bridgeless BT board: phone -> in use");
    in.bleClientCount = 0;
    check(!computeVehicleInUse(in), "bridgeless BT board: no phone -> not in use");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
