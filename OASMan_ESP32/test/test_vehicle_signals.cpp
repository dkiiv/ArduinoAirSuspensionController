// Host tests for manifold vehicleSignals freshness / caution / motion latch (uses a tiny Arduino stub).
#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../src/vehicleSignals.h"

static unsigned long g_ms = 0;
unsigned long millis() { return g_ms; }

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

static can_bridge_report_t make_report(uint32_t seq, bool awake, bool speedValid, uint16_t speedMs10,
                                       bool gearValid, uint8_t gear, uint16_t sampleAge = 0)
{
    can_bridge_report_t r;
    memset(&r, 0, sizeof(r));
    r.version = CAN_REPORT_VERSION;
    r.flags = (awake ? CAN_REPORT_FLAG_AWAKE : 0) | (speedValid ? CAN_REPORT_FLAG_SPEED_VALID : 0) |
              (gearValid ? CAN_REPORT_FLAG_GEAR_VALID : 0);
    r.gear = gear;
    r.speed_ms10 = speedMs10;
    r.seq = seq;
    r.uptime_ms = seq;
    r.sample_age_ms = sampleAge;
    return r;
}

int main(void)
{
    printf("vehicleSignals: motion latch + sleep clear + caution\n");
    vehicleSignalsSetBridgeConnected(true);

    // Driving report latches motion.
    g_ms = 1000;
    vehicleSignalsOnReport(make_report(1, true, true, 2000, true, CAN_GEAR_D), g_ms);
    check(vehicleSignalsMotionUnresolved(), "awake + speed > 0.5 latches motion");
    check(vehicleSignalsCanCaution() == false, "healthy awake + valid speed is not caution");

    // Fresh awake report with invalid speed -> caution, latch kept.
    g_ms = 1200;
    vehicleSignalsOnReport(make_report(2, true, false, 0, false, CAN_GEAR_UNKNOWN), g_ms);
    check(vehicleSignalsCanCaution(), "awake + speed invalid is caution");
    check(vehicleSignalsMotionUnresolved(), "awake invalid-speed report does not clear the latch");

    // Gear not P keeps latch; wrong/invalid can't clear.
    g_ms = 1400;
    vehicleSignalsOnReport(make_report(3, true, true, 0, true, CAN_GEAR_N), g_ms);
    check(vehicleSignalsMotionUnresolved(), "gear N keeps the motion latch");
    g_ms = 1600;
    vehicleSignalsOnReport(make_report(4, true, true, 0, false, CAN_GEAR_UNKNOWN), g_ms);
    check(vehicleSignalsMotionUnresolved(), "invalid gear does not clear the latch");

    // Fresh parked report clears it.
    g_ms = 1800;
    vehicleSignalsOnReport(make_report(5, true, true, 0, true, CAN_GEAR_P), g_ms);
    check(!vehicleSignalsMotionUnresolved(), "fresh awake parked report (speed<=0.2, gear P) clears latch");

    // Latch again, then verify sleep timeout: fresh awake=0 reports for 30 s clear it.
    g_ms = 2000;
    vehicleSignalsOnReport(make_report(6, true, true, 2000, true, CAN_GEAR_D), g_ms);
    check(vehicleSignalsMotionUnresolved(), "motion latched again");
    g_ms = 10000;
    vehicleSignalsOnReport(make_report(7, false, false, 0, false, CAN_GEAR_UNKNOWN), g_ms);
    check(vehicleSignalsCanCaution(), "awake=0 while motion-latched is caution");
    check(vehicleSignalsMotionUnresolved(), "short sleep window does not clear the latch yet");
    g_ms = 31000; // 30 s after last awake (g_ms=1000/2000? last awake was 2000, quiet ~29 s)
    vehicleSignalsOnReport(make_report(8, false, false, 0, false, CAN_GEAR_UNKNOWN), g_ms);
    check(vehicleSignalsMotionUnresolved(), "29 s quiet still latched");
    g_ms = 32000; // > 30 s since last awake report (t=2000)
    vehicleSignalsOnReport(make_report(9, false, false, 0, false, CAN_GEAR_UNKNOWN), g_ms);
    check(!vehicleSignalsMotionUnresolved(), "30 s of fresh awake=0 reports clears the latch (car slept)");
    check(!vehicleSignalsCanCaution(), "fresh awake=0 after sleep timeout is not caution");

    // A bridge disconnect does NOT clear the latch.
    g_ms = 33000;
    vehicleSignalsOnReport(make_report(10, true, true, 2000, true, CAN_GEAR_D), g_ms);
    check(vehicleSignalsMotionUnresolved(), "latched before disconnect");
    vehicleSignalsOnBridgeDisconnect(g_ms);
    check(vehicleSignalsCanCaution(), "disconnect with a previously seen bridge is caution");
    g_ms = 73000; // long after disconnect, no reports
    check(vehicleSignalsMotionUnresolved(), "disconnect does not clear the motion latch");

    // Reconnect: a fresh asleep report after a long gap clears the latch (quiet timeout elapsed).
    // Use a smaller seq (bridge rebooted): disconnect reset accepts the first report after reconnect.
    vehicleSignalsSetBridgeConnected(true);
    g_ms = 74000;
    vehicleSignalsOnReport(make_report(1, false, false, 0, false, CAN_GEAR_UNKNOWN), g_ms);
    check(!vehicleSignalsMotionUnresolved(), "fresh asleep report after reconnect clears latch (quiet >= 30 s)");
    check(!vehicleSignalsCanCaution(), "fresh asleep report after reconnect is not caution");

    // Frozen seq must not advance history/clear anything.
    g_ms = 110000;
    vehicleSignalsOnReport(make_report(13, true, true, 2000, true, CAN_GEAR_D), g_ms);
    check(vehicleSignalsMotionUnresolved(), "latched before frozen-seq test");
    for (int i = 0; i < 100; i++)
    {
        g_ms += 500;
        vehicleSignalsOnReport(make_report(13, true, true, 0, true, CAN_GEAR_P), g_ms); // same seq
    }
    check(vehicleSignalsMotionUnresolved(), "frozen/repeated seq parked report does not clear latch");
    check(vehicleSignalsCanCaution(), "frozen seq is caution");
    // Older/out-of-order seq is not "advancing" either.
    g_ms += 500;
    vehicleSignalsOnReport(make_report(12, true, true, 0, true, CAN_GEAR_P), g_ms);
    check(vehicleSignalsMotionUnresolved(), "older seq does not clear latch / refresh history");
    check(vehicleSignalsCanCaution(), "older seq does not refresh freshness");

    // 32-bit seq wrap: near-max seq -> wrapped small seq is still advancing.
    vehicleSignalsOnBridgeDisconnect(g_ms);
    vehicleSignalsSetBridgeConnected(true);
    g_ms = 130000;
    vehicleSignalsOnReport(make_report(0xFFFFFF00u, true, true, 2000, true, CAN_GEAR_D), g_ms);
    check(vehicleSignalsMotionUnresolved(), "pre-wrap moving report latches");
    g_ms = 130100;
    vehicleSignalsOnReport(make_report(0x00000040u, true, true, 0, true, CAN_GEAR_P), g_ms);
    check(!vehicleSignalsMotionUnresolved() && !vehicleSignalsCanCaution(),
          "wrapped seq is accepted as advancing (parked report clears latch)");

    // Older seq inside the 1 s advance window must not overwrite the live snapshot or clear caution.
    vehicleSignalsOnBridgeDisconnect(g_ms);
    vehicleSignalsSetBridgeConnected(true);
    g_ms = 160000;
    vehicleSignalsOnReport(make_report(300, true, false, 0, false, CAN_GEAR_UNKNOWN), g_ms); // speed invalid
    g_ms = 160100;
    vehicleSignalsOnReport(make_report(299, true, true, 1000, true, CAN_GEAR_D), g_ms); // older, valid speed
    VehicleSignals o;
    memset(&o, 0, sizeof(o));
    check(vehicleSignalsGet(o) && !o.speedValid, "older seq within 1 s does not overwrite snapshot");
    check(vehicleSignalsCanCaution(), "older seq within 1 s does not clear caution");

    // End-to-end sample_age_ms budget.
    vehicleSignalsOnBridgeDisconnect(g_ms);
    vehicleSignalsSetBridgeConnected(true);
    g_ms = 170000;
    const bool accepted = vehicleSignalsOnReport(make_report(400, true, true, 100, true, CAN_GEAR_P, 900), g_ms);
    check(accepted && vehicleSignalsGet(o) && o.sampleAgeMs == 900, "sample_age 900 within budget accepted");
    g_ms = 170200;
    check(!vehicleSignalsGet(o) && vehicleSignalsCanCaution(), "end-to-end age >1 s rejected");
    g_ms = 170300;
    vehicleSignalsOnReport(make_report(401, true, true, 100, true, CAN_GEAR_P, 1200), g_ms);
    check(!vehicleSignalsGet(o) && vehicleSignalsCanCaution(), "sample_age >1 s rejected");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
