// Host regression tests for audit-9a fixes:
//   P2-9  no twist measurement/consumption while a stance sets absolute targets (ignoreTwist);
//         fresh twist adoption still runs after the stance ends, stance targets still applied.
//   P2-29 stale-source CANREPORT (advancing seq, sample_age_ms > 1 s) must not set/clear the
//         motion latch or refresh vehicleSignalsBridgeSeenRecently.
#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../src/heightHoldLogic.h"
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

static bool near(float a, float b, float eps = 0.01f) { return fabsf(a - b) <= eps; }

struct HhSim
{
    HeightHoldLogic logic;
    HeightHoldInputs in;
    HeightHoldOutputs out;
    uint32_t t = 0;

    HhSim()
    {
        memset(&in, 0, sizeof(in));
        in.enabled = true;
        in.inUse = true;
        in.speedValid = true;
        in.speedMs = 0.0f;
        in.heightMax = 100.0f;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            in.height[i] = 50.0f;
            in.pressure[i] = 85.0f;
            in.minRide[i] = 20.0f;
            in.targetPreset[i] = 50.0f;
        }
    }

    const HeightHoldOutputs &tick(uint32_t dt = 200)
    {
        t += dt;
        in.nowMs = t;
        logic.update(in, out);
        return out;
    }
};

static void test_stance_ignores_twist_adoption(void)
{
    printf("P2-9: no twist adoption during a stance, stance targets applied, re-adopt after\n");
    HhSim s;
    // Wake parked on a diagonal pattern while twist adoption is still pending (flat start would
    // reject or adopt; use a pure diagonal relative to the 50 % preset).
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.minRide[i] = 0.0f; // air-out stance exempts min ride
    s.in.height[0] = 45.0f;
    s.in.height[1] = 50.0f;
    s.in.height[2] = 50.0f;
    s.in.height[3] = 45.0f;
    s.tick(); // wake: adoption settle starts

    // Air-out stance engages inside the 1.5 s adopt settle: absolute target 0 %.
    s.in.ignoreTwist = true;
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.targetPreset[i] = 0.0f;
    s.tick();
    bool stanceApplied = s.out.state == HH_PARKED;
    for (int i = 0; i < HH_CORNERS; i++)
        stanceApplied = stanceApplied && s.out.want[i] && !s.out.onlyAirUp[i] && s.out.goal[i] == 0;
    check(stanceApplied, "stance targets applied while twist adoption is pending/ignored");

    for (int k = 0; k < 10; k++)
        s.tick(); // > 1.5 s with the stance active
    check(!s.logic.twistValid() && near(s.logic.twist(), 0.0f), "no twist measured/adopted during stance");

    // Stance ends while parked, back on preset 50 %. The diagonal is now a -2.5 % ground twist.
    s.in.ignoreTwist = false;
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.targetPreset[i] = 50.0f;
    for (int k = 0; k < 10; k++)
        s.tick(); // fresh 1.5 s settle then adopt
    check(s.logic.twistValid() && near(s.logic.twist(), -2.5f), "fresh twist adopted after stance ends");
}

static void test_stance_preserves_accepted_twist(void)
{
    printf("P2-9: an accepted twist survives Air out and subsequent stance end\n");
    HhSim s;
    s.in.height[0] = 45.0f; // pure -5 % diagonal vs preset 50
    s.in.height[1] = 55.0f;
    s.in.height[2] = 55.0f;
    s.in.height[3] = 45.0f;
    for (int k = 0; k < 10; k++)
        s.tick();
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f), "twist accepted before stance");

    // Air out: absolute target 0, corners reach 0 % during the stance.
    s.in.ignoreTwist = true;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        s.in.minRide[i] = 0.0f;
        s.in.targetPreset[i] = 0.0f;
        s.in.height[i] = 0.0f;
        s.in.pressure[i] = 0.0f;
    }
    for (int k = 0; k < 10; k++)
        s.tick(); // > 1.5 s so an unwanted re-request would have re-measured
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f),
          "accepted twist not consumed or re-measured during Air out");

    // Stance ends on the same spot, back on preset 50 % with all corners lifted to min ride + 1.
    s.in.ignoreTwist = false;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        s.in.minRide[i] = 20.0f;
        s.in.targetPreset[i] = 50.0f;
        s.in.height[i] = 21.0f;
        s.in.pressure[i] = 40.0f;
    }
    s.tick();
    check(s.out.goal[0] == 45 && s.out.goal[1] == 55 && s.out.goal[2] == 55 && s.out.goal[3] == 45,
          "targets after stance = preset +/- accepted twist");
    for (int k = 0; k < 10; k++)
        s.tick(); // > 1.5 s: no re-measurement flattens the twist
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f) &&
              s.out.goal[0] == 45 && s.out.goal[1] == 55 && s.out.goal[2] == 55 && s.out.goal[3] == 45,
          "accepted twist and twist targets survive after the stance");
}

static can_bridge_report_t make_report(uint32_t seq, bool awake, bool speedValid, uint16_t speedMs10,
                                       bool gearValid, uint8_t gear, uint16_t sampleAge)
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

static void test_stale_source_reports(void)
{
    printf("P2-29: stale-source reports do not touch latch/history\n");
    g_ms = 1000;
    vehicleSignalsSetBridgeConnected(true); // connectedAt = 1000

    // First report has an advancing seq (bridge just connected) but a stale source sample.
    g_ms = 2000;
    const bool acceptedMove =
        vehicleSignalsOnReport(make_report(1, true, true, 2000, true, CAN_GEAR_D, 1200), g_ms);
    check(!acceptedMove, "stale-source moving report rejected");
    check(!vehicleSignalsMotionUnresolved(), "stale-source moving report does not set the motion latch");
    g_ms = 2500;
    check(!vehicleSignalsBridgeSeenRecently(1000),
          "stale-source report does not refresh vehicleSignalsBridgeSeenRecently");

    // Fresh driving report latches motion.
    g_ms = 3000;
    check(vehicleSignalsOnReport(make_report(2, true, true, 2000, true, CAN_GEAR_D, 0), g_ms),
          "fresh driving report accepted");
    check(vehicleSignalsMotionUnresolved(), "fresh driving report latches motion");

    // Advancing seq, fresh-looking parked data, but stale source: must not clear the latch.
    g_ms = 4000;
    check(!vehicleSignalsOnReport(make_report(3, true, true, 0, true, CAN_GEAR_P, 1200), g_ms),
          "stale-source parked report rejected");
    check(vehicleSignalsMotionUnresolved(), "stale-source parked report does not clear the motion latch");

    // Stale-source asleep report after >30 s quiet: must not clear the latch via the sleep timeout,
    // and must not refresh the bridge-seen timestamp.
    g_ms = 35000;
    check(!vehicleSignalsBridgeSeenRecently(1000), "bridge-seen timestamp still from the fresh report");
    check(!vehicleSignalsOnReport(make_report(4, false, false, 0, false, CAN_GEAR_UNKNOWN, 1200), g_ms),
          "stale-source asleep report rejected");
    check(vehicleSignalsMotionUnresolved(), "stale-source asleep report does not clear the motion latch");
}

int main(void)
{
    test_stance_ignores_twist_adoption();
    test_stance_preserves_accepted_twist();
    test_stale_source_reports();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
