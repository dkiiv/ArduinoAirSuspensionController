// Host tests for the height-hold logic (no Arduino needed). Build & run: ./run_tests.sh
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../src/heightHoldLogic.h"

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

struct Sim
{
    HeightHoldLogic logic;
    HeightHoldInputs in;
    uint32_t t = 0;
    HeightHoldOutputs last;

    Sim()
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
        logic.update(in, last);
        return last;
    }

    void run(int ticks, uint32_t dt = 200)
    {
        for (int i = 0; i < ticks; i++)
            tick(dt);
    }

    static bool anyWant(const HeightHoldOutputs &o)
    {
        for (int i = 0; i < HH_CORNERS; i++)
            if (o.want[i])
                return true;
        return false;
    }

    // Simulate a wheel batch reaching the requested goals and settling afterwards.
    void applyAndSettle(int settleTicks = 14)
    {
        if (anyWant(last))
        {
            for (int i = 0; i < HH_CORNERS; i++)
            {
                if (!last.want[i])
                    continue;
                float old = in.height[i];
                float goal = (float)last.goal[i];
                in.height[i] = goal;
                float dh = goal - old;
                in.pressure[i] += dh * 0.6f; // filling raises pressure, venting lowers it
            }
            in.anyActive = true;
            tick();
            in.anyActive = false;
            run(settleTicks);
        }
        else
        {
            run(settleTicks);
        }
    }
};

static void test_flat_hold(void)
{
    printf("parked flat hold\n");
    Sim s;
    s.run(12);
    check(!Sim::anyWant(s.last) && s.last.state == HH_PARKED, "flat at target: no action, state parked");
}

static void test_load_detection(void)
{
    printf("loading detection (height down + pressure up)\n");
    Sim s;
    s.run(22); // establish references
    // rear axle loaded: indices 1 (REAR_PASSENGER) and 3 (REAR_DRIVER)
    s.in.height[1] = 44.0f;
    s.in.height[3] = 44.0f;
    s.in.pressure[1] = 90.0f;
    s.in.pressure[3] = 90.0f;
    s.tick();
    check(s.last.want[1] && s.last.want[3] && !s.last.want[0] && !s.last.want[2], "loaded rear corners request fill");
    check(s.last.goal[1] == 50 && s.last.goal[3] == 50, "fill goals are the preset target height");
    check(s.last.reason[1] == HH_REASON_LOAD && s.last.reason[3] == HH_REASON_LOAD, "classified as load (pressure rose)");
    check(!s.last.leakNoted[1] && !s.last.leakNoted[3], "load is not flagged as a leak");
    s.applyAndSettle();
    check(!Sim::anyWant(s.last) && s.last.state == HH_PARKED, "settled after refill, no further action");
}

static void test_leak_while_off(void)
{
    printf("leak while vehicle OFF: noted, no air until ON\n");
    Sim s;
    s.run(22);
    s.in.inUse = false;
    s.tick(); // snapshot off baseline
    s.in.height[3] = 43.0f; // REAR_DRIVER leaks 7 %
    s.in.pressure[3] = 80.0f;
    bool sawEvent = false, sawWant = false;
    for (int i = 0; i < 10; i++)
    {
        s.tick();
        sawEvent |= s.last.leakEvent[3];
        sawWant |= Sim::anyWant(s.last);
    }
    check(s.last.state == HH_OFF, "state OFF while not in use");
    check(!sawWant, "no valve request while OFF (even below target)");
    check(sawEvent && s.last.leakNoted[3], "leak noted on REAR_DRIVER");
    check(!s.last.leakNoted[0] && !s.last.leakNoted[1] && !s.last.leakNoted[2], "other corners not flagged");
    // Vehicle turns ON: corner is lifted immediately (no long cooldown wait)
    s.in.inUse = true;
    bool filled = false;
    int goal = -1;
    for (int i = 0; i < 12 && !filled; i++)
    {
        s.tick();
        if (s.last.want[3])
        {
            filled = true;
            goal = s.last.goal[3];
        }
    }
    check(filled && goal == 50, "on ON the leaking corner is filled to target");

    // A goal still running when the car goes off must not create a false leak note.
    Sim q;
    q.run(22);
    q.in.inUse = false;
    q.in.anyActive = true;
    q.in.height[3] = 40.0f;
    q.in.pressure[3] = 80.0f;
    q.tick();
    check(!q.last.leakEvent[3] && !q.last.leakNoted[3], "in-flight goal while going OFF does not flag a leak");
    q.in.anyActive = false;
    q.tick(); // snapshot at the settled reading
    q.in.height[3] = 35.0f;
    q.in.pressure[3] = 79.0f;
    bool sawLate = false;
    for (int i = 0; i < 3; i++)
    {
        q.tick();
        sawLate |= q.last.leakEvent[3];
    }
    check(sawLate && !Sim::anyWant(q.last), "leak after the OFF snapshot is still noted with no air");

    // Fresh boot while already leaking below min ride, still OFF: leak noted, no action.
    Sim b;
    b.run(22);
    b.in.inUse = false;
    b.tick();
    b.in.height[2] = 18.0f; // FRONT_DRIVER below min ride 20
    b.in.pressure[2] = 84.0f;
    bool sawMinEvent = false;
    for (int i = 0; i < 3; i++)
    {
        b.tick();
        sawMinEvent |= b.last.leakEvent[2];
    }
    check(!Sim::anyWant(b.last) && b.last.leakNoted[2] && sawMinEvent, "below min ride while OFF: noted, no air");
}

static void test_load_while_off(void)
{
    printf("load while OFF: not a leak, no action, corrected on ON\n");
    Sim s;
    s.run(12);
    s.in.inUse = false;
    s.tick();
    s.in.height[1] = 44.0f;
    s.in.height[3] = 44.0f;
    s.in.pressure[1] = 92.0f;
    s.in.pressure[3] = 92.0f;
    for (int i = 0; i < 10; i++)
        s.tick();
    check(!s.last.leakEvent[1] && !s.last.leakEvent[3] && !Sim::anyWant(s.last),
          "pressure rise while dropping = load, not leak; no air while OFF");
    s.in.inUse = true;
    bool filledRear = false;
    for (int i = 0; i < 14; i++)
    {
        s.tick();
        if (s.last.want[1] && s.last.want[3] && s.last.goal[1] == 50 && s.last.goal[3] == 50)
            filledRear = true;
    }
    check(filledRear, "when ON the loaded corners are filled back to target");
}

static void driveToParkOnTwist(Sim &s)
{
    // Drive, then stop on a twisted spot: (FP,RD) low / (RP,FD) high = 5 % twist.
    s.run(22); // parked flat baseline
    s.in.speedMs = 10.0f;
    s.run(10);
    s.in.speedMs = 0.0f;
    s.in.height[0] = 45.0f;
    s.in.height[3] = 45.0f;
    s.in.height[1] = 55.0f;
    s.in.height[2] = 55.0f;
    s.run(30); // stop settle 2.5 s + twist adopt settle 1.5 s
    s.run(20); // baseline the pressure references at the twisted targets
}

static void test_twist_parking(void)
{
    printf("uneven ground (cross-wheel twist) accepted, not leveled\n");
    Sim s;
    driveToParkOnTwist(s);
    check(s.last.state == HH_PARKED, "parked after stopping");
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f), "measured ground twist = -5 %");
    check(!Sim::anyWant(s.last), "no fill/vent on the twisted corners");
    s.run(10);
    check(!Sim::anyWant(s.last), "still no action while parked on the twist");

    // Load on the twisted spot: rear corners drop with pressure rise -> fill to preset+twist targets
    s.in.height[1] = 50.0f; // RP target 55
    s.in.height[3] = 40.0f; // RD target 45
    s.in.pressure[1] = 89.0f;
    s.in.pressure[3] = 89.0f;
    s.tick();
    check(s.last.want[1] && s.last.goal[1] == 55 && s.last.want[3] && s.last.goal[3] == 45,
          "loaded corners filled to preset + twist targets");
    check(s.last.reason[1] == HH_REASON_LOAD && s.last.reason[3] == HH_REASON_LOAD, "classified as load");
    s.applyAndSettle();
    check(!Sim::anyWant(s.last) && s.last.state == HH_PARKED, "twisted spot held after refill");
}

static void test_twist_plus_plane(void)
{
    printf("twisted spot AND plane low: accept twist, correct plane\n");
    Sim s;
    s.run(22);
    s.in.speedMs = 10.0f;
    s.run(10);
    s.in.speedMs = 0.0f;
    // -5 % twist plus the whole car 6 % below the preset plane
    s.in.height[0] = 39.0f; // FP target 45
    s.in.height[3] = 39.0f; // RD target 45
    s.in.height[1] = 49.0f; // RP target 55
    s.in.height[2] = 49.0f; // FD target 55
    bool saw = false;
    HeightHoldOutputs hit = {};
    for (int i = 0; i < 40 && !saw; i++)
    {
        s.tick();
        if (s.last.want[0] && s.last.want[1] && s.last.want[2] && s.last.want[3])
        {
            saw = true;
            hit = s.last;
        }
    }
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f), "twist accepted even with a plane offset");
    check(saw && hit.goal[0] == 45 && hit.goal[1] == 55 && hit.goal[2] == 55 && hit.goal[3] == 45,
          "plane raised to preset + twist targets (no pure leveling)");
}

static void test_preset_while_driving(void)
{
    printf("preset change while driving\n");
    Sim s;
    s.run(12);
    s.in.speedMs = 20.0f;
    s.run(5); // only 1 s into the drive (inside the 8 s settle window)
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.targetPreset[i] = 70.0f;
    s.tick();
    check(s.last.want[0] && s.last.want[1] && s.last.want[2] && s.last.want[3], "preset change applies while driving");
    check(s.last.goal[0] == 70 && s.last.goal[3] == 70, "goals are the new preset height");
    check(s.last.reason[0] == HH_REASON_PRESET, "reason = preset change");
    check(s.last.state == HH_DRIVING, "state driving");
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = 70.0f;
    s.in.anyActive = true;
    s.tick();
    s.in.anyActive = false;
    s.run(15);
    check(!Sim::anyWant(s.last), "settled at new preset while driving");
}

static void test_preset_while_parked_on_twist(void)
{
    printf("preset change while parked on a twist spot\n");
    Sim s;
    driveToParkOnTwist(s);
    float goals[HH_CORNERS] = {60, 60, 60, 60};
    bool adjusted = s.logic.adjustTargetsForPresetLoad(goals);
    check(adjusted, "preset load adjusts goals for the accepted twist");
    check(goals[0] == 55 && goals[3] == 55 && goals[1] == 65 && goals[2] == 65,
          "goals = preset 60 + twist (-5/+5) per corner");
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.targetPreset[i] = 60.0f;
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = goals[i];
    s.in.anyActive = true;
    s.tick();
    s.in.anyActive = false;
    s.run(15);
    check(!Sim::anyWant(s.last), "holds new preset on the twist without leveling it");
    check(near(s.logic.twist(), -5.0f), "twist unchanged by preset change");
}

static void test_stance_adjust_twist_sync(void)
{
    printf("preset load adjust: ignoreTwist synced across stance end\n");
    Sim s;
    driveToParkOnTwist(s);
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f), "twist accepted before stance test");

    // Active stance: update() cached ignoreTwist=true -> preset goals are NOT twist-adjusted.
    s.in.ignoreTwist = true;
    s.tick();
    float goals[HH_CORNERS] = {60, 60, 60, 60};
    bool adjusted = s.logic.adjustTargetsForPresetLoad(goals);
    check(!adjusted && goals[0] == 60 && goals[1] == 60 && goals[2] == 60 && goals[3] == 60,
          "active stance: adjust refused, goals flat");

    // Stance ended (loader calls setIgnoreTwist(false) after stanceEndForPresetLoad) without
    // waiting for the next height-hold tick: adjust must immediately apply the twist again.
    s.logic.setIgnoreTwist(false);
    goals[0] = goals[1] = goals[2] = goals[3] = 60;
    adjusted = s.logic.adjustTargetsForPresetLoad(goals);
    check(adjusted && goals[0] == 55 && goals[3] == 55 && goals[1] == 65 && goals[2] == 65,
          "ended stance: adjust applies twist immediately (no wait for tick)");

    // Reverse direction: cached false, setter true must refuse even before the next tick.
    Sim t;
    driveToParkOnTwist(t);
    t.tick();
    check(t.logic.adjustTargetsForPresetLoad(goals), "no stance: adjust applies twist");
    t.logic.setIgnoreTwist(true);
    float g2[HH_CORNERS] = {60, 60, 60, 60};
    check(!t.logic.adjustTargetsForPresetLoad(g2) && g2[0] == 60, "setter true: adjust refused immediately");
}

static void test_driving_hold(void)
{
    printf("driving hold\n");
    Sim s;
    s.run(22);
    s.in.speedMs = 20.0f;
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = 45.0f; // 5 % low while rolling
    bool sawEarly = false;
    for (int i = 0; i < 20; i++)
    {
        s.tick();
        sawEarly |= Sim::anyWant(s.last);
    }
    check(!sawEarly, "no hold correction during the first 8 s of driving");
    bool sawFill = false;
    HeightHoldOutputs hit = {};
    for (int i = 0; i < 40 && !sawFill; i++)
    {
        s.tick();
        if (s.last.want[0] && s.last.want[1] && s.last.want[2] && s.last.want[3])
        {
            sawFill = true;
            hit = s.last;
        }
    }
    check(sawFill, "low while driving -> fill all corners");
    check(hit.goal[0] == 50 && hit.reason[0] == HH_REASON_HOLD, "fill goal = preset, reason = hold");
    check(s.last.state == HH_DRIVING, "state driving");
}

static void test_min_ride_floor(void)
{
    printf("min-ride hard floor while ON\n");
    Sim s;
    s.in.height[0] = 16.0f; // below min ride 20 at boot
    s.in.pressure[0] = 70.0f;
    s.tick();
    check(s.last.want[0] && s.last.goal[0] == 50 && s.last.reason[0] == HH_REASON_MIN_RIDE,
          "corner below min ride -> immediate fill to target");
}

static void test_thermal_and_unload(void)
{
    printf("above target: vent whenever height is high; pressure rise alone ignored\n");
    Sim s;
    s.run(22); // refs at 50 % / 85 psi

    // Pressure up without a height change (thermal, no height effect): nothing to do.
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.pressure[i] = 95.0f;
    s.run(4);
    check(!Sim::anyWant(s.last), "pressure rise without height change: no vent, no fill");

    // Height + pressure both up (thermal expansion raising the car): vent back to target.
    for (int i = 0; i < HH_CORNERS; i++)
    {
        s.in.height[i] = 54.0f;
        s.in.pressure[i] = 92.0f;
    }
    bool sawThermalVent = false;
    HeightHoldOutputs hit = {};
    for (int i = 0; i < 8 && !sawThermalVent; i++)
    {
        s.tick();
        if (s.last.want[0])
        {
            sawThermalVent = true;
            hit = s.last;
        }
    }
    check(sawThermalVent && hit.goal[0] == 50 && hit.reason[0] == HH_REASON_HIGH,
          "hot bags (height up + pressure up): vent to target");

    // Fresh sim for unload: height up, pressure down -> vent to target.
    Sim u;
    u.run(22);
    for (int i = 0; i < HH_CORNERS; i++)
    {
        u.in.height[i] = 54.0f;
        u.in.pressure[i] = 80.0f;
    }
    bool sawUnloadVent = false;
    for (int i = 0; i < 8 && !sawUnloadVent; i++)
    {
        u.tick();
        if (u.last.want[0] && u.last.goal[0] == 50 && u.last.reason[0] == HH_REASON_HIGH)
            sawUnloadVent = true;
    }
    check(sawUnloadVent, "unloaded (height up, pressure not up): vent to target");
}

static void test_active_and_cooldown(void)
{
    printf("manual activity + cooldown\n");
    Sim s;
    s.run(12);
    s.in.height[3] = 43.0f;
    s.in.pressure[3] = 84.0f;
    s.tick();
    check(s.last.want[3], "first correction requested");
    s.tick();
    check(!Sim::anyWant(s.last), "cooldown blocks an immediate second batch");

    Sim m;
    m.run(12);
    m.in.height[3] = 43.0f;
    m.in.pressure[3] = 84.0f;
    m.tick();
    check(m.last.want[3], "wants fill before manual activity");
    m.in.anyActive = true;
    m.tick();
    check(!Sim::anyWant(m.last), "no requests while a wheel/valve is active");
    m.in.anyActive = false;
    m.tick();
    check(!Sim::anyWant(m.last), "grace period after activity ends");
}

static void test_can_caution(void)
{
    printf("CAN bridge lost: caution (fill-only, never auto vent)\n");
    Sim s;
    s.run(22);
    s.in.speedMs = 20.0f;
    s.run(15);
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = 56.0f; // high while driving
    s.in.canCaution = true;     // bridge dropped
    bool sawWant = false;
    for (int i = 0; i < 20; i++)
    {
        s.tick();
        sawWant |= Sim::anyWant(s.last);
    }
    check(s.last.state == HH_CAUTION, "state CAUTION when CAN data is lost");
    check(!sawWant, "no automatic vent/correction while high in caution");
    s.in.height[2] = 18.0f; // below min ride 20
    bool lifted = false;
    int goal = -1;
    for (int i = 0; i < 12 && !lifted; i++)
    {
        s.tick();
        if (s.last.want[2])
        {
            lifted = true;
            goal = s.last.goal[2];
        }
    }
    check(lifted && goal == 50, "min-ride floor still lifts in caution (air up only)");
    // CAN data returns: normal driving hold resumes
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = 45.0f;
    s.in.speedMs = 20.0f;
    s.in.canCaution = false;
    s.in.anyActive = true;
    s.tick();
    s.in.anyActive = false;
    bool resumed = false;
    for (int i = 0; i < 50 && !resumed; i++)
    {
        s.tick();
        if (s.last.want[0] && s.last.want[1] && s.last.want[2] && s.last.want[3])
            resumed = true;
    }
    check(resumed && s.last.state == HH_DRIVING, "driving hold resumes after CAN returns");

    // Caution on a twisted pattern: no twist adoption, no vent on the high corners, low corners
    // may still be filled air-up-only (height hold works bridgeless as long as it never vents).
    Sim t;
    t.in.canCaution = true;
    t.in.height[0] = 45.0f;
    t.in.height[3] = 45.0f;
    t.in.height[1] = 55.0f;
    t.in.height[2] = 55.0f;
    bool sawLowFill = false, sawHighWant = false, lowOnlyAirUp = true;
    for (int i = 0; i < 25; i++)
    {
        t.tick();
        if (t.last.want[0] || t.last.want[3])
        {
            sawLowFill = true;
            if (!t.last.onlyAirUp[0] || !t.last.onlyAirUp[3])
                lowOnlyAirUp = false;
        }
        if (t.last.want[1] || t.last.want[2])
            sawHighWant = true;
    }
    check(t.last.state == HH_CAUTION && !t.logic.twistValid() && sawLowFill && lowOnlyAirUp && !sawHighWant,
          "caution: no twist adoption; low corners air-up only, high corners never vented");
}

static void test_min_ride_safe_goals(void)
{
    printf("min-ride: safe air-up-only goals (low preset, twist, caution)\n");
    Sim s;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        s.in.targetPreset[i] = 10.0f;
        s.in.height[i] = 18.0f;
        s.in.pressure[i] = 60.0f;
    }
    s.tick();
    check(s.last.want[0] && s.last.onlyAirUp[0] && s.last.goal[0] >= 21 && s.last.goal[0] > s.in.height[0],
          "low preset: min-ride goal clamped to floor/current, not 10");
    check(s.last.reason[0] == HH_REASON_MIN_RIDE, "low preset: reason min-ride");

    // Twisted pattern accepted, then corner below min ride: goal is floor, not twist target below floor.
    Sim t;
    t.in.height[0] = 70.0f;
    t.in.height[1] = 30.0f;
    t.in.height[2] = 30.0f;
    t.in.height[3] = 70.0f;
    t.run(10);
    check(t.logic.twistValid(), "twist accepted before min-ride change");
    t.in.minRide[1] = 40.0f;
    t.in.minRide[2] = 40.0f;
    t.in.height[1] = 38.0f;
    t.in.height[2] = 38.0f;
    bool saw = false;
    for (int i = 0; i < 10 && !saw; i++)
    {
        t.tick();
        if (t.last.want[1])
        {
            saw = true;
            check(t.last.onlyAirUp[1] && t.last.goal[1] >= 41 && t.last.reason[1] == HH_REASON_MIN_RIDE,
                  "twist + low corner: min-ride goal >= floor and air-up only");
        }
    }
    check(saw, "twist + low corner: fill requested");

    // CAUTION: same clamp applies, never a descent.
    Sim c;
    c.in.canCaution = true;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        c.in.targetPreset[i] = 10.0f;
        c.in.height[i] = 18.0f;
        c.in.pressure[i] = 60.0f;
    }
    c.tick();
    check(c.last.state == HH_CAUTION && c.last.want[0] && c.last.onlyAirUp[0] && c.last.goal[0] >= 21,
          "caution min-ride: clamped goal, air-up only");
}

static void test_no_speed_is_caution(void)
{
    printf("missing speed evidence = caution (fill only, never auto vent)\n");
    Sim s;
    s.in.speedValid = false; // bridge absent / no speed yet
    s.in.canCaution = false;
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = 70.0f; // high
    bool saw = false;
    for (int i = 0; i < 25; i++)
    {
        s.tick();
        saw |= Sim::anyWant(s.last);
    }
    check(s.last.state == HH_CAUTION && !saw, "no speed valid: caution, no vent");
    s.in.height[0] = 18.0f;
    s.in.minRide[0] = 20.0f;
    bool lifted = false;
    for (int i = 0; i < 8 && !lifted; i++)
    {
        s.tick();
        if (s.last.want[0])
        {
            lifted = true;
            check(s.last.onlyAirUp[0] && s.last.goal[0] >= 21, "no speed: min-ride lift, air-up only");
        }
    }
    check(lifted, "no speed: min-ride lift requested");

    // Bridgeless (no speed evidence, no bridge seen): below-target leveling still fills air-up-only.
    Sim b;
    b.in.speedValid = false;
    b.in.canCaution = false;
    b.in.height[1] = 42.0f; // 8 % below preset 50
    bool filled = false;
    for (int i = 0; i < 10 && !filled; i++)
    {
        b.tick();
        if (b.last.want[1])
        {
            filled = true;
            check(b.last.state == HH_CAUTION && b.last.onlyAirUp[1] && b.last.goal[1] == 50,
                  "bridgeless low corner: air-up-only hold fill to preset");
        }
    }
    check(filled, "bridgeless low corner fill requested");
    // ...while a high corner in the same mode is never vented.
    Sim h;
    h.in.speedValid = false;
    h.in.canCaution = false;
    h.in.height[2] = 62.0f;
    bool vented = false;
    for (int i = 0; i < 25; i++)
    {
        h.tick();
        if (h.last.want[2] && !h.last.onlyAirUp[2])
            vented = true;
    }
    check(h.last.state == HH_CAUTION && !vented, "bridgeless high corner: never auto vented");
}

static void test_twist_edge_cases(void)
{
    printf("twist adoption edge cases\n");
    // Single-corner 4.8% drop must not be mistaken for ground twist.
    Sim s;
    s.in.height[3] = 45.2f;
    bool corrected = false;
    for (int i = 0; i < 14 && !corrected; i++)
    {
        s.tick();
        if (s.last.want[3] && s.last.goal[3] == 50 && s.last.onlyAirUp[3])
            corrected = true;
    }
    check(!s.logic.twistValid(), "single-corner drop rejected as twist");
    check(corrected, "single-corner drop corrected to preset");

    // Below-min corner on a twisted stop: lift, then re-adopt twist (no flattening).
    Sim t;
    t.in.height[0] = 70.0f;
    t.in.height[1] = 30.0f;
    t.in.height[2] = 30.0f;
    t.in.height[3] = 70.0f;
    t.in.minRide[1] = 40.0f;
    t.in.minRide[2] = 40.0f;
    t.tick();
    check(t.last.want[1] && t.last.want[2] && t.last.onlyAirUp[1], "below-min twisted corner lifts first");
    t.in.anyActive = true;
    t.tick();
    t.in.height[1] = 51.0f;
    t.in.height[2] = 51.0f;
    t.in.anyActive = false;
    t.run(20);
    check(t.logic.twistValid(), "twist re-adopted after min-ride lift");
    check(!Sim::anyWant(t.last), "no flattening of the twisted spot afterwards");
}

static void test_off_load_then_leak(void)
{
    printf("OFF: load then leak still flagged\n");
    Sim s;
    s.run(22);
    s.in.inUse = false;
    s.tick();
    s.in.height[3] = 44.0f; // loaded while off (pressure rises)
    s.in.pressure[3] = 95.0f;
    for (int i = 0; i < 25; i++)
        s.tick(); // >4 s stable -> OFF baseline refreshed
    check(!s.last.leakNoted[3], "OFF load is not a leak");
    s.in.height[3] = 35.0f; // leak after load
    s.in.pressure[3] = 87.0f;
    bool sawEvent = false;
    for (int i = 0; i < 5; i++)
    {
        s.tick();
        sawEvent |= s.last.leakEvent[3];
    }
    check(sawEvent && s.last.leakNoted[3], "leak after OFF load flagged");
    check(!Sim::anyWant(s.last), "no actuation while OFF");
}

static void test_reenable_cleanup(void)
{
    printf("disable/re-enable: no stale preset bypass\n");
    Sim s;
    s.run(12);
    s.in.targetPreset[0] = s.in.targetPreset[1] = s.in.targetPreset[2] = s.in.targetPreset[3] = 60.0f;
    s.in.enabled = false;
    s.tick();
    s.in.enabled = true;
    bool sawWant = false;
    HeightHoldOutputs hit = {};
    for (int i = 0; i < 15 && !sawWant; i++)
    {
        s.tick();
        if (s.last.want[0])
        {
            sawWant = true;
            hit = s.last;
        }
    }
    check(sawWant, "after re-enable, low vs preset requests fill");
    check(hit.reason[0] != HH_REASON_PRESET && hit.onlyAirUp[0] && hit.goal[0] == 60,
          "re-enabled hold uses normal reason, not stale preset bypass");
}

static void test_min_ride_during_activity(void)
{
    printf("min-ride evaluated during wheel activity (normal + caution)\n");
    Sim s;
    s.run(22);
    s.in.anyActive = true;
    s.in.height[0] = 18.0f; // below min ride 20 while another wheel/goal is active
    s.tick();
    check(s.last.want[0] && s.last.onlyAirUp[0] && s.last.goal[0] >= 21 && s.last.reason[0] == HH_REASON_MIN_RIDE,
          "normal: min-ride emits immediate air-up-only fill despite anyActive");

    Sim c;
    c.run(22);
    c.in.canCaution = true;
    c.in.anyActive = true;
    c.in.height[0] = 18.0f;
    c.tick();
    check(c.last.state == HH_CAUTION && c.last.want[0] && c.last.onlyAirUp[0] && c.last.goal[0] >= 21,
          "caution: min-ride emits immediate air-up-only fill despite anyActive");
}

static void test_twist_off_on_and_creep(void)
{
    printf("twist reset across OFF->ON and no adoption while creeping\n");
    Sim s;
    s.in.height[0] = 45.0f;
    s.in.height[3] = 45.0f;
    s.in.height[1] = 55.0f;
    s.in.height[2] = 55.0f;
    s.run(12);
    check(s.logic.twistValid() && near(s.logic.twist(), -5.0f, 0.1f), "twist accepted while parked on diagonal");
    s.in.inUse = false;
    for (int i = 0; i < 10; i++)
        s.tick();
    check(!s.logic.twistValid(), "OFF clears accepted ground twist");
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.height[i] = 50.0f;
    s.in.inUse = true;
    s.run(12);
    check(!s.logic.twistValid(), "flat wake re-measure does not restore the old twist");
    check(s.last.goal[0] == 50 && s.last.goal[1] == 50 && s.last.goal[2] == 50 && s.last.goal[3] == 50,
          "wake on flat uses flat preset targets (no stale twist offsets)");

    Sim c;
    c.in.speedMs = 0.4f; // creeping: below drive threshold 0.5, above stop 0.2
    c.in.height[0] = 45.0f;
    c.in.height[3] = 45.0f;
    c.in.height[1] = 55.0f;
    c.in.height[2] = 55.0f;
    c.run(15);
    check(!c.logic.twistValid() && c.last.state == HH_PARKED, "no twist adoption while creeping 0.2-0.5 m/s");
    c.in.speedMs = 0.1f; // stopped
    c.run(15);
    check(c.logic.twistValid() && near(c.logic.twist(), -5.0f, 0.1f), "twist adopted once stopped (<0.2 m/s)");
}

static void test_stop_timer_hysteresis(void)
{
    printf("stop timer resets when speed re-enters the 0.2-0.5 m/s band\n");
    Sim s;
    s.in.speedMs = 2.0f;
    s.run(15);
    check(s.logic.driving(), "driving after high speed");
    s.in.speedMs = 0.1f;
    s.run(5); // 1.0 s < 0.2
    check(s.logic.driving(), "1 s at <0.2 still driving");
    s.in.speedMs = 0.3f;
    s.run(2); // 0.4 s in hysteresis band resets stop timer
    s.in.speedMs = 0.1f;
    s.run(7); // 1.4 s continuous <0.2 (old timer would have parked at 2.8 s total)
    check(s.logic.driving(), "hysteresis band reset prevents early park");
    s.run(7); // total 2.6 s continuous <0.2
    check(!s.logic.driving(), "2.5 s continuous <0.2 parks");
}

static void test_stop_pause_hysteresis(void)
{
    printf("driving corrections stay paused while stopping through the 0.2-0.5 band\n");
    Sim p;
    p.in.speedMs = 2.0f;
    p.run(10);
    p.in.height[0] = 90.0f;
    bool got = false;
    for (int i = 0; i < 40 && !got; i++)
    {
        p.tick();
        if (p.last.want[0])
            got = true;
    }
    check(got, "high corner corrected while driving");
    p.in.speedMs = 0.1f;
    p.run(5); // 1.0 s stopping (<0.2)
    check(!p.last.want[0], "no correction while stopping (<0.2)");
    p.in.speedMs = 0.3f;
    p.run(12); // 2.4 s in hysteresis band; stop timer reset but pause persists
    check(!p.last.want[0], "no correction in hysteresis stop band");
    p.in.speedMs = 2.0f;
    p.tick();
    check(p.last.want[0], "correction resumes above drive threshold");

    // Dropping directly from >0.5 m/s into the 0.2-0.5 m/s band also sets the stop-pause.
    Sim q;
    q.in.speedMs = 2.0f;
    q.run(10);
    q.in.height[0] = 90.0f;
    bool gotQ = false;
    for (int i = 0; i < 40 && !gotQ; i++)
    {
        q.tick();
        if (q.last.want[0])
            gotQ = true;
    }
    q.in.speedMs = 0.3f;
    bool sawInBand = false;
    for (int i = 0; i < 15; i++) // 3 s > cooldown: pause (not cooldown) must hold
    {
        q.tick();
        sawInBand |= q.last.want[0];
    }
    check(gotQ && !sawInBand, "direct >0.5 -> 0.2-0.5 band pauses corrections");
    q.in.speedMs = 2.0f;
    q.tick();
    check(q.last.want[0], "correction resumes after the band when speed exceeds 0.5");
}

static void test_floor_and_caution_twist(void)
{
    printf("floor clamp + stale twist cleared on CAUTION\n");
    // Preset below min ride (0 %, min ride 20): the hold must never target/vent below the floor.
    Sim s;
    for (int i = 0; i < HH_CORNERS; i++)
        s.in.targetPreset[i] = 0.0f;
    bool belowFloor = false, sawWant = false;
    for (int k = 0; k < 30; k++)
    {
        s.tick();
        for (int i = 0; i < HH_CORNERS; i++)
            if (s.last.want[i])
            {
                sawWant = true;
                if (s.last.goal[i] < 21)
                    belowFloor = true;
            }
    }
    check(sawWant && !belowFloor, "below-floor preset: all goals clamped to min ride + 1 (no vent cycle)");

    // Twist accepted at spot A must not survive a CAUTION gap (car may have moved): re-measured flat.
    Sim t;
    driveToParkOnTwist(t);
    check(t.logic.twistValid() && near(t.logic.twist(), -5.0f), "twist accepted at spot A");
    t.in.canCaution = true;
    t.in.speedValid = false;
    for (int i = 0; i < HH_CORNERS; i++)
        t.in.height[i] = 50.0f; // flat spot B
    t.run(20);
    t.in.canCaution = false;
    t.in.speedValid = true;
    t.in.speedMs = 0.0f;
    t.run(20);
    check(!t.logic.twistValid() && t.last.goal[0] == 50 && t.last.goal[1] == 50,
          "after CAUTION: stale twist dropped, flat targets re-measured");
}

static void test_min_ride_no_starvation(void)
{
    printf("min-ride blocked does not starve other below-target corners\n");
    // Normal path: corner 0 below min ride, corner 1 below target (min-ride fill assumed blocked).
    Sim s;
    s.in.height[0] = 18.0f;
    s.in.height[1] = 42.0f;
    s.tick();
    check(s.last.want[0] && s.last.onlyAirUp[0] && s.last.reason[0] == HH_REASON_MIN_RIDE && s.last.goal[0] >= 21,
          "normal: min-ride output preserved alongside other corrections");
    check(s.last.want[1] && s.last.onlyAirUp[1] && s.last.goal[1] == 50 && s.last.reason[1] == HH_REASON_HOLD,
          "normal: other below-target corner fills in the same tick");

    // Activity still blocks other corners (min-ride output itself stays immediate).
    Sim a;
    a.in.anyActive = true;
    a.in.height[0] = 18.0f;
    a.in.height[1] = 42.0f;
    a.tick();
    check(a.last.want[0] && a.last.reason[0] == HH_REASON_MIN_RIDE && !a.last.want[1],
          "normal: active goal still blocks other corners");
    a.in.anyActive = false;
    a.tick();
    check(!a.last.want[1], "normal: grace period after activity still respected");
    bool sawSecond = false;
    for (int i = 0; i < 8; i++) // > HH_ACTIVE_GRACE_MS
    {
        a.tick();
        sawSecond |= a.last.want[1];
    }
    check(a.last.want[0] && sawSecond, "normal: other corner proceeds after grace while min-ride persists");

    // CAUTION path: same behaviour, air-up only.
    Sim c;
    c.in.canCaution = true;
    c.in.height[0] = 18.0f;
    c.in.height[1] = 42.0f;
    c.tick();
    check(c.last.state == HH_CAUTION && c.last.want[0] && c.last.onlyAirUp[0] &&
              c.last.reason[0] == HH_REASON_MIN_RIDE && c.last.goal[0] >= 21,
          "caution: min-ride output preserved alongside other fills");
    check(c.last.want[1] && c.last.onlyAirUp[1] && c.last.goal[1] == 50,
          "caution: other below-target corner fills in the same tick");
}

static void test_floor_above_height_max(void)
{
    printf("floor clamp when min-ride floor exceeds height max\n");
    Sim s;
    s.in.heightMax = 15.0f;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        s.in.minRide[i] = 20.0f; // floor 21 % > heightMax 15 %
        s.in.targetPreset[i] = 0.0f;
        s.in.height[i] = 50.0f; // not below min ride, so normal high-target vent path
    }
    bool saw = false;
    for (int k = 0; k < 20 && !saw; k++)
    {
        s.tick();
        saw = s.last.want[0];
    }
    bool ok = saw && s.last.goal[0] <= 15;
    check(ok, "corner target capped to heightMax (never returns floor > max)");
    check(s.last.reason[0] == HH_REASON_HIGH && s.last.goal[0] == 15, "vent goal uses the capped target");
}

static void test_disabled(void)
{
    printf("disabled / off\n");
    Sim s;
    s.in.enabled = false;
    s.in.height[3] = 30.0f;
    s.tick();
    check(!Sim::anyWant(s.last) && s.last.state == HH_OFF, "disabled: no actions, state OFF");
}

int main(void)
{
    test_flat_hold();
    test_load_detection();
    test_leak_while_off();
    test_load_while_off();
    test_twist_parking();
    test_twist_plus_plane();
    test_preset_while_driving();
    test_preset_while_parked_on_twist();
    test_stance_adjust_twist_sync();
    test_driving_hold();
    test_min_ride_floor();
    test_thermal_and_unload();
    test_active_and_cooldown();
    test_can_caution();
    test_min_ride_safe_goals();
    test_no_speed_is_caution();
    test_twist_edge_cases();
    test_off_load_then_leak();
    test_reenable_cleanup();
    test_min_ride_during_activity();
    test_twist_off_on_and_creep();
    test_stop_timer_hysteresis();
    test_stop_pause_hysteresis();
    test_floor_and_caution_twist();
    test_min_ride_no_starvation();
    test_floor_above_height_max();
    test_disabled();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
