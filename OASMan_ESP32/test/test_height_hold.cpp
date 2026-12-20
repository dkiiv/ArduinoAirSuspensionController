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
    printf("CAN bridge lost: caution (no auto vent, min-ride lift only)\n");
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
    check(!sawWant, "no automatic correction (no vent) while in caution");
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

    // Caution on a twisted pattern: no twist adoption and no corrections
    Sim t;
    t.in.canCaution = true;
    t.in.height[0] = 45.0f;
    t.in.height[3] = 45.0f;
    t.in.height[1] = 55.0f;
    t.in.height[2] = 55.0f;
    bool sawParkedWant = false;
    for (int i = 0; i < 25; i++)
    {
        t.tick();
        sawParkedWant |= Sim::anyWant(t.last);
    }
    check(t.last.state == HH_CAUTION && !t.logic.twistValid() && !sawParkedWant,
          "caution does not adopt twist or correct on untrusted data");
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
    test_driving_hold();
    test_min_ride_floor();
    test_thermal_and_unload();
    test_active_and_cooldown();
    test_can_caution();
    test_disabled();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
