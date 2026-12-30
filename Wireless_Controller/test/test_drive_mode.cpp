// Host tests for the touchscreen's driving-mode rules (pure module).
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include <initializer_list>

#include "../src/drive/drive_mode.h"

using namespace drive;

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

static void checkf(int ok, const char *group, const char *what)
{
    char line[128];
    snprintf(line, sizeof(line), "%s: %s", group, what);
    check(ok, line);
}

static const uint8_t P = 1, R = 2, N = 3, D = 4;

// A connected, healthy car, parked. Time moves in 10 ms ticks.
struct Rig
{
    DriveMode dm;
    Inputs in;

    explicit Rig(uint32_t startMs = 10000)
    {
        in.nowMs = startMs;
        in.linked = in.fresh = in.speedValid = in.gearValid = true;
        in.gear = P;
        tick();
    }
    void tick() { dm.tick(in); }
    void run(uint32_t ms)
    {
        while (ms > 0)
        {
            const uint32_t step = ms < 10 ? ms : 10;
            in.nowMs += step;
            ms -= step;
            tick();
        }
    }
    void settle() { run(3000); } // past every lock-out
    void at(uint8_t gear, float mph)
    {
        in.gear = gear;
        in.speedMph = mph;
        tick();
    }
    void stance(Stance s)
    {
        in.carStance = s;
        tick();
    }
    void press() { dm.press(in.nowMs); }
    void release(bool inside = true) { dm.release(in.nowMs, inside); }
    void tap()
    {
        press();
        release();
    }
    bool took(Stance s, bool on)
    {
        Request r;
        return dm.takeRequest(r) && r.stance == s && r.on == on;
    }
    bool none()
    {
        Request r;
        return !dm.takeRequest(r);
    }
    Mode mode() const { return dm.mode(); }
    bool shows(Stance s, bool engaged) const { return dm.slot().stance == s && dm.slot().engaged == engaged; }
    bool empty() const { return shows(Stance::None, false); }
};

// Every way the speed and gear data can be unusable.
struct Bad
{
    const char *what;
    void (*spoil)(Inputs &);
};
static const Bad BAD[] = {
    {"stale data", [](Inputs &i) { i.fresh = false; }},
    {"speed invalid", [](Inputs &i) { i.speedValid = false; }},
    {"gear invalid", [](Inputs &i) { i.gearValid = false; }},
    {"gear 0", [](Inputs &i) { i.gear = 0; }},
    {"gear 5", [](Inputs &i) { i.gear = 5; }},
    {"speed NaN", [](Inputs &i) { i.speedMph = NAN; }},
    {"speed +inf", [](Inputs &i) { i.speedMph = INFINITY; }},
    {"speed -inf", [](Inputs &i) { i.speedMph = -INFINITY; }},
    {"speed negative", [](Inputs &i) { i.speedMph = -0.1f; }},
    {"speed over 250", [](Inputs &i) { i.gear = D; i.speedMph = 250.1f; }},
    {"P at 0.5 mph", [](Inputs &i) { i.speedMph = 0.5f; }},
    {"P at 30 mph", [](Inputs &i) { i.speedMph = 30.0f; }},
};

static void testDefaults()
{
    const Config c;
    check(c.stopMph == 0.5f && c.zeroMph == 0.2f && c.rollMph == 0.5f && c.highwayEnterMph == 45.0f &&
              c.highwayLeaveMph == 42.0f && c.maxMph == 250.0f,
          "speed thresholds have their defaults");
    check(c.holdMs == 1500 && c.swapLockMs == 400 && c.requestLockMs == 2000, "timings have their defaults");

    DriveMode dm;
    Request r;
    dm.press(0);
    dm.release(0, true);
    check(dm.mode() == Mode::Offline && dm.slot().stance == Stance::None && dm.holdProgress() == 0.0f &&
              !dm.takeRequest(r),
          "before the first tick: offline, no button, presses do nothing");
}

static void testConfigIsUsed()
{
    Config c;
    c.highwayEnterMph = 10.0f;
    c.rollMph = 0.5f;
    c.holdMs = 100;
    c.swapLockMs = 0;
    DriveMode dm(c);
    Inputs in;
    in.linked = in.fresh = in.speedValid = in.gearValid = true;
    in.gear = D;
    in.speedMph = 8.0f;
    dm.tick(in);
    check(dm.mode() == Mode::Moving, "a changed speed threshold is used");

    in.gear = P;
    in.speedMph = 0.0f;
    dm.tick(in);
    in.nowMs = 1;
    dm.tick(in);
    dm.press(1);
    in.nowMs = 101;
    dm.tick(in);
    Request r;
    check(dm.takeRequest(r) && r.on, "changed timings are used");
}

static void testModes()
{
    for (const Bad &b : BAD)
    {
        Rig r;
        b.spoil(r.in);
        r.run(10);
        checkf(r.mode() == Mode::NoData && r.empty(), "no data, no button", b.what);
    }

    struct Band
    {
        uint8_t gear;
        float mph;
        Mode mode;
        const char *what;
    };
    const Band bands[] = {
        {P, 0.0f, Mode::Park, "P at 0"},
        {P, 0.49f, Mode::Park, "P at 0.49"},
        {D, 0.0f, Mode::Stopped, "D at 0"},
        {D, 0.19f, Mode::Stopped, "D at 0.19"},
        {D, 0.49f, Mode::Stopped, "D at 0.49 from Park"},
        {D, 0.5f, Mode::Moving, "D at 0.5"},
        {D, 1.0f, Mode::Moving, "D at 1"},
        {D, 44.99f, Mode::Moving, "D at 44.99"},
        {D, 45.0f, Mode::Moving, "D at 45.0"},
        {D, 45.01f, Mode::Highway, "D at 45.01"},
        {D, 250.0f, Mode::Highway, "D at 250"},
        {R, 0.0f, Mode::Other, "R at 0"},
        {R, 3.0f, Mode::Other, "R at 3"},
        {N, 0.0f, Mode::Other, "N at 0"},
        {N, 25.0f, Mode::Other, "N at 25"},
    };
    for (const Band &b : bands)
    {
        Rig r;
        r.at(b.gear, b.mph);
        checkf(r.mode() == b.mode, "band from a standing start", b.what);
    }

    Rig r;
    r.in.linked = false;
    r.run(10);
    check(r.mode() == Mode::Offline && r.empty(), "not linked: offline, no button");
}

static void testHysteresis()
{
    struct Step
    {
        float mph;
        Mode mode;
        const char *what;
    };
    const Step steps[] = {
        {0.0f, Mode::Stopped, "0 is Stopped"},
        {0.49f, Mode::Stopped, "0.49 stays Stopped"},
        {0.5f, Mode::Moving, "0.5 leaves Stopped (Axle lift)"},
        {0.3f, Mode::Moving, "0.3 does not re-enter Stopped"},
        {0.2f, Mode::Stopped, "0.2 is Stopped"},
        {0.4f, Mode::Stopped, "0.4 does not flick back to Moving"},
        {0.6f, Mode::Moving, "0.6 leaves Stopped again"},
        {46.0f, Mode::Highway, "46 is Highway"},
        {42.01f, Mode::Highway, "42.01 stays Highway"},
        {42.0f, Mode::Moving, "42.0 leaves Highway"},
        {45.0f, Mode::Moving, "45.0 does not re-enter Highway"},
        {45.01f, Mode::Highway, "45.01 is Highway again"},
        {3.0f, Mode::Moving, "Highway straight to 3.0 is Moving"},
    };
    Rig r;
    for (const Step &s : steps)
    {
        r.at(D, s.mph);
        checkf(r.mode() == s.mode, "hysteresis", s.what);
    }

    // Speed jitters across one threshold: the mode may change once, then must hold.
    struct Wobble
    {
        float from, a, b;
        const char *what;
    };
    const Wobble wobbles[] = {
        {0.7f, 0.55f, 0.45f, "around 0.5"}, {0.0f, 0.55f, 0.45f, "around 0.5 from a stop"},
        {0.1f, 0.25f, 0.15f, "around 0.2"}, {30.0f, 44.9f, 45.1f, "around 45"},
        {50.0f, 42.1f, 41.9f, "around 42"},
    };
    for (const Wobble &w : wobbles)
    {
        Rig car;
        car.at(D, w.from);
        Mode last = car.mode();
        int changes = 0;
        for (int i = 0; i < 100; i++)
        {
            car.at(D, (i & 1) ? w.b : w.a);
            car.run(10);
            if (car.mode() != last)
                changes++;
            last = car.mode();
        }
        checkf(changes <= 1, "no flicker", w.what);
    }
}

static void testNoMemoryAcrossGaps()
{
    Rig a;
    a.at(D, 50);
    a.in.fresh = false;
    a.run(10);
    a.in.fresh = true;
    a.at(D, 43);
    check(a.mode() == Mode::Moving, "after no data, 43 mph is Moving (Axle lift), not the old Highway");

    Rig b;
    b.at(D, 30);
    b.in.linked = false;
    b.run(10);
    b.in.linked = true;
    b.at(D, 0.3f);
    check(b.mode() == Mode::Stopped, "after offline, 0.3 mph is Stopped, not the old Moving");

    Rig c;
    c.at(D, 0);
    c.in.speedValid = false;
    c.run(10);
    c.in.speedValid = true;
    c.at(D, 0.7f);
    check(c.mode() == Mode::Moving, "after no data, 0.7 mph is Moving");

    Rig d;
    d.at(D, 0.7f);
    check(d.mode() == Mode::Moving, "shifting P to D at 0.7 mph is Moving (Axle lift)");
}

static void testSlot()
{
    Rig r;
    check(r.shows(Stance::AirOut, false), "Park shows AirOut");
    r.at(D, 0);
    check(r.shows(Stance::Cheetah, false), "D at a standstill shows Cheetah");
    r.at(D, 0.6f);
    check(r.shows(Stance::AxleLift, false), "D just rolling shows AxleLift");
    r.at(D, 30);
    check(r.shows(Stance::AxleLift, false), "30 mph shows AxleLift");
    r.at(D, 60);
    check(r.empty(), "Highway shows nothing");
    r.at(R, 2);
    check(r.empty(), "Reverse shows nothing");
    r.at(N, 20);
    check(r.empty(), "Neutral shows nothing");
    r.at(P, 0);
    check(r.shows(Stance::AirOut, false), "back in Park shows AirOut");

    const struct
    {
        Stance stance;
        const char *what;
    } stances[] = {{Stance::AirOut, "AirOut"}, {Stance::Cheetah, "Cheetah"}, {Stance::AxleLift, "AxleLift"}};
    const struct
    {
        uint8_t gear;
        float mph;
    } drives[] = {{P, 0}, {R, 2}, {N, 10}, {D, 0}, {D, 3}, {D, 30}, {D, 60}};
    for (const auto &s : stances)
    {
        bool always = true;
        Rig car;
        car.stance(s.stance);
        for (const auto &d : drives)
        {
            car.at(d.gear, d.mph);
            always = always && car.shows(s.stance, true);
        }
        for (const Bad &b : BAD)
        {
            Rig bad;
            bad.in.carStance = s.stance;
            b.spoil(bad.in);
            bad.run(10);
            always = always && bad.shows(s.stance, true);
        }
        checkf(always, "engaged stance keeps the off button in every mode", s.what);
        car.in.linked = false;
        car.run(10);
        checkf(car.empty(), "offline hides even an engaged stance", s.what);
    }

    Rig u;
    u.stance(static_cast<Stance>(4));
    u.settle();
    u.press();
    u.run(2000);
    u.release();
    check(u.empty() && u.none(), "a stance this screen does not know: no button");
}

static void testTap()
{
    Rig r;
    r.at(D, 0);
    r.settle();
    r.press();
    r.run(100);
    check(r.none(), "a tap does not fire while the finger is down");
    r.release();
    check(r.took(Stance::Cheetah, true), "release inside asks for Cheetah on");
    check(r.none(), "a request is taken only once");

    Rig o;
    o.at(D, 30);
    o.settle();
    o.press();
    o.release(false);
    check(o.none(), "release outside does nothing");
    o.press();
    o.dm.cancelPress();
    o.release();
    check(o.none(), "a cancelled press does nothing");
    o.release();
    check(o.none(), "a release without a press does nothing");
    o.tap();
    check(o.took(Stance::AxleLift, true), "tap asks for AxleLift on");

    for (Stance s : {Stance::AirOut, Stance::Cheetah, Stance::AxleLift})
    {
        Rig car;
        car.stance(s);
        car.settle();
        car.tap();
        check(car.took(s, false), "tap on an engaged stance asks for it off");
    }

    Rig n;
    n.in.fresh = false;
    n.stance(Stance::AxleLift);
    n.settle();
    n.tap();
    check(n.took(Stance::AxleLift, false), "an engaged stance can be turned off with no data");
}

static void testHold()
{
    Rig r;
    r.settle();
    r.tap();
    check(r.none() && r.dm.holdProgress() == 0.0f, "a tap never airs out");
    r.press();
    r.run(750);
    check(fabsf(r.dm.holdProgress() - 0.5f) < 0.001f, "half way through the hold: progress 0.5");
    r.run(749);
    check(r.none() && r.dm.holdProgress() > 0.99f && r.dm.holdProgress() < 1.0f, "nothing at 1499 ms");
    r.run(1);
    check(r.took(Stance::AirOut, true), "AirOut fires at 1500 ms with the finger still down");
    check(r.dm.holdProgress() == 0.0f, "progress clears once fired");
    r.run(5000);
    check(r.none(), "a held finger fires only once");
    r.release();
    check(r.none(), "releasing after it fired does nothing");

    Rig b;
    b.settle();
    b.press();
    b.run(1000);
    b.release();
    check(b.dm.holdProgress() == 0.0f, "early release clears progress");
    b.press();
    b.run(1000);
    check(b.none(), "two short holds do not add up");
    b.dm.cancelPress();
    b.run(1000);
    check(b.none() && b.dm.holdProgress() == 0.0f, "a finger sliding off cancels the hold");
    b.press();
    b.in.nowMs += 1600; // released before any tick saw the hold complete
    b.release();
    b.tick();
    check(b.none(), "release never airs out, only the hold itself");

    Rig t;
    t.settle();
    t.press();
    t.run(1500);
    check(t.took(Stance::AirOut, true), "hold fired (setup for a second hold)");
    t.release();
    t.press();
    t.run(1600);
    check(t.none(), "a second hold straight after a request is ignored");

    Rig s;
    s.settle();
    s.dm.press(s.in.nowMs + 5); // event clock read after the tick clock
    s.tick();
    check(s.none() && s.dm.holdProgress() == 0.0f, "a press stamped after the tick does not fire at once");
    s.run(1505);
    check(s.took(Stance::AirOut, true), "and it still fires after the full hold");

    Rig u;
    u.at(D, 0);
    u.settle();
    u.press();
    u.dm.release(u.in.nowMs + 5, true);
    u.tick();
    check(u.took(Stance::Cheetah, true), "release stamped after the tick fires");
    u.tap();
    check(u.none(), "and the next tick does not end its lock-out early");
}

static void testWrap()
{
    Rig h(UINT32_MAX - 4000);
    h.settle(); // 1000 ms before the wrap
    h.press();
    h.run(1499);
    check(h.in.nowMs < 1000 && h.none() && h.dm.holdProgress() > 0.99f, "millis wrap mid-hold: nothing early");
    h.run(1);
    check(h.took(Stance::AirOut, true), "millis wrap mid-hold: fires at 1500 ms");

    Rig s(UINT32_MAX - 3100);
    s.settle();
    s.at(D, 0); // swap 100 ms before the wrap
    s.run(399);
    s.tap();
    check(s.in.nowMs < 1000 && s.none(), "millis wrap: swap lock-out still holds at 399 ms");
    s.run(1);
    s.tap();
    check(s.took(Stance::Cheetah, true), "millis wrap: swap lock-out ends at 400 ms");

    Rig q(UINT32_MAX - 4000);
    q.at(D, 0);
    q.settle(); // 1000 ms before the wrap
    q.tap();
    check(q.took(Stance::Cheetah, true), "request just before the wrap");
    q.run(1999);
    q.tap();
    check(q.in.nowMs < 1000 && q.none(), "millis wrap: request lock-out still holds at 1999 ms");
    q.run(1);
    q.tap();
    check(q.took(Stance::Cheetah, true), "millis wrap: request lock-out ends at 2000 ms");
}

static void testHoldInterrupted()
{
    Rig r;
    r.settle();
    r.press();
    r.run(1400);
    r.at(D, 0);
    check(r.dm.holdProgress() == 0.0f, "shifting out of Park clears the hold");
    r.run(2000);
    r.release();
    check(r.none(), "shifting out of Park at 1.4 s gives no request");

    Rig back;
    back.settle();
    back.press();
    back.run(1000);
    back.at(D, 0);
    back.run(50);
    back.at(P, 0);
    back.run(3000);
    check(back.none(), "back in Park, the old hold stays dropped");

    for (const Bad &b : BAD)
    {
        Rig car;
        car.settle();
        car.press();
        car.run(1400);
        Inputs good = car.in;
        b.spoil(car.in);
        car.run(50);
        const bool cleared = car.dm.holdProgress() == 0.0f;
        good.nowMs = car.in.nowMs;
        car.in = good;
        car.run(3000);
        car.release();
        checkf(cleared && car.none(), "data lost mid-hold, no request", b.what);
    }

    Rig edge;
    edge.settle();
    edge.press();
    edge.run(1490);
    edge.in.nowMs += 10; // the very tick the hold would complete
    edge.at(D, 0);
    check(edge.none(), "shifting out of Park on the completing tick gives no request");

    Rig off;
    off.settle();
    off.press();
    off.run(1400);
    off.in.linked = false;
    off.run(2000);
    check(off.none(), "link lost mid-hold gives no request");

    Rig other;
    other.settle();
    other.press();
    other.run(1400);
    other.stance(Stance::AirOut);
    other.run(2000);
    other.release();
    check(other.none(), "car airs out by other means mid-hold: the press is dropped, not turned into Air up");
}

static void testSwapLock()
{
    Rig r;
    r.settle();
    r.at(D, 0);
    r.tap();
    check(r.none(), "a tap right after the button swaps is ignored");
    r.run(399);
    r.tap();
    check(r.none(), "still ignored at 399 ms");
    r.run(1);
    r.tap();
    check(r.took(Stance::Cheetah, true), "accepted at 400 ms");

    Rig d;
    d.at(D, 30);
    d.settle();
    d.press();
    d.at(D, 60);
    d.run(1000);
    d.at(D, 30);
    d.run(1000);
    d.release();
    check(d.none(), "a press is dropped when its button goes away, even if it comes back");

    Rig early;
    early.at(D, 0);
    early.press();
    early.run(1000);
    early.release();
    check(early.none(), "a press begun inside the lock-out never counts");
    check(early.took(Stance::None, false) == false, "nothing was queued either");

    Rig e;
    e.at(D, 0);
    e.settle();
    e.at(D, 30);
    e.tap();
    check(e.none(), "a button appearing in an empty slot (Cheetah to Axle lift) is locked too");

    Rig on;
    on.at(D, 30);
    on.settle();
    on.stance(Stance::AxleLift);
    on.tap();
    check(on.none(), "engaged flag changing is a swap");
    on.run(400);
    on.press();
    on.at(D, 60);
    on.release();
    check(on.took(Stance::AxleLift, false), "mode change that keeps the same button does not drop the press");

    Rig late;
    late.settle();
    late.press();
    late.run(1500); // fired, not yet taken
    late.at(D, 0);
    check(late.none(), "an untaken request is dropped when its button goes away");
}

static void testDoubleTap()
{
    Rig r;
    r.at(D, 0);
    r.settle();
    r.tap();
    check(r.took(Stance::Cheetah, true), "first tap asks");
    r.run(100);
    r.tap();
    check(r.none(), "double tap: second tap ignored");
    r.run(1899);
    r.tap();
    check(r.none(), "car silent: still ignored at 1999 ms");
    r.run(1);
    r.tap();
    check(r.took(Stance::Cheetah, true), "car silent: accepted again at 2000 ms");

    Rig u;
    u.at(D, 0);
    u.settle();
    u.tap();
    u.run(2000);
    check(u.none(), "a request nobody takes expires, it is not sent late");

    Rig a;
    a.at(D, 30);
    a.settle();
    a.tap();
    check(a.took(Stance::AxleLift, true), "ask for AxleLift");
    a.run(100);
    a.stance(Stance::AxleLift);
    a.run(400);
    a.tap();
    check(a.took(Stance::AxleLift, false), "car answered: the off tap works before 2 s are up");

    Rig o;
    o.at(D, 30);
    o.stance(Stance::AxleLift);
    o.settle();
    o.tap();
    check(o.took(Stance::AxleLift, false), "ask for AxleLift off");
    o.in.linked = false;
    o.stance(Stance::None);
    o.run(100);
    o.in.linked = true;
    o.stance(Stance::AxleLift);
    o.run(500);
    o.tap();
    check(o.none(), "a stance value seen while offline is not the car's answer");
}

static void testTrip()
{
    struct Leg
    {
        uint8_t gear;
        float mph;
        Mode mode;
        Stance stance;
    };
    const Leg legs[] = {
        {P, 0, Mode::Park, Stance::AirOut},        {R, 0, Mode::Other, Stance::None},
        {R, 3, Mode::Other, Stance::None},         {N, 20, Mode::Other, Stance::None},
        {D, 0, Mode::Stopped, Stance::Cheetah},    {D, 0.4f, Mode::Stopped, Stance::Cheetah},
        {D, 0.5f, Mode::Moving, Stance::AxleLift}, {D, 2, Mode::Moving, Stance::AxleLift},
        {D, 44.9f, Mode::Moving, Stance::AxleLift}, {D, 46, Mode::Highway, Stance::None},
        {D, 43, Mode::Highway, Stance::None},      {D, 42, Mode::Moving, Stance::AxleLift},
        {D, 30, Mode::Moving, Stance::AxleLift},   {D, 0.3f, Mode::Moving, Stance::AxleLift},
        {D, 0.1f, Mode::Stopped, Stance::Cheetah}, {D, 0, Mode::Stopped, Stance::Cheetah},
        {N, 0, Mode::Other, Stance::None},         {P, 0, Mode::Park, Stance::AirOut},
    };
    Rig r;
    int i = 0;
    for (const Leg &l : legs)
    {
        r.at(l.gear, l.mph);
        r.run(1000);
        char what[64];
        snprintf(what, sizeof(what), "leg %d, gear %d at %.1f mph", ++i, l.gear, l.mph);
        checkf(r.mode() == l.mode && r.shows(l.stance, false), "trip", what);
    }
    check(r.none(), "a whole trip with no touches asks for nothing");
}

int main(void)
{
    printf("touchscreen driving-mode rules\n");
    testDefaults();
    testConfigIsUsed();
    testModes();
    testHysteresis();
    testNoMemoryAcrossGaps();
    testSlot();
    testTap();
    testHold();
    testWrap();
    testHoldInterrupted();
    testSwapLock();
    testDoubleTap();
    testTrip();

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
