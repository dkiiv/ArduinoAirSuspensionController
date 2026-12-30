// Host tests for the 6f97a495 OASMan audit fixes: BLE auth gates/throttle
// (P1-2, P2-6, P2-9), compressor freeze wrap/sentinel (P2-8) and e-brake debounce (P2-11).
#include <cstdint>
#include <map>
#include <stdio.h>

#include "../src/bluetooth/auth_gates.h"
#include "../src/bluetooth/auth_throttle.h"
#include "../src/components/compressor_freeze.h"
#include "../src/components/ebrake_debounce.h"

static int g_fail = 0, g_checks = 0;
static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
}

static void test_auth_gates(void)
{
    // P1-2: UPDATEKEY needs a fresh WAITING auth on the same handle, wrap-safe.
    check(!updateKeyFreshAuthAllowed(false, 0, 1000), "never-authed handle rejected");
    check(updateKeyFreshAuthAllowed(true, 1000, 11000), "exactly 10 s accepted (inclusive)");
    check(!updateKeyFreshAuthAllowed(true, 1000, 11001), "stale auth (10 s + 1 ms) rejected");
    check(updateKeyFreshAuthAllowed(true, 0xFFFFFFF0u, 5000), "wrap-safe fresh auth accepted");
    check(!updateKeyFreshAuthAllowed(true, 0xFFFFFFF0u, 0xFFFFFFF0u + 10001u), "wrap-safe stale rejected");
    std::map<uint16_t, uint32_t> lastAuth{{1, 5000}};
    auto proof = [&](uint16_t h, uint32_t now) {
        auto it = lastAuth.find(h);
        return it != lastAuth.end() && updateKeyFreshAuthAllowed(true, it->second, now);
    };
    check(proof(1, 6000) && !proof(2, 6000), "freshness is per-handle");

    // P2-6: flag-0 bridge-role auth fails closed; UI/other roles unaffected.
    check(!bridgeRoleAuthAllowedWhenBridgeDisabled(CAN_BRIDGE_ROLE_CAN_BRIDGE), "bridge role rejected when disabled");
    check(bridgeRoleAuthAllowedWhenBridgeDisabled(CAN_BRIDGE_ROLE_UI) &&
              bridgeRoleAuthAllowedWhenBridgeDisabled(2),
          "UI/unknown roles allowed when disabled");

    // P2-9: per-handle window decay, locked guard, global lock guard.
    {
        AuthThrottle t;
        for (int i = 0; i < 4; i++)
            t.recordFailure(1, 1000);
        t.recordFailure(1, 61000); // old failures expired -> fresh count 1, not locked
        check(t.isAllowed(1, 61001), "per-handle failure window decays from first failure");
    }
    {
        AuthThrottle t;
        for (int i = 0; i < 4; i++)
            t.recordFailure(1, 0);
        t.recordFailure(1, 59999); // still inside window: 5th failure locks
        check(!t.isAllowed(1, 60000), "5th failure inside window locks");
    }
    {
        AuthThrottle t;
        for (int i = 0; i < 5; i++)
            t.recordFailure(1, 100); // locked until 60100
        t.recordFailure(1, 50000);
        t.recordFailure(1, 60099);
        check(!t.isAllowed(1, 60099) && t.isAllowed(1, 60100),
              "failures while handle-locked do not extend the lockout");
    }
    {
        AuthThrottle t;
        for (int i = 0; i < 5; i++)
            t.recordFailure((uint16_t)(i + 1), (uint32_t)(i * 10)); // global lock until 60040
        t.recordFailure(9, 30000);
        check(t.isAllowed(9, 60040), "failure while globally locked does not extend the lockout");
    }
}

static void test_compressor_freeze(void)
{
    check(compressorFreezeActive(1000, 2000), "now before deadline -> frozen");
    check(!compressorFreezeActive(2000, 2000) && !compressorFreezeActive(2001, 2000),
          "at/after deadline -> not frozen");
    check(compressorFreezeActive(0xFFFFFF00u, 0x00000100u), "deadline across wrap -> frozen");
    check(!compressorFreezeActive(0x00000100u, 0x00000100u) && !compressorFreezeActive(0x00000101u, 0x00000100u),
          "at/after wrapped deadline -> not frozen");
    check(!compressorFreezeActive(0, 0) && !compressorFreezeActive(0x80000010u, 0),
          "unset deadline not frozen even past 2^31");
    check(compressorFreezeActive(0, COMPRESSOR_FREEZE_DISABLED) &&
              compressorFreezeActive(0x80000010u, COMPRESSOR_FREEZE_DISABLED) &&
              compressorFreezeActive(0xFFFFFF00u, COMPRESSOR_FREEZE_DISABLED),
          "manual-disable sentinel always frozen across range/wrap");

    check(compressorExtendFreeze(1000, 0, 90000) == 91000u, "extend from unset -> now + ms");
    check(compressorExtendFreeze(0x80000010u, 0, 90000) == 0x80000010u + 90000u,
          "extend from unset past 2^31 -> now + ms");
    check(compressorExtendFreeze(1000, 100000, 90000) == 100000u, "existing longer pause kept");
    check(compressorExtendFreeze(1000, 50000, 90000) == 91000u, "existing shorter pause extended");
    check(compressorExtendFreeze(2000, 1000, 90000) == 92000u, "expired pause extended from now");
    check(compressorExtendFreeze(0xFFFFFF00u, 0x00000100u, 90000) == 0xFFFFFF00u + 90000u &&
              compressorExtendFreeze(0xFFFFFFF0u, 0, 90000) == 0xFFFFFFF0u + 90000u,
          "extend wrap-safe across 2^32");
    check(compressorExtendFreeze(1000, COMPRESSOR_FREEZE_DISABLED, 90000) == COMPRESSOR_FREEZE_DISABLED &&
              compressorExtendFreeze(0xFFFFFF00u, COMPRESSOR_FREEZE_DISABLED, 90000) == COMPRESSOR_FREEZE_DISABLED,
          "manual-disable sentinel never overwritten");
}

static void test_ebrake_debounce(void)
{
    const int normal = 20;
    EbrakeDebounceState s = ebrakeDebounceStep(0, true, normal);
    check(s.counter == 1 && !s.on, "single LOW does not engage");
    s = ebrakeDebounceStep(s.counter, false, normal);
    check(s.counter == 0 && !s.on, "HIGH resets partial count");

    for (int i = 0; i < normal - 1; i++)
        s = ebrakeDebounceStep(s.counter, true, normal);
    check(!s.on, "N-1 consecutive LOW does not engage");
    s = ebrakeDebounceStep(s.counter, false, normal);
    check(!s.on && s.counter == 0, "HIGH after N-1 resets to 0");

    for (int i = 0; i < normal; i++)
        s = ebrakeDebounceStep(s.counter, true, normal);
    check(s.on && s.counter == normal, "20 consecutive LOW engages");
    s = ebrakeDebounceStep(s.counter, true, normal);
    check(s.on && s.counter == normal, "extra LOW stays engaged and capped");
    s = ebrakeDebounceStep(s.counter, false, normal);
    check(!s.on && s.counter == 0, "first HIGH releases and clears counter");

    s = ebrakeDebounceStep(0, true, 2);
    check(s.counter == 1 && !s.on, "double-lock: first LOW does not engage");
    s = ebrakeDebounceStep(s.counter, false, 2);
    check(!s.on && s.counter == 0, "double-lock: HIGH between presses resets");
    s = ebrakeDebounceStep(0, true, 2);
    s = ebrakeDebounceStep(s.counter, true, 2);
    check(s.on && s.counter == 2, "double-lock: 2 consecutive LOW engages");
    s = ebrakeDebounceStep(s.counter, false, 2);
    check(!s.on && s.counter == 0, "double-lock: first HIGH releases");
}

int main(void)
{
    test_auth_gates();
    test_compressor_freeze();
    test_ebrake_debounce();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
