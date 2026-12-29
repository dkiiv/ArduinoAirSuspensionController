// Host tests for BLE auth gates (P1-2 UPDATEKEY freshness, P2-6 flag-0 bridge
// role) and auth-throttle policy pins (P2-9). Pure headers, no Arduino.
// NEW file: existing test_auth_throttle.cpp and run_tests.sh are frozen.
#include <cstdint>
#include <map>
#include <stdio.h>

#include "../src/bluetooth/auth_gates.h"
#include "../src/bluetooth/auth_throttle.h"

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

// Mirrors ble.cpp's per-handle lookup: freshness is keyed by handle, so a
// fresh auth on handle 1 must not authorize UPDATEKEY on handle 2.
static bool freshProofFor(const std::map<uint16_t, uint32_t> &lastAuth, uint16_t handle, uint32_t now)
{
    auto it = lastAuth.find(handle);
    return it != lastAuth.end() && updateKeyFreshAuthAllowed(true, it->second, now);
}

int main()
{
    // ---- P1-2: UPDATEKEY freshness gate ----
    check(!updateKeyFreshAuthAllowed(false, 0, 1000), "never-authed handle rejected");
    check(updateKeyFreshAuthAllowed(true, 1000, 1000), "auth at same instant accepted");
    check(updateKeyFreshAuthAllowed(true, 1000, 1000 + 9999), "within 10 s accepted");
    check(updateKeyFreshAuthAllowed(true, 1000, 1000 + 10000), "exactly 10 s accepted (inclusive)");
    check(!updateKeyFreshAuthAllowed(true, 1000, 1000 + 10001), "stale (10 s + 1 ms) rejected");
    check(!updateKeyFreshAuthAllowed(true, 0, 20000), "old auth rejected");
    { // wrap-safe: auth just before millis() wrap, UPDATEKEY just after
        check(updateKeyFreshAuthAllowed(true, 0xFFFFFFF0u, 5000), "wrap-safe within window");
        check(!updateKeyFreshAuthAllowed(true, 0xFFFFFFF0u, 0xFFFFFFF0u + 10001u), "wrap-safe stale rejected");
    }
    { // wrong handle: only handle 1 authed; handle 2 must fail, handle 1 passes
        std::map<uint16_t, uint32_t> lastAuth;
        lastAuth[1] = 5000;
        check(freshProofFor(lastAuth, 1, 6000), "authed handle accepted");
        check(!freshProofFor(lastAuth, 2, 6000), "wrong handle rejected");
        check(!freshProofFor(lastAuth, 2, 5000), "wrong handle rejected even at auth instant");
    }

    // ---- P2-6: ENABLE_CAN_BRIDGE 0 bridge-role gate ----
    check(!bridgeRoleAuthAllowedWhenBridgeDisabled(1), "bridge role (1) rejected when bridge disabled");
    check(!bridgeRoleAuthAllowedWhenBridgeDisabled(BLE_AUTH_ROLE_CAN_BRIDGE), "bridge role constant rejected");
    check(bridgeRoleAuthAllowedWhenBridgeDisabled(0), "UI role (0) allowed when bridge disabled");
    check(bridgeRoleAuthAllowedWhenBridgeDisabled(2), "unknown role treated as UI (flag-1 parity)");

    // ---- P2-9: per-handle failure-window decay ----
    {
        AuthThrottle t;
        for (int i = 0; i < 4; i++)
            t.recordFailure(1, 1000);
        check(t.isAllowed(1, 1000 + 59999), "4 failures: still allowed before window expiry");
        t.recordFailure(1, 1000 + 60000); // window from first failure expired -> fresh count of 1
        check(t.isAllowed(1, 1000 + 60001), "failure after window decay: fresh count, not locked");
    }
    {
        AuthThrottle t;
        for (int i = 0; i < 4; i++)
            t.recordFailure(1, 0);
        t.recordFailure(1, 59999); // inside window: 5th failure
        check(!t.isAllowed(1, 60000), "5th failure inside window locks");
    }
    {
        // Post-expiry fresh count: after lock expiry one failure must not re-lock.
        AuthThrottle t;
        for (int i = 0; i < 5; i++)
            t.recordFailure(1, 100); // locked until 60100
        check(!t.isAllowed(1, 60100 - 1), "locked until expiry");
        t.recordFailure(1, 60100);
        check(t.isAllowed(1, 60101), "first failure after lock expiry: fresh count");
        for (int i = 0; i < 3; i++)
            t.recordFailure(1, 60110);
        check(t.isAllowed(1, 60120), "4 failures after expiry: still allowed");
        t.recordFailure(1, 60120);
        check(!t.isAllowed(1, 60130), "5th failure after expiry locks again");
    }
    {
        // Already locked: recordFailure is a no-op and must not extend the lock.
        AuthThrottle t;
        for (int i = 0; i < 5; i++)
            t.recordFailure(1, 100); // locked until 60100
        t.recordFailure(1, 50000); // while locked: ignored
        t.recordFailure(1, 60099); // still locked: ignored
        check(!t.isAllowed(1, 60099), "still locked just before original expiry");
        check(t.isAllowed(1, 60100), "lock NOT extended by failures while locked");
    }
    {
        // Global lock is likewise not extended by failures while locked.
        AuthThrottle t;
        t.recordFailure(1, 0);
        t.recordFailure(2, 10);
        t.recordFailure(3, 20);
        t.recordFailure(4, 30);
        t.recordFailure(5, 40); // global lock until 60040
        t.recordFailure(9, 30000); // global-locked: ignored
        check(t.isAllowed(9, 60040), "global lock not extended by failure while locked");
    }
    {
        // Success lifts the global lock (deliberate DoS mitigation) and the
        // handle's own lock; other handles are freed by the global lift.
        AuthThrottle t;
        t.recordFailure(1, 0);
        t.recordFailure(2, 10);
        t.recordFailure(3, 20);
        t.recordFailure(4, 30);
        t.recordFailure(5, 40);
        check(!t.isAllowed(9, 50), "globally locked before success");
        t.recordSuccess(1, 60);
        check(t.isAllowed(9, 70), "success lifts global lock");
        check(t.isAllowed(1, 70), "success lifts handle lock");
    }
    {
        // Success clears per-handle count even without a lock.
        AuthThrottle t;
        for (int i = 0; i < 4; i++)
            t.recordFailure(3, 100);
        t.recordSuccess(3, 200);
        for (int i = 0; i < 4; i++)
            t.recordFailure(3, 300);
        check(t.isAllowed(3, 400), "success resets per-handle failures");
    }

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
