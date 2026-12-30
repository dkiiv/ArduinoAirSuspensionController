// Host tests for BLE auth throttling (pure header, no Arduino).
#include <stdio.h>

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

int main()
{
    AuthThrottle t;
    // Allowed initially; 4 failures still allowed, 5th locks.
    check(t.isAllowed(1, 1000), "initially allowed");
    for (int i = 0; i < 4; i++)
        t.recordFailure(1, 1000 + (uint32_t)i * 10);
    check(t.isAllowed(1, 2000), "4 failures still allowed");
    t.recordFailure(1, 2000);
    check(!t.isAllowed(1, 2000), "5th failure locks handle");
    check(!t.isAllowed(1, 2000 + 59999), "still locked 1 ms before 60 s");
    check(t.isAllowed(1, 2000 + 60000), "lock expires at exactly 60 s");
    // Per-handle: another handle is not locked by handle 1's per-handle count
    // (global count here is also 5, so use a fresh throttle for isolation).
    AuthThrottle t2;
    for (int i = 0; i < 5; i++)
        t2.recordFailure(7, 100);
    check(!t2.isAllowed(7, 200), "handle 7 locked");
    // Global window: 5 failures spread across handles locks every handle.
    AuthThrottle t3;
    t3.recordFailure(1, 0);
    t3.recordFailure(2, 10);
    t3.recordFailure(3, 20);
    t3.recordFailure(4, 30);
    check(t3.isAllowed(9, 40), "4 global failures: other handle allowed");
    t3.recordFailure(5, 40);
    check(!t3.isAllowed(9, 50), "5th global failure locks all handles");
    check(t3.isAllowed(9, 40 + 60000), "global lock expires at 60 s");
    // Success resets per-handle counter and global window.
    AuthThrottle t4;
    for (int i = 0; i < 4; i++)
        t4.recordFailure(3, 100);
    t4.recordSuccess(3, 200);
    for (int i = 0; i < 4; i++)
        t4.recordFailure(3, 300);
    check(t4.isAllowed(3, 400), "success reset: 4 more failures allowed");
    t4.recordFailure(3, 400);
    check(!t4.isAllowed(3, 500), "5th failure after reset locks again");
    // Global window expiry: old failures age out.
    AuthThrottle t5;
    for (int i = 0; i < 4; i++)
        t5.recordFailure(1, 0);
    t5.recordFailure(2, 60000); // window expired, count restarts
    check(t5.isAllowed(1, 60001), "global window expired: not locked");
    // UPDATEKEY rate limit: first allowed, immediate second refused, after 1 s allowed.
    AuthThrottle t6;
    check(t6.updateKeyAllowed(1, 1000), "first UPDATEKEY allowed");
    t6.recordUpdateKey(1, 1000);
    check(!t6.updateKeyAllowed(1, 1999), "UPDATEKEY within 1 s refused");
    check(t6.updateKeyAllowed(1, 2000), "UPDATEKEY at 1 s allowed");
    check(t6.updateKeyAllowed(2, 1001), "UPDATEKEY limit is per-handle");
    // UPDATEKEY blocked while auth-locked.
    AuthThrottle t7;
    for (int i = 0; i < 5; i++)
        t7.recordFailure(1, 100);
    check(!t7.updateKeyAllowed(1, 200), "UPDATEKEY blocked while auth-locked");
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
