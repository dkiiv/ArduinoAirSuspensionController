#pragma once

// BLE auth throttling (pure C++, host-testable): bounds passkey/bridge-key brute force.
// Per-handle failure counter plus a global failure window. After AUTH_THROTTLE_MAX_FAILURES
// failures for one handle, or that many failures overall inside one window, further auth
// attempts are ignored for AUTH_THROTTLE_LOCKOUT_MS. Per-handle failure counts decay once
// AUTH_THROTTLE_LOCKOUT_MS has elapsed since the first failure in the current window
// (mirroring the global window); recordFailure is a no-op while the handle (or globally)
// is already locked, so failures can never extend a lockout. A success clears that
// handle's counter and lifts the global window/lock (lockout-DoS mitigation). UPDATEKEY (passkey change) is rate-limited separately: at most one
// accepted change per AUTH_THROTTLE_UPDATEKEY_MIN_INTERVAL_MS per handle, and never while
// the handle is auth-locked. All time comparisons use wrap-safe unsigned subtraction.
#include <cstdint>
#include <map>

static constexpr uint32_t AUTH_THROTTLE_MAX_FAILURES = 5;
static constexpr uint32_t AUTH_THROTTLE_LOCKOUT_MS = 60000;
static constexpr uint32_t AUTH_THROTTLE_UPDATEKEY_MIN_INTERVAL_MS = 1000;

struct AuthThrottleEntry
{
    uint32_t failures = 0;
    uint32_t lockedUntil = 0; // millis() deadline; 0 = not locked
    uint32_t firstFailureMs = 0; // start of the current per-handle failure window
    bool failureWindowActive = false;
    uint32_t lastUpdateKeyMs = 0;
    bool hasUpdateKey = false;
};

class AuthThrottle
{
public:
    // True when an auth attempt from handle may be checked against the passkey/key now.
    bool isAllowed(uint16_t handle, uint32_t now) const
    {
        if (locked(globalLockedUntil_, now))
            return false;
        auto it = perHandle_.find(handle);
        if (it != perHandle_.end() && locked(it->second.lockedUntil, now))
            return false;
        return true;
    }

    void recordFailure(uint16_t handle, uint32_t now)
    {
        // Already locked (per-handle or global): ignore. Counting it would
        // extend the lockout, so a locked handle must not refresh its deadline.
        auto existing = perHandle_.find(handle);
        if (existing != perHandle_.end() && locked(existing->second.lockedUntil, now))
            return;
        if (locked(globalLockedUntil_, now))
            return;
        AuthThrottleEntry &e = perHandle_[handle];
        // Per-handle failure counts decay with the failure window: once
        // AUTH_THROTTLE_LOCKOUT_MS has passed since the FIRST failure, old
        // failures no longer count (4 old failures + 1 typo must not lock).
        // A failure recorded after a lock expired likewise starts fresh.
        if ((e.failureWindowActive && (uint32_t)(now - e.firstFailureMs) >= AUTH_THROTTLE_LOCKOUT_MS) ||
            (e.lockedUntil != 0 && !locked(e.lockedUntil, now)))
        {
            e.failures = 0;
            e.lockedUntil = 0;
            e.failureWindowActive = false;
        }
        if (!e.failureWindowActive)
        {
            e.firstFailureMs = now;
            e.failureWindowActive = true;
        }
        e.failures++;
        if (e.failures >= AUTH_THROTTLE_MAX_FAILURES)
            e.lockedUntil = now + AUTH_THROTTLE_LOCKOUT_MS;
        if (!globalWindowActive_ || globalWindowExpired(now))
        {
            globalFailures_ = 0;
            globalWindowStart_ = now;
            globalWindowActive_ = true;
        }
        globalFailures_++;
        if (globalFailures_ >= AUTH_THROTTLE_MAX_FAILURES)
            globalLockedUntil_ = now + AUTH_THROTTLE_LOCKOUT_MS;
    }

    void recordSuccess(uint16_t handle, uint32_t /*now*/)
    {
        perHandle_.erase(handle); // counter and any lock for this handle cleared
        globalFailures_ = 0;
        globalWindowStart_ = 0;
        globalWindowActive_ = false;
        globalLockedUntil_ = 0;
    }

    // UPDATEKEY rate limit: allowed only while not auth-locked and at least the minimum
    // interval has passed since the last accepted UPDATEKEY for this handle.
    bool updateKeyAllowed(uint16_t handle, uint32_t now) const
    {
        if (!isAllowed(handle, now))
            return false;
        auto it = perHandle_.find(handle);
        if (it != perHandle_.end() && it->second.hasUpdateKey &&
            (uint32_t)(now - it->second.lastUpdateKeyMs) < AUTH_THROTTLE_UPDATEKEY_MIN_INTERVAL_MS)
            return false;
        return true;
    }

    void recordUpdateKey(uint16_t handle, uint32_t now)
    {
        AuthThrottleEntry &e = perHandle_[handle];
        e.lastUpdateKeyMs = now;
        e.hasUpdateKey = true;
    }

private:
    static bool locked(uint32_t lockedUntil, uint32_t now)
    {
        return lockedUntil != 0 && (int32_t)(now - lockedUntil) < 0;
    }
    bool globalWindowExpired(uint32_t now) const
    {
        return globalWindowActive_ && (uint32_t)(now - globalWindowStart_) >= AUTH_THROTTLE_LOCKOUT_MS;
    }

    std::map<uint16_t, AuthThrottleEntry> perHandle_;
    uint32_t globalFailures_ = 0;
    uint32_t globalWindowStart_ = 0;
    bool globalWindowActive_ = false;
    uint32_t globalLockedUntil_ = 0;
};
