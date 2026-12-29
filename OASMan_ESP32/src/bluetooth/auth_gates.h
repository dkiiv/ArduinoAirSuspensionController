#pragma once

// Pure, host-testable BLE auth gates extracted from ble.cpp (no Arduino).
// UPDATEKEY freshness (P1-2) and ENABLE_CAN_BRIDGE=0 bridge-role rejection (P2-6).
#include <cstdint>

// UPDATEKEY (passkey rotation) is only accepted within this window after a
// successful WAITING auth on the SAME handle. A stolen/shared live session
// alone is not proof of the old passkey; a fresh WAITING auth is.
static constexpr uint32_t UPDATEKEY_FRESH_AUTH_WINDOW_MS = 10000;

// CAN_BRIDGE_ROLE_CAN_BRIDGE value (CanBridgeProtocol.h); duplicated here so
// this header stays dependency-free for host tests.
static constexpr int BLE_AUTH_ROLE_CAN_BRIDGE = 1;

// True when the handle has a recorded successful WAITING auth no older than
// UPDATEKEY_FRESH_AUTH_WINDOW_MS (inclusive, wrap-safe unsigned subtraction).
// `hasLastAuth` must be false when the handle has never successfully authed.
inline bool updateKeyFreshAuthAllowed(bool hasLastAuth, uint32_t lastAuthMs, uint32_t now)
{
    return hasLastAuth &&
           (uint32_t)(now - lastAuthMs) <= UPDATEKEY_FRESH_AUTH_WINDOW_MS;
}

// With ENABLE_CAN_BRIDGE 0 there is no bridge support: a bridge-role auth
// must fail closed instead of silently becoming a plain UI client. UI role
// (and any other non-bridge role, matching flag-1 wantsBridge handling) is
// unaffected.
inline bool bridgeRoleAuthAllowedWhenBridgeDisabled(int role)
{
    return role != BLE_AUTH_ROLE_CAN_BRIDGE;
}
