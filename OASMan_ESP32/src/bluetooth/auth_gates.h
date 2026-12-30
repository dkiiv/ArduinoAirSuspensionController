#pragma once

// Pure, host-testable BLE auth gates (P1-2 UPDATEKEY freshness, P2-6 flag-0 bridge reject).
#include <CanBridgeProtocol.h>
#include <cstdint>

// UPDATEKEY (passkey rotation) needs a successful WAITING auth on the SAME handle
// within this window; a live session alone is not proof of the old passkey.
static constexpr uint32_t UPDATEKEY_FRESH_AUTH_WINDOW_MS = 10000;

// Window check, inclusive, wrap-safe unsigned subtraction.
inline bool updateKeyFreshAuthAllowed(bool hasLastAuth, uint32_t lastAuthMs, uint32_t now)
{
    return hasLastAuth && (uint32_t)(now - lastAuthMs) <= UPDATEKEY_FRESH_AUTH_WINDOW_MS;
}

// Flag-0 build: bridge-role auth fails closed; UI and other roles are unaffected.
inline bool bridgeRoleAuthAllowedWhenBridgeDisabled(int role)
{
    return role != CAN_BRIDGE_ROLE_CAN_BRIDGE;
}
