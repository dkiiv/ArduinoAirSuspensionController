#pragma once

// BLE central link to the OASMan manifold: scan, connect, negotiate MTU, discover the OASMan service,
// subscribe to the REST characteristic, authenticate with the bridge role, then write CANREPORT packets.

#include <stdbool.h>
#include <stdint.h>

#include "CanBridgeProtocol.h"

void ble_bridge_init(uint32_t passkey, uint32_t bridge_key, const char *expected_name);

// Call often (e.g. every 10 ms). Pass a report every 100 ms; ble_bridge_tick decides whether it can be sent.
void ble_bridge_tick(uint32_t now_ms, const can_bridge_report_t *report);

bool ble_bridge_authenticated(void);
