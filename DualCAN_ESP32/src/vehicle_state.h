#pragma once

// Decoded vehicle state: last good value + timestamp of every configured signal, plus the CAN bus
// activity that defines "car awake". Pure C, host-testable.

#include <stdbool.h>
#include <stdint.h>

#include "CanBridgeProtocol.h"
#include "signal_decode.h"

#define VS_MAX_SIGNALS 16
#define VS_SIGNAL_STALE_MS 1000u // a signal older than this is not valid
#define VS_BUS_ALIVE_MS 1000u    // a bus with no frame for this long is not alive
#define VS_AWAKE_MS 3000u        // no frame on either bus for this long -> car asleep

typedef struct
{
    const signal_def_t *defs;
    int n_defs;
    int idx_speed;          // index into defs, or -1
    int idx_gear;
    int idx_steer;
    int idx_steer_validity;
    int idx_steer_status;

    uint32_t frames[2];        // every standard data frame accepted, per bus
    uint32_t decoded[VS_MAX_SIGNALS];
    uint32_t last_frame_ms[2]; // 0 = none yet

    bool have[VS_MAX_SIGNALS];
    double value[VS_MAX_SIGNALS];
    uint32_t at_ms[VS_MAX_SIGNALS];
} vehicle_state_t;

void vehicle_state_init(vehicle_state_t *s, const signal_def_t *defs, int n_defs, int idx_speed, int idx_gear,
                        int idx_steer, int idx_steer_validity, int idx_steer_status);

// Feed one received CAN frame. bus 0/1, 11-bit standard data frames only (caller filters ext/rtr).
void vehicle_state_on_frame(vehicle_state_t *s, int bus, uint32_t id, const uint8_t *data, uint8_t dlc,
                            uint32_t now_ms);

// Build the CANREPORT payload. seq and uptime_ms are both now_ms (bridge uptime).
void vehicle_state_build_report(const vehicle_state_t *s, uint32_t now_ms, can_bridge_report_t *out);
