#pragma once

// Decoded vehicle state: last good value + timestamp of every signal in the car profile, plus the
// CAN bus activity that defines "car awake". Pure C, host-testable.

#include <stdbool.h>
#include <stdint.h>

#include "CanBridgeProtocol.h"
#include "car_profile.h"

#define VS_SIGNAL_STALE_MS 700u // a signal older than this is not valid (leaves 300 ms of the manifold 1000 ms freshness budget)
#define VS_BUS_ALIVE_MS 1000u    // a bus with no frame for this long is not alive
#define VS_AWAKE_MS 3000u        // no frame on either bus for this long -> car asleep

typedef struct
{
    const car_profile_t *prof; // borrowed; must outlive this state

    uint32_t frames[2]; // every standard data frame accepted, per bus
    uint32_t decoded[CP_SIG_COUNT];
    uint32_t last_frame_ms[2]; // valid only when seen[bus] (0 is a real timestamp)
    bool seen[2];              // a frame has been accepted on this bus at least once

    bool have[CP_SIG_COUNT];
    double value[CP_SIG_COUNT];
    uint64_t raw[CP_SIG_COUNT];
    uint32_t at_ms[CP_SIG_COUNT];
} vehicle_state_t;

void vehicle_state_init(vehicle_state_t *s, const car_profile_t *prof);

// Feed one received CAN frame. bus 0/1, 11-bit standard data frames only (caller filters ext/rtr).
void vehicle_state_on_frame(vehicle_state_t *s, int bus, uint32_t id, const uint8_t *data, uint8_t dlc,
                            uint32_t now_ms);

// Build the CANREPORT payload. seq and uptime_ms are both now_ms (bridge uptime).
void vehicle_state_build_report(const vehicle_state_t *s, uint32_t now_ms, can_bridge_report_t *out);
