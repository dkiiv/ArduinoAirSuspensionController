#pragma once

// Car profile: profile.cfg + the DBC file it names (both in the same folder, SPIFFS /spiffs on the
// bridge). Maps the car's speed / gear / steering DBC signals onto the bridge's labelled roles and
// holds the car geometry used to derive lateral acceleration. Pure C, host-testable.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "CanBridgeProtocol.h"
#include "dbc_parser.h"
#include "signal_decode.h"

#define CP_STR_LEN 64
#define CP_SIG_COUNT 5
#define CP_MAX_GEAR 8

enum
{
    CP_SPEED = 0,
    CP_GEAR = 1,
    CP_STEER = 2,
    CP_STEER_VALIDITY = 3,
    CP_STEER_STATUS = 4,
};

typedef struct
{
    bool valid;
    char dbc_file[CP_STR_LEN];
    uint32_t bitrate_kbps;
    float speed_to_ms; // decoded speed unit -> m/s
    float wheelbase_m; // 0 = lateral acceleration disabled
    float steer_ratio; // steering wheel degrees per road-wheel degree
    uint32_t bridge_key; // auth key presented with the bridge role (default CAN_BRIDGE_AUTH_KEY)
    char ble_name[32];   // expected exact manifold BLE name; empty = legacy "OASMan" prefix (and exact when set)

    signal_def_t defs[CP_SIG_COUNT]; // unused slots have msg_id == 0xFFFFFFFF
    char names[CP_SIG_COUNT][DBC_NAME_MAX];

    int idx_speed; // index into defs (== CP_SPEED), or -1 when not configured
    int idx_gear;
    int idx_steer;
    int idx_steer_validity;
    int idx_steer_status;
    bool has_steer_validity;
    bool has_steer_status;
    uint32_t steer_validity_ok;
    uint32_t steer_status_ok;

    uint8_t gear_count;
    uint64_t gear_raw[CP_MAX_GEAR];
    uint8_t gear_code[CP_MAX_GEAR]; // CAN_GEAR_* code

    char err[192];
} car_profile_t;

// Load <dir>/profile.cfg and the DBC file it names. Fills p->err and returns false on error.
bool car_profile_load(car_profile_t *p, const char *dir, char *err, size_t errlen);

// Map a decoded gear selector value to CAN_GEAR_* (0 = not a valid P/R/N/D position).
uint8_t car_profile_gear(const car_profile_t *p, double decoded_gear);
// Map the raw extracted gear selector value (before scale/offset) to CAN_GEAR_*.
uint8_t car_profile_gear_raw(const car_profile_t *p, uint64_t raw);
