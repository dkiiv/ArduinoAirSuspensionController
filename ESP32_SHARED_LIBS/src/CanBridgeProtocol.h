#pragma once

// Wire contract between the ESP32-DualCAN CAN bridge (DualCAN_ESP32/) and the OASMan manifold.
// Pure C (no Arduino / ESP-IDF dependencies) so both firmwares include the same definition.
//
// Every packet is a BTOasPacket (104 bytes): cmd u16 LE at byte 0, sender byte 2, recipient byte 3,
// args[100] at byte 4. See ESP32_SHARED_LIBS/src/BTOas.h.
//
// Security/role: the bridge authenticates on the manifold's existing REST characteristic with the same
// passkey as the phone app, but sets a role byte in the (otherwise zero) tail of the AuthPacket. The
// manifold then knows this connection is the CAN bridge and does not count it as a phone/UI client.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define CAN_BRIDGE_BTOAS_SIZE 104
#define CAN_BRIDGE_CMD_AUTH 22    // BTOasIdentifier::AUTHPACKET
#define CAN_BRIDGE_CMD_REPORT 40  // BTOasIdentifier::CANREPORT (added)

// AuthPacket args: args32()[0] = passkey (bytes 4..7), args32()[1] = AuthResult (bytes 8..11).
// args[8] (packet byte 12) is zero for every existing UI client; the bridge sets it to its role.
#define CAN_BRIDGE_ROLE_OFFSET_IN_ARGS 8
#define CAN_BRIDGE_ROLE_UI 0
#define CAN_BRIDGE_ROLE_CAN_BRIDGE 1
// A bridge-role client must also present the dedicated bridge auth key (args[9..12], LE u32),
// separate from the UI passkey. Any client can set the role byte; only a provisioned bridge knows
// this key. Override per vehicle with -DCAN_BRIDGE_AUTH_KEY=0x... (same value in bridge profile.cfg
// `bridge_key=` or build flag, and in the manifold build).
#define CAN_BRIDGE_KEY_OFFSET_IN_ARGS 9
#ifndef CAN_BRIDGE_DEFAULT_KEY
#define CAN_BRIDGE_DEFAULT_KEY 0x4F41534Du // "OASM" default; change per vehicle in production
#endif
#ifndef CAN_BRIDGE_AUTH_KEY
#define CAN_BRIDGE_AUTH_KEY CAN_BRIDGE_DEFAULT_KEY
#endif
// Deliberate setup mode only: allow the shared default bridge key / default "OASMan" name on the
// bridge profile without unique per-vehicle provisioning. Default 0 = fail closed.
#ifndef CAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING
#define CAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING 0
#endif
// Unique manifold BLE name limit: the manifold advertisement carries the legacy BT_NAME field of at
// most 8 characters (matching is exact against this name). Names > 8 chars are rejected.
#define CAN_BRIDGE_BLE_NAME_MAX 8
static inline bool can_bridge_ble_name_valid(const char *s)
{
    if (!s || !*s)
        return false;
    size_t n = 0;
    while (s[n])
        n++;
    return n <= CAN_BRIDGE_BLE_NAME_MAX;
}

// CANREPORT (cmd 40) args[] layout. All multi-byte fields are little-endian.
#define CAN_REPORT_VERSION 3

enum
{
    CAN_REPORT_FLAG_AWAKE = 1u << 0,       // live CAN traffic within the bridge's awake timeout
    CAN_REPORT_FLAG_SPEED_VALID = 1u << 1, // speed_ms10 is a fresh, plausible value
    CAN_REPORT_FLAG_GEAR_VALID = 1u << 2,  // gear is a fresh, valid selector position
    CAN_REPORT_FLAG_STEER_VALID = 1u << 3, // steer_deg10 is fresh, plausible and the sensor says VALID
    CAN_REPORT_FLAG_BUS0_ALIVE = 1u << 4,  // frames on CAN0 within the alive timeout
    CAN_REPORT_FLAG_BUS1_ALIVE = 1u << 5,  // frames on CAN1 within the alive timeout
    CAN_REPORT_FLAG_LAT_ACCEL_VALID = 1u << 6, // lat_accel_ms2 derived from speed + steering + car geometry
};

// Gear published in CAN_REPORT_OFF_GEAR: the DBC DI_gear encoding (1=P 2=R 3=N 4=D), 0 = unknown.
enum
{
    CAN_GEAR_UNKNOWN = 0,
    CAN_GEAR_P = 1,
    CAN_GEAR_R = 2,
    CAN_GEAR_N = 3,
    CAN_GEAR_D = 4,
};

#define CAN_REPORT_OFF_VERSION 0
#define CAN_REPORT_OFF_FLAGS 1
#define CAN_REPORT_OFF_GEAR 2
#define CAN_REPORT_OFF_RESERVED 3
#define CAN_REPORT_OFF_SPEED_MS10 4   // u16 LE, 0.01 m/s
#define CAN_REPORT_OFF_STEER_DEG10 6  // i16 LE, 0.1 deg (positive = DBC SCCM_steeringAngle sign)
#define CAN_REPORT_OFF_SEQ 8          // u32 LE, bridge uptime ms when the report was built
#define CAN_REPORT_OFF_UPTIME_MS 12   // u32 LE
#define CAN_REPORT_OFF_LAT_ACCEL_MS2 16 // i16 LE, lateral acceleration 0.01 m/s^2 (v^2*tan(steer/ratio)/wheelbase)
#define CAN_REPORT_OFF_SAMPLE_AGE_MS 18 // u16 LE, age of the oldest sample used in this report (ms)

typedef struct
{
    uint8_t version;
    uint8_t flags;
    uint8_t gear;
    uint16_t speed_ms10;
    int16_t steer_deg10;
    uint32_t seq;
    uint32_t uptime_ms;
    int16_t lat_accel_ms2;
    uint16_t sample_age_ms;
} can_bridge_report_t;

static inline uint16_t can_bridge_get_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static inline void can_bridge_put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline uint32_t can_bridge_get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void can_bridge_put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

// Build the bridge's AuthPacket: passkey + AUTHRESULT_WAITING + role byte + bridge key.
static inline void can_bridge_encode_auth_key(uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE], uint32_t passkey, uint32_t bridge_key)
{
    memset(pkt, 0, CAN_BRIDGE_BTOAS_SIZE);
    can_bridge_put_le16(pkt, CAN_BRIDGE_CMD_AUTH);
    uint8_t *args = pkt + 4;
    can_bridge_put_le32(args + 0, passkey);
    can_bridge_put_le32(args + 4, 0); // AUTHRESULT_WAITING
    args[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS] = CAN_BRIDGE_ROLE_CAN_BRIDGE;
    can_bridge_put_le32(args + CAN_BRIDGE_KEY_OFFSET_IN_ARGS, bridge_key);
}

// Auth responses must not echo the request secrets: keep only the result (args[4..7]) and zero the
// passkey (args[0..3]), role byte (args[8]) and bridge key (args[9..12]).
static inline void can_bridge_scrub_auth_response(uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE])
{
    uint8_t *args = pkt + 4;
    memset(args, 0, 4);
    args[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS] = 0;
    memset(args + CAN_BRIDGE_KEY_OFFSET_IN_ARGS, 0, 4);
}

static inline void can_bridge_encode_auth(uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE], uint32_t passkey)
{
    can_bridge_encode_auth_key(pkt, passkey, CAN_BRIDGE_AUTH_KEY);
}

// Classify a REST-characteristic notification / write payload:
// 0 = not an auth response, 1 = success, 2 = fail, 3 = update-key, -1 = waiting (request echo).
// Only an exact result value of 3 is update-key; any other unknown value is not an auth response.
static inline int can_bridge_auth_result(const uint8_t *pkt, size_t len)
{
    if (len != CAN_BRIDGE_BTOAS_SIZE || can_bridge_get_le16(pkt) != CAN_BRIDGE_CMD_AUTH)
        return 0;
    const uint32_t r = can_bridge_get_le32(pkt + 4 + 4);
    if (r == 0)
        return -1;
    if (r == 1)
        return 1;
    if (r == 2)
        return 2;
    if (r == 3)
        return 3;
    return 0;
}

static inline void can_bridge_encode_report(uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE], const can_bridge_report_t *r)
{
    memset(pkt, 0, CAN_BRIDGE_BTOAS_SIZE);
    can_bridge_put_le16(pkt, CAN_BRIDGE_CMD_REPORT);
    uint8_t *a = pkt + 4;
    a[CAN_REPORT_OFF_VERSION] = r->version;
    a[CAN_REPORT_OFF_FLAGS] = r->flags;
    a[CAN_REPORT_OFF_GEAR] = r->gear;
    can_bridge_put_le16(a + CAN_REPORT_OFF_SPEED_MS10, r->speed_ms10);
    can_bridge_put_le16(a + CAN_REPORT_OFF_STEER_DEG10, (uint16_t)r->steer_deg10);
    can_bridge_put_le32(a + CAN_REPORT_OFF_SEQ, r->seq);
    can_bridge_put_le32(a + CAN_REPORT_OFF_UPTIME_MS, r->uptime_ms);
    can_bridge_put_le16(a + CAN_REPORT_OFF_LAT_ACCEL_MS2, (uint16_t)r->lat_accel_ms2);
    can_bridge_put_le16(a + CAN_REPORT_OFF_SAMPLE_AGE_MS, r->sample_age_ms);
}

// 1 if this is a valid CANREPORT packet of the exact wire size, 0 otherwise.
static inline int can_bridge_decode_report(const uint8_t *pkt, size_t len, can_bridge_report_t *r)
{
    if (len != CAN_BRIDGE_BTOAS_SIZE || can_bridge_get_le16(pkt) != CAN_BRIDGE_CMD_REPORT)
        return 0;
    const uint8_t *a = pkt + 4;
    r->version = a[CAN_REPORT_OFF_VERSION];
    r->flags = a[CAN_REPORT_OFF_FLAGS];
    r->gear = a[CAN_REPORT_OFF_GEAR];
    r->speed_ms10 = can_bridge_get_le16(a + CAN_REPORT_OFF_SPEED_MS10);
    r->steer_deg10 = (int16_t)can_bridge_get_le16(a + CAN_REPORT_OFF_STEER_DEG10);
    r->seq = can_bridge_get_le32(a + CAN_REPORT_OFF_SEQ);
    r->uptime_ms = can_bridge_get_le32(a + CAN_REPORT_OFF_UPTIME_MS);
    r->lat_accel_ms2 = (int16_t)can_bridge_get_le16(a + CAN_REPORT_OFF_LAT_ACCEL_MS2);
    r->sample_age_ms = can_bridge_get_le16(a + CAN_REPORT_OFF_SAMPLE_AGE_MS);
    return r->version == CAN_REPORT_VERSION;
}
