#pragma once

// Notify-frame length guards (pure, host-testable). The notify callback must check the
// frame length BEFORE casting pData to a packet struct or reading any field: a short
// frame would otherwise read past the received buffer. BTOasPacket layout: 2-byte cmd,
// 1-byte sender, 1-byte recipient, then 100 bytes of args (104 bytes total).
#include <cstddef>
#include <cstdint>

static constexpr size_t BT_NOTIFY_HEADER_SIZE = 4;   // cmd + sender + recipient
static constexpr size_t BT_NOTIFY_FULL_PACKET_SIZE = 104; // BTOAS_PACKET_SIZE (4 + 100 args)
// Status: args16[0..4] (args 0..9), args32[3] (args 12..15), args8[10] -> header + 16.
static constexpr size_t BT_NOTIFY_STATUS_MIN = 20;
// Auth: getBleAuthResult reads args32[1] (args 4..7) -> header + 8.
static constexpr size_t BT_NOTIFY_AUTH_MIN = 12;
// Preset: args16[0..4] (args 0..9) -> header + 10.
static constexpr size_t BT_NOTIFY_PRESET_MIN = 14;
// Rest header only: the 2-byte cmd (read before any per-cmd field access).
static constexpr size_t BT_NOTIFY_REST_MIN = 2;

// BTOasIdentifier values (ESP32_SHARED_LIBS/src/BTOas.h).
static constexpr uint16_t BT_CMD_PRESETREPORT = 18;
static constexpr uint16_t BT_CMD_GETCONFIGVALUES = 21;
static constexpr uint16_t BT_CMD_AUTHPACKET = 22;
static constexpr uint16_t BT_CMD_UPDATESTATUSREQUEST = 36;

static inline bool btNotifyStatusLengthOk(size_t length) { return length >= BT_NOTIFY_STATUS_MIN; }
static inline bool btNotifyRestLengthOk(size_t length) { return length >= BT_NOTIFY_REST_MIN; }
static inline bool btNotifyAuthLengthOk(size_t length) { return length >= BT_NOTIFY_AUTH_MIN; }
static inline bool btNotifyPresetLengthOk(size_t length) { return length >= BT_NOTIFY_PRESET_MIN; }
static inline bool btNotifyFullPacketLengthOk(size_t length) { return length >= BT_NOTIFY_FULL_PACKET_SIZE; }

// Per-cmd minimum: Auth/Preset read fixed fields; GETCONFIGVALUES/UPDATESTATUSREQUEST
// memcpy the whole 100-byte args array, so they need a full packet. Other cmds only
// need the header (cmd) here.
static inline bool btNotifyCommandLengthOk(uint16_t cmd, size_t length)
{
    if (length < BT_NOTIFY_REST_MIN)
        return false;
    switch (cmd)
    {
    case BT_CMD_AUTHPACKET: return length >= BT_NOTIFY_AUTH_MIN;
    case BT_CMD_PRESETREPORT: return length >= BT_NOTIFY_PRESET_MIN;
    case BT_CMD_GETCONFIGVALUES:
    case BT_CMD_UPDATESTATUSREQUEST: return length >= BT_NOTIFY_FULL_PACKET_SIZE;
    default: return true;
    }
}
