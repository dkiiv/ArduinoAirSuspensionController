// Web-sim shim for ESP32_SHARED_LIBS/src/BTOas.h: the wire enums and the handful of packet
// classes the drive/manual screens construct. Layout matches the real 104-byte BTOasPacket
// (cmd u16 @0, sender @2, recipient @3, args[100] @4). The real enums are copied verbatim so
// command ids and ConfigFlagsBit stay in lock-step with the firmware.
#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

#include "user_defines.h"

enum BTOasIdentifier
{
    IDLE = 0,
    STATUSREPORT = 1,
    AIRSM = 4,
    AIRUPQUICK = 7,
    BASEPROFILE = 8,
    RAISEONPRESSURESET = 11,
    REBOOT = 12,
    CALIBRATE = 13,
    STARTWEB = 14,
    ASSIGNRECEPIENT = 15,
    MESSAGE = 16,
    SAVECURRENTPRESSURESTOPROFILE = 17,
    PRESETREPORT = 18,
    GETCONFIGVALUES = 21,
    AUTHPACKET = 22,
    COMPRESSORSTATUS = 24,
    TURNOFF = 25,
    DETECTPRESSURESENSORS = 27,
    RESETAIPKT = 29,
    BP32PKT = 30,
    BROADCASTNAME = 35,
    UPDATESTATUSREQUEST = 36,
    RFCOMMAND = 37,
    AUXILLARYOUTPUTCONTROL = 38,
    CALIBRATEHEIGHTSENSORS = 39,
    CANREPORT = 40,
    STANCECMD = 41
};

enum StatusPacketBittset
{
    COMPRESSOR_FROZEN,
    COMPRESSOR_STATUS_ON,
    ACC_STATUS_ON,
    TIMER_STATUS_EXPIRED,
    CLOCK,
    EBRAKE_STATUS_ON,
    ADJUSTMENT_IN_PROGRESS
};

enum ConfigFlagsBit
{
    CONFIG_MAINTAIN_PRESSURE = 0,
    CONFIG_RISE_ON_START = 1,
    CONFIG_AIR_OUT_ON_SHUTOFF = 2,
    CONFIG_HEIGHT_SENSOR_MODE = 3,
    CONFIG_SAFETY_MODE = 4,
    CONFIG_AI_STATUS_ENABLED = 5,
    CONFIG_SENSORLESS_LEVELING = 6
};

enum AuxillaryOutputMode : uint8_t
{
    AUX_MODE_NONE,
    AUX_MODE_STARTUP_TIMED,
    AUX_MODE_SHUTDOWN_TIMED,
};

enum AuxillaryOutputModeTimeUnit : uint8_t
{
    AUX_MODE_TIME_DECISECONDS,
    AUX_MODE_TIME_SECONDS,
    AUX_MODE_TIME_MINUTES,
    AUX_MODE_TIME_HOURS
};

struct AuxillaryOutputModePayload
{
    AuxillaryOutputMode mode;
    AuxillaryOutputModeTimeUnit timeUnit;
    uint8_t time;
    uint8_t interval;
};
static_assert(sizeof(AuxillaryOutputModePayload) == 4, "AuxillaryOutputModePayload must pack into 32 bits");

union BTOasValue32
{
    uint32_t i;
    float f;
};
union BTOasValue16
{
    uint16_t i;
};
union BTOasValue8
{
    uint8_t i;
};

struct BTOasPacket
{
    uint16_t cmd;
    uint8_t sender;
    uint8_t recipient;
    uint8_t args[100];

    BTOasPacket() : cmd(IDLE), sender(0), recipient(0), args{} {}
    uint8_t *tx() { return (uint8_t *)&cmd; }
    BTOasValue8 *args8() { return (BTOasValue8 *)args; }
    BTOasValue16 *args16() { return (BTOasValue16 *)args; }
    BTOasValue32 *args32() { return (BTOasValue32 *)args; }
};
#define BTOAS_PACKET_SIZE sizeof(BTOasPacket)
static_assert(sizeof(BTOasPacket) == 104, "BTOasPacket must be 104 bytes on the wire");

struct PresetPacket : BTOasPacket
{
    PresetPacket(int profileIndex, float fp, float rp, float fd, float rd)
    {
        this->cmd = PRESETREPORT;
        args16()[WHEEL_FRONT_PASSENGER].i = (uint16_t)fp;
        args16()[WHEEL_REAR_PASSENGER].i = (uint16_t)rp;
        args16()[WHEEL_FRONT_DRIVER].i = (uint16_t)fd;
        args16()[WHEEL_REAR_DRIVER].i = (uint16_t)rd;
        args16()[4].i = (uint16_t)profileIndex;
    }
    int getProfile() { return args16()[4].i; }
};

struct ProfilePacket : BTOasPacket
{
    int getProfileIndex() { return (int)args32()[0].i; }
};
struct BooleanPacket : BTOasPacket
{
    bool getBoolean() { return args32()[0].i != 0; }
};
struct SaveCurrentPressuresToProfilePacket : ProfilePacket
{
    SaveCurrentPressuresToProfilePacket(int profileIndex)
    {
        this->cmd = SAVECURRENTPRESSURESTOPROFILE;
        args32()[0].i = (uint32_t)profileIndex;
    }
};
struct AirupQuickPacket : ProfilePacket
{
    AirupQuickPacket(int profileIndex)
    {
        this->cmd = AIRUPQUICK;
        args32()[0].i = (uint32_t)profileIndex;
    }
};
struct BaseProfilePacket : ProfilePacket
{
    BaseProfilePacket(int profileIndex)
    {
        this->cmd = BASEPROFILE;
        args32()[0].i = (uint32_t)profileIndex;
    }
};

struct ConfigValuesPacket : BTOasPacket
{
    ConfigValuesPacket() { this->cmd = GETCONFIGVALUES; }
    bool *_setValues() { return (bool *)&args8()[12 + 3].i; }
    uint8_t *_bagMaxPressure() { return (uint8_t *)&args8()[12 + 0].i; }
    uint32_t *_systemShutoffTimeM() { return &args32()[0].i; }
    uint8_t *_compressorOnPSI() { return (uint8_t *)&args8()[12 + 1].i; }
    uint8_t *_compressorOffPSI() { return (uint8_t *)&args8()[12 + 2].i; }
    uint16_t *_pressureSensorMax() { return (uint16_t *)&args16()[4].i; }
    uint32_t *_configFlagsBits() { return &args32()[1].i; }
    AuxillaryOutputModePayload *_auxillaryOutputConfig() { return (AuxillaryOutputModePayload *)&args32()[6].i; }
};

struct StanceCommandPacket : BTOasPacket
{
    StanceCommandPacket(uint8_t stance, bool on)
    {
        this->cmd = STANCECMD;
        args8()[0].i = stance;
        args8()[1].i = on ? 1 : 0;
    }
    uint8_t getStance() { return args8()[0].i; }
    bool getOn() { return args8()[1].i != 0; }
};
