// Web-sim shim for ESP32_SHARED_LIBS/src/BTOas.h. Layout matches the real 104-byte BTOasPacket
// (cmd u16 @0, sender @2, recipient @3, args[100] @4). The enums and every packet class used by
// the controller UI/settings are copied from the real header with the implementations from
// BTOas.cpp inlined, so command ids, config field offsets and accessors stay in lock-step with
// the firmware.
#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <string.h>
#include <string>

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

enum AuthResult
{
    AUTHRESULT_WAITING,
    AUTHRESULT_SUCCESS,
    AUTHRESULT_FAIL,
    AUTHRESULT_UPDATEKEY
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

enum RfCommandType
{
    RF_COMMAND_CHIP_CMD = 1,
    RF_COMMAND_BUTTON_ASSIGN = 2
};

enum RfCommandChipNumber
{
    RF_CMD_DELETE = 1,
    RF_CMD_LEARN_MOMENTARY = 2,
    RF_CMD_LEARN_TOGGLE = 3,
    RF_CMD_LEARN_RADIOBUTTON = 4
};

enum RfCommandButtonNumber
{
    RF_BUTTON_A = 1,
    RF_BUTTON_B = 2,
    RF_BUTTON_C = 3,
    RF_BUTTON_D = 4
};

enum BP32CMD
{
    BP32CMD_ENABLE_NEW_CONN,
    BP32CMD_FORGET_DEVICES,
    BP32CMD_DISCONNECT_DEVICES
};

enum HeightCalibrationType : uint8_t
{
    HEIGHT_CAL_MIN = 0,
    HEIGHT_CAL_MAX = 1,
    HEIGHT_CAL_MIN_RIDE_HEIGHT = 2
};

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
    void dump() {}
};
#define BTOAS_PACKET_SIZE sizeof(BTOasPacket)
static_assert(sizeof(BTOasPacket) == 104, "BTOasPacket must be 104 bytes on the wire");

// Outgoing packets
struct StatusPacket : BTOasPacket
{
    StatusPacket(float fp, float rp, float fd, float rd, float tank, uint32_t bittset, uint8_t aiPercentage)
    {
        this->cmd = STATUSREPORT;
        this->args16()[WHEEL_FRONT_PASSENGER].i = (uint16_t)fp;
        this->args16()[WHEEL_REAR_PASSENGER].i = (uint16_t)rp;
        this->args16()[WHEEL_FRONT_DRIVER].i = (uint16_t)fd;
        this->args16()[WHEEL_REAR_DRIVER].i = (uint16_t)rd;
        this->args16()[_TANK_INDEX].i = (uint16_t)tank;
        this->args8()[10].i = aiPercentage;
        this->args8()[11].i = 0;
        this->args32()[3].i = bittset;
    }
};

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
        sender = 0;
        recipient = 0;
    }
    int getProfile() { return args16()[4].i; }
};

struct AssignRecipientPacket : BTOasPacket
{
    AssignRecipientPacket(int n) { cmd = ASSIGNRECEPIENT; args32()[0].i = n; }
};
struct IdlePacket : BTOasPacket
{
    IdlePacket() { cmd = IDLE; }
};
struct MessagePacket : BTOasPacket
{
    MessagePacket(short recipientIn, std::string message)
    {
        cmd = MESSAGE;
        recipient = recipientIn;
        memcpy(args, message.data(), message.length() > 100 ? 100 : message.length());
    }
};

// Incoming packets
struct DetectPressureSensorsPacket : BTOasPacket
{
    DetectPressureSensorsPacket() { cmd = DETECTPRESSURESENSORS; }
};
struct CalibratePacket : BTOasPacket
{
    CalibratePacket() { cmd = CALIBRATE; }
};
struct ProfilePacket : BTOasPacket
{
    int getProfileIndex() { return (int)args32()[0].i; }
    int getProfile() { return getProfileIndex(); }
};
struct BooleanPacket : BTOasPacket
{
    bool getBoolean() { return args32()[0].i != 0; }
};
struct SaveCurrentPressuresToProfilePacket : ProfilePacket
{
    SaveCurrentPressuresToProfilePacket(int profileIndex)
    {
        cmd = SAVECURRENTPRESSURESTOPROFILE;
        args32()[0].i = (uint32_t)profileIndex;
    }
};
struct AirupQuickPacket : ProfilePacket
{
    AirupQuickPacket(int profileIndex)
    {
        cmd = AIRUPQUICK;
        args32()[0].i = (uint32_t)profileIndex;
    }
};
struct BaseProfilePacket : ProfilePacket
{
    BaseProfilePacket(int profileIndex)
    {
        cmd = BASEPROFILE;
        args32()[0].i = (uint32_t)profileIndex;
    }
};
struct RaiseOnPressureSetPacket : BooleanPacket
{
    RaiseOnPressureSetPacket(bool enable) { cmd = RAISEONPRESSURESET; args32()[0].i = enable; }
};
struct CompressorStatusPacket : BooleanPacket
{
    CompressorStatusPacket(bool enable) { cmd = COMPRESSORSTATUS; args32()[0].i = enable; }
};
struct RebootPacket : BTOasPacket
{
    RebootPacket() { cmd = REBOOT; }
};
struct TurnOffPacket : BTOasPacket
{
    TurnOffPacket() { cmd = TURNOFF; }
};
struct ResetAIPacket : BTOasPacket
{
    ResetAIPacket() { cmd = RESETAIPKT; }
};
struct StartwebPacket : BTOasPacket
{
    StartwebPacket(String ssid, String password)
    {
        cmd = STARTWEB;
        strcpy((char *)&args[0], ssid.c_str());
        strcpy((char *)&args[50], password.c_str());
    }
    String getSSID() { return String((char *)&args[0]); }
    String getPassword() { return String((char *)&args[50]); }
};

struct ConfigValuesPacket : BTOasPacket
{
    ConfigValuesPacket(bool setValues = false, uint8_t bagMaxPressure = 0, uint32_t systemShutoffTimeM = 0,
                       uint8_t compressorOnPSI = 0, uint8_t compressorOffPSI = 0, uint16_t pressureSensorMax = 0,
                       uint8_t rfButtonA = 0, uint8_t rfButtonB = 0, uint8_t rfButtonC = 0, uint8_t rfButtonD = 0,
                       uint8_t airUpBagStretchTriggerBelowPressure = 0, uint8_t airUpBagStretchPressure = 0,
                       uint8_t compressorCrankOffset = 0, uint32_t configFlagsBits = 0,
                       AuxillaryOutputModePayload auxillaryOutputConfig = {AUX_MODE_NONE, AUX_MODE_TIME_DECISECONDS, 0, 0})
    {
        this->cmd = GETCONFIGVALUES;
        *this->_systemShutoffTimeM() = systemShutoffTimeM;
        *this->_bagMaxPressure() = bagMaxPressure;
        *this->_compressorOnPSI() = compressorOnPSI;
        *this->_compressorOffPSI() = compressorOffPSI;
        *this->_pressureSensorMax() = pressureSensorMax;
        *this->_setValues() = setValues;
        *this->_rfButtonA() = rfButtonA;
        *this->_rfButtonB() = rfButtonB;
        *this->_rfButtonC() = rfButtonC;
        *this->_rfButtonD() = rfButtonD;
        *this->_AirUpBagStretchTriggerBelowPressure() = airUpBagStretchTriggerBelowPressure;
        *this->_AirUpBagStretchPressure() = airUpBagStretchPressure;
        *this->_compressorCrankOffset() = compressorCrankOffset;
        *this->_configFlagsBits() = configFlagsBits;
        this->_auxillaryOutputConfig()->mode = auxillaryOutputConfig.mode;
        this->_auxillaryOutputConfig()->timeUnit = auxillaryOutputConfig.timeUnit;
        this->_auxillaryOutputConfig()->time = auxillaryOutputConfig.time;
        this->_auxillaryOutputConfig()->interval = auxillaryOutputConfig.interval;
    }
    bool *_setValues() { return (bool *)&args8()[12 + 3].i; }
    uint8_t *_bagMaxPressure() { return (uint8_t *)&args8()[12 + 0].i; }
    uint32_t *_systemShutoffTimeM() { return &args32()[0].i; }
    uint8_t *_compressorOnPSI() { return (uint8_t *)&args8()[12 + 1].i; }
    uint8_t *_compressorOffPSI() { return (uint8_t *)&args8()[12 + 2].i; }
    uint16_t *_pressureSensorMax() { return (uint16_t *)&args16()[4].i; }
    uint8_t *_rfButtonA() { return (uint8_t *)&args8()[12 + 4].i; }
    uint8_t *_rfButtonB() { return (uint8_t *)&args8()[12 + 5].i; }
    uint8_t *_rfButtonC() { return (uint8_t *)&args8()[12 + 6].i; }
    uint8_t *_rfButtonD() { return (uint8_t *)&args8()[12 + 7].i; }
    uint8_t *_AirUpBagStretchTriggerBelowPressure() { return (uint8_t *)&args8()[12 + 8].i; }
    uint8_t *_AirUpBagStretchPressure() { return (uint8_t *)&args8()[12 + 9].i; }
    uint8_t *_compressorCrankOffset() { return (uint8_t *)&args8()[12 + 10].i; }
    uint32_t *_configFlagsBits() { return &args32()[1].i; }
    AuxillaryOutputModePayload *_auxillaryOutputConfig() { return (AuxillaryOutputModePayload *)&args32()[6].i; }
};

struct AuthPacket : BTOasPacket
{
    AuthPacket(uint32_t blePasskey, AuthResult authResult)
    {
        cmd = AUTHPACKET;
        args32()[0].i = blePasskey;
        args32()[1].i = (uint32_t)authResult;
    }
    uint32_t getBlePasskey() { return args32()[0].i; }
    AuthResult getBleAuthResult() { return (AuthResult)args32()[1].i; }
    void setBleAuthResult(AuthResult ar) { args32()[1].i = (uint32_t)ar; }
};

struct BP32Packet : BTOasPacket
{
    BP32Packet(BP32CMD bp32Cmd, bool value)
    {
        cmd = BP32PKT;
        args16()[0].i = (uint16_t)bp32Cmd;
        args16()[1].i = value ? 1 : 0;
    }
};
struct BroadcastNamePacket : BTOasPacket
{
    BroadcastNamePacket(String bleBroadcast)
    {
        cmd = BROADCASTNAME;
        int len = (int)bleBroadcast.length();
        if (len > 8)
            len = 8;
        strncpy((char *)&args[0], bleBroadcast.c_str(), len);
    }
    String getBroadcastName() { return String((char *)&args[0]); }
};

struct UpdateStatusRequestPacket : BTOasPacket
{
    bool _setStatus = false;
    UpdateStatusRequestPacket()
    {
        cmd = UPDATESTATUSREQUEST;
        memset(args, 0, sizeof(args));
        _setStatus = false;
    }
    UpdateStatusRequestPacket(String status) : UpdateStatusRequestPacket() { setStatus(status); }
    String getStatus() { return String((char *)&args[0]); }
    void setStatus(String status)
    {
        int len = (int)status.length();
        if (len > (int)sizeof(args))
            len = (int)sizeof(args);
        memset(args, 0, sizeof(args));
        strncpy((char *)&args[0], status.c_str(), len);
    }
};

struct RfCommandPacket : BTOasPacket
{
    RfCommandPacket(RfCommandType commandType, int commandValueOne, int commandValueTwo)
    {
        cmd = RFCOMMAND;
        args32()[0].i = (uint32_t)commandType;
        args32()[1].i = (uint32_t)commandValueOne;
        args32()[2].i = (uint32_t)commandValueTwo;
    }
    RfCommandType getCommandType() { return (RfCommandType)args32()[0].i; }
    RfCommandChipNumber getChipCommandNumber() { return (RfCommandChipNumber)args32()[1].i; }
    RfCommandButtonNumber getButtonNumber() { return (RfCommandButtonNumber)args32()[1].i; }
    int getPresetNumber() { return (int)args32()[2].i; }
};

struct AuxillaryOutputControlPacket : BooleanPacket
{
    AuxillaryOutputControlPacket(bool on) { cmd = AUXILLARYOUTPUTCONTROL; args32()[0].i = on ? 1 : 0; }
};

struct CalibrateHeightSensorsPacket : BTOasPacket
{
    CalibrateHeightSensorsPacket(uint8_t calibrationType)
    {
        cmd = CALIBRATEHEIGHTSENSORS;
        args32()[0].i = calibrationType;
    }
    uint8_t getCalibrationType() { return (uint8_t)args32()[0].i; }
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
