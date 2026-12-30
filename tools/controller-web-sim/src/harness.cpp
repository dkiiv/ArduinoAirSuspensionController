// Web-sim harness: LVGL port for Emscripten, two transports (fake car / live Web Bluetooth),
// packet decoding mirroring the firmware's ble.cpp notification handlers, the settings screen
// support stubs, and the Scr base-class implementation.
// The UI itself is the real firmware code: ui_scrDrive.cpp, ui_scrManual.cpp, ui_scrSettings.cpp,
// option.cpp, radioOption.cpp, drive_mode.cpp, BTOas.cpp and the Montserrat fonts.
#include "lvgl.h"

#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "bt/ble.h"
#include "ui/ui.h"
#include "ui/screens/ui_scrDrive.h"
#include "ui/screens/ui_scrManual.h"
#include "ui/screens/ui_scrSettings.h"
#include "ui/components/option.h"
#include "ui/components/navbar.h"
#include "ui/components/statusbar.h"
#include "drive/drive_mode.h"
#include "drive/preset_map.h"
#include "utils/util.h"
#include "utils/imu.h"
#include "utils/auto_rotate.h"
#include "utils/wake_on_movement.h"
#include "custom_car_storage.h"
#include "serial_image_upload.h"
#include "directdownload.h"
#include "waveshare/waveshare.h"
#include "waveshare/board_driver_util.h"
#include "stance_logic.h" // real manifold rules: stanceCanEngage / stanceMustEnd / stanceLevelToHeight
#include "MotionInterlock.h" // same fresh-CAN motion condition as the controller UI

void requestPasskeyChange(uint32_t newPasskey); // also declared in Wireless_Controller/src/bt/ble.h

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#define SIM_EXPORT extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define SIM_EXPORT extern "C"
#endif

#ifndef MAX_PROFILE_COUNT
#define MAX_PROFILE_COUNT 5
#endif

// ───────────────────────────── fake clock (Arduino millis/delay) ─────────────────────────────
static uint32_t s_now_ms = 1000;
unsigned long millis() { return s_now_ms; }
void delay(unsigned long ms) { s_now_ms += (uint32_t)ms; }

// ───────────────────────────── shared status block (was the BLE task) ─────────────────────────────
int currentPressures[5] = {50, 50, 50, 50, 0};
int profilePressures[5][4] = {};
uint32_t statusBittset = 0;
uint8_t AIPercentage = 0;
int currentPreset = 1; // 1-based, follows the active preset (index + 1)
bool profileUpdated = false;
ConfigValuesPacket util_configValues(false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    {AUX_MODE_NONE, AUX_MODE_TIME_DECISECONDS, 1, 0});
UpdateStatusRequestPacket util_statusRequestPacket;

SCREEN currentScreen = SCREEN_HOME;
Scr *currentScr = nullptr;
Scr *screens[3] = {nullptr, nullptr, nullptr};

std::vector<ble_addr_t> authblacklist;

// ───────────────────────────── transport state ─────────────────────────────
static bool g_live = false;       // false = fake manifold, true = live Web Bluetooth
static bool g_bleConnected = false;
static AuthResult g_authResult = AUTHRESULT_SUCCESS; // fake mode starts "linked + authed"
static uint32_t g_valveBits = 0;
static uint8_t g_rxBuf[128];
static char g_fakeName[16] = "OASMan";

// ───────────────────────────── fake car ─────────────────────────────
namespace car
{
bool linked = true; // BLE link to the manifold
bool can = true;    // CAN bridge data fresh
uint8_t gear = CAN_GEAR_P; // 1=P 2=R 3=N 4=D
float mph = 0.0f;
int activePreset = drive::kPresetMed; // 0 air out, 1 Low, 2 Medium, 3 High, 4 spare
uint8_t stance = STANCE_NONE;
float w[4] = {50, 50, 50, 50}; // heights %: FP, RP, FD, RD
float preset[MAX_PROFILE_COUNT][4];
float trim[4] = {0, 0, 0, 0}; // manual trims off the target, cleared on preset/stance/gear change
uint8_t valves = 0;           // SOLENOID_INDEX bitmask
} // namespace car

static VehicleStatus g_vs;
static bool g_vsValid = false;
static uint32_t g_vsAt = 0;
static drive::DriveMode g_shadow; // read-only mirror used for the state readout only
static uint32_t g_packets = 0;
static uint32_t g_settingsClicks = 0;
static int g_lastAirup = -1, g_lastSave = -1; // last profile index the UI asked the manifold for
static uint32_t g_airups = 0, g_saves = 0;
static bool g_compressorOn = false;
static uint32_t g_fakePasskey = BLE_PASSKEY;
static uint32_t g_pendingPasskey = 0;
static uint32_t g_pendingPasskeySetAt = 0;
static uint32_t g_lastWaitingAuthAt = 0;
static bool g_hasWaitingAuth = false;
static const uint32_t kFakeConfigFlagsDefault = (1u << CONFIG_MAINTAIN_PRESSURE) | (1u << CONFIG_HEIGHT_SENSOR_MODE);
static ConfigValuesPacket g_fakeConfig(false, 200, 0, 100, 150, 200, 0, 0, 0, 0, 0, 0, 0,
    kFakeConfigFlagsDefault, {AUX_MODE_NONE, AUX_MODE_TIME_DECISECONDS, 1, 0});

// Same gate as the manifold's heightHoldEnabled().
static bool fakeHeightHoldEnabled()
{
    const uint32_t flags = *g_fakeConfig._configFlagsBits();
    return (flags & (1u << CONFIG_HEIGHT_SENSOR_MODE)) &&
           (flags & (1u << CONFIG_MAINTAIN_PRESSURE)) &&
           !(flags & (1u << CONFIG_SAFETY_MODE));
}

static void carInit()
{
    car::linked = true;
    car::can = true;
    car::gear = CAN_GEAR_P;
    car::mph = 0.0f;
    car::activePreset = drive::kPresetMed;
    car::stance = STANCE_NONE;
    for (int i = 0; i < 4; i++)
        car::w[i] = 50.0f;
    for (int p = 0; p < MAX_PROFILE_COUNT; p++)
        for (int i = 0; i < 4; i++)
            car::preset[p][i] = 50.0f;
    for (int i = 0; i < 4; i++)
        car::preset[0][i] = 0.0f; // profile 0 = air out (manifold internal only)
    for (int i = 0; i < 4; i++)
    {
        car::preset[drive::kPresetLow][i] = 35.0f;  // Low
        car::preset[drive::kPresetMed][i] = 50.0f;  // Medium
        car::preset[drive::kPresetHigh][i] = 66.0f; // High
    }
    // profile 4 (spare) stays at the default 50 and is never selected by the drive UI
    g_airups = g_saves = 0;
    g_lastAirup = g_lastSave = -1;
    memset(car::trim, 0, sizeof(car::trim));
    car::valves = 0;
    g_compressorOn = false;
    g_fakePasskey = BLE_PASSKEY;
    g_pendingPasskey = 0;
    g_pendingPasskeySetAt = 0;
    g_lastWaitingAuthAt = 0;
    g_hasWaitingAuth = false;
    g_fakeConfig = ConfigValuesPacket(false, 200, 0, 100, 150, 200, 0, 0, 0, 0, 0, 0, 0,
        kFakeConfigFlagsDefault, {AUX_MODE_NONE, AUX_MODE_TIME_DECISECONDS, 1, 0});
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Height target for wheel i from the active preset and the stance (same rules as stance.cpp).
static float carTarget(int i)
{
    const bool front = (i == WHEEL_FRONT_PASSENGER || i == WHEEL_FRONT_DRIVER);
    const float low = car::preset[drive::kPresetLow][i], med = car::preset[drive::kPresetMed][i],
                high = car::preset[drive::kPresetHigh][i];
    float t = car::preset[car::activePreset][i];
    if (car::stance == STANCE_AIR_OUT)
        t = 0.0f;
    else if (car::stance == STANCE_CHEETAH)
        t = front ? stanceLevelToHeight(0.25f, low, med, high) : stanceLevelToHeight(1.5f, low, med, high);
    else if (car::stance == STANCE_AXLE_LIFT && front)
    {
        const float lift = stanceLevelToHeight(1.5f, low, med, high);
        if (lift > t)
            t = lift; // never lower the nose
    }
    return clampf(t + car::trim[i], 0.0f, 100.0f);
}

static void carPublish()
{
    for (int p = 0; p < MAX_PROFILE_COUNT; p++)
        for (int i = 0; i < 4; i++)
            profilePressures[p][i] = (int)lroundf(car::preset[p][i]);
    for (int i = 0; i < 4; i++)
        currentPressures[i] = (int)lroundf(car::w[i]);
    currentPressures[4] = 0;
    currentPreset = (int)car::activePreset + 1; // 1-based mirror of the active preset

    bool adjusting = false;
    for (int i = 0; i < 4; i++)
        if (fabsl(carTarget(i) - car::w[i]) > 0.3f)
            adjusting = true;
    statusBittset = (adjusting ? (1u << ADJUSTMENT_IN_PROGRESS) : 0u) |
                    (g_compressorOn ? (1u << COMPRESSOR_STATUS_ON) : 0u);

    const bool fresh = car::can;
    g_vs = VehicleStatus();
    g_vs.fresh = fresh;
    g_vs.awake = fresh;
    g_vs.speedValid = fresh;
    g_vs.gearValid = fresh;
    g_vs.gear = car::gear;
    g_vs.presetIndex = (uint8_t)car::activePreset;
    g_vs.speedMs = car::mph / 2.2369363f;
    g_vs.ageMs = 0;
    g_vs.stance = car::stance;
    g_vsValid = true;
    g_vsAt = s_now_ms;
}

static void carStep(float dtMs)
{
    const float dtS = dtMs / 1000.0f;
    const bool liveCan = car::can; // fresh speed + gear

    // A stance ends by itself where it stops making sense (stance.cpp stanceLoop / stanceMustEnd).
    if (car::stance != STANCE_NONE)
    {
        if (!liveCan || !fakeHeightHoldEnabled())
            car::stance = STANCE_NONE; // lost CAN or height hold disabled: side of caution
        else if (stanceMustEnd(car::stance, car::gear, car::mph))
            car::stance = STANCE_NONE;
    }
    if (liveCan && (car::gear != MOTION_GEAR_P || car::mph > MOTION_MOVE_MPH))
    {
        for (int i = 0; i < 4; i++)
            car::trim[i] = 0.0f; // manual trims belong to the parked car
        car::valves = 0;
        if (!g_live)
            g_valveBits = 0;
    }

    // Manual pills: holding an arrow moves its trim target at 24 %/s.
    for (int i = 0; i < 4; i++)
    {
        if (car::valves & (1u << (2 * i)))
            car::trim[i] += 24.0f * dtS;
        if (car::valves & (1u << (2 * i + 1)))
            car::trim[i] -= 24.0f * dtS;
        car::trim[i] = clampf(car::trim[i], -100.0f, 100.0f);
    }

    // Wheels move toward their targets: 9 %/s up, 14 %/s down.
    for (int i = 0; i < 4; i++)
    {
        const float t = carTarget(i);
        const float d = t - car::w[i];
        const float m = (d > 0.0f ? 9.0f : 14.0f) * dtS;
        car::w[i] += fabsl(d) <= m ? d : (d > 0.0f ? m : -m);
    }
    carPublish();

    drive::Inputs in;
    in.nowMs = s_now_ms;
    in.linked = car::linked;
    in.fresh = g_vs.fresh;
    in.speedValid = g_vs.speedValid;
    in.speedMph = car::mph;
    in.gearValid = g_vs.gearValid;
    in.gear = car::gear;
    if (car::stance == STANCE_AIR_OUT) in.carStance = drive::Stance::AirOut;
    else if (car::stance == STANCE_CHEETAH) in.carStance = drive::Stance::Cheetah;
    else if (car::stance == STANCE_AXLE_LIFT) in.carStance = drive::Stance::AxleLift;
    g_shadow.tick(in);
}

// ───────────────────────────── BLE notification decoding (mirrors Wireless_Controller/src/bt/ble.cpp) ─────────────────────────────
static void handleRestRx(const uint8_t *data, int len)
{
    if (!data || len < 4)
        return;
    BTOasPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    memcpy(&pkt, data, len > (int)BTOAS_PACKET_SIZE ? (int)BTOAS_PACKET_SIZE : len);
    // Fixed-size REST packets are 104 bytes; ignore short/split notifications instead of
    // acting on zero-padded partial data.
    if ((pkt.cmd == PRESETREPORT || pkt.cmd == GETCONFIGVALUES || pkt.cmd == AUTHPACKET) &&
        len < (int)BTOAS_PACKET_SIZE)
        return;

    if (pkt.cmd == AUTHPACKET)
    {
        const AuthResult result = ((AuthPacket *)&pkt)->getBleAuthResult();
        g_authResult = result;
        if (g_pendingPasskey != 0 && result == AUTHRESULT_SUCCESS)
        {
            const uint32_t newKey = g_pendingPasskey;
            g_pendingPasskey = 0;
            AuthPacket update(newKey, AUTHRESULT_UPDATEKEY);
            sendRestPacket(&update);
            if (!g_live)
            {
                setblePasskey(newKey);
                showDialog("Passkey changed", lv_color_hex(0x22bb33));
            }
        }
        else if (g_pendingPasskey != 0 && result == AUTHRESULT_FAIL)
        {
            g_pendingPasskey = 0;
            g_authResult = AUTHRESULT_SUCCESS; // keep the session on the old key
            showDialog("Passkey not changed", lv_color_hex(0xFF0000));
        }
    }
    if (g_authResult != AUTHRESULT_SUCCESS)
        return;

    switch (pkt.cmd)
    {
    case PRESETREPORT:
    {
        PresetPacket *profile = (PresetPacket *)&pkt;
        const int idx = profile->getProfile();
        if (idx < 0 || idx >= MAX_PROFILE_COUNT)
            break;
        profilePressures[idx][WHEEL_FRONT_PASSENGER] = profile->args16()[WHEEL_FRONT_PASSENGER].i;
        profilePressures[idx][WHEEL_REAR_PASSENGER] = profile->args16()[WHEEL_REAR_PASSENGER].i;
        profilePressures[idx][WHEEL_FRONT_DRIVER] = profile->args16()[WHEEL_FRONT_DRIVER].i;
        profilePressures[idx][WHEEL_REAR_DRIVER] = profile->args16()[WHEEL_REAR_DRIVER].i;
        profileUpdated = true;
        break;
    }
    case GETCONFIGVALUES:
        memcpy(util_configValues.args, pkt.args, sizeof(BTOasPacket::args));
        *util_configValues._setValues() = true;
        break;
    case UPDATESTATUSREQUEST:
        memcpy(util_statusRequestPacket.args, pkt.args, sizeof(BTOasPacket::args));
        util_statusRequestPacket._setStatus = true;
        break;
    default:
        break;
    }
}

static void handleStatusRx(const uint8_t *data, int len)
{
    if (!data || len < 20)
        return;
    BTOasPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    memcpy(&pkt, data, len > (int)BTOAS_PACKET_SIZE ? (int)BTOAS_PACKET_SIZE : len);
    if (pkt.cmd != STATUSREPORT)
        return;

    StatusPacket *status = (StatusPacket *)&pkt;
    currentPressures[WHEEL_FRONT_PASSENGER] = status->args16()[WHEEL_FRONT_PASSENGER].i;
    currentPressures[WHEEL_REAR_PASSENGER] = status->args16()[WHEEL_REAR_PASSENGER].i;
    currentPressures[WHEEL_FRONT_DRIVER] = status->args16()[WHEEL_FRONT_DRIVER].i;
    currentPressures[WHEEL_REAR_DRIVER] = status->args16()[WHEEL_REAR_DRIVER].i;
    currentPressures[_TANK_INDEX] = status->args16()[_TANK_INDEX].i;
    statusBittset = status->args32()[3].i;
    AIPercentage = status->args8()[10].i;

    if (len >= BTOAS_PACKET_SIZE)
    {
        VehicleStatus vehicle;
        const bool valid = decodeVehicleStatus(status->args, sizeof(status->args), vehicle);
        g_vs = vehicle;
        g_vsValid = valid;
        g_vsAt = s_now_ms;
        if (valid && vehicle.presetIndex < MAX_PROFILE_COUNT)
            currentPreset = (int)vehicle.presetIndex + 1;
    }
}

// ───────────────────────────── JS bridge (live Web Bluetooth transport) ─────────────────────────────
#ifdef __EMSCRIPTEN__
EM_JS(void, em_ble_send, (int kind, uintptr_t ptr, int len), {
    if (typeof window !== 'undefined' && window.OAS_BLE_SEND) {
        try {
            window.OAS_BLE_SEND(kind, HEAPU8.slice(ptr, ptr + len));
        } catch (e) {
            console.error('OAS_BLE_SEND failed', e);
        }
    }
});
#else
static void em_ble_send(int, uintptr_t, int) {}
#endif

static void emitValves()
{
    if (g_live)
        em_ble_send(1, (uintptr_t)&g_valveBits, 4);
}

bool isConnectedToManifold() { return g_live ? g_bleConnected : car::linked; }

bool getVehicleStatus(VehicleStatus &out)
{
    if (!isConnectedToManifold() || !g_vsValid)
        return false;
    if ((uint32_t)(s_now_ms - g_vsAt) > 1000u)
        return false;
    out = g_vs;
    return true;
}

// ───────────────────────────── fake manifold (answers the real firmware's packets) ─────────────────────────────
static void fakeManifoldHandle(BTOasPacket *packet)
{
    switch (packet->cmd)
    {
    case AUTHPACKET:
    {
        AuthPacket *ap = (AuthPacket *)packet;
        if (ap->getBleAuthResult() == AUTHRESULT_WAITING)
        {
            const bool ok = ap->getBlePasskey() == g_fakePasskey;
            if (ok)
            {
                g_lastWaitingAuthAt = s_now_ms;
                g_hasWaitingAuth = true;
            }
            AuthPacket reply(ap->getBlePasskey(), ok ? AUTHRESULT_SUCCESS : AUTHRESULT_FAIL);
            handleRestRx(reply.tx(), BTOAS_PACKET_SIZE);
        }
        else if (ap->getBleAuthResult() == AUTHRESULT_UPDATEKEY)
        {
            // Same rule as the manifold: only within 10 s of a successful WAITING auth.
            if (g_hasWaitingAuth && (uint32_t)(s_now_ms - g_lastWaitingAuthAt) <= 10000u &&
                ap->getBlePasskey() != g_fakePasskey)
                g_fakePasskey = ap->getBlePasskey();
        }
        break;
    }
    case GETCONFIGVALUES:
    {
        ConfigValuesPacket *in = (ConfigValuesPacket *)packet;
        if (*in->_setValues())
        {
            memcpy(g_fakeConfig.args, packet->args, sizeof(BTOasPacket::args));
            *g_fakeConfig._setValues() = false;
        }
        ConfigValuesPacket reply(false,
            *g_fakeConfig._bagMaxPressure(), *g_fakeConfig._systemShutoffTimeM(),
            *g_fakeConfig._compressorOnPSI(), *g_fakeConfig._compressorOffPSI(),
            *g_fakeConfig._pressureSensorMax(),
            *g_fakeConfig._rfButtonA(), *g_fakeConfig._rfButtonB(),
            *g_fakeConfig._rfButtonC(), *g_fakeConfig._rfButtonD(),
            *g_fakeConfig._AirUpBagStretchTriggerBelowPressure(),
            *g_fakeConfig._AirUpBagStretchPressure(),
            *g_fakeConfig._compressorCrankOffset(), *g_fakeConfig._configFlagsBits(),
            *g_fakeConfig._auxillaryOutputConfig());
        handleRestRx(reply.tx(), BTOAS_PACKET_SIZE);
        break;
    }
    case PRESETREPORT:
    {
        const int idx = ((PresetPacket *)packet)->getProfile();
        if (idx < 0 || idx >= MAX_PROFILE_COUNT)
            break;
        PresetPacket reply(idx, car::preset[idx][WHEEL_FRONT_PASSENGER], car::preset[idx][WHEEL_REAR_PASSENGER],
                           car::preset[idx][WHEEL_FRONT_DRIVER], car::preset[idx][WHEEL_REAR_DRIVER]);
        handleRestRx(reply.tx(), BTOAS_PACKET_SIZE);
        break;
    }
    case UPDATESTATUSREQUEST:
    {
        UpdateStatusRequestPacket reply;
        reply.setStatus("v" FIRMWARE_RELEASE_NAME "-sim");
        handleRestRx(reply.tx(), BTOAS_PACKET_SIZE);
        break;
    }
    case BROADCASTNAME:
    {
        String n = ((BroadcastNamePacket *)packet)->getBroadcastName();
        snprintf(g_fakeName, sizeof(g_fakeName), "%s", n.c_str());
        break;
    }
    case STANCECMD: // args[0] stance 1/2/3, args[1] on
    {
        const uint8_t st = packet->args[0];
        const bool on = packet->args[1] != 0;
        if (!stanceIdKnown(st))
            break;
        if (!on)
        {
            if (car::stance == st)
                car::stance = STANCE_NONE;
            break;
        }
        if (!fakeHeightHoldEnabled())
            break; // heightHoldEnabled(): height sensor + maintain pressure, safety off
        if (!car::can)
            break; // no fresh speed/gear evidence
        if (car::stance != STANCE_NONE)
            break; // one stance at a time
        if (!stanceCanEngage(st, car::gear, car::mph))
            break; // refused
        car::stance = st;
        break;
    }
    case AIRUPQUICK:
    {
        const int idx = (int)packet->args32()[0].i;
        g_lastAirup = idx;
        g_airups++;
        if (idx < 0 || idx >= MAX_PROFILE_COUNT)
            break;
        car::activePreset = idx;
        car::stance = STANCE_NONE;
        for (int i = 0; i < 4; i++)
            car::trim[i] = 0.0f;
        break;
    }
    case SAVECURRENTPRESSURESTOPROFILE:
    {
        const int idx = (int)packet->args32()[0].i;
        g_lastSave = idx;
        g_saves++;
        if (!car::linked || car::stance != STANCE_NONE)
            break; // refused while disconnected or a stance is setting the heights
        if (car::gear != STANCE_GEAR_P || car::mph >= STANCE_STOP_MPH)
            break; // Park only
        if (idx < 0 || idx >= MAX_PROFILE_COUNT)
            break;
        for (int i = 0; i < 4; i++)
            car::preset[idx][i] = clampf(lroundf(car::w[i]), 1.0f, 100.0f);
        break;
    }
    case COMPRESSORSTATUS:
        g_compressorOn = ((CompressorStatusPacket *)packet)->getBoolean();
        break;
    case AUXILLARYOUTPUTCONTROL:
    case RFCOMMAND:
    case BP32PKT:
    case CALIBRATEHEIGHTSENSORS:
    case DETECTPRESSURESENSORS:
    case CALIBRATE:
    case REBOOT:
    case TURNOFF:
    case RESETAIPKT:
    case STARTWEB:
        // Accepted no-ops in the fake manifold (the UI shows its own confirmation dialogs/toasts).
        break;
    default:
        break;
    }
}

void sendRestPacket(BTOasPacket *packet)
{
    if (!packet)
        return;
    g_packets++;
    if (g_live)
    {
        em_ble_send(0, (uintptr_t)packet, (int)BTOAS_PACKET_SIZE);
        return;
    }
    fakeManifoldHandle(packet);
}

// ───────────────────────────── util shims / controller preferences ─────────────────────────────
static int g_dispW = DISPLAY_WIDTH, g_dispH = DISPLAY_HEIGHT; // logical size; swapped by the orientation toggle
int getScreenWidth() { return g_dispW; }
int getScreenHeight() { return g_dispH; }
bool isLandscape() { return g_dispW > g_dispH; }
float getScaleX()
{
    const int currentWidth = isLandscape() ? getScreenHeight() : getScreenWidth();
    return currentWidth / 240.0f;
}
float getScaleY()
{
    const int currentHeight = isLandscape() ? getScreenWidth() : getScreenHeight();
    return currentHeight / 320.0f;
}
static int g_unitsMode = PSI;
static uint32_t g_blePasskey = BLE_PASSKEY;
static uint32_t g_screenDimTimeM = 3;
static String g_wifiSSID, g_wifiPassword;
static byte g_screenRotation = 1; // landscape, matches the 480x320 sim display
static bool g_autoRotate = false;
static uint32_t g_themeLight = 0x4C8DFF, g_themeDark = 0x0A0B0D, g_themeMedium = 0x2A3038;
static bool g_swipeNavigation = false;
static bool g_showBattery = false;
static byte g_presetButtonCount = MAX_PROFILE_COUNT;

#ifdef __EMSCRIPTEN__
EM_JS(void, em_ble_passkey_changed, (uint32_t passkey), {
    if (typeof window !== 'undefined' && window.OAS_BLE_PASSKEY_CHANGED) {
        try {
            window.OAS_BLE_PASSKEY_CHANGED(passkey);
        } catch (e) {
            console.error('OAS_BLE_PASSKEY_CHANGED failed', e);
        }
    }
});
#else
static void em_ble_passkey_changed(uint32_t) {}
#endif

int getunitsMode() { return g_unitsMode; }
void setunitsMode(int v) { g_unitsMode = v; }
uint32_t getblePasskey() { return g_blePasskey; }
void setblePasskey(uint32_t v)
{
    if (g_blePasskey == v)
        return;
    g_blePasskey = v;
    em_ble_passkey_changed(v); // keep live.html passkey field + localStorage in sync
}
void requestPasskeyChange(uint32_t newPasskey)
{
    if (newPasskey < 1 || newPasskey > 999999 || g_pendingPasskey != 0)
        return; // one change at a time: a second re-auth would carry the already replaced key
    g_pendingPasskey = newPasskey;
    g_pendingPasskeySetAt = s_now_ms;
    AuthPacket pkt(getblePasskey(), AUTHRESULT_WAITING);
    sendRestPacket(&pkt);
}
// Same 3 s limit as ble_loop: a re-auth that never answers leaves the old key in place.
static void passkeyPendingTimeout()
{
    if (g_pendingPasskey != 0 && (uint32_t)(s_now_ms - g_pendingPasskeySetAt) > 3000u)
    {
        g_pendingPasskey = 0;
        g_authResult = AUTHRESULT_SUCCESS;
        showDialog("Passkey not changed", lv_color_hex(0xFF0000));
    }
}
uint32_t getscreenDimTimeM() { return g_screenDimTimeM; }
void setscreenDimTimeM(uint32_t v) { g_screenDimTimeM = v; }
String getwifiSSID() { return g_wifiSSID; }
void setwifiSSID(String v) { g_wifiSSID = v; }
String getwifiPassword() { return g_wifiPassword; }
void setwifiPassword(String v) { g_wifiPassword = v; }
byte getscreenRotation() { return g_screenRotation; }
void setscreenRotation(byte v) { g_screenRotation = v; }
bool getautoRotate() { return g_autoRotate; }
void setautoRotate(bool v) { g_autoRotate = v; }
uint32_t getthemeColorLight() { return g_themeLight; }
void setthemeColorLight(uint32_t v) { g_themeLight = v; }
uint32_t getthemeColorMedium() { return g_themeMedium; }
void setthemeColorMedium(uint32_t v) { g_themeMedium = v; }
uint32_t getthemeColorDark() { return g_themeDark; }
void setthemeColorDark(uint32_t v) { g_themeDark = v; }
bool getswipeNavigation() { return g_swipeNavigation; }
void setswipeNavigation(bool v) { g_swipeNavigation = v; }
bool getshowBattery() { return g_showBattery; }
void setshowBattery(bool v) { g_showBattery = v; }
void setpresetButtonCount(byte v) { g_presetButtonCount = v; }
int getPresetCount()
{
    int count = (int)g_presetButtonCount;
    if (count < 1)
        count = 1;
    if (count > MAX_PROFILE_COUNT)
        count = MAX_PROFILE_COUNT;
    return count;
}

static const uint32_t kThemeColors[4][3] = {
    {THEME_COLOR_OCEAN_BLUE_LIGHT, THEME_COLOR_OCEAN_BLUE_MEDIUM, THEME_COLOR_OCEAN_BLUE_DARK},
    {THEME_COLOR_PLUMP_PURPLE_LIGHT, THEME_COLOR_PLUMP_PURPLE_MEDIUM, THEME_COLOR_PLUMP_PURPLE_DARK},
    {THEME_COLOR_FOREST_GREEN_LIGHT, THEME_COLOR_FOREST_GREEN_MEDIUM, THEME_COLOR_FOREST_GREEN_DARK},
    {THEME_COLOR_DESERT_SAND_LIGHT, THEME_COLOR_DESERT_SAND_MEDIUM, THEME_COLOR_DESERT_SAND_DARK},
};

void applyThemePreset(ThemePreset preset)
{
    if (preset < PRESET_BLUE || preset > PRESET_DESERT_SAND)
        return;
    const uint32_t *c = kThemeColors[preset];
    setthemeColorLight(c[0]);
    setthemeColorMedium(c[1]);
    setthemeColorDark(c[2]);
}

int getCurrentThemePreset()
{
    for (int i = PRESET_BLUE; i <= PRESET_DESERT_SAND; i++)
        if (g_themeLight == kThemeColors[i][0] && g_themeMedium == kThemeColors[i][1] &&
            g_themeDark == kThemeColors[i][2])
            return i;
    return PRESET_CUSTOM;
}

static char g_toast[64] = "";
static uint32_t g_toastUntil = 0;

static void setToast(const char *text, uint32_t ms)
{
    snprintf(g_toast, sizeof(g_toast), "%s", text ? text : "");
    g_toastUntil = s_now_ms + ms;
}

void showDialog(const char *text, lv_color_t, unsigned long)
{
    setToast(text, 2500);
}

void sendConfigValuesPacket(bool saveToManifold)
{
    *util_configValues._setValues() = saveToManifold;
    sendRestPacket(&util_configValues);
}
void setManifoldConfigValuesFlag(ConfigFlagsBit configFlagBit, bool value)
{
    uint32_t flags = *util_configValues._configFlagsBits();
    if (value)
        flags |= (1u << configFlagBit);
    else
        flags &= ~(1u << configFlagBit);
    *util_configValues._configFlagsBits() = flags;
    sendConfigValuesPacket(true);
}
void sendUpdateStatusRequestPacket()
{
    util_statusRequestPacket.setStatus("UNKNOWN");
    util_statusRequestPacket._setStatus = true;
    sendRestPacket(&util_statusRequestPacket);
}
void onBLEConnectionCompleted()
{
    sendConfigValuesPacket(false);
    for (int i = 0; i < MAX_PROFILE_COUNT; i++)
    {
        PresetPacket pkt(i, 0, 0, 0, 0);
        sendRestPacket(&pkt);
    }
    sendUpdateStatusRequestPacket();
}

void setupPressureLabel(lv_obj_t *parent, lv_obj_t **label, int x, int y, lv_align_t align, const char *defaultText)
{
    *label = lv_label_create(parent);
    lv_obj_set_style_text_color(*label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(*label, getScaledFont(14), 0);
    lv_obj_set_style_text_opa(*label, LV_OPA_COVER, 0);
    lv_obj_set_width(*label, LV_SIZE_CONTENT);
    lv_obj_set_height(*label, LV_SIZE_CONTENT);
    lv_obj_set_x(*label, x);
    lv_obj_set_y(*label, y);
    lv_obj_set_align(*label, align);
    lv_label_set_text(*label, defaultText ? defaultText : "");
    lv_obj_move_foreground(*label);
}

// ───────────────────────────── runNextFrame ─────────────────────────────
static std::function<void()> g_nextFrameFn;
static bool g_nextFramePending = false;
void runNextFrame(std::function<void()> function)
{
    g_nextFrameFn = function;
    g_nextFramePending = true;
}
void handleFunctionRunOnNextFrame()
{
    if (g_nextFramePending)
    {
        g_nextFramePending = false;
        auto fn = g_nextFrameFn;
        g_nextFrameFn = nullptr;
        if (fn)
            fn();
    }
}

// ───────────────────────────── keyboard / textarea / slider event handlers (from util.cpp) ─────────────────────────────
static lv_obj_t *kb = nullptr;
static lv_obj_t *kbScrollObj = nullptr;
static int32_t kbScrollOrigH = 0;
static char g_itoaBuf[20];

static lv_obj_t *findVScrollAncestor(lv_obj_t *o)
{
    lv_obj_t *p = lv_obj_get_parent(o);
    while (p != NULL && p != lv_screen_active())
    {
        if (lv_obj_has_flag(p, LV_OBJ_FLAG_SCROLLABLE) &&
            (lv_obj_get_scroll_top(p) + lv_obj_get_scroll_bottom(p)) > 0)
            return p;
        p = lv_obj_get_parent(p);
    }
    return NULL;
}
static void closeKeyboard()
{
    if (kbScrollObj != nullptr)
    {
        lv_obj_set_height(kbScrollObj, kbScrollOrigH);
        kbScrollObj = nullptr;
    }
    if (kb != nullptr)
    {
        lv_keyboard_set_textarea(kb, NULL);
        lv_obj_del(kb);
        kb = nullptr;
    }
}
static void defocus(Option *option)
{
    lv_obj_send_event(option->root, LV_EVENT_FOCUSED, NULL);
    lv_obj_send_event(option->rightHandObj, LV_EVENT_DEFOCUSED, NULL);
    lv_obj_remove_state(option->rightHandObj, LV_STATE_FOCUSED);
    lv_group_focus_obj(option->root);
    lv_indev_reset(NULL, option->rightHandObj);
}
static void kb_event_cb(lv_event_t *e)
{
    lv_event_code_t event_code = lv_event_get_code(e);
    Option *option = (Option *)lv_event_get_user_data(e);
    if (event_code == LV_EVENT_CANCEL)
    {
        if (option != nullptr)
            defocus(option);
        closeKeyboard();
    }
    if (event_code == LV_EVENT_READY)
    {
        if (option != nullptr)
        {
            defocus(option);
            if (option->type == OptionType::KEYBOARD_INPUT_NUMBER)
                option->event_cb((void *)(uintptr_t)atoi(lv_textarea_get_text(option->rightHandObj)));
            else
                option->event_cb((void *)lv_textarea_get_text(option->rightHandObj));
        }
        closeKeyboard();
    }
}
static void initKB(Option *option)
{
    closeKeyboard();
    kb = lv_keyboard_create(lv_screen_active());
    if (option->type == OptionType::KEYBOARD_INPUT_NUMBER)
        lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_NUMBER);
    else
        lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_TEXT_LOWER);
    lv_obj_add_event_cb(kb, kb_event_cb, LV_EVENT_ALL, option);
    lv_obj_set_style_bg_color(kb, lv_color_hex(THEME_COLOR_DARK), LV_PART_MAIN);
    lv_obj_set_style_bg_color(kb, lv_color_hex(THEME_COLOR_LIGHT), LV_PART_ITEMS);
    lv_obj_set_style_bg_color(kb, lv_color_hex(THEME_COLOR_LIGHT), LV_PART_ITEMS | (lv_style_selector_t)LV_STATE_CHECKED);
    lv_obj_set_style_bg_color(kb, lv_color_hex(THEME_COLOR_MEDIUM), LV_PART_ITEMS | (lv_style_selector_t)LV_STATE_FOCUSED);

    lv_obj_update_layout(kb);
    lv_obj_t *sc = findVScrollAncestor(option->rightHandObj);
    if (sc != NULL)
    {
        lv_area_t kbArea, scArea;
        lv_obj_get_coords(kb, &kbArea);
        lv_obj_get_coords(sc, &scArea);
        int32_t visibleH = kbArea.y1 - scArea.y1;
        if (visibleH > option->optionRowHeight && visibleH < lv_obj_get_height(sc))
        {
            kbScrollObj = sc;
            kbScrollOrigH = lv_obj_get_height(sc);
            lv_obj_set_height(sc, visibleH);
            lv_obj_scroll_to_view_recursive(option->rightHandObj, LV_ANIM_ON);
        }
    }
}
void ta_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = (lv_obj_t *)lv_event_get_target(e);
    Option *option = (Option *)lv_event_get_user_data(e);
    if (code == LV_EVENT_CLICKED)
    {
        lv_obj_set_style_opa(ta, LV_OPA_COVER, LV_PART_CURSOR | (lv_style_selector_t)LV_STATE_FOCUSED);
        initKB(option);
        lv_keyboard_set_textarea(kb, ta);
    }
    if (code == LV_EVENT_DEFOCUSED)
    {
        lv_obj_set_style_opa(ta, LV_OPA_TRANSP, LV_PART_CURSOR | (lv_style_selector_t)LV_STATE_FOCUSED);
        closeKeyboard();
    }
}
void slider_event_cb(lv_event_t *e)
{
    lv_event_code_t event_code = lv_event_get_code(e);
    lv_obj_t *target = (lv_obj_t *)lv_event_get_target(e);
    Option *option = (Option *)lv_event_get_user_data(e);
    if (event_code == option->slider_trigger_event)
    {
        int32_t val = lv_slider_get_value(target);
        lv_label_set_text(option->ui_slider_value_text, itoa(val, g_itoaBuf, 10));
        option->event_cb((void *)(uintptr_t)val);
    }
    if (event_code == LV_EVENT_REFR_EXT_DRAW_SIZE)
    {
        lv_event_set_ext_draw_size(e, 50);
    }
    else if (event_code == LV_EVENT_DRAW_MAIN_END)
    {
        if (!lv_obj_has_state(target, LV_STATE_PRESSED))
            return;
        lv_area_t slider_area;
        lv_obj_get_coords(target, &slider_area);
        const int denom = option->slider_max - option->slider_min;
        if (denom == 0)
            return;
        lv_area_set_width(&slider_area, lv_area_get_width(&slider_area) * (lv_slider_get_value(target) - option->slider_min) / denom);
        char buf[16];
        lv_snprintf(buf, sizeof(buf), "%d", (int)lv_slider_get_value(target));
        lv_point_t label_size;
        lv_text_get_size(&label_size, buf, LV_FONT_DEFAULT, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        lv_area_t label_area;
        label_area.x1 = 0;
        label_area.x2 = label_size.x - 1;
        label_area.y1 = 0;
        label_area.y2 = label_size.y - 1;
        lv_area_align(&slider_area, &label_area, LV_ALIGN_RIGHT_MID, label_size.x / 2, 0);
        lv_draw_label_dsc_t label_draw_dsc;
        lv_draw_label_dsc_init(&label_draw_dsc);
        label_draw_dsc.color = lv_color_hex3(0x888);
        label_draw_dsc.text = buf;
        label_draw_dsc.text_local = true;
        lv_layer_t *layer = lv_event_get_layer(e);
        lv_draw_label(layer, &label_draw_dsc, &label_area);
    }
}

// ───────────────────────────── valve control ─────────────────────────────
void setValveBit(int bit)
{
    if (bit < 0 || bit >= 8)
        return;
    g_valveBits |= (1u << bit);
    if (g_live)
        emitValves();
    else
        car::valves = (uint8_t)g_valveBits;
}
void unsetValveBit(int bit)
{
    if (bit < 0 || bit >= 8)
        return;
    g_valveBits &= ~(1u << bit);
    if (g_live)
        emitValves();
    else
        car::valves = (uint8_t)g_valveBits;
}
void closeValves()
{
    if (g_valveBits == 0 && (!g_live || car::valves == 0))
        return;
    g_valveBits = 0;
    if (g_live)
        emitValves();
    else
        car::valves = 0;
}

// ───────────────────────────── emulated hardware stubs ─────────────────────────────
WiFiClass WiFi;
EspClass ESP;
Navbar globalNavbar;
Statusbar globalStatusbar;

char *getBatteryVoltageString()
{
    static char buf[16] = "USB 5.0V";
    return buf;
}
void set_brightness(float) {}
void customCarClear() {}
bool serialImageUploadRun() { return false; }

const char *ble_getMAC()
{
    if (!isConnectedToManifold())
        return "Not connected";
    return g_live ? "WebBLE (browser)" : "84:F7:03:00:00:01";
}

// ───────────────────────────── Scr base class ─────────────────────────────
Scr::Scr(bool showPressures)
{
    this->showPressures = showPressures;
    this->scr = nullptr;
    this->rect_bg = nullptr;
    this->alert = nullptr;
    this->ui_lblPressureFrontDriver = nullptr;
    this->ui_lblPressureRearDriver = nullptr;
    this->ui_lblPressureFrontPassenger = nullptr;
    this->ui_lblPressureRearPassenger = nullptr;
    this->ui_lblPressureTank = nullptr;
    this->prevUnitsMode = -1;
    for (int i = 0; i < 5; i++)
        this->prevPressures[i] = -1;
    this->mb_dialog = nullptr;
    this->deleteMessageBoxNextFrame = false;
    this->mb_force_button_press = false;
}

void Scr::init(lv_obj_t *parent)
{
    this->scr = parent;
    if (this->scr)
        lv_obj_remove_flag(this->scr, LV_OBJ_FLAG_SCROLLABLE);
    this->rect_bg = nullptr;
    this->alert = nullptr;
    this->mb_dialog = nullptr;
    this->deleteMessageBoxNextFrame = false;
    for (int i = 0; i < 5; i++)
        this->prevPressures[i] = -1;
    this->prevUnitsMode = -1;
}

static void dialogClickedCb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;
    DialogData *dd = (DialogData *)lv_event_get_user_data(e);
    if (currentScr)
        currentScr->deleteMessageBoxNextFrame = true;
    if (dd && dd->callback)
        dd->callback();
}

void Scr::showMsgBox(const char *title, const char *text, const char *yesText, const char *noText,
                     std::function<void()> onYes, std::function<void()> onNo, bool forceButtonPress)
{
    if (this->mb_dialog)
    {
        lv_msgbox_close(this->mb_dialog);
        this->mb_dialog = nullptr;
    }
    this->mb_dialog = lv_msgbox_create(NULL);
    this->mb_force_button_press = forceButtonPress;
    this->dialogDataYes.callback = onYes;
    this->dialogDataYes.type = 0;
    this->dialogDataNo.callback = onNo;
    this->dialogDataNo.type = 0;

    if (title != NULL)
        lv_msgbox_add_title(this->mb_dialog, title);
    if (text != NULL)
        lv_msgbox_add_text(this->mb_dialog, text);
    if (yesText != NULL)
    {
        lv_obj_t *yesbtn = lv_msgbox_add_footer_button(this->mb_dialog, yesText);
        lv_obj_set_flex_grow(yesbtn, 1);
        lv_obj_add_event_cb(yesbtn, dialogClickedCb, LV_EVENT_CLICKED, (void *)&this->dialogDataYes);
        lv_obj_set_style_bg_color(yesbtn, lv_color_hex(THEME_COLOR_LIGHT), LV_PART_MAIN);
    }
    if (noText != NULL)
    {
        lv_obj_t *nobtn = lv_msgbox_add_footer_button(this->mb_dialog, noText);
        lv_obj_set_flex_grow(nobtn, 1);
        lv_obj_add_event_cb(nobtn, dialogClickedCb, LV_EVENT_CLICKED, (void *)&this->dialogDataNo);
        lv_obj_set_style_bg_color(nobtn, lv_color_hex(THEME_COLOR_MEDIUM), LV_PART_MAIN);
    }
    lv_obj_set_width(this->mb_dialog, getScreenWidth() - 20);
    lv_obj_set_style_bg_color(this->mb_dialog, lv_color_hex(THEME_COLOR_DARK), LV_PART_MAIN);
    if (lv_msgbox_get_header(this->mb_dialog) != NULL)
        lv_obj_set_style_bg_color(lv_msgbox_get_header(this->mb_dialog), lv_color_hex(THEME_COLOR_MEDIUM), LV_PART_MAIN);
    lv_obj_set_style_border_color(this->mb_dialog, lv_color_hex(THEME_COLOR_LIGHT), LV_PART_MAIN);
    lv_obj_t *backdrop = lv_obj_get_parent(this->mb_dialog);
    if (backdrop != NULL)
    {
        lv_obj_set_style_bg_color(backdrop, lv_color_black(), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(backdrop, LV_OPA_40, LV_PART_MAIN);
    }
}

bool Scr::isMsgBoxDisplayed() { return this->mb_dialog != NULL; }

void Scr::loop()
{
    if (this->deleteMessageBoxNextFrame)
    {
        if (this->mb_dialog != NULL)
        {
            lv_msgbox_close(this->mb_dialog);
            this->mb_dialog = NULL;
        }
        this->deleteMessageBoxNextFrame = false;
    }
    handleFunctionRunOnNextFrame();
    this->updatePressureValues();
}

void Scr::cleanup()
{
    closeKeyboard();
    if (this->mb_dialog)
    {
        lv_msgbox_close(this->mb_dialog);
        this->mb_dialog = nullptr;
    }
    this->scr = nullptr;
    this->rect_bg = nullptr;
    this->alert = nullptr;
}
void Scr::updatePressureValues() {}

// ───────────────────────────── screens / navigation (mirrors ui.cpp) ─────────────────────────────
static lv_obj_t *driveScreen = nullptr;
static lv_obj_t *settingsScreen = nullptr;
static lv_obj_t *manualScreen = nullptr;

static void prepScreen(lv_obj_t *s)
{
    lv_obj_remove_flag(s, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_border_width(s, 0, 0);
    lv_obj_set_style_pad_all(s, 0, 0);
    lv_obj_set_style_bg_color(s, lv_color_hex(0x0A0B0D), 0);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
}

static void uiEnsureScreens()
{
    driveScreen = lv_obj_create(NULL);
    prepScreen(driveScreen);
    scrDrive.init(driveScreen);

    settingsScreen = lv_obj_create(NULL);
    prepScreen(settingsScreen);
    scrSettings.init(settingsScreen);
    // Back to the drive screen (same pill as ui.cpp; geometry from settingsTopRowGeometry so
    // firmware and WASM match: left third of the top row, aligned with the section dropdown).
    const SettingsTopRowGeometry row = settingsTopRowGeometry(getScreenWidth());
    lv_obj_t *back = lv_obj_create(settingsScreen);
    lv_obj_remove_style_all(back);
    lv_obj_set_size(back, row.backW, row.h);
    lv_obj_set_pos(back, row.x, row.y);
    lv_obj_set_style_bg_color(back, lv_color_hex(0x16181B), 0);
    lv_obj_set_style_bg_opa(back, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(back, lv_color_hex(0x24272B), 0);
    lv_obj_set_style_border_width(back, 1, 0);
    lv_obj_set_style_radius(back, row.h / 2, 0);
    lv_obj_add_flag(back, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(back, [](lv_event_t *e) {
        if (lv_event_get_code(e) == LV_EVENT_CLICKED)
            uiOpenDrive();
    }, LV_EVENT_CLICKED, NULL);
    lv_obj_t *bl = lv_label_create(back);
    lv_obj_set_style_text_font(bl, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(bl, lv_color_hex(0xF4F6F7), 0);
    lv_label_set_text(bl, LV_SYMBOL_LEFT);
    lv_obj_center(bl);
    lv_obj_move_foreground(back);

    manualScreen = lv_obj_create(NULL);
    prepScreen(manualScreen);
    scrManual.init(manualScreen);

    lv_screen_load(driveScreen);
    screens[0] = &scrDrive;
    screens[1] = &scrDrive;
    screens[2] = &scrSettings;
    currentScreen = SCREEN_HOME;
    currentScr = &scrDrive;
}

void uiOpenDrive()
{
    if (!driveScreen)
        return;
    lv_screen_load(driveScreen);
    currentScreen = SCREEN_HOME;
    currentScr = &scrDrive;
}

void uiOpenManual()
{
    if (!manualScreen)
        return;
    lv_screen_load(manualScreen);
    currentScreen = SCREEN_PRESETS;
    currentScr = &scrManual;
}

void uiOpenSettings()
{
    if (!settingsScreen)
        return;
    g_settingsClicks++;
    closeValves(); // never leave a held solenoid open while Settings is active (same as ui.cpp)
    lv_screen_load(settingsScreen);
    currentScreen = SCREEN_SETTINGS;
    currentScr = &scrSettings;
}

void ui_reinit();
void reinitializeScreens() { ui_reinit(); }

void ui_reinit()
{
    static bool busy = false;
    if (busy)
        return;
    busy = true;
    const SCREEN prevScreen = currentScreen; // restore Drive / Manual / Settings like ui.cpp
    currentScreen = SCREEN_NONE;
    currentScr = nullptr;
    scrDrive.cleanup();
    scrSettings.cleanup();
    scrManual.cleanup();
    if (driveScreen) { lv_obj_del(driveScreen); driveScreen = nullptr; }
    if (settingsScreen) { lv_obj_del(settingsScreen); settingsScreen = nullptr; }
    if (manualScreen) { lv_obj_del(manualScreen); manualScreen = nullptr; }
    uiEnsureScreens();
    if (prevScreen == SCREEN_SETTINGS)
        uiOpenSettings();
    else if (prevScreen == SCREEN_PRESETS)
        uiOpenManual();
    busy = false;
}

// ───────────────────────────── LVGL port ─────────────────────────────
static uint16_t g_fb[DISPLAY_WIDTH * DISPLAY_HEIGHT]; // 153600 px in both orientations
static uint16_t g_drawBuf1[DISPLAY_WIDTH * 40];
static uint16_t g_drawBuf2[DISPLAY_WIDTH * 40];
static lv_display_t *g_disp = nullptr;
static uint32_t g_frameGen = 0;

static void flushCb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    const int32_t w = area->x2 - area->x1 + 1;
    const uint16_t *src = (const uint16_t *)px_map;
    for (int32_t y = area->y1; y <= area->y2; y++)
    {
        if (y < 0 || y >= g_dispH)
            continue;
        const int32_t x0 = area->x1 < 0 ? 0 : area->x1;
        const int32_t x1 = area->x2 >= g_dispW ? g_dispW - 1 : area->x2;
        if (x1 < x0 || w <= 0)
            continue;
        const uint16_t *row = src + (size_t)(y - area->y1) * (size_t)w;
        memcpy(&g_fb[y * g_dispW + x0], row + (x0 - area->x1), (size_t)(x1 - x0 + 1) * sizeof(uint16_t));
    }
    g_frameGen++;
    lv_display_flush_ready(disp);
}

static bool g_touchDown = false;
static int32_t g_touchX = 0, g_touchY = 0;

static void touchReadCb(lv_indev_t *, lv_indev_data_t *data)
{
    data->point.x = g_touchX;
    data->point.y = g_touchY;
    data->state = g_touchDown ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

static uint32_t tickCb(void) { return s_now_ms; }

SIM_EXPORT void sim_init()
{
    s_now_ms = 1000;
    lv_init();
    lv_tick_set_cb(tickCb);

    lv_display_t *disp = lv_display_create(g_dispW, g_dispH);
    g_disp = disp;
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_flush_cb(disp, flushCb);
    lv_display_set_buffers(disp, g_drawBuf1, g_drawBuf2, sizeof(g_drawBuf1), LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_default(disp);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touchReadCb);
    lv_indev_set_display(indev, disp);

    lv_theme_t *theme = lv_theme_default_init(disp, lv_palette_main(LV_PALETTE_BLUE), lv_palette_main(LV_PALETTE_RED),
                                              false, LV_FONT_DEFAULT);
    lv_display_set_theme(disp, theme);

    *util_configValues._configFlagsBits() = kFakeConfigFlagsDefault;
    *util_configValues._setValues() = false;

    g_live = false;
    g_bleConnected = false;
    g_authResult = AUTHRESULT_SUCCESS;
    g_valveBits = 0;

    carInit();
    carPublish();
    lv_timer_handler();

    uiEnsureScreens();

    // Mirrors onBLEConnectionCompleted() after the controller links to the manifold.
    onBLEConnectionCompleted();

    lv_timer_handler();
}

SIM_EXPORT void sim_set_mode(int live)
{
    const bool wantLive = live != 0;
    if (wantLive == g_live)
        return;
    g_live = wantLive;
    g_bleConnected = false;
    g_authResult = wantLive ? AUTHRESULT_WAITING : AUTHRESULT_SUCCESS;
    g_valveBits = 0;
    car::valves = 0;
    g_pendingPasskey = 0;
    g_pendingPasskeySetAt = 0;
    g_hasWaitingAuth = false;
    g_vs = VehicleStatus();
    g_vsValid = false;
    memset(profilePressures, 0, sizeof(profilePressures));
    memset(currentPressures, 0, sizeof(currentPressures));
    currentPressures[4] = 0;
    statusBittset = 0;
    AIPercentage = 0;
    currentPreset = -1;
    profileUpdated = false;
    memset(util_configValues.args, 0, sizeof(util_configValues.args));
    *util_configValues._setValues() = false;
    memset(util_statusRequestPacket.args, 0, sizeof(util_statusRequestPacket.args));
    util_statusRequestPacket._setStatus = false;
}

SIM_EXPORT void sim_set_ble_connected(int connected)
{
    if (!g_live)
        return;
    g_bleConnected = connected != 0;
    if (!g_bleConnected)
    {
        g_vs = VehicleStatus();
        g_vsValid = false;
        g_valveBits = 0;
        g_authResult = AUTHRESULT_WAITING;
        g_pendingPasskey = 0;
        g_pendingPasskeySetAt = 0;
        g_hasWaitingAuth = false;
    }
}

SIM_EXPORT uintptr_t sim_ble_rx_buf() { return (uintptr_t)g_rxBuf; }

SIM_EXPORT void sim_ble_rx(int kind, uintptr_t ptr, int len)
{
    if (!g_live || !ptr || len <= 0)
        return;
    const uint8_t *data = (const uint8_t *)ptr;
    if (len > (int)sizeof(g_rxBuf))
        len = (int)sizeof(g_rxBuf);
    memcpy(g_rxBuf, data, (size_t)len);
    if (kind == 0)
        handleRestRx(g_rxBuf, len);
    else if (kind == 1)
        handleStatusRx(g_rxBuf, len);
}

SIM_EXPORT void sim_tick(int dtMs)
{
    if (dtMs < 0)
        dtMs = 0;
    if (dtMs > 100)
        dtMs = 100;
    s_now_ms += (uint32_t)dtMs;
    passkeyPendingTimeout();
    if (!g_live)
    {
        carStep((float)dtMs);
    }
    else
    {
        // Read-only mirror for the state readout; the real drive screen has its own DriveMode.
        drive::Inputs in;
        in.nowMs = s_now_ms;
        in.linked = isConnectedToManifold();
        VehicleStatus vs;
        if (in.linked && getVehicleStatus(vs))
        {
            in.fresh = vs.fresh;
            in.speedValid = vs.speedValid;
            in.speedMph = vs.speedMs * 2.2369363f;
            in.gearValid = vs.gearValid;
            in.gear = vs.gear;
            if (vs.stance == 1) in.carStance = drive::Stance::AirOut;
            else if (vs.stance == 2) in.carStance = drive::Stance::Cheetah;
            else if (vs.stance == 3) in.carStance = drive::Stance::AxleLift;
        }
        g_shadow.tick(in);
    }
    if (currentScr == &scrSettings)
        scrSettings.loop();
    else if (currentScr == &scrManual)
        scrManual.loop();
    else
        scrDrive.loop();
    lv_timer_handler();
}

SIM_EXPORT void sim_touch(int pressed, int x, int y)
{
    g_touchX = x;
    g_touchY = y;
    g_touchDown = pressed != 0;
}

// Safety release for a missed pointerup/tab hide: cancel any held touch and close every
// valve (live transport emits a 0-bitset valve write when bits were held).
SIM_EXPORT void sim_release_valves()
{
    g_touchDown = false;
    closeValves();
}
SIM_EXPORT uint32_t sim_get_passkey() { return g_blePasskey; }
SIM_EXPORT void sim_set_passkey(uint32_t passkey) { g_blePasskey = passkey; } // page already authenticated with it
SIM_EXPORT void sim_request_passkey_change(uint32_t passkey) { requestPasskeyChange(passkey); }
// Live transport: the page reports the result of the UPDATEKEY write; only a successful
// write commits the new key (same order as ble_loop).
SIM_EXPORT void sim_passkey_update_result(uint32_t newKey)
{
    if (newKey == 0)
    {
        showDialog("Passkey not changed", lv_color_hex(0xFF0000));
        return;
    }
    setblePasskey(newKey);
    showDialog("Passkey changed", lv_color_hex(0x22bb33));
}
// Test hook: open Settings exactly like the gear button, so closeValves is exercised.
SIM_EXPORT void sim_open_settings() { uiOpenSettings(); }

SIM_EXPORT void sim_set_linked(int linked)
{
    if (g_live)
        return;
    const bool was = car::linked;
    car::linked = linked != 0;
    if (car::linked && !was)
    {
        g_authResult = AUTHRESULT_SUCCESS;
        onBLEConnectionCompleted();
    }
    else if (!car::linked)
    {
        g_vsValid = false;
        g_valveBits = 0;
        car::valves = 0;
        g_pendingPasskey = 0;
        g_pendingPasskeySetAt = 0;
        g_hasWaitingAuth = false;
    }
}
SIM_EXPORT void sim_set_can(int can) { car::can = can != 0; }

// Emulate another client changing the manifold's active preset (0 air out .. 4 spare).
SIM_EXPORT void sim_set_preset(int preset)
{
    if (preset < 0 || preset >= MAX_PROFILE_COUNT)
        return;
    if (g_live)
        return;
    car::activePreset = preset;
}

SIM_EXPORT void sim_set_gear(int gear)
{
    if (gear < 1 || gear > 4)
        return;
    car::gear = (uint8_t)gear;
    if (car::gear == CAN_GEAR_P)
        car::mph = 0.0f;
}

SIM_EXPORT void sim_set_speed(float mph)
{
    car::mph = clampf(mph, 0.0f, 250.0f);
    if (car::gear == CAN_GEAR_P && car::mph > 0.0f)
        car::gear = CAN_GEAR_D;
}

SIM_EXPORT uintptr_t sim_fb_ptr() { return (uintptr_t)g_fb; }
// Test/demo only: logical orientation toggle (the live page is fixed to 480x320 landscape).
// Mirrors the firmware path: rotation preference -> hardware MADCTL -> reinitializeScreens().
SIM_EXPORT void sim_set_landscape(int land)
{
    const int wantW = land ? 480 : 320, wantH = land ? 320 : 480;
    g_screenRotation = land ? 1 : 0;
    if (g_dispW == wantW && g_dispH == wantH)
        return;
    g_dispW = wantW;
    g_dispH = wantH;
    if (g_disp) lv_display_set_resolution(g_disp, wantW, wantH);
    g_touchDown = false;
    g_touchX = g_touchY = 0;
    ui_reinit();
    lv_timer_handler();
}
SIM_EXPORT int sim_landscape() { return g_dispW > g_dispH ? 1 : 0; }
SIM_EXPORT uint32_t sim_frame_gen() { return g_frameGen; }
SIM_EXPORT uint32_t sim_settings_count() { return g_settingsClicks; }

SIM_EXPORT const char *sim_toast_text()
{
    return (s_now_ms < g_toastUntil) ? g_toast : "";
}
SIM_EXPORT int sim_toast_ms()
{
    return (s_now_ms < g_toastUntil) ? (int)(g_toastUntil - s_now_ms) : 0;
}

// Debug/verification readout for the JS shell (not used by the UI).
SIM_EXPORT const char *sim_state_json()
{
    static char buf[3072];
    static const char *kMode[] = {"Offline", "NoData", "Park", "Stopped", "Moving", "Highway", "Other"};
    static const char *kPresetName[] = {"air out", "Low", "Medium", "High", "spare"};
    const int mode = (int)g_shadow.mode();
    const char *modeName = (mode >= 0 && mode < 7) ? kMode[mode] : "?";
    int preset = car::activePreset;
    int dispGear = (int)car::gear;
    double dispMph = (double)car::mph;
    int dispStance = (int)car::stance;
    if (g_live)
    {
        if (g_vsValid && isConnectedToManifold())
        {
            preset = (int)g_vs.presetIndex;
            dispGear = (int)g_vs.gear;
            dispMph = (double)(g_vs.speedMs * 2.2369363f);
            dispStance = (int)g_vs.stance;
        }
        else
        {
            preset = -1;
            dispGear = 0;
            dispMph = 0;
            dispStance = 0;
        }
    }
    const char *presetName = (preset >= 0 && preset < (int)(sizeof(kPresetName) / sizeof(kPresetName[0])))
                                 ? kPresetName[preset]
                                 : "?";
    const bool ready = profilePressures[drive::kPresetLow][0] > 0 && profilePressures[drive::kPresetLow][1] > 0 &&
                       profilePressures[drive::kPresetMed][0] > 0 && profilePressures[drive::kPresetMed][1] > 0 &&
                       profilePressures[drive::kPresetHigh][0] > 0 && profilePressures[drive::kPresetHigh][1] > 0;
    const char *scrName = (currentScr == &scrManual) ? "manual" : ((currentScr == &scrSettings) ? "settings" : "drive");
    snprintf(buf, sizeof(buf),
             "{\"transport\":\"%s\",\"linked\":%d,\"ble\":%d,\"auth\":%d,\"can\":%d,\"gear\":%d,\"mph\":%.2f,\"stance\":%d,"
             "\"preset\":%d,\"presetName\":\"%s\",\"key\":%u,\"lastAirup\":%d,\"lastSave\":%d,\"airups\":%u,\"saves\":%u,"
             "\"w\":[%.1f,%.1f,%.1f,%.1f],\"front\":%.1f,\"rear\":%.1f,\"trim\":[%.1f,%.1f,%.1f,%.1f],"
             "\"mode\":\"%s\",\"screen\":\"%s\",\"ready\":%d,\"toast\":\"%s\",\"toastMs\":%d,"
             "\"settings\":%u,\"packets\":%u,\"frame\":%u,\"valves\":%u,\"presets\":[[%d,%d,%d,%d],[%d,%d,%d,%d],[%d,%d,%d,%d]],"
             "\"p0\":[%d,%d,%d,%d],\"p4\":[%d,%d,%d,%d],"
             "\"cfg\":{\"bagMax\":%u,\"shutoff\":%u,\"on\":%u,\"off\":%u,\"flags\":%u,\"sensorMax\":%u,\"stretchBelow\":%u,"
             "\"stretch\":%u,\"crank\":%u,\"auxMode\":%u,\"auxUnit\":%u,\"auxTime\":%u,\"auxInterval\":%u},"
             "\"statusText\":\"%s\",\"dispW\":%d,\"dispH\":%d}",
             g_live ? "live" : "fake", isConnectedToManifold() ? 1 : 0, g_bleConnected ? 1 : 0, (int)g_authResult,
             car::can ? 1 : 0, dispGear, dispMph, dispStance,
             preset, presetName, (unsigned)scrDrive.chosenPreset(), g_lastAirup, g_lastSave,
             (unsigned)g_airups, (unsigned)g_saves,
             (double)car::w[0], (double)car::w[1], (double)car::w[2], (double)car::w[3],
             (double)currentPressures[0], (double)currentPressures[1],
             (double)car::trim[0], (double)car::trim[1], (double)car::trim[2], (double)car::trim[3], modeName,
             scrName, ready ? 1 : 0, sim_toast_text(), sim_toast_ms(),
             (unsigned)g_settingsClicks, (unsigned)g_packets, (unsigned)g_frameGen, (unsigned)g_valveBits,
             profilePressures[drive::kPresetLow][0], profilePressures[drive::kPresetLow][1],
             profilePressures[drive::kPresetLow][2], profilePressures[drive::kPresetLow][3],
             profilePressures[drive::kPresetMed][0], profilePressures[drive::kPresetMed][1],
             profilePressures[drive::kPresetMed][2], profilePressures[drive::kPresetMed][3],
             profilePressures[drive::kPresetHigh][0], profilePressures[drive::kPresetHigh][1],
             profilePressures[drive::kPresetHigh][2], profilePressures[drive::kPresetHigh][3],
             profilePressures[0][0], profilePressures[0][1], profilePressures[0][2], profilePressures[0][3],
             profilePressures[4][0], profilePressures[4][1], profilePressures[4][2], profilePressures[4][3],
             (unsigned)*util_configValues._bagMaxPressure(), (unsigned)*util_configValues._systemShutoffTimeM(),
             (unsigned)*util_configValues._compressorOnPSI(), (unsigned)*util_configValues._compressorOffPSI(),
             (unsigned)*util_configValues._configFlagsBits(), (unsigned)*util_configValues._pressureSensorMax(),
             (unsigned)*util_configValues._AirUpBagStretchTriggerBelowPressure(),
             (unsigned)*util_configValues._AirUpBagStretchPressure(),
             (unsigned)*util_configValues._compressorCrankOffset(),
             (unsigned)util_configValues._auxillaryOutputConfig()->mode,
             (unsigned)util_configValues._auxillaryOutputConfig()->timeUnit,
             (unsigned)util_configValues._auxillaryOutputConfig()->time,
             (unsigned)util_configValues._auxillaryOutputConfig()->interval,
             util_statusRequestPacket.getStatus().c_str(), g_dispW, g_dispH);
    return buf;
}
