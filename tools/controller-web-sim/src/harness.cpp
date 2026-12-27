// Web-sim harness: LVGL port for Emscripten, fake car (heights/presets/stances/manual valves),
// packet handler standing in for the manifold, and the Scr base-class implementation.
// The UI itself is the real firmware code: ui_scrDrive.cpp, ui_scrManual.cpp, drive_mode.cpp and
// the Montserrat fonts are compiled unchanged.
#include "lvgl.h"

#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>

#include "bt/ble.h"
#include "ui/ui.h"
#include "ui/screens/ui_scrDrive.h"
#include "ui/screens/ui_scrManual.h"
#include "drive/drive_mode.h"
#include "drive/preset_map.h"
#include "utils/util.h"
#include "stance_logic.h" // real manifold rules: stanceCanEngage / stanceMustEnd / stanceLevelToHeight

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
ConfigValuesPacket util_configValues;

SCREEN currentScreen = SCREEN_HOME;
Scr *currentScr = nullptr;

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
static drive::DriveMode g_shadow; // read-only mirror used for the state readout only
static uint32_t g_packets = 0;
static uint32_t g_settingsClicks = 0;
static int g_lastAirup = -1, g_lastSave = -1; // last profile index the UI asked the manifold for
static uint32_t g_airups = 0, g_saves = 0;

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
    statusBittset = adjusting ? (1u << ADJUSTMENT_IN_PROGRESS) : 0u;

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
}

static void carStep(float dtMs)
{
    const float dtS = dtMs / 1000.0f;
    const bool liveCan = car::can; // fresh speed + gear

    // A stance ends by itself where it stops making sense (stance.cpp stanceLoop / stanceMustEnd).
    if (car::stance != STANCE_NONE)
    {
        if (!liveCan)
            car::stance = STANCE_NONE; // lost CAN evidence: side of caution
        else if (stanceMustEnd(car::stance, car::gear, car::mph))
            car::stance = STANCE_NONE;
    }
    if (car::gear != STANCE_GEAR_P)
    {
        for (int i = 0; i < 4; i++)
            car::trim[i] = 0.0f; // manual trims belong to the parked car
        car::valves = 0;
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

// ───────────────────────────── BLE / packet shims ─────────────────────────────
bool isConnectedToManifold() { return car::linked; }

bool getVehicleStatus(VehicleStatus &out)
{
    if (!car::linked)
        return false;
    out = g_vs;
    return true;
}

void sendRestPacket(BTOasPacket *packet)
{
    if (!packet)
        return;
    g_packets++;
    switch (packet->cmd)
    {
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
        // Same bounds as the manifold's ble.cpp handler: any profile index 0..4 is accepted for
        // upstream clients. The drive screen's keys only ever send 1 (Low), 2 (Medium), 3 (High).
        if (idx < 0 || idx >= MAX_PROFILE_COUNT)
            break;
        for (int i = 0; i < 4; i++)
            car::preset[idx][i] = clampf(lroundf(car::w[i]), 1.0f, 100.0f);
        break;
    }
    default:
        break;
    }
}

// ───────────────────────────── util shims ─────────────────────────────
int getScreenWidth() { return DISPLAY_WIDTH; }
int getScreenHeight() { return DISPLAY_HEIGHT; }
bool isLandscape() { return DISPLAY_WIDTH > DISPLAY_HEIGHT; }
float getScaleX() { return getScreenWidth() / 240.0f; }
float getScaleY() { return getScreenHeight() / 240.0f; }
int getBaseWidth() { return 240; }
int getBaseHeight() { return 320; }
int getPresetCount() { return MAX_PROFILE_COUNT; }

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

void setValveBit(int bit)
{
    if (bit >= 0 && bit < 8)
        car::valves |= (uint8_t)(1u << bit);
}
void unsetValveBit(int bit)
{
    if (bit >= 0 && bit < 8)
        car::valves &= (uint8_t)~(1u << bit);
}
void closeValves() { car::valves = 0; }

// ───────────────────────────── Scr base class (minimal) ─────────────────────────────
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
    // No gradient rect_bg and no pressure labels: the drive/manual screens paint everything.
    this->rect_bg = nullptr;
    this->alert = nullptr;
    this->mb_dialog = nullptr;
    this->deleteMessageBoxNextFrame = false;
    for (int i = 0; i < 5; i++)
        this->prevPressures[i] = -1;
    this->prevUnitsMode = -1;
}

void Scr::loop() {}
void Scr::cleanup()
{
    this->scr = nullptr;
    this->rect_bg = nullptr;
    this->alert = nullptr;
    this->mb_dialog = nullptr;
}
void Scr::updatePressureValues() {}
void Scr::showMsgBox(const char *, const char *, const char *, const char *, std::function<void()> onYes, std::function<void()> onNo, bool) {}
bool Scr::isMsgBoxDisplayed() { return false; }

// ───────────────────────────── screens / navigation (mirrors ui.cpp) ─────────────────────────────
static lv_obj_t *driveScreen = nullptr;
static lv_obj_t *manualScreen = nullptr;

static void prepScreen(lv_obj_t *s)
{
    lv_obj_remove_flag(s, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_border_width(s, 0, 0);
    lv_obj_set_style_pad_all(s, 0, 0);
    lv_obj_set_style_bg_color(s, lv_color_hex(0x0A0B0D), 0);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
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

// The Settings screen does not exist in this build: record the tap and toast "Settings".
void uiOpenSettings()
{
    g_settingsClicks++;
    setToast("Settings", 2500);
}

// ───────────────────────────── LVGL port ─────────────────────────────
static uint16_t g_fb[DISPLAY_WIDTH * DISPLAY_HEIGHT];
static uint16_t g_drawBuf1[DISPLAY_WIDTH * 40];
static uint16_t g_drawBuf2[DISPLAY_WIDTH * 40];
static uint32_t g_frameGen = 0;

static void flushCb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    // Partial render mode: px_map holds a tightly packed (area width x area height) block of RGB565.
    const int32_t w = area->x2 - area->x1 + 1;
    const uint16_t *src = (const uint16_t *)px_map;
    for (int32_t y = area->y1; y <= area->y2; y++)
    {
        if (y < 0 || y >= DISPLAY_HEIGHT)
            continue;
        const int32_t x0 = area->x1 < 0 ? 0 : area->x1;
        const int32_t x1 = area->x2 >= DISPLAY_WIDTH ? DISPLAY_WIDTH - 1 : area->x2;
        if (x1 < x0 || w <= 0)
            continue;
        const uint16_t *row = src + (size_t)(y - area->y1) * (size_t)w;
        memcpy(&g_fb[y * DISPLAY_WIDTH + x0], row + (x0 - area->x1), (size_t)(x1 - x0 + 1) * sizeof(uint16_t));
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

    lv_display_t *disp = lv_display_create(DISPLAY_WIDTH, DISPLAY_HEIGHT);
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

    // Height-sensor mode: the manual screen shows %, the drive scale shows levels.
    *util_configValues._configFlagsBits() = 1u << CONFIG_HEIGHT_SENSOR_MODE;

    carInit();
    carPublish();
    lv_timer_handler();

    // Mirrors uiEnsureScreens() in Wireless_Controller/src/ui/ui.cpp.
    driveScreen = lv_obj_create(NULL);
    prepScreen(driveScreen);
    scrDrive.init(driveScreen);

    manualScreen = lv_obj_create(NULL);
    prepScreen(manualScreen);
    scrManual.init(manualScreen);

    lv_screen_load(driveScreen);
    currentScreen = SCREEN_HOME;
    currentScr = &scrDrive;

    lv_timer_handler();
}

SIM_EXPORT void sim_tick(int dtMs)
{
    if (dtMs < 0)
        dtMs = 0;
    if (dtMs > 100)
        dtMs = 100;
    s_now_ms += (uint32_t)dtMs;
    carStep((float)dtMs);
    if (currentScr == &scrManual)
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

SIM_EXPORT void sim_set_linked(int linked) { car::linked = linked != 0; }
SIM_EXPORT void sim_set_can(int can) { car::can = can != 0; }

// Emulate another client changing the manifold's active preset (0 air out .. 4 spare).
SIM_EXPORT void sim_set_preset(int preset)
{
    if (preset < 0 || preset >= MAX_PROFILE_COUNT)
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
        car::gear = CAN_GEAR_D; // rolling while "P" is contradictory: the slider pulls it into Drive, as in the mock
}

SIM_EXPORT uintptr_t sim_fb_ptr() { return (uintptr_t)g_fb; }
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
    static char buf[1024];
    static const char *kMode[] = {"Offline", "NoData", "Park", "Stopped", "Moving", "Highway", "Other"};
    static const char *kPresetName[] = {"air out", "Low", "Medium", "High", "spare"};
    const int mode = (int)g_shadow.mode();
    const char *modeName = (mode >= 0 && mode < 7) ? kMode[mode] : "?";
    const int preset = car::activePreset;
    const char *presetName = (preset >= 0 && preset < (int)(sizeof(kPresetName) / sizeof(kPresetName[0])))
                                 ? kPresetName[preset]
                                 : "?";
    const bool ready = profilePressures[drive::kPresetLow][0] > 0 && profilePressures[drive::kPresetLow][1] > 0 &&
                       profilePressures[drive::kPresetMed][0] > 0 && profilePressures[drive::kPresetMed][1] > 0 &&
                       profilePressures[drive::kPresetHigh][0] > 0 && profilePressures[drive::kPresetHigh][1] > 0;
    snprintf(buf, sizeof(buf),
             "{\"linked\":%d,\"can\":%d,\"gear\":%d,\"mph\":%.2f,\"stance\":%d,\"preset\":%d,\"presetName\":\"%s\","
             "\"key\":%u,\"lastAirup\":%d,\"lastSave\":%d,\"airups\":%u,\"saves\":%u,"
             "\"w\":[%.1f,%.1f,%.1f,%.1f],\"front\":%.1f,\"rear\":%.1f,\"trim\":[%.1f,%.1f,%.1f,%.1f],"
             "\"mode\":\"%s\",\"screen\":\"%s\",\"ready\":%d,\"toast\":\"%s\",\"toastMs\":%d,"
             "\"settings\":%u,\"packets\":%u,\"frame\":%u,\"presets\":[[%d,%d,%d,%d],[%d,%d,%d,%d],[%d,%d,%d,%d]],"
             "\"p0\":[%d,%d,%d,%d],\"p4\":[%d,%d,%d,%d]}",
             car::linked ? 1 : 0, car::can ? 1 : 0, (int)car::gear, (double)car::mph, (int)car::stance,
             preset, presetName, (unsigned)scrDrive.chosenPreset(), g_lastAirup, g_lastSave,
             (unsigned)g_airups, (unsigned)g_saves,
             (double)car::w[0], (double)car::w[1], (double)car::w[2], (double)car::w[3],
             (double)((car::w[0] + car::w[2]) / 2.0f), (double)((car::w[1] + car::w[3]) / 2.0f),
             (double)car::trim[0], (double)car::trim[1], (double)car::trim[2], (double)car::trim[3], modeName,
             (currentScr == &scrManual) ? "manual" : "drive", ready ? 1 : 0, sim_toast_text(), sim_toast_ms(),
             (unsigned)g_settingsClicks, (unsigned)g_packets, (unsigned)g_frameGen,
             profilePressures[drive::kPresetLow][0], profilePressures[drive::kPresetLow][1],
             profilePressures[drive::kPresetLow][2], profilePressures[drive::kPresetLow][3],
             profilePressures[drive::kPresetMed][0], profilePressures[drive::kPresetMed][1],
             profilePressures[drive::kPresetMed][2], profilePressures[drive::kPresetMed][3],
             profilePressures[drive::kPresetHigh][0], profilePressures[drive::kPresetHigh][1],
             profilePressures[drive::kPresetHigh][2], profilePressures[drive::kPresetHigh][3],
             profilePressures[0][0], profilePressures[0][1], profilePressures[0][2], profilePressures[0][3],
             profilePressures[4][0], profilePressures[4][1], profilePressures[4][2], profilePressures[4][3]);
    return buf;
}
