// Web-sim shim for utils/util.h: the shared declarations used by the drive/manual/settings
// screens. Implementations live in harness.cpp on top of the fake/live transport.
#ifndef util_h
#define util_h

#include <BTOas.h>
#include <lvgl.h>
#include <functional>
#include <Arduino.h>

#include "device_lib_exports.h"

// Screen size helpers (rotation-aware; the sim display is 480x320 landscape unless rebuilt).
int getScreenWidth();
int getScreenHeight();
bool isLandscape();
float getScaleX();
float getScaleY();
int getBaseWidth();
int getBaseHeight();

inline int scaled(int referenceValue) { return (int)(referenceValue * getScaleX()); }
inline int scaledX(int referenceValue) { return (int)(referenceValue * getScaleX()); }
inline int scaledY(int referenceValue) { return (int)(referenceValue * getScaleY()); }

#ifndef DEVICE_DPI
#define DEVICE_DPI 143
#endif
inline int mmToPx(float mm) { return (int)(mm * (float)DEVICE_DPI / 25.4f + 0.5f); }

#ifndef HAS_BRIGHTNESS_ADJUSTMENT
#define HAS_BRIGHTNESS_ADJUSTMENT 1
#endif
#ifndef HAS_BATTERY_SENSE_READING
#define HAS_BATTERY_SENSE_READING 1
#endif

#define UI_BASELINE_DPI 143
#ifndef UI_MAX_FONT_SCALE
#define UI_MAX_FONT_SCALE 1.5f
#endif

constexpr int uiScaledTargetPx(int baselinePx)
{
    float scale = (float)DEVICE_DPI / (float)UI_BASELINE_DPI;
    if (scale > (float)UI_MAX_FONT_SCALE)
        scale = (float)UI_MAX_FONT_SCALE;
    return (int)((float)baselinePx * scale + 0.5f);
}
constexpr int uiSnapFontPx(int target)
{
    const int sizes[] = {10, 12, 14, 16, 18, 20, 22, 24, 28, 32, 40};
    int best = sizes[0];
    int bestDiff = target - best;
    if (bestDiff < 0)
        bestDiff = -bestDiff;
    for (int i = 1; i < (int)(sizeof(sizes) / sizeof(sizes[0])); i++)
    {
        int diff = target - sizes[i];
        if (diff < 0)
            diff = -diff;
        if (diff < bestDiff) { bestDiff = diff; best = sizes[i]; }
    }
    return best;
}
template <int px>
constexpr const lv_font_t *uiFontForPx()
{
    if constexpr (px == 10) return &lv_font_montserrat_10;
    else if constexpr (px == 12) return &lv_font_montserrat_12;
    else if constexpr (px == 14) return &lv_font_montserrat_14;
    else if constexpr (px == 16) return &lv_font_montserrat_16;
    else if constexpr (px == 18) return &lv_font_montserrat_18;
    else if constexpr (px == 20) return &lv_font_montserrat_20;
    else if constexpr (px == 22) return &lv_font_montserrat_22;
    else if constexpr (px == 24) return &lv_font_montserrat_24;
    else if constexpr (px == 28) return &lv_font_montserrat_28;
    else if constexpr (px == 32) return &lv_font_montserrat_32;
    else if constexpr (px == 40) return &lv_font_montserrat_40;
    else return &lv_font_montserrat_14;
}
#define getScaledFont(baselinePx) (::uiFontForPx< ::uiSnapFontPx(::uiScaledTargetPx((baselinePx))) >())

inline int getNavbarHeight() { return scaledY(50); }
inline int getStatusbarHeight() { return scaledY(18); }
#ifdef NAVBAR_HEIGHT
#undef NAVBAR_HEIGHT
#endif
#define NAVBAR_HEIGHT getNavbarHeight()
#ifdef STATUSBAR_HEIGHT
#undef STATUSBAR_HEIGHT
#endif
#define STATUSBAR_HEIGHT getStatusbarHeight()

#define SCALE_X getScaleX()
#define SCALE_Y getScaleY()

class Scr;
class Option;

struct SimpleRect { int x, y, w, h; };

void runNextFrame(std::function<void()> function);
void handleFunctionRunOnNextFrame();

// Status block shared with the BLE task.
extern int currentPressures[5];
extern int profilePressures[5][4];
extern uint32_t statusBittset;
extern uint8_t AIPercentage;
extern int currentPreset;
extern bool profileUpdated;
extern ConfigValuesPacket util_configValues;
extern UpdateStatusRequestPacket util_statusRequestPacket;
void requestPreset();
void sendConfigValuesPacket(bool saveToManifold);
void setManifoldConfigValuesFlag(ConfigFlagsBit configFlagBit, bool value);
void onBLEConnectionCompleted();
void sendUpdateStatusRequestPacket();

#include <BTOas.h>
void sendRestPacket(BTOasPacket *packet);
void showDialog(const char *text, lv_color_t color = {}, unsigned long durationMS = 2500);
void dialogLoop();

unsigned int getValveControlValue();
void setValveBit(int bit);
void unsetValveBit(int bit);
void closeValves();

void setupPressureLabel(lv_obj_t *parent, lv_obj_t **label, int x, int y, lv_align_t align, const char *defaultText);

extern Scr *screens[3];
extern Scr *currentScr;

enum UNITS_MODE
{
    PSI,
    BAR
};

// Controller preferences (emulated in-browser, persisted in localStorage by the shell where it matters).
enum ThemePreset
{
    PRESET_CUSTOM = -1,
    PRESET_BLUE = 0,
    PRESET_PURPLE = 1,
    PRESET_GREEN = 2,
    PRESET_DESERT_SAND = 3
};

#define GENERIC_GREY_VERY_DARK 0x121212
#define GENERIC_GREY_DARK 0x1F1F1F
#define GENERIC_GREY 0x4e4954
#define GENERIC_GREY_LIGHT 0x6a6571

#define THEME_COLOR_PLUMP_PURPLE_LIGHT  0xA78BFA
#define THEME_COLOR_PLUMP_PURPLE_MEDIUM 0x8B5CF6
#define THEME_COLOR_PLUMP_PURPLE_DARK   0x6D28D9
#define THEME_COLOR_OCEAN_BLUE_LIGHT 0x60A5FA
#define THEME_COLOR_OCEAN_BLUE_MEDIUM 0x3B82F6
#define THEME_COLOR_OCEAN_BLUE_DARK 0x2563EB
#define THEME_COLOR_FOREST_GREEN_LIGHT 0x34D399
#define THEME_COLOR_FOREST_GREEN_MEDIUM 0x10B981
#define THEME_COLOR_FOREST_GREEN_DARK 0x059669
#define THEME_COLOR_DESERT_SAND_LIGHT  0xE7D399
#define THEME_COLOR_DESERT_SAND_MEDIUM 0xC4B382
#define THEME_COLOR_DESERT_SAND_DARK  0xA2946B

#define THEME_COLOR_LIGHT  getthemeColorLight()
#define THEME_COLOR_MEDIUM getthemeColorMedium()
#define THEME_COLOR_DARK   getthemeColorDark()

int getunitsMode();
void setunitsMode(int v);
uint32_t getblePasskey();
void setblePasskey(uint32_t v);
uint32_t getscreenDimTimeM();
void setscreenDimTimeM(uint32_t v);
unsigned long getScreenDimTimeMs();
bool getupdateMode();
void setupdateMode(bool v);
String getwifiSSID();
void setwifiSSID(String v);
String getwifiPassword();
void setwifiPassword(String v);
byte getupdateResult();
void setupdateResult(byte v);
byte getbrightness();
void setbrightness(byte v);
byte getscreenRotation();
void setscreenRotation(byte v);
bool getautoRotate();
void setautoRotate(bool v);
bool getwakeOnMovement();
void setwakeOnMovement(bool v);
uint32_t getthemeColorLight();
void setthemeColorLight(uint32_t v);
uint32_t getthemeColorMedium();
void setthemeColorMedium(uint32_t v);
uint32_t getthemeColorDark();
void setthemeColorDark(uint32_t v);
bool getswipeNavigation();
void setswipeNavigation(bool v);
bool getshowBattery();
void setshowBattery(bool v);
byte getpresetButtonCount();
void setpresetButtonCount(byte v);
int getPresetCount();

inline bool showBatteryReadout() { return HAS_BATTERY_SENSE_READING && getshowBattery(); }

void applyThemePreset(ThemePreset preset);
int getCurrentThemePreset();

void ta_event_cb(lv_event_t *e);
void slider_event_cb(lv_event_t *e);
bool isKeyboardHidden();
float getBrightnessFloat();
void reinitializeScreens();
#endif
