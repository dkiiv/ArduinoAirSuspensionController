#ifndef ui_scrSettings_h
#define ui_scrSettings_h

#include "ui/components/Scr.h"
#include "ui/components/option.h"
#include "ui/components/radioOption.h"

#include <vector>
#include <iostream>
#include "NimBLEDevice.h"

#include <directdownload.h>

#include "bt/ble.h"

#include "waveshare/waveshare.h"
#include "waveshare/board_driver_util.h"

#include "device_lib_exports.h"

class ScrSettings : public Scr
{
    using Scr::Scr;

public:
    static constexpr int kSettingsMaxPages = 16;

    void updateUpdateButtonVisbility();
    int settingsPageCount = 0;
    lv_obj_t *pages[kSettingsMaxPages];

    lv_obj_t *addSettingsPage(lv_obj_t *pages_container, bool hiddenInitially = true);
    lv_obj_t *ui_qrcode;
    Option *ui_s1;  // Compressor Frozen (text with value)
    Option *ui_s2;  // Compressor Status (switch)
    Option *ui_s3;  // ACC Status (text with value)
    Option *ui_ebrakeStatus;  // E-Brake Status (text with value)
    Option *ui_rebootbutton;  // Reboot button
    Option *ui_aiPercentage;  // AI Percentage (text with value)
    Option *ui_maintainprssure;  // Maintain Pressure (switch)
    Option *ui_sensorlessleveling;  // Sensorless Leveling (switch)
    Option *ui_riseonstart;  // Rise on start (switch)
#if ENABLE_AIR_OUT_ON_SHUTOFF
    Option *ui_airoutonshutoff;  // Fall on shutdown (switch)
#endif
    Option *ui_safetymode;  // Safety Mode (switch)
    RadioOption *ui_heightsensormode;  // Height sensor mode (radio)
    Option *ui_calibrateMinHeight;  // Calibrate Min Height button (level mode only)
    Option *ui_calibrateMinRideHeight;  // Calibrate Minimum Ride Height button (level mode only)
    Option *ui_calibrateMaxHeight;  // Calibrate Max Height button (level mode only)
    Option *ui_config1;  // Bag Max PSI (slider)
    Option *ui_config2;  // Shutoff Time (textarea)
    Option *ui_config3;  // Compressor On PSI (textarea)
    Option *ui_config4;  // Compressor Off PSI (textarea)
    Option *ui_config5;  // Pressure Sensor Rating PSI (textarea)
    Option *ui_config7;  // Bag Stretch Below PSI (textarea)
    Option *ui_config8;  // Bag Stretch PSI (textarea)
    Option *ui_config9;  // Compressor Crank Offset seconds (textarea)
    Option *ui_wifiSSID;  // SSID selection (scanning dropdown)
    std::vector<String> scannedSSIDs;  // index -> SSID name mapping for the dropdown value callback
    bool wifiScanInProgress = false;
    Option *ui_updateBtn;  // Update button (Option*)
    Option *ui_manifoldUpdateStatus;  // Manifold status (text with value)
    Option *ui_mac;  // MAC address (text with value)
    Option *ui_volts;  // Battery voltage (text with value)
    Option *ui_brightnessSlider;  // Brightness (slider)
    Option *ui_screenRotation;  // Screen orientation dropdown (index == saved rotation value)
    // Auto rotate switch. Non-owning - it lives in allOptions, which cleanup() deletes.
    // Stays null on boards without rotation support or without an IMU fitted.
    Option *ui_autoRotate = nullptr;
    RadioOption *ui_themePreset;  // Theme preset selection (radio)
    Option *ui_rfbuttonA;
    Option *ui_rfbuttonB;
    Option *ui_rfbuttonC;
    Option *ui_rfbuttonD;

    Option *ui_auxHoldButton;
    Option *ui_auxOutputSwitch;
    Option *ui_auxModeStartup;
    Option *ui_auxModeShutdown;
    Option *ui_auxTimeUnit;
    Option *ui_auxPulseDuration;
    Option *ui_auxIntervalCycles;

    // Track all Options/RadioOptions for cleanup
    std::vector<Option*> allOptions;
    std::vector<RadioOption*> allRadioOptions;

    void init(lv_obj_t *parent = nullptr) override;
    void loop() override;
    void cleanup() override;
    void showColorPickerModal();
    void updateLevelModeOptionsVisibility(bool isLevelMode);
};

extern ScrSettings scrSettings;
extern std::vector<ble_addr_t> authblacklist;

// Single source of truth for the Settings screen top row (drive UI only). The Back pill (created
// by ui.cpp in the firmware and harness.cpp in the WASM emulator) and the section dropdown (built
// in ui_scrSettings.cpp) share these exact numbers: one row at the same y/height, Back = left
// third of the usable width, dropdown = right two thirds, even 6 px margin and gap.
struct SettingsTopRowGeometry
{
    int x;        // left margin (Back pill x)
    int y;        // top margin (row top)
    int h;        // row height (Back and dropdown identical)
    int gap;      // gap between Back and dropdown
    int backW;
    int dropdownX;
    int dropdownW;
};

inline SettingsTopRowGeometry settingsTopRowGeometry(int screenW)
{
    SettingsTopRowGeometry g;
    g.x = 6;
    g.y = 6;
    g.h = 44;
    g.gap = 6;
    const int usableW = screenW - g.x * 2 - g.gap;
    g.backW = usableW / 3;
    g.dropdownX = g.x + g.backW + g.gap;
    g.dropdownW = usableW - g.backW;
    return g;
}

#endif /* ui_scrSettings_h */