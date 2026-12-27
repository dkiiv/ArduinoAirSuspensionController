// Web-sim shim for utils/util.h: only the pieces ui_scrDrive.cpp / ui_scrManual.cpp and their
// headers use. Implementations live in harness.cpp on top of the fake car.
#pragma once

#include <BTOas.h>
#include <lvgl.h>
#include <functional>

#include "device_lib_exports.h"

// Screen size helpers (rotation-aware; the sim display is 480x320 landscape).
int getScreenWidth();
int getScreenHeight();
bool isLandscape();
float getScaleX();
float getScaleY();
int getBaseWidth();
int getBaseHeight();
inline int scaled(int v) { return (int)(v * getScaleX()); }

// Status block shared with the BLE task.
extern int currentPressures[5];
extern int profilePressures[5][4];
extern uint32_t statusBittset;
extern uint8_t AIPercentage;
extern int currentPreset;
extern ConfigValuesPacket util_configValues;

void sendRestPacket(BTOasPacket *packet);
void showDialog(const char *text, lv_color_t color = {}, unsigned long durationMS = 2500);

void setValveBit(int bit);
void unsetValveBit(int bit);
void closeValves();

int getPresetCount();
