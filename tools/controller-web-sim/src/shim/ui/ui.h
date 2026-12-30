// Web-sim shim for ui/ui.h: the screen enum plus the navigation hooks the screens call.
#pragma once

#include <Arduino.h>
#include <lvgl.h>

#include "device_lib_exports.h"

typedef enum
{
    SCREEN_NONE,
    SCREEN_HOME,
    SCREEN_PRESETS,
    SCREEN_SETTINGS
} SCREEN;

void uiOpenSettings();
void uiOpenManual();
void uiOpenDrive();

extern SCREEN currentScreen;
