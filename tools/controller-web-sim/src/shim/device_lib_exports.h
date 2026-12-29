// Web-sim shim for device_lib_exports.h (ws3p5 panel, landscape 480x320).
// Replaces the Waveshare board HAL with the two constants the UI code reads.
#pragma once

#include <lvgl.h>

#ifndef DISPLAY_WIDTH
#define DISPLAY_WIDTH 480
#endif
#ifndef DISPLAY_HEIGHT
#define DISPLAY_HEIGHT 320
#endif

#define LCD_WIDTH DISPLAY_WIDTH
#define LCD_HEIGHT DISPLAY_HEIGHT

#define DEVICE_DPI 165
#define SUPPORTS_ROTATION 1
#define HAS_BATTERY_SENSE_READING 0
#define HAS_BRIGHTNESS_ADJUSTMENT 0
