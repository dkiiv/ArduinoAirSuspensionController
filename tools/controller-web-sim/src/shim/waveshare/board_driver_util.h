// Web-sim shim for waveshare/board_driver_util.h: board init/brightness are replaced by the LVGL
// port in harness.cpp.
#pragma once

void set_brightness(float level);
void board_drivers_init();
