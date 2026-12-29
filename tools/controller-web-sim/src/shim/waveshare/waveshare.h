// Web-sim shim for waveshare/waveshare.h: battery/charger status of the emulated panel.
#pragma once

void waveshare_init();
void waveshare_loop();
char *getBatteryVoltageString();
bool isBatteryCharging();
