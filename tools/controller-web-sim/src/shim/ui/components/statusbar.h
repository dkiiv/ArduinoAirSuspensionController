// Web-sim shim for ui/components/statusbar.h (the drive UI has no statusbar).
#pragma once
class Statusbar { public: void setBatteryVisible(bool) {} void update() {} };
extern Statusbar globalStatusbar;
