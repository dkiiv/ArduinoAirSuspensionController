#ifndef ui_scrManual_h
#define ui_scrManual_h

#ifndef SCREEN_MODE_CIRCLE

#include <Arduino.h>
#include "ui/components/Scr.h"
#include "utils/util.h"

// Manual control in the drive UI's theme: six hold-to-move pills (FD, Front axle, FP / RD, Rear axle,
// RP). Holding an arrow half opens that corner's or axle's IN or OUT solenoids directly through the
// valve-control characteristic, exactly like the upstream manual screen. Values come from the status
// packet (height % in height-sensor mode, psi otherwise).
class ScrManual : public Scr
{
public:
    ScrManual() : Scr(false) {}

    void init(lv_obj_t *parent = nullptr) override;
    void loop() override;
    void cleanup() override;

    // Called from the arrow event callbacks: pill index 0..5, dir 0 = up, 1 = down.
    void pillEvent(int idx, int dir, lv_event_code_t code);
    // Close every manual valve (clearing the UI state) and return to the Drive screen.
    void leave();

private:
    struct Pill
    {
        lv_obj_t *up = nullptr, *dn = nullptr, *upLbl = nullptr, *dnLbl = nullptr, *nm = nullptr, *val = nullptr;
        int lastVal = -9999;
    };
    void paintArrow(int idx, int dir, bool down);

    Pill pills[6];
    bool land_ = true;
    bool lastHs_ = false;
};

extern ScrManual scrManual;

#endif /* !SCREEN_MODE_CIRCLE */
#endif
