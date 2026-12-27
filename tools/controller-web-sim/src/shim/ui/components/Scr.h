// Web-sim shim for ui/components/Scr.h: same declaration as the firmware base class; the
// implementation in harness.cpp stores the parent as this->scr, draws no rect_bg/pressure
// labels, and leaves alert == nullptr (the drive/manual screens hide rect_bg if present).
#pragma once

#include <Arduino.h>
#include "lvgl.h"

#include "utils/util.h"
#include "utils/touch_lib.h"

#include "alert.h"

class Alert;

struct DialogData
{
    int type;
    std::function<void()> callback;
};

class Scr
{
public:
    bool showPressures;
    lv_obj_t *scr;
    lv_obj_t *rect_bg;
    Alert *alert;
    lv_obj_t *ui_lblPressureFrontDriver;
    lv_obj_t *ui_lblPressureRearDriver;
    lv_obj_t *ui_lblPressureFrontPassenger;
    lv_obj_t *ui_lblPressureRearPassenger;
    lv_obj_t *ui_lblPressureTank;
    int prevPressures[5];
    int prevUnitsMode;
    lv_obj_t *mb_dialog;
    DialogData dialogDataYes;
    DialogData dialogDataNo;
    bool deleteMessageBoxNextFrame;
    bool mb_force_button_press;

    Scr(bool showPressures);
    virtual void init(lv_obj_t *parent);
    virtual void loop();
    virtual void cleanup();
    void updatePressureValues();
    void showMsgBox(const char *title, const char *text, const char *yesText, const char *noText, std::function<void()> onYes, std::function<void()> onNo, bool forceButtonPress);
    bool isMsgBoxDisplayed();
};
