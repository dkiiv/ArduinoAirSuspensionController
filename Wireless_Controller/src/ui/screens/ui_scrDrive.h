#ifndef ui_scrDrive_h
#define ui_scrDrive_h

#ifndef SCREEN_MODE_CIRCLE

#include <Arduino.h>
#include "ui/components/Scr.h"
#include "utils/util.h"
#include "drive/drive_mode.h"

// The drive screen (design C, "flap lever"): three height keys (High / Medium / Low), a scale with
// two needles (F front, R rear), and one action button whose meaning follows gear and speed:
//   Park -> Air out (hold 1.5 s) | Drive at a standstill -> Cheetah stance | Drive 0-45 mph -> Axle lift
// The manifold owns each stance; this screen only asks for changes and shows what the car reports.
class ScrDrive : public Scr
{
public:
    ScrDrive() : Scr(false) {}

    void init(lv_obj_t *parent = nullptr) override;
    void loop() override;
    void cleanup() override;

    // Touch hooks (called from the LVGL event callbacks).
    void keyPressed();
    void keyClicked(int profileIndex);
    void keyLongPressed(int profileIndex);
    void actionDown(uint32_t nowMs);
    void actionUp(uint32_t nowMs, bool inside);
    uint8_t chosenPreset() const { return chosen_; } // 0-based highlighted profile (0/4 = no key)

private:
    enum { KEY_HIGH = 0, KEY_MED = 1, KEY_LOW = 2 };
    enum { GEO_LANDSCAPE, GEO_PORTRAIT };

    void build();
    void render();

    lv_obj_t *root = nullptr;
    lv_obj_t *keys[3] = {nullptr, nullptr, nullptr};
    lv_obj_t *keyLbl[3] = {nullptr, nullptr, nullptr};
    lv_obj_t *marks[4] = {nullptr, nullptr, nullptr, nullptr};
    lv_obj_t *line = nullptr, *riser = nullptr, *tickF = nullptr, *tickR = nullptr;
    lv_obj_t *needleF = nullptr, *needleR = nullptr;
    lv_obj_t *act = nullptr, *actLbl = nullptr, *fill = nullptr, *msg = nullptr, *setBtn = nullptr;
    lv_obj_t *manualBtn = nullptr;
    bool longPress_ = false; // this key gesture was a long press; its release click must not load

    drive::DriveMode dm_;
    uint8_t chosen_ = RIDE_HEIGHT_PRESET_NUMBER; // 0-based preset, follows the car's active profile
    uint32_t presetHoldUntil_ = 0;               // after a tap, keep our choice until the car reports it
    bool wasLinked_ = false;
    bool movingLock_ = false; // fresh vehicle status says gear != P or speed > 0.5 mph
    bool land_ = true;
    uint32_t sig_ = 0;
    bool haveSig_ = false;

    // geometry, chosen in build() from the screen orientation
    int keyX_, keyW_, keyH_, keyTop_[3];
    int scaleX_, scaleY_, lineH_, pts_[4]; // pts_: y inside the scale area for levels -1, 0, 1, 2
    int actX_, actY_, actW_, actH_, actHPark_;
    int setX_, setY_, setW_, setH_;
    int manX_, manY_, manW_, manH_;

    // view state for render()
    drive::Mode mode_ = drive::Mode::Offline;
    drive::Slot slot_;
    float hold_ = 0.0f;
    bool ready_ = false, linked_ = false;
    float fLv_ = 1.0f, rLv_ = 1.0f, tF_ = 1.0f, tR_ = 1.0f;
};

extern ScrDrive scrDrive;

#endif /* !SCREEN_MODE_CIRCLE */
#endif
