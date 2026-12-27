#include "device_lib_exports.h"

#ifndef SCREEN_MODE_CIRCLE

#include "ui_scrDrive.h"
#include "ui/ui.h"
#include "bt/ble.h"
#include "utils/touch_lib.h"
#include "waveshare/board_driver_util.h"

#include <BTOas.h>
#include <VehicleStatus.h>
#include <cmath>
#include <cstdio>
#include <cstring>

LV_FONT_DECLARE(font_b612_30)
LV_FONT_DECLARE(font_b612_20)
LV_FONT_DECLARE(font_b612r_18)
LV_FONT_DECLARE(font_b612r_16)

ScrDrive scrDrive;

bool isConnectedToManifold(); // bt/ble.cpp

// Preset indices the keys load (0-based profiles). Profile 0 is air out; 1, 2, 3 are Low, Medium, High.
static const int kPresetLow = 1, kPresetMed = 2, kPresetHigh = 3;
static const int kKeyPreset[3] = {kPresetHigh, kPresetMed, kPresetLow};

// Colours (same palette as the mock / the PDF deck).
static const uint32_t C_BG = 0x1B1E20, C_TEXT = 0xECE9DF, C_DIM = 0xA9AEB0;
static const uint32_t C_KEY = 0x2A2F32, C_KEY_BD = 0x394044, C_CYAN = 0x35D0E6, C_INK = 0x0B0D0E;
static const uint32_t C_LINE = 0x4A5256, C_MARK = 0x8A9297, C_GREEN = 0x46D369, C_AMBER = 0xFFB000;
static const uint32_t C_RED = 0xA3191E, C_RED_ON = 0xFF7A70, C_YELLOW = 0xF5C400, C_YELLOW_DN = 0xC79F00, C_DARK = 0x14171A;

static lv_obj_t *box(lv_obj_t *par, int x, int y, int w, int h, uint32_t bg, uint32_t bd, int bw, int radius)
{
    lv_obj_t *o = lv_obj_create(par);
    lv_obj_remove_style_all(o);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(o, lv_color_hex(bd), 0);
    lv_obj_set_style_border_width(o, bw, 0);
    lv_obj_set_style_border_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    return o;
}

static lv_obj_t *label(lv_obj_t *par, const lv_font_t *f, uint32_t col)
{
    lv_obj_t *l = lv_label_create(par);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(col), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(l, "");
    return l;
}

static void styleBg(lv_obj_t *o, uint32_t bg) { lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0); }
static void styleBd(lv_obj_t *o, uint32_t bd, int w)
{
    lv_obj_set_style_border_color(o, lv_color_hex(bd), 0);
    lv_obj_set_style_border_width(o, w, 0);
}
static void styleTxt(lv_obj_t *l, uint32_t c) { lv_obj_set_style_text_color(l, lv_color_hex(c), 0); }
static void setText(lv_obj_t *l, const char *t)
{
    if (strcmp(lv_label_get_text(l), t) != 0)
        lv_label_set_text(l, t);
}

// "Cheetah stance" -> "Cheetah\nstance" on the tall landscape button, as in the mock.
static const char *wrapLabel(const char *t, char *buf, size_t n, bool land)
{
    const size_t len = strlen(t);
    if (!land || len <= 8)
        return t;
    const char *sp = strchr(t + (len / 2 - 2 > 0 ? len / 2 - 2 : 0), ' ');
    if (!sp || (size_t)(sp - t) >= n)
        return t;
    snprintf(buf, n, "%.*s\n%s", (int)(sp - t), t, sp + 1);
    return buf;
}

// Value -> level: -1..0 below the low preset, 0..1 low..medium, 1..2 medium..high, above 2 kept
// (the drawing clamps it to the top). Works for height % and for pressure presets alike.
static float levelOf(float v, float low, float med, float high)
{
    if (v <= 0.0f)
        return -1.0f;
    if (v <= low)
        return low > 0.0f ? v / low - 1.0f : -1.0f;
    if (med > low && v <= med)
        return (v - low) / (med - low);
    if (high > med && v <= high)
        return 1.0f + (v - med) / (high - med);
    return 2.0f + (high > 0.0f ? (v - high) / (high * 0.5f) : 0.0f);
}

static int yOfLevel(float lv, const int pts[4])
{
    if (lv <= -1.0f)
        return pts[0];
    if (lv >= 2.0f)
        return pts[3];
    const int i = lv <= 0.0f ? 1 : (lv <= 1.0f ? 2 : 3);
    const float l0 = -1.0f + (float)(i - 1), l1 = -1.0f + (float)i;
    const float f = (lv - l0) / (l1 - l0);
    return (int)lroundf((float)pts[i - 1] + (float)(pts[i] - pts[i - 1]) * f);
}

static void keyEventCb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    const int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (code == LV_EVENT_CLICKED)
        scrDrive.keyClicked(kKeyPreset[i]);
    else if (code == LV_EVENT_LONG_PRESSED)
        scrDrive.keyLongPressed(kKeyPreset[i]);
}

static void manualEventCb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
        uiOpenManual();
}

static void actEventCb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    const uint32_t now = millis();
    if (code == LV_EVENT_PRESSED)
        scrDrive.actionDown(now);
    else if (code == LV_EVENT_RELEASED)
        scrDrive.actionUp(now, true);
    else if (code == LV_EVENT_PRESS_LOST)
        scrDrive.actionUp(now, false);
}

static void settingsEventCb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
        uiOpenSettings();
}

void ScrDrive::keyLongPressed(int profileIndex)
{
    suppressClickUntil = millis() + 400u; // the release after a hold must not also load the preset
    if (mode_ != drive::Mode::Park || !linked_ || slot_.stance != drive::Stance::None)
        return; // Park only, and never while a stance (Air out included) is setting the heights
    SaveCurrentPressuresToProfilePacket save(profileIndex);
    sendRestPacket(&save);
    PresetPacket refresh(profileIndex, 0, 0, 0, 0); // read the saved values back for the scale
    sendRestPacket(&refresh);
    const char *name = profileIndex == kPresetLow ? "Low" : (profileIndex == kPresetMed ? "Medium" : (profileIndex == kPresetHigh ? "High" : "preset"));
    static char buf[32];
    snprintf(buf, sizeof(buf), "Saved %s", name);
    showDialog(buf, lv_color_hex(C_CYAN));
}

void ScrDrive::keyClicked(int profileIndex)
{
    if ((int32_t)(millis() - suppressClickUntil) < 0)
        return; // this release belongs to a long-press save
    AirupQuickPacket pkt(profileIndex);
    sendRestPacket(&pkt);
    currentPreset = profileIndex + 1;
    chosen_ = (uint8_t)profileIndex;
    presetHoldUntil_ = millis() + 1500u;
    haveSig_ = false; // repaint with the new choice at once
}

void ScrDrive::actionDown(uint32_t nowMs)
{
    dm_.press(nowMs);
    haveSig_ = false;
}

void ScrDrive::actionUp(uint32_t nowMs, bool inside)
{
    if (inside)
        dm_.release(nowMs, true);
    else
        dm_.cancelPress();
    haveSig_ = false;
}

void ScrDrive::init(lv_obj_t *parent)
{
    Scr::init(parent);
    root = this->scr;
    // The base class draws its own gradient background; this screen paints over it.
    if (this->rect_bg)
        lv_obj_add_flag(this->rect_bg, LV_OBJ_FLAG_HIDDEN);
    build();
    haveSig_ = false;
}

void ScrDrive::build()
{
    land_ = isLandscape();
    if (land_)
    {
        keyX_ = 8; keyW_ = 200; keyH_ = 96; keyTop_[0] = 8; keyTop_[1] = 112; keyTop_[2] = 216;
        scaleX_ = 216; scaleY_ = 8; lineH_ = 280; pts_[0] = 284; pts_[1] = 248; pts_[2] = 144; pts_[3] = 40;
        // Park: tools take 25 % of the action area (12.5 % each): action 172x228 + two 86x76 buttons.
        actX_ = 300; actY_ = 8; actW_ = 172; actH_ = 304; actHPark_ = 228;
        manX_ = 300; manY_ = 236; manW_ = 86; manH_ = 76;
        setX_ = 386; setY_ = 236; setW_ = 86; setH_ = 76;
    }
    else
    {
        keyX_ = 12; keyW_ = 212; keyH_ = 108; keyTop_[0] = 12; keyTop_[1] = 128; keyTop_[2] = 244;
        scaleX_ = 232; scaleY_ = 12; lineH_ = 316; pts_[0] = 316; pts_[1] = 274; pts_[2] = 158; pts_[3] = 42;
        // Park portrait: action 218x104 (75 %), tools column 74x104 split into two 74x52 (12.5 % each).
        actX_ = 12; actY_ = 364; actW_ = 296; actH_ = 104; actHPark_ = 104;
        manX_ = 234; manY_ = 364; manW_ = 74; manH_ = 52;
        setX_ = 234; setY_ = 416; setW_ = 74; setH_ = 52;
    }

    static const char *kNames[3] = {"High", "Medium", "Low"};
    for (int i = 0; i < 3; i++)
    {
        keys[i] = box(root, keyX_, keyTop_[i], keyW_, keyH_, C_KEY, C_KEY_BD, 2, 6);
        lv_obj_add_flag(keys[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_color(keys[i], lv_color_hex(0x4A5A63), LV_PART_MAIN | LV_STATE_PRESSED);
        lv_obj_add_event_cb(keys[i], keyEventCb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_add_event_cb(keys[i], keyEventCb, LV_EVENT_LONG_PRESSED, (void *)(intptr_t)i);
        keyLbl[i] = label(keys[i], &font_b612_30, C_TEXT);
        lv_label_set_text(keyLbl[i], kNames[i]);
        lv_obj_center(keyLbl[i]);
    }

    // Scale: line, four detent marks (-1, 0, 1, 2), target ticks, the riser, then the needles on top.
    line = box(root, scaleX_ + 35, scaleY_ + 12, 6, lineH_, C_LINE, C_LINE, 0, 0);
    for (int i = 0; i < 4; i++)
    {
        const bool end = (i == 0 || i == 3);
        marks[i] = box(root, scaleX_ + (end ? 28 : 22), scaleY_ + pts_[i] - 1, end ? 20 : 32, 2, C_MARK, C_MARK, 0, 0);
    }
    tickF = box(root, scaleX_ + 0, 0, 22, 4, C_CYAN, C_CYAN, 0, 0);
    tickR = box(root, scaleX_ + 54, 0, 22, 4, C_CYAN, C_CYAN, 0, 0);
    riser = box(root, scaleX_ + 35, 0, 6, 0, C_GREEN, C_GREEN, 0, 0);
    needleF = box(root, scaleX_ + 8, 0, 33, 24, C_GREEN, C_GREEN, 0, 0);
    needleR = box(root, scaleX_ + 35, 0, 33, 24, C_GREEN, C_GREEN, 0, 0);
    lv_obj_t *lf = label(needleF, &font_b612_20, C_INK);
    lv_label_set_text(lf, "F");
    lv_obj_center(lf);
    lv_obj_t *lr = label(needleR, &font_b612_20, C_INK);
    lv_label_set_text(lr, "R");
    lv_obj_center(lr);

    // Action button: fill first (bottom layer), the label on top.
    act = box(root, actX_, actY_, actW_, actH_, C_BG, 0x737C81, 3, 6);
    lv_obj_add_flag(act, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(act, actEventCb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(act, actEventCb, LV_EVENT_RELEASED, NULL);
    lv_obj_add_event_cb(act, actEventCb, LV_EVENT_PRESS_LOST, NULL);
    fill = box(act, 0, 0, 10, 0, C_RED, C_RED, 0, 0);
    lv_obj_add_flag(fill, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(fill, LV_OBJ_FLAG_CLICKABLE);
    actLbl = label(act, &font_b612_30, C_TEXT);
    lv_obj_center(actLbl);

    msg = label(root, &font_b612r_18, C_TEXT);
    lv_obj_set_width(msg, actW_);
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_pos(msg, actX_, actY_ + actH_ / 2 - 30);
    lv_obj_add_flag(msg, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(msg, LV_OBJ_FLAG_CLICKABLE);

    // Park-only: Manual (icon only: a car with up/down chevrons = "raise or lower the car") and
    // Settings (gear), sharing 25 % of the action area under / beside Air out.
    manualBtn = box(root, manX_, manY_, manW_, manH_, C_BG, 0x737C81, 3, 6);
    lv_obj_add_flag(manualBtn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(manualBtn, manualEventCb, LV_EVENT_CLICKED, NULL);
    {
        // Built from primitives so it needs no bitmap: body, cabin, two wheels, two chevrons.
        const int ox = land_ ? 12 : 11, oy = land_ ? 17 : 8;
        auto shape = [&](int x, int y, int w, int h, int r) {
            lv_obj_t *o = box(manualBtn, ox + x, oy + y, w, h, C_TEXT, C_TEXT, 0, r);
            lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
        };
        if (land_)
        {
            shape(0, 17, 44, 12, 5);
            shape(9, 9, 23, 11, 5);
            shape(8, 26, 10, 10, LV_RADIUS_CIRCLE);
            shape(30, 26, 10, 10, LV_RADIUS_CIRCLE);
        }
        else
        {
            shape(0, 14, 36, 10, 4);
            shape(7, 7, 19, 9, 4);
            shape(6, 21, 9, 9, LV_RADIUS_CIRCLE);
            shape(24, 21, 9, 9, LV_RADIUS_CIRCLE);
        }
        lv_obj_t *up = lv_label_create(manualBtn);
        lv_obj_t *dn = lv_label_create(manualBtn);
        lv_obj_set_style_text_font(up, land_ ? &lv_font_montserrat_18 : &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_font(dn, land_ ? &lv_font_montserrat_18 : &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(up, lv_color_hex(C_TEXT), 0);
        lv_obj_set_style_text_color(dn, lv_color_hex(C_TEXT), 0);
        lv_label_set_text(up, LV_SYMBOL_UP);
        lv_label_set_text(dn, LV_SYMBOL_DOWN);
        lv_obj_set_pos(up, ox + (land_ ? 46 : 36), oy + (land_ ? 4 : 1));
        lv_obj_set_pos(dn, ox + (land_ ? 46 : 36), oy + (land_ ? 20 : 14));
    }
    lv_obj_add_flag(manualBtn, LV_OBJ_FLAG_HIDDEN);

    setBtn = box(root, setX_, setY_, setW_, setH_, C_BG, 0x737C81, 3, 6);
    lv_obj_add_flag(setBtn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(setBtn, settingsEventCb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *sg = lv_label_create(setBtn);
    lv_obj_set_style_text_font(sg, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(sg, lv_color_hex(C_TEXT), 0);
    lv_label_set_text(sg, LV_SYMBOL_SETTINGS);
    lv_obj_center(sg);
    lv_obj_add_flag(setBtn, LV_OBJ_FLAG_HIDDEN);
}

void ScrDrive::cleanup()
{
    Scr::cleanup();
    root = nullptr;
    for (int i = 0; i < 3; i++) { keys[i] = nullptr; keyLbl[i] = nullptr; }
    for (int i = 0; i < 4; i++) marks[i] = nullptr;
    line = riser = tickF = tickR = needleF = needleR = nullptr;
    act = actLbl = fill = msg = setBtn = nullptr;
    manualBtn = nullptr;
    haveSig_ = false;
}

void ScrDrive::loop()
{
    const uint32_t now = millis();
    const bool linked = isConnectedToManifold();
    VehicleStatus vs;
    const bool have = linked && getVehicleStatus(vs);

    if (linked != wasLinked_)
    {
        wasLinked_ = linked;
        haveSig_ = false; // link came or went: repaint at once
    }

    drive::Inputs in;
    in.nowMs = now;
    in.linked = linked;
    if (have)
    {
        in.fresh = vs.fresh;
        in.speedValid = vs.speedValid;
        in.speedMph = vs.speedMs * 2.2369363f;
        in.gearValid = vs.gearValid;
        in.gear = vs.gear;
        if (vs.stance == 1) in.carStance = drive::Stance::AirOut;
        else if (vs.stance == 2) in.carStance = drive::Stance::Cheetah;
        else if (vs.stance == 3) in.carStance = drive::Stance::AxleLift;
    }
    dm_.tick(in);
    drive::Request rq;
    while (dm_.takeRequest(rq))
    {
        // drive::Stance values are the wire ids: None 0, AirOut 1, Cheetah 2, AxleLift 3.
        StanceCommandPacket pkt((uint8_t)rq.stance, rq.on);
        sendRestPacket(&pkt);
    }

    if (have && vs.presetIndex < MAX_PROFILE_COUNT && (int32_t)(now - presetHoldUntil_) >= 0)
        chosen_ = vs.presetIndex;

    mode_ = dm_.mode();
    slot_ = dm_.slot();
    hold_ = dm_.holdProgress();
    linked_ = linked;

    // Live heights and levels. front = (FP + FD) / 2, rear = (RP + RD) / 2, in the active unit.
    const int FP = WHEEL_FRONT_PASSENGER, RP = WHEEL_REAR_PASSENGER, FD = WHEEL_FRONT_DRIVER, RD = WHEEL_REAR_DRIVER;
    const int pLow = kPresetLow, pMed = kPresetMed, pHigh = kPresetHigh;
    ready_ = profilePressures[pLow][FP] > 0 && profilePressures[pLow][RP] > 0 && profilePressures[pMed][FP] > 0 &&
             profilePressures[pMed][RP] > 0 && profilePressures[pHigh][FP] > 0 && profilePressures[pHigh][RP] > 0;
    if (ready_)
    {
        const float lowF = (profilePressures[pLow][FP] + profilePressures[pLow][FD]) / 2.0f;
        const float medF = (profilePressures[pMed][FP] + profilePressures[pMed][FD]) / 2.0f;
        const float highF = (profilePressures[pHigh][FP] + profilePressures[pHigh][FD]) / 2.0f;
        const float lowR = (profilePressures[pLow][RP] + profilePressures[pLow][RD]) / 2.0f;
        const float medR = (profilePressures[pMed][RP] + profilePressures[pMed][RD]) / 2.0f;
        const float highR = (profilePressures[pHigh][RP] + profilePressures[pHigh][RD]) / 2.0f;
        const float frontVal = (currentPressures[FP] + currentPressures[FD]) / 2.0f;
        const float rearVal = (currentPressures[RP] + currentPressures[RD]) / 2.0f;
        fLv_ = levelOf(frontVal, lowF, medF, highF);
        rLv_ = levelOf(rearVal, lowR, medR, highR);
        // Target: the chosen preset first, then the stance overrides (the same levels the manifold uses).
        tF_ = levelOf((profilePressures[chosen_ % MAX_PROFILE_COUNT][FP] + profilePressures[chosen_ % MAX_PROFILE_COUNT][FD]) / 2.0f, lowF, medF, highF);
        tR_ = levelOf((profilePressures[chosen_ % MAX_PROFILE_COUNT][RP] + profilePressures[chosen_ % MAX_PROFILE_COUNT][RD]) / 2.0f, lowR, medR, highR);
        if (slot_.stance == drive::Stance::AirOut) { tF_ = -1.0f; tR_ = -1.0f; }
        else if (slot_.stance == drive::Stance::Cheetah) { tF_ = 0.25f; tR_ = 1.5f; }
        else if (slot_.stance == drive::Stance::AxleLift && tF_ < 1.5f) tF_ = 1.5f;
    }

    // Repaint only when something visible changed.
    uint32_t sig = 2166136261u;
    auto mix = [&sig](uint32_t v) { sig ^= v; sig *= 16777619u; };
    mix((uint32_t)mode_);
    mix((uint32_t)slot_.stance);
    mix(slot_.engaged ? 1u : 0u);
    mix((uint32_t)lroundf(hold_ * 100.0f));
    mix(chosen_);
    mix(linked_ ? 1u : 0u);
    mix(ready_ ? 1u : 0u);
    if (ready_)
    {
        mix((uint32_t)(lroundf(fLv_ * 40.0f) + 500));
        mix((uint32_t)(lroundf(rLv_ * 40.0f) + 500));
        mix((uint32_t)(lroundf(tF_ * 40.0f) + 500));
        mix((uint32_t)(lroundf(tR_ * 40.0f) + 500));
    }
    if (!haveSig_ || sig != sig_)
    {
        sig_ = sig;
        haveSig_ = true;
        render();
    }

    Scr::loop();
}

void ScrDrive::render()
{
    const bool off = !linked_;
    const bool park = (mode_ == drive::Mode::Park);

    // --- height keys ---
    for (int i = 0; i < 3; i++)
    {
        const bool isChosen = (!off && chosen_ == (uint8_t)kKeyPreset[i]);
        uint32_t bg = C_KEY, bd = C_KEY_BD, txt = C_TEXT;
        if (off) { bg = C_BG; bd = C_KEY_BD; txt = C_DIM; }
        else if (isChosen && !slot_.engaged) { bg = C_CYAN; bd = C_CYAN; txt = C_INK; }
        else if (isChosen) { bg = C_KEY; bd = C_CYAN; txt = C_TEXT; }
        styleBg(keys[i], bg);
        styleBd(keys[i], bd, 2);
        styleTxt(keyLbl[i], txt);
    }

    // --- scale ---
    const bool showScale = ready_ && !off;
    auto disp = [](lv_obj_t *o, bool on) {
        if (on) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    };
    disp(needleF, showScale);
    disp(needleR, showScale);
    disp(riser, showScale);
    disp(tickF, showScale);
    disp(tickR, showScale);
    if (showScale)
    {
        const int f = scaleY_ + yOfLevel(fLv_, pts_), r = scaleY_ + yOfLevel(rLv_, pts_);
        lv_obj_set_y(needleF, f - 12);
        lv_obj_set_y(needleR, r - 12);
        lv_obj_set_y(riser, (f < r ? f : r) - 3);
        lv_obj_set_size(riser, 6, (f > r ? f - r : r - f) + 6);
        const bool split = slot_.engaged && (f > r ? f - r : r - f) > 2;
        styleBg(riser, split ? C_AMBER : C_GREEN);
        lv_obj_set_y(tickF, scaleY_ + yOfLevel(tF_, pts_) - 2);
        lv_obj_set_y(tickR, scaleY_ + yOfLevel(tR_, pts_) - 2);
    }

    // --- action button ---
    const bool hasAction = (slot_.stance != drive::Stance::None);
    disp(act, hasAction);
    if (hasAction)
    {
        // In Park the button is shorter / narrower to make room for Settings.
        if (park)
        {
            if (land_) lv_obj_set_size(act, actW_, actHPark_);
            else lv_obj_set_size(act, actW_ - 78, actH_); // portrait: 218 of 296 wide
        }
        else
        {
            lv_obj_set_size(act, actW_, actH_);
        }
        const int aw = lv_obj_get_width(act), ah = lv_obj_get_height(act);
        const bool air = (slot_.stance == drive::Stance::AirOut);
        const bool on = slot_.engaged;
        const bool holding = air && !on && hold_ > 0.0f;

        uint32_t bg = C_BG, bd = 0x737C81, txt = C_TEXT;
        if (holding) { bg = C_DARK; bd = C_RED_ON; txt = C_RED_ON; }
        else if (air && !on) { bg = C_RED; bd = 0xFFFFFF; txt = 0xFFFFFF; }
        else if (!air && !on) { bg = C_YELLOW; bd = 0x000000; txt = 0x000000; }
        else if (air && on) { bg = C_DARK; bd = C_RED_ON; txt = C_RED_ON; }
        else { bg = C_DARK; bd = C_YELLOW; txt = C_YELLOW; }
        styleBg(act, bg);
        styleBd(act, bd, on || holding ? 4 : 3);
        lv_obj_set_style_bg_color(act, lv_color_hex(air ? (on ? C_RED : C_DARK) : (on ? C_YELLOW : C_YELLOW_DN)), LV_PART_MAIN | LV_STATE_PRESSED);
        styleTxt(actLbl, txt);

        const char *label = "Air out";
        if (slot_.stance == drive::Stance::AirOut) label = on ? "Air up" : (holding ? "Hold to air out" : "Air out");
        else if (slot_.stance == drive::Stance::Cheetah) label = on ? "End stance" : "Cheetah stance";
        else if (slot_.stance == drive::Stance::AxleLift) label = on ? "Lower axle" : "Axle lift";
        char wrapped[48];
        setText(actLbl, wrapLabel(label, wrapped, sizeof(wrapped), land_));

        // Hold progress: red fill rising from the bottom of the button.
        if (holding)
        {
            const int innerW = aw - 8, innerH = ah - 8;
            int fh = (int)lroundf(hold_ * (float)innerH);
            if (fh < 1) fh = 1;
            if (fh > innerH) fh = innerH;
            lv_obj_set_size(fill, innerW, fh);
            lv_obj_set_pos(fill, 0, innerH - fh);
            lv_obj_remove_flag(fill, LV_OBJ_FLAG_HIDDEN);
        }
        else
        {
            lv_obj_add_flag(fill, LV_OBJ_FLAG_HIDDEN);
        }
    }
    else
    {
        lv_obj_add_flag(fill, LV_OBJ_FLAG_HIDDEN);
    }

    // --- message when there is no action ---
    const char *note = "";
    if (!hasAction)
        note = off ? "Not connected" : (mode_ == drive::Mode::NoData ? "No speed data" : "");
    setText(msg, note);
    disp(msg, note[0] != '\0');
    if (note[0])
    {
        // Centre it in the action column's area.
        const int mh = lv_obj_get_height(msg);
        const int colH = (land_ ? actH_ : actH_);
        lv_obj_set_y(msg, actY_ + (colH - mh) / 2);
    }

    // --- Manual and Settings: Park only (never while disconnected) ---
    const bool showParkTools = park && !off;
    disp(setBtn, showParkTools);
    disp(manualBtn, showParkTools);
}

#endif /* !SCREEN_MODE_CIRCLE */
