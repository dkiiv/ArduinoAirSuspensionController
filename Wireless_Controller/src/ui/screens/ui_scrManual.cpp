#include "device_lib_exports.h"

#ifndef SCREEN_MODE_CIRCLE

#include "ui_scrManual.h"
#include "ui/ui.h"
#include "bt/ble.h"

#include <MotionInterlock.h>
#include <VehicleStatus.h>

LV_FONT_DECLARE(font_mont_30) // title
LV_FONT_DECLARE(font_mont_20) // values + pill names

ScrManual scrManual;

// OEM+ dark theme (same tokens as the drive screen).
static const uint32_t M_BG = 0x0A0B0D, M_SURF = 0x16181B, M_HAIR = 0x24272B, M_TEXT = 0xF4F6F7;
static const uint32_t M_DIM = 0xA0A6AC, M_SEL = 0xF2F4F6, M_INK = 0x0C0E10, M_BAND = 0x0F1113;

struct PillDef
{
    const char *name;
    uint8_t wheel[2];
    uint8_t wheelCount;
    int inBit[2];
    int outBit[2];
};

// Pills in the mock's order. Wheel order FP, RP, FD, RD.
static const PillDef kPills[6] = {
    {"FD", {WHEEL_FRONT_DRIVER}, 1, {FRONT_DRIVER_IN, 0}, {FRONT_DRIVER_OUT, 0}},
    {"Front axle", {WHEEL_FRONT_PASSENGER, WHEEL_FRONT_DRIVER}, 2, {FRONT_PASSENGER_IN, FRONT_DRIVER_IN}, {FRONT_PASSENGER_OUT, FRONT_DRIVER_OUT}},
    {"FP", {WHEEL_FRONT_PASSENGER}, 1, {FRONT_PASSENGER_IN, 0}, {FRONT_PASSENGER_OUT, 0}},
    {"RD", {WHEEL_REAR_DRIVER}, 1, {REAR_DRIVER_IN, 0}, {REAR_DRIVER_OUT, 0}},
    {"Rear axle", {WHEEL_REAR_PASSENGER, WHEEL_REAR_DRIVER}, 2, {REAR_PASSENGER_IN, REAR_DRIVER_IN}, {REAR_PASSENGER_OUT, REAR_DRIVER_OUT}},
    {"RP", {WHEEL_REAR_PASSENGER}, 1, {REAR_PASSENGER_IN, 0}, {REAR_PASSENGER_OUT, 0}},
};

static lv_obj_t *plain(lv_obj_t *par, int x, int y, int w, int h, uint32_t bg, uint32_t bd, int bw, int radius)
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

static void pillCb(lv_event_t *e)
{
    const uintptr_t id = (uintptr_t)lv_event_get_user_data(e);
    scrManual.pillEvent((int)(id >> 1), (int)(id & 1), lv_event_get_code(e));
}

static void backCb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
        scrManual.leave();
}

// Motion interlock: true only when a FRESH vehicle status says gear != P or speed > 0.5 mph.
// Stale/missing data returns false: manual valves are deliberately fail-open on CAN loss
// (unlike stance/height-hold, which fail closed) so a dead bridge cannot strand the car.
static bool freshVehicleMoving()
{
    VehicleStatus vs;
    if (!getVehicleStatus(vs))
        return false;
    if (!motionStatusCurrent(vs.fresh, vs.ageMs))
        return false;
    return motionIsMoving(true, vs.gearValid, vs.gear, vs.speedValid, vs.speedMs * 2.2369363f);
}

void ScrManual::paintArrow(int idx, int dir, bool down)
{
    Pill &p = pills[idx];
    lv_obj_t *btn = dir == 0 ? p.up : p.dn;
    lv_obj_t *lbl = dir == 0 ? p.upLbl : p.dnLbl;
    lv_obj_set_style_bg_opa(btn, down ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    if (down)
        lv_obj_set_style_bg_color(btn, lv_color_hex(M_SEL), 0);
    lv_obj_set_style_text_color(lbl, lv_color_hex(down ? M_INK : M_TEXT), 0);
}

void ScrManual::pillEvent(int idx, int dir, lv_event_code_t code)
{
    if (idx < 0 || idx >= 6)
        return;
    const PillDef &d = kPills[idx];
    const int *bits = (dir == 0) ? d.inBit : d.outBit;
    if (code == LV_EVENT_PRESSED)
    {
        if (freshVehicleMoving())
        {
            leave(); // moving: never open a valve, drop out of Manual
            return;
        }
        for (int k = 0; k < d.wheelCount; k++)
            setValveBit(bits[k]);
        paintArrow(idx, dir, true);
    }
    else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST)
    {
        for (int k = 0; k < d.wheelCount; k++)
            unsetValveBit(bits[k]);
        paintArrow(idx, dir, false);
    }
}

void ScrManual::leave()
{
    closeValves(); // never leave a held solenoid open after leaving Manual
    for (int i = 0; i < 6; i++)
    {
        if (pills[i].up)
            paintArrow(i, 0, false);
        if (pills[i].dn)
            paintArrow(i, 1, false);
    }
    uiOpenDrive();
}

void ScrManual::init(lv_obj_t *parent)
{
    Scr::init(parent);
    if (this->rect_bg)
        lv_obj_add_flag(this->rect_bg, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < 6; i++)
    {
        pills[i] = Pill();
        pills[i].lastVal = -9999;
    }
    land_ = isLandscape();

    // Two rows of pills with the Back button and the "Manual" title in the band BETWEEN them.
    // The band is 64 px tall so Back (44 px) has 10 px of padding above and below it, plus the
    // 6 px row gaps and a 6 px dead strip at each arrow's band-facing edge (see hitInset) — a
    // thumb aiming for Back cannot catch FD-down or RD-up (22 px effective clearance).
    const int scrW = land_ ? 480 : 320, scrH = land_ ? 320 : 480;
    const int margin = land_ ? 4 : 8, gap = land_ ? 6 : 8, midH = 64;
    const int ph = (scrH - 2 * margin - 2 * gap - midH) / 2; // 118 landscape, 192 portrait
    const int midY = margin + ph + gap;
    const int py[2] = {margin, midY + midH + gap};

    lv_obj_t *mid = plain(this->scr, 0, midY, scrW, midH, M_BG, M_BG, 0, 0);
    lv_obj_remove_flag(mid, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *back = plain(mid, 4, (midH - 44) / 2, 96, 44, M_SURF, M_HAIR, 1, 22); // "< Back" is 83 px wide
    lv_obj_add_flag(back, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(back, backCb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *backLbl = lv_label_create(back);
    lv_obj_set_style_text_font(backLbl, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(backLbl, lv_color_hex(M_TEXT), 0);
    lv_label_set_text(backLbl, LV_SYMBOL_LEFT " Back");
    lv_obj_center(backLbl);
    lv_obj_t *title = lv_label_create(mid);
    lv_obj_set_style_text_font(title, &font_mont_30, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(M_TEXT), 0);
    lv_label_set_text(title, "Manual");
    lv_obj_center(title);

    // Sized for a 3.5 in panel seen inside a car: names 20 px, values 20 px bold, arrows 24 px.
    const int pw = land_ ? 140 : 92;
    const int px[3] = {land_ ? 16 : 12, land_ ? 170 : 114, land_ ? 324 : 216};
    const int innerW = pw - 2, innerH = ph - 2;
    const int arrowH = land_ ? 36 : 66;
    const int hitInset = 6; // dead strip on an arrow's outer edge, next to the screen edge / middle band
    const int bandH = innerH - 2 * arrowH, bandY = arrowH;

    for (int i = 0; i < 6; i++)
    {
        Pill &p = pills[i];
        lv_obj_t *card = plain(this->scr, px[i % 3], py[i / 3], pw, ph, M_SURF, M_HAIR, 1, 14);

        // Transparent arrow dock (visual area) with the clickable area trimmed by hitInset on the
        // edge that faces the outer screen edge / the middle band. Row 2's up-arrow top edge and
        // row 1's down-arrow bottom edge are the ones next to Back.
        lv_obj_t *upDock = plain(card, 0, 0, innerW, arrowH, M_SURF, M_SURF, 0, 0);
        lv_obj_remove_flag(upDock, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_opa(upDock, LV_OPA_TRANSP, 0);
        p.up = plain(upDock, 0, hitInset, innerW, arrowH - hitInset, M_SURF, M_SURF, 0, 0);
        lv_obj_set_style_bg_opa(p.up, LV_OPA_TRANSP, 0);
        lv_obj_add_flag(p.up, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(p.up, pillCb, LV_EVENT_PRESSED, (void *)(uintptr_t)(i * 2 + 0));
        lv_obj_add_event_cb(p.up, pillCb, LV_EVENT_RELEASED, (void *)(uintptr_t)(i * 2 + 0));
        lv_obj_add_event_cb(p.up, pillCb, LV_EVENT_PRESS_LOST, (void *)(uintptr_t)(i * 2 + 0));
        p.upLbl = lv_label_create(p.up);
        lv_obj_set_style_text_font(p.upLbl, &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(p.upLbl, lv_color_hex(M_TEXT), 0);
        lv_label_set_text(p.upLbl, LV_SYMBOL_UP);
        lv_obj_center(p.upLbl);

        lv_obj_t *dnDock = plain(card, 0, innerH - arrowH, innerW, arrowH, M_SURF, M_SURF, 0, 0);
        lv_obj_remove_flag(dnDock, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_opa(dnDock, LV_OPA_TRANSP, 0);
        p.dn = plain(dnDock, 0, 0, innerW, arrowH - hitInset, M_SURF, M_SURF, 0, 0);
        lv_obj_set_style_bg_opa(p.dn, LV_OPA_TRANSP, 0);
        lv_obj_add_flag(p.dn, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(p.dn, pillCb, LV_EVENT_PRESSED, (void *)(uintptr_t)(i * 2 + 1));
        lv_obj_add_event_cb(p.dn, pillCb, LV_EVENT_RELEASED, (void *)(uintptr_t)(i * 2 + 1));
        lv_obj_add_event_cb(p.dn, pillCb, LV_EVENT_PRESS_LOST, (void *)(uintptr_t)(i * 2 + 1));
        p.dnLbl = lv_label_create(p.dn);
        lv_obj_set_style_text_font(p.dnLbl, &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(p.dnLbl, lv_color_hex(M_TEXT), 0);
        lv_label_set_text(p.dnLbl, LV_SYMBOL_DOWN);
        lv_obj_center(p.dnLbl);

        // Centre band with the two-line name and live value; taps fall through to the arrows.
        lv_obj_t *band = plain(card, 0, bandY, innerW, bandH, M_BAND, M_HAIR, 1, 0);
        lv_obj_remove_flag(band, LV_OBJ_FLAG_CLICKABLE);
        p.nm = lv_label_create(band);
        lv_obj_set_style_text_font(p.nm, &font_mont_20, 0);
        lv_obj_set_style_text_color(p.nm, lv_color_hex(M_DIM), 0);
        lv_label_set_text(p.nm, (!land_ && kPills[i].wheelCount == 2) ? (i < 3 ? "Front" : "Rear") : kPills[i].name);
        lv_obj_align(p.nm, LV_ALIGN_TOP_MID, 0, land_ ? 0 : 6);
        p.val = lv_label_create(band);
        lv_obj_set_style_text_font(p.val, &font_mont_20, 0);
        lv_obj_set_style_text_color(p.val, lv_color_hex(M_TEXT), 0);
        lv_label_set_text(p.val, "0");
        lv_obj_align(p.val, LV_ALIGN_BOTTOM_MID, 0, land_ ? 0 : -6);
    }
}

void ScrManual::loop()
{
    if (freshVehicleMoving())
    {
        leave(); // the car left Park / started moving: close valves and exit Manual
        return;
    }
    // Live values in the active unit (% in height-sensor mode, psi otherwise).
    const bool hs = (*util_configValues._configFlagsBits() & (1 << ConfigFlagsBit::CONFIG_HEIGHT_SENSOR_MODE)) != 0;
    for (int i = 0; i < 6; i++)
    {
        const PillDef &d = kPills[i];
        int v = 0;
        for (int k = 0; k < d.wheelCount; k++)
            v += currentPressures[d.wheel[k]];
        v /= d.wheelCount;
        if (v != pills[i].lastVal || hs != lastHs_)
        {
            pills[i].lastVal = v;
            lv_label_set_text_fmt(pills[i].val, "%d%s", v, hs ? "%" : "psi");
        }
    }
    lastHs_ = hs;
    Scr::loop();
}

void ScrManual::cleanup()
{
    closeValves(); // never leave a manual valve open when this screen goes away
    Scr::cleanup();
    for (int i = 0; i < 6; i++)
        pills[i] = Pill();
}

#endif /* !SCREEN_MODE_CIRCLE */
