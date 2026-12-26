#include "drive_mode.h"

#include <cmath>

namespace drive
{
namespace
{

constexpr uint8_t kGearP = 1, kGearR = 2, kGearN = 3, kGearD = 4;

// Age of a stamp, safe across the millis() wrap. An event stamped just after the tick read its
// clock is 0 old, not 49 days (which would fire a hold, or end a lock-out, at once).
uint32_t since(uint32_t nowMs, uint32_t stampMs)
{
    const uint32_t age = nowMs - stampMs;
    return age > 0x7FFFFFFFu ? 0 : age;
}

} // namespace

Mode DriveMode::modeFor(const Inputs &in) const
{
    if (!in.linked)
        return Mode::Offline;
    const float v = in.speedMph;
    if (!in.fresh || !in.speedValid || !in.gearValid || in.gear < kGearP || in.gear > kGearD ||
        !std::isfinite(v) || v < 0.0f || v > cfg_.maxMph)
        return Mode::NoData;
    if (in.gear == kGearP)
        return v < cfg_.stopMph ? Mode::Park : Mode::NoData;
    // Reverse and Neutral: no extra button at any speed.
    if (in.gear == kGearR || in.gear == kGearN)
        return Mode::Other;

    // Drive. Hysteresis only holds on to the current mode, so nothing is remembered across a gap.
    if (v > cfg_.highwayEnterMph || (mode_ == Mode::Highway && v > cfg_.highwayLeaveMph))
        return Mode::Highway;
    // Axle lift runs from the first real roll up to the highway line. At a standstill in Drive the
    // slot is Cheetah stance. Around zero, hold the mode the car was already in so a noisy speed
    // reading cannot flicker between the two.
    if (v <= cfg_.zeroMph || (mode_ != Mode::Moving && v < cfg_.rollMph))
        return Mode::Stopped;
    return Mode::Moving;
}

void DriveMode::tick(const Inputs &in)
{
    mode_ = modeFor(in);
    const bool stanceKnown = in.carStance <= Stance::AxleLift;

    // Lock-outs only end here, so a press with an odd timestamp cannot slip past one.
    const Stance sentFrom = request_.on ? Stance::None : request_.stance;
    const bool answered = in.linked && stanceKnown && in.carStance != sentFrom;
    // An untaken request expires with its lock-out, so it can never be sent late.
    if (waiting_ && (answered || since(in.nowMs, sentAt_) >= cfg_.requestLockMs))
        waiting_ = unread_ = false;
    if (swapLock_ && since(in.nowMs, swappedAt_) >= cfg_.swapLockMs)
        swapLock_ = false;

    Slot next;
    if (mode_ != Mode::Offline && stanceKnown)
    {
        if (in.carStance != Stance::None)
            next = {in.carStance, true};
        else if (mode_ == Mode::Park)
            next.stance = Stance::AirOut;
        else if (mode_ == Mode::Stopped)
            next.stance = Stance::Cheetah;
        else if (mode_ == Mode::Moving)
            next.stance = Stance::AxleLift;
    }
    if (next.stance != slot_.stance || next.engaged != slot_.engaged)
    {
        slot_ = next;
        cancelPress();
        unread_ = false; // never hand over a request from a button that is gone
        swapLock_ = true;
        swappedAt_ = in.nowMs;
    }

    if (pressed_ && needsHold())
    {
        const uint32_t held = since(in.nowMs, pressedAt_);
        if (held >= cfg_.holdMs)
            fire(in.nowMs);
        else
            progress_ = static_cast<float>(held) / static_cast<float>(cfg_.holdMs);
    }
}

void DriveMode::press(uint32_t nowMs)
{
    if (slot_.stance == Stance::None || swapLock_ || waiting_)
        return;
    pressed_ = true;
    pressedAt_ = nowMs;
    progress_ = 0.0f;
}

void DriveMode::release(uint32_t nowMs, bool inside)
{
    if (pressed_ && inside && !needsHold())
        fire(nowMs);
    cancelPress();
}

void DriveMode::cancelPress()
{
    pressed_ = false;
    progress_ = 0.0f;
}

void DriveMode::fire(uint32_t nowMs)
{
    request_ = {slot_.stance, !slot_.engaged};
    unread_ = waiting_ = true;
    sentAt_ = nowMs;
    cancelPress();
}

bool DriveMode::takeRequest(Request &out)
{
    if (!unread_)
        return false;
    out = request_;
    unread_ = false;
    return true;
}

} // namespace drive
