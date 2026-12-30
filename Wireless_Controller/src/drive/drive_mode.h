// Rules for the touchscreen's one extra button: what it shows for the car's gear and speed, and
// how taps and holds on it behave. Pure C++ (no Arduino, LVGL or BLE); call from the UI task only.
// The car owns the stance: this shows what the car reports and asks for changes.
// Wrong or stale input must always mean fewer buttons, never more.
#pragma once

#include <cstdint>

namespace drive
{

// Park: P at rest -> Air out. Stopped: Drive at a standstill -> Cheetah stance.
// Moving: Drive above 0 to 45 mph -> Axle lift. Highway: Drive over 45 -> nothing.
// Other: Reverse or Neutral -> nothing. Offline / NoData: nothing, plus a message.
enum class Mode : uint8_t { Offline, NoData, Park, Stopped, Moving, Highway, Other };
enum class Stance : uint8_t { None, AirOut, Cheetah, AxleLift };

struct Config
{
    float stopMph = 0.5f;          // P at or above this is contradictory (NoData)
    float zeroMph = 0.2f;          // at or below: the car is at a standstill
    float rollMph = 0.5f;          // Stopped ends at or above this; Axle lift starts
    float highwayEnterMph = 45.0f; // above: Highway (nothing)
    float highwayLeaveMph = 42.0f; // at or below: back to Moving (Axle lift)
    float maxMph = 250.0f;         // above: not believable
    uint32_t holdMs = 1500;        // hold needed to turn AirOut on
    uint32_t swapLockMs = 400;     // presses ignored after the button changes
    uint32_t requestLockMs = 2000; // presses ignored after a request, unless the car answers first
};

struct Inputs
{
    uint32_t nowMs = 0;
    bool linked = false; // BLE connected
    bool fresh = false;  // speed and gear data is recent
    bool speedValid = false;
    float speedMph = 0.0f;
    bool gearValid = false;
    uint8_t gear = 0;                // 1=P 2=R 3=N 4=D
    Stance carStance = Stance::None; // as reported by the car
};

struct Slot
{
    Stance stance = Stance::None; // None: no button
    bool engaged = false;         // the car has it on, so the button turns it off
};

struct Request
{
    Stance stance = Stance::None;
    bool on = false;
};

class DriveMode
{
public:
    explicit DriveMode(const Config &cfg = Config()) : cfg_(cfg) {}

    // Order in each UI loop: touch events, tick(), takeRequest(). Then a lifted finger is known
    // before a hold can complete, and a request whose button has just gone is dropped.
    void tick(const Inputs &in);
    void press(uint32_t nowMs);
    void release(uint32_t nowMs, bool inside);
    void cancelPress(); // also when the finger slides off the button

    Mode mode() const { return mode_; }
    Slot slot() const { return slot_; }
    float holdProgress() const { return progress_; } // 0..1, as of the last tick
    bool takeRequest(Request &out);                  // true once for each fired press

private:
    Mode modeFor(const Inputs &in) const;
    bool needsHold() const { return slot_.stance == Stance::AirOut && !slot_.engaged; }
    void fire(uint32_t nowMs);

    Config cfg_;
    Mode mode_ = Mode::Offline;
    Slot slot_;
    Request request_;      // the last one fired
    bool unread_ = false;  // request_ not taken yet
    bool waiting_ = false; // for the car to answer request_
    bool swapLock_ = false;
    bool pressed_ = false;
    float progress_ = 0.0f;
    uint32_t sentAt_ = 0, swappedAt_ = 0, pressedAt_ = 0;
};

} // namespace drive
