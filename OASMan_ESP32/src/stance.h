#pragma once

// Manifold side of the touchscreen stances (Air out, Cheetah stance, Axle lift).
// The car owns the stance: the screen only asks for it, and the manifold enforces gear/speed limits,
// ends it when the rule says so, and hands the targets to the height-hold controller.

#include <stdint.h>

#include "components/stance_logic.h"

// Which profiles (0-based) the screen's Low, Medium and High keys use. Profile 0 is the manifold's
// internal air-out path and profile 4 is spare, so stances never read or return to 0/4.
static constexpr int STANCE_PRESET_LOW = 1;
static constexpr int STANCE_PRESET_MED = 2;
static constexpr int STANCE_PRESET_HIGH = 3;

void stanceSetup();
uint8_t stanceGet();

// From the touchscreen (BLE task). Returns true when accepted. Refuses when height control is not
// active, when there is no fresh CAN speed/gear evidence, or when the gear/speed does not allow it.
bool stanceRequest(uint8_t stance, bool on);

// Call from task_heightHold before heightHoldLoop's work: ends a stance that is no longer allowed
// (speed reached, gear changed, or CAN evidence lost -> side of caution).
void stanceLoop();

// Targets (height %, or the preset unit in pressure mode) for the active stance, per corner in
// WHEEL_* order. False when no stance is on or the controller is not in height-sensor mode.
bool stanceTargets(float out[4]);

// End an active stance when an explicit preset load takes over (internalAirOut=true is the
// profile-0 shutdown/e-brake command and leaves the stance alone).
void stanceEndForPresetLoad(bool internalAirOut);
