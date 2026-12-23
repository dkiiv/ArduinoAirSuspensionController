#pragma once

#include "heightHoldLogic.h"

// Manifold glue for the height-hold controller (heightHoldLogic is the pure, host-tested core).
//
// Active in height-sensor mode when "maintain pressure" is enabled and safety mode is off. It holds
// the active preset (preset changes apply while parked AND while driving), accepts ground twist
// instead of fighting it, detects loads/leaks, keeps a hard min-ride floor while the vehicle is ON
// and never requests air while the vehicle is OFF.

void heightHoldSetup();
void heightHoldLoop(); // call periodically (task_heightHold, 200 ms)

// height-sensor mode && maintainPressure && !safetyMode
bool heightHoldEnabled();

// loadProfileAirUp() hook: while parked on an accepted ground twist, add the twist offsets to the
// explicit preset goals so changing preset doesn't level the twist away. Returns true if adjusted.
bool heightHoldAdjustPresetGoals(int goals[4]);

// Cancel every automatic goal routine (User goals untouched). keepProtective=true keeps a
// running/pending min-ride air-up fill during CAUTION; keepAirUpOnly=true also keeps automatic
// fills that cannot vent (onlyAirUp). false/false cancels everything automatic (OFF).
void heightHoldCancelAutoGoals(bool keepProtective = false, bool keepAirUpOnly = false,
                               bool keepRiseOnStart = false);
// Cancel height-hold-owned goals (HeightHold + Protective), e.g. when height hold becomes disabled.
void heightHoldCancelHeightHoldGoals();
// Cancel every active/pending goal including User goals (sensor-mode unit change from BLE task).
void heightHoldCancelAllGoals();
// Parked<->driving transition: cancel automatic goals (keeps protective) and, when driving starts,
// cancel active/pending twist-adjusted User preset goals so flat driving targets take over.
void heightHoldOnDriveStateChange(bool nowDriving);
