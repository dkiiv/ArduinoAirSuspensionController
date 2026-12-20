#pragma once

// Built-in Tesla Model 3 / Y (Highland, 2025) signal profile.
//
// Source: ESP32-DualCAN dbc/Model3_VEH.dbc (CAN0 / VehicleCAN) and dbc/Model3_CH.dbc (CAN1 /
// ChassisCAN), version 2026.05 in github.com/opencartools/ESP32-DualCAN. If a car's software uses a
// different layout (e.g. older DI_speed: DI_vehicleSpeed 12|12), the table below is the only thing to
// change until the generic DBC upload path exists.

#include "signal_decode.h"

enum
{
    TSIG_SPEED = 0,        // DI_vehicleSpeed, km/h
    TSIG_GEAR,             // DI_gear (raw 1=P 2=R 3=N 4=D)
    TSIG_STEER,            // SCCM_steeringAngle, deg
    TSIG_STEER_VALIDITY,   // SCCM_steeringAngleValidity (1 = VALID)
    TSIG_STEER_STATUS,     // SCCM_steeringAngleSensorStatus (0 = OK)
    TSIG_COUNT
};

extern const signal_def_t tesla_model3_signals[TSIG_COUNT];
