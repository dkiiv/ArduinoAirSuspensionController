#include "tesla_model3_profile.h"

// Bit positions and scaling straight from the DBCs (DBC @1 = Intel little-endian -> big_endian = 0).
//  - DI_speed           (599 / 0x257) on VehicleCAN (bus 0): DI_vehicleSpeed 43|13@1+ (0.08,-40) [kph],
//                       VAL_ 599 DI_vehicleSpeed 8191 "SNA".
//  - DI_systemStatus    (280 / 0x118) on VehicleCAN (bus 0): DI_gear 21|3@1+ (1,0),
//                       VAL_ 280 DI_gear 1 P, 2 R, 3 N, 4 D, 0 INVALID, 7 SNA.
//  - SCCM_steeringAngleSensor (297 / 0x129) on ChassisCAN (bus 1):
//                       SCCM_steeringAngle 16|14@1+ (0.1,-819.2) [deg], SNA 16383;
//                       SCCM_steeringAngleValidity 30|2@1+ (1 = VALID); SCCM_steeringAngleSensorStatus 14|2@1+ (0 = OK).
const signal_def_t tesla_model3_signals[TSIG_COUNT] = {
    [TSIG_SPEED] = {
        .name = "DI_vehicleSpeed", .bus = 0, .msg_id = 0x257, .start_bit = 43, .bit_len = 13,
        .big_endian = 0, .is_signed = 0, .scale = 0.08, .offset = -40.0,
        .sna_raw = 8191, .min_phys = 0.0, .max_phys = 300.0,
    },
    [TSIG_GEAR] = {
        .name = "DI_gear", .bus = 0, .msg_id = 0x118, .start_bit = 21, .bit_len = 3,
        .big_endian = 0, .is_signed = 0, .scale = 1.0, .offset = 0.0,
        .sna_raw = 7, .min_phys = 1.0, .max_phys = 4.0,
    },
    [TSIG_STEER] = {
        .name = "SCCM_steeringAngle", .bus = 1, .msg_id = 0x129, .start_bit = 16, .bit_len = 14,
        .big_endian = 0, .is_signed = 0, .scale = 0.1, .offset = -819.2,
        .sna_raw = 16383, .min_phys = -820.0, .max_phys = 820.0,
    },
    [TSIG_STEER_VALIDITY] = {
        .name = "SCCM_steeringAngleValidity", .bus = 1, .msg_id = 0x129, .start_bit = 30, .bit_len = 2,
        .big_endian = 0, .is_signed = 0, .scale = 1.0, .offset = 0.0,
        .sna_raw = SIGNAL_NO_SNA, .min_phys = 0.0, .max_phys = 3.0,
    },
    [TSIG_STEER_STATUS] = {
        .name = "SCCM_steeringAngleSensorStatus", .bus = 1, .msg_id = 0x129, .start_bit = 14, .bit_len = 2,
        .big_endian = 0, .is_signed = 0, .scale = 1.0, .offset = 0.0,
        .sna_raw = SIGNAL_NO_SNA, .min_phys = 0.0, .max_phys = 3.0,
    },
};
