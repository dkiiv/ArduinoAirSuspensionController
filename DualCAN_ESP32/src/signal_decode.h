#pragma once

// Generic DBC-style signal decoder. Pure C (host-testable, no ESP-IDF / Arduino dependencies).
// Bit numbering follows DBC: bit 0 is the LSB of data byte 0. Intel (@1) start_bit is the LSB of the
// signal; Motorola (@0) start_bit is the MSB of the signal (sawtooth walk across bytes).

#include <stdbool.h>
#include <stdint.h>

#define SIGNAL_NO_SNA UINT64_MAX

typedef struct
{
    const char *name;
    int8_t bus;        // 0, 1, or -1 = accept the message on either bus
    uint32_t msg_id;   // 11-bit standard CAN id
    uint8_t msg_dlc;   // DBC message length; a frame shorter than this invalidates the signal
    uint8_t start_bit; // DBC bit position
    uint8_t bit_len;   // 1..32
    uint8_t big_endian; // 0 = Intel (@1), 1 = Motorola (@0)
    uint8_t is_signed;  // 0 = unsigned, 1 = two's complement
    double scale;
    double offset;
    uint64_t sna_raw;  // raw value that means SNA; SIGNAL_NO_SNA when the DBC has none
    double min_phys;   // physical plausibility window; enabled when min_phys < max_phys
    double max_phys;
} signal_def_t;

// Extract the raw (unscaled) value. Returns false if the signal does not fit in dlc bytes.
bool signal_bit_extract(const uint8_t *data, uint8_t dlc, uint8_t start_bit, uint8_t bit_len, bool big_endian,
                        uint64_t *raw_out);

// Decode one signal. Returns false for dlc too small, SNA raw values, or a value outside [min_phys, max_phys].
// raw_out (optional) receives the raw extracted value before scaling.
bool signal_decode_ex(const signal_def_t *def, const uint8_t *data, uint8_t dlc, double *phys_out,
                      uint64_t *raw_out);
bool signal_decode(const signal_def_t *def, const uint8_t *data, uint8_t dlc, double *phys_out);

// Raw -> engineering units (sign extension, scale, offset).
double signal_raw_to_phys(const signal_def_t *def, uint64_t raw);
