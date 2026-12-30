#pragma once

// Minimal DBC reader for the signals named in profile.cfg. Pure C (host-testable, stdio only).
//
// Reads the subset of the DBC format the bridge needs:
//   BO_ <id> <Name>: <dlc> <transmitter>
//   SG_ <Signal> : <start>|<len>@<order><sign> (<scale>,<offset>) [<min>|<max>] "<unit>" ...
//   VAL_ <id> <Signal> <raw> "<text>" ... ;      (used for SNA raw values and the gear table)
// Multiplexed signals (SG_ ... mN : / M :) are skipped.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signal_decode.h"

#define DBC_NAME_MAX 64
#define DBC_VAL_MAX 32
#define DBC_VAL_TEXT_MAX 24

typedef struct
{
    char name[DBC_NAME_MAX];
    uint32_t msg_id;
    uint8_t dlc;
    uint8_t start_bit;
    uint8_t bit_len;
    uint8_t big_endian; // @0 = Motorola -> 1
    uint8_t is_signed;  // '-' -> 1
    double scale;
    double offset;
    double dbc_min;
    double dbc_max;
    uint64_t sna_raw; // raw value whose VAL_ text contains "SNA"; SIGNAL_NO_SNA if none
    bool found;

    // VAL_ value table (raw + text) for this signal, e.g. the gear P/R/N/D table
    uint8_t val_count;
    uint64_t val_raw[DBC_VAL_MAX];
    char val_text[DBC_VAL_MAX][DBC_VAL_TEXT_MAX];
} dbc_signal_t;

// Look up `n` signal names in the DBC file at `path`. For each i, out[i] is filled (out[i].found set
// when the signal was found). Returns the number of signals found. Returns -1 if the file cannot be
// opened (err contains a message).
int dbc_lookup_signals(const char *path, const char *const *names, int n, dbc_signal_t *out, char *err,
                       size_t errlen);
