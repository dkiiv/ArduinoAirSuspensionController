#pragma once

// One e-brake wire sample step. The wire is active-low: `low` is true when it reads LOW
// (brake engaged). Engage only after `sampleSize` consecutive LOW samples; any HIGH resets
// the count, so the first HIGH releases immediately.
struct EbrakeDebounceState
{
    int counter;
    bool on;
};

static inline EbrakeDebounceState ebrakeDebounceStep(int counter, bool low, int sampleSize)
{
    int next = low ? (counter < sampleSize ? counter + 1 : sampleSize) : 0;
    return {next, next >= sampleSize};
}
