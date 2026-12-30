#pragma once

// One active-low e-brake wire sample: N consecutive LOW engage, first HIGH releases.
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
