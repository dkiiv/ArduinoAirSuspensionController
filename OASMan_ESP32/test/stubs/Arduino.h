#pragma once
// Minimal host stub for testing vehicleSignals.cpp (only what that file needs).
#include <stdint.h>
#include <stddef.h>

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))

unsigned long millis();
