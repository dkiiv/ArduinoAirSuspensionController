// Web-sim shim for Arduino.h: only what the screens and packet classes touch.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <functional>

typedef uint8_t byte;
using String = std::string;

// Fake clock, advanced by sim_tick() in harness.cpp.
unsigned long millis();
void delay(unsigned long ms);

// Minimal Serial/HEX surface for the real ESP32_SHARED_LIBS/src/BTOas.cpp dump() helper.
#define DEC 10
#define HEX 16
struct SimSerial
{
    template <typename T>
    void print(T, int = DEC) {}
    void println(const char *) {}
};
inline SimSerial Serial;

// Arduino String helpers used by the settings/screen code.
inline char *itoa(int value, char *buf, int base) {
    if (base == 16)
        snprintf(buf, 32, "%x", (unsigned)value);
    else
        snprintf(buf, 32, "%d", value);
    return buf;
}

#ifndef HIGH
#define HIGH 1
#endif
#ifndef LOW
#define LOW 0
#endif
#ifndef INPUT
#define INPUT 0
#endif
#ifndef OUTPUT
#define OUTPUT 1
#endif

// ESP-IDF log macros used by the settings screen: no-ops in the browser.
#ifndef log_i
#define log_i(...) ((void)0)
#endif
#ifndef log_e
#define log_e(...) ((void)0)
#endif
#ifndef log_w
#define log_w(...) ((void)0)
#endif
#ifndef log_d
#define log_d(...) ((void)0)
#endif

#ifndef PROGMEM
#define PROGMEM
#endif
#ifndef F
#define F(x) (x)
#endif
