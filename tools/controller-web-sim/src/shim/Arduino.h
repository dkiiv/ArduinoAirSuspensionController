// Web-sim shim for Arduino.h: only what the drive/manual screens touch.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <string>
#include <functional>

typedef uint8_t byte;
using String = std::string;

// Fake clock, advanced by sim_tick() in harness.cpp.
unsigned long millis();
void delay(unsigned long ms);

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
