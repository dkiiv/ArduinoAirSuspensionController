#pragma once
// Minimal host Arduino stub just enough to compile ESP32_SHARED_LIBS/src/BTOas.cpp for the
// web-controller wire-compatibility test (String, Serial, byte).
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t byte;
#define HEX 16

class String
{
public:
    String() : s_(0) { c_[0] = 0; }
    String(const char *s) : s_(s ? (int)strlen(s) : 0)
    {
        size_t n = (size_t)s_ < sizeof(c_) - 1 ? (size_t)s_ : sizeof(c_) - 1;
        if (s)
            memcpy(c_, s, n);
        c_[n] = 0;
    }
    int length() const { return s_; }
    const char *c_str() const { return c_; }
    String substring(int from, int to) const
    {
        if (from < 0)
            from = 0;
        if (to > s_)
            to = s_;
        if (to <= from)
            return String();
        char tmp[128];
        size_t n = (size_t)(to - from) < sizeof(tmp) - 1 ? (size_t)(to - from) : sizeof(tmp) - 1;
        memcpy(tmp, c_ + from, n);
        tmp[n] = 0;
        return String(tmp);
    }
    bool operator!=(const String &o) const { return strcmp(c_, o.c_) != 0; }
    bool operator==(const String &o) const { return strcmp(c_, o.c_) == 0; }

private:
    char c_[100];
    int s_;
};

class SerialStub
{
public:
    void print(const char *) {}
    void print(int, int = 10) {}
    void println(const char *) {}
};
static SerialStub Serial;
