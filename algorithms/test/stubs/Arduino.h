/* Just enough fake Arduino/ESP32/RadioLib to run esp32/src/main.cpp on a PC.
 * It checks the logic of the glue code, not the real hardware or libraries. */
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <deque>
#include <map>
#include <string>
#define IRAM_ATTR
#define SERIAL_8N1 0
#define ADC_11db 3
#define constrain(x, a, b) ((x) < (a) ? (a) : (x) > (b) ? (b) : (x))
inline uint32_t fake_ms, fake_duty[4], fake_batt_mv = 2650; /* 8.29 V */
inline bool fake_restart;
inline uint32_t millis() { return fake_ms; }
inline void delay(uint32_t ms) { fake_ms += ms; }
inline uint32_t esp_random() { static uint32_t x = 1; return x = x * 1664525u + 1013904223u; }
inline uint32_t analogReadMilliVolts(uint8_t) { return fake_batt_mv; }
inline void analogSetPinAttenuation(uint8_t, int) {}
inline uint32_t ledcSetup(uint8_t, uint32_t f, uint8_t) { return f; }
inline void ledcAttachPin(uint8_t, uint8_t) {}
inline void ledcWrite(uint8_t ch, uint32_t d) { fake_duty[ch] = d; }
inline void enableLoopWDT() {}
struct String : std::string {
    String(const char *s = "") : std::string(s) {}
    String(const std::string &s) : std::string(s) {}
    void replace(char a, char b) { for (char &c : *this) if (c == a) c = b; }
};
struct FakeSerial {
    std::deque<char> in; std::string out;
    void begin(unsigned long, int = 0, int = 0, int = 0) {}
    int available() { return (int)in.size(); }
    int read() { char c = in.front(); in.pop_front(); return c; }
    void type(const char *s) { for (; *s; s++) in.push_back(*s); in.push_back('\n'); }
    void print(const char *s) { out += s; }
    void println(const char *s = "") { out += s; out += '\n'; }
    void println(const String &s) { println(s.c_str()); }
    size_t write(const uint8_t *p, size_t n) { out.append((const char *)p, n); return n; }
    template <class... A> void printf(const char *f, A... a) { char b[300]; snprintf(b, sizeof b, f, a...); out += b; }
};
inline FakeSerial Serial, Serial2;
struct FakeEsp { void restart() { fake_restart = true; } };
inline FakeEsp ESP;
