#pragma once
#include "Arduino.h"
inline bool fake_bno = true;
inline float fake_compass; /* degrees, clockwise from magnetic north */
struct TwoWire {
    uint8_t reg = 0, pos = 0, sent = 0;
    void begin(int, int) {}
    void setTimeOut(uint16_t) {}
    void beginTransmission(int) { sent = 0; }
    void write(uint8_t v) { if (!sent++) reg = v; }
    uint8_t endTransmission(bool = true) { return fake_bno ? 0 : 2; }
    uint8_t requestFrom(uint8_t, uint8_t n) { pos = 0; return fake_bno ? n : 0; }
    int read() {
        uint16_t h = (uint16_t)(fake_compass * 16);
        int r = reg + pos++;
        return r == 0x00 ? 0xA0 : r == 0x35 ? 0xFF : r == 0x1A ? h & 255 : r == 0x1B ? h >> 8 : 0;
    }
};
inline TwoWire Wire;
