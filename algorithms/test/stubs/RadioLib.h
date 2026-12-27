/* Signatures as in RadioLib 7.1.2. */
#pragma once
#include "Arduino.h"
#define RADIOLIB_ERR_NONE 0
#define RADIOLIB_ERR_UNKNOWN -1
#define RADIOLIB_CHANNEL_FREE -15
#define RADIOLIB_LORA_DETECTED -702
#define RADIOLIB_SX126X_IRQ_HEADER_VALID 0x10
struct Module { Module(uint32_t, uint32_t, uint32_t, uint32_t) {} };
inline void (*fake_isr)();
inline std::string fake_rx, fake_tx; /* frame waiting to be read, frame being sent */
inline std::deque<std::string> fake_sent;
inline bool fake_listening, fake_channel_busy, fake_header;
struct SX1262 {
    SX1262(Module *) {}
    int16_t begin(float, float, uint8_t, uint8_t, uint8_t, int8_t, uint16_t, float = 1.6f, bool = false) { return 0; }
    int16_t setCurrentLimit(float) { return 0; }
    void setRfSwitchPins(uint32_t, uint32_t) {}
    void setDio1Action(void (*f)()) { fake_isr = f; }
    int16_t startReceive() { fake_listening = true; fake_header = false; return 0; }
    uint32_t getIrqFlags() { return fake_header ? RADIOLIB_SX126X_IRQ_HEADER_VALID : 0; }
    int16_t scanChannel() { fake_listening = false; fake_isr(); return fake_channel_busy ? RADIOLIB_LORA_DETECTED : RADIOLIB_CHANNEL_FREE; }
    int16_t startTransmit(const uint8_t *p, size_t n, uint8_t = 0) { fake_listening = false; fake_tx.assign((const char *)p, n); fake_sent.push_back(fake_tx); return 0; }
    int16_t finishTransmit() { fake_tx.clear(); return 0; }
    size_t getPacketLength(bool = true) { return fake_rx.size(); }
    int16_t readData(uint8_t *p, size_t n) { memcpy(p, fake_rx.data(), n); fake_rx.clear(); return 0; }
    float getRSSI() { return -105; }
    float getSNR() { return 2; }
};
