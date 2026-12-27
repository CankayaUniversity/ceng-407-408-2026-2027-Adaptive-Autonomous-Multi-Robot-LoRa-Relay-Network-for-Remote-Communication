#pragma once
#include "Arduino.h"
inline std::map<std::string, std::string> fake_flash;
struct Preferences {
    bool begin(const char *, bool) { return true; }
    size_t putBytes(const char *k, const void *p, size_t n) { fake_flash[k].assign((const char *)p, n); return n; }
    size_t getBytes(const char *k, void *p, size_t n) {
        auto i = fake_flash.find(k);
        if (i == fake_flash.end() || i->second.size() > n) return 0;
        memcpy(p, i->second.data(), i->second.size()); return i->second.size();
    }
    size_t putUChar(const char *k, uint8_t v) { return putBytes(k, &v, 1); }
    uint8_t getUChar(const char *k, uint8_t d) { getBytes(k, &d, 1); return d; }
    size_t putUShort(const char *k, uint16_t v) { return putBytes(k, &v, 2); }
    uint16_t getUShort(const char *k, uint16_t d) { getBytes(k, &d, 2); return d; }
    size_t putString(const char *k, const String &v) { return putBytes(k, v.data(), v.size()); }
    String getString(const char *k, const char *d) { auto i = fake_flash.find(k); return i == fake_flash.end() ? String(d) : String(i->second); }
    bool remove(const char *k) { return fake_flash.erase(k) > 0; }
};
