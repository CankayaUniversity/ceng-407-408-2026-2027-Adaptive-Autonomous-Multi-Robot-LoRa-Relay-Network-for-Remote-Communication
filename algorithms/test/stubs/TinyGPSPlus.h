#pragma once
inline double fake_lat, fake_lon;
inline bool fake_fix;
struct TinyGPSPlus {
    struct { bool isUpdated() { return fake_fix; } bool isValid() { return fake_fix; }
             double lat() { return fake_lat; } double lng() { return fake_lon; } } location;
    struct { double hdop() { return 1; } } hdop;
    struct { uint32_t value() { return 7; } } satellites;
    bool encode(char) { return true; }
};
