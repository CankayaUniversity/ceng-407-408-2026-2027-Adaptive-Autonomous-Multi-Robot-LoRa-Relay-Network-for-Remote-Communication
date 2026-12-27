/* Minimal math.h for the browser build; web/build.mjs supplies the functions. */
#ifndef LRN_WASM_MATH_H
#define LRN_WASM_MATH_H
float sinf(float); float cosf(float); float atan2f(float, float);
float expf(float); float logf(float); float log10f(float); float powf(float, float);
static inline float sqrtf(float x) { return __builtin_sqrtf(x); }
static inline float fabsf(float x) { return __builtin_fabsf(x); }
static inline float floorf(float x) { return __builtin_floorf(x); }
static inline float fminf(float a, float b) { return a < b ? a : b; }
static inline float roundf(float x) { return x < 0 ? -floorf(-x + 0.5f) : floorf(x + 0.5f); }
static inline long lroundf(float x) { return (long)roundf(x); }
#endif
