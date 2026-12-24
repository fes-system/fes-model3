// SPDX-License-Identifier: GPL-3.0-or-later
// Freestanding hard-float C torture test for the FES PowerPC 603e FPU.
// Exercises 4x4 matrix/vector transform & lighting math, Newton sqrt (since
// 603e has no fsqrt), polynomial sin/cos in both float and double, and hashes
// every result bit with FNV-1a. Both RTL and Unicorn must produce the same hash.

#include <stdint.h>

static uint32_t fnv = 2166136261u;

static inline void mix32(uint32_t v) {
    fnv ^= v;
    fnv *= 16777619u;
}

static inline void mixf(float x) {
    union { float f; uint32_t u; } v;
    v.f = x;
    mix32(v.u);
}

static inline void mixd(double x) {
    union { double d; uint64_t u; } v;
    v.d = x;
    mix32((uint32_t)(v.u >> 32));
    mix32((uint32_t)v.u);
}

static float my_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
    float g = x * 0.5f + 0.5f;
    for (int i = 0; i < 10; i++)
        g = 0.5f * (g + x / g);
    return g;
}

static double my_sqrtd(double x) {
    if (x <= 0.0) return 0.0;
    double g = x * 0.5 + 0.5;
    for (int i = 0; i < 14; i++)
        g = 0.5 * (g + x / g);
    return g;
}

static float poly_sinf(float x) {
    float x2 = x * x;
    return x * (1.0f - x2 * (0.16666667f - x2 * (0.0083333338f - x2 * 0.0001984127f)));
}

static double poly_cosd(double x) {
    double x2 = x * x;
    return 1.0 - x2 * (0.5 - x2 * (1.0 / 24.0 - x2 * (1.0 / 720.0 - x2 * (1.0 / 40320.0))));
}

static const float m[4][4] = {
    { 0.8660254f, -0.5f, 0.1f,  1.25f },
    { 0.5f,        0.8660254f, -0.2f, -2.5f },
    { -0.1f,       0.2f, 0.9746794f, 3.75f },
    { 0.0f,        0.0f, 0.0f,  1.0f },
};

uint32_t torture_main(void) {
    // 4x4 transform matrix (single precision, T&L style)
    float v[4];
    v[0] = 1.1f; v[1] = -2.3f; v[2] = 3.7f; v[3] = 1.0f;
    for (int iter = 0; iter < 8; iter++) {
        float out[4];
        for (int r = 0; r < 4; r++) {
            float acc = 0.0f;
            for (int c = 0; c < 4; c++)
                acc = acc + m[r][c] * v[c];
            out[r] = acc;
        }
        float invw = 1.0f / (out[3] + 0.125f * (float)iter);
        for (int i = 0; i < 4; i++) {
            v[i] = out[i] * invw;
            mixf(v[i]);
        }
        float len = my_sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
        mixf(len);
        mixf(poly_sinf(0.1f * (float)(iter + 1)));
    }

    // Double-precision checks (Newton sqrt + cos + cast round-trip)
    double d = 2.0;
    for (int i = 1; i <= 12; i++) {
        double s = my_sqrtd(d * (double)i);
        mixd(s);
        mixd(poly_cosd(0.13 * (double)i));
        int32_t iv = (int32_t)(s * 100.0 - 50.5);
        mix32((uint32_t)iv);
    }

    // Mixed single/double + denormal boundary
    float tiny = 1.0e-38f;
    for (int i = 0; i < 6; i++) {
        tiny = tiny * 0.25f;
        mixf(tiny);
    }
    return fnv;
}
