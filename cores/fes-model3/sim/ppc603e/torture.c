/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Freestanding integer C torture program for PowerPC 603e (-msoft-float). */
#include <stdint.h>

static uint32_t fnv_step(uint32_t h, uint32_t v) {
    h ^= v;
    h *= 0x01000193u;
    h ^= (h >> 13) | (h << 19);
    return h;
}

static uint32_t xorshift(uint32_t *s) {
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

struct Big {
    uint32_t a, b, c, d, e, f, g, h;
};

static uint32_t mix_struct(struct Big x, struct Big y) {
    uint32_t h = 0x811C9DC5u;
    h = fnv_step(h, x.a + y.h);
    h = fnv_step(h, x.b ^ y.g);
    h = fnv_step(h, x.c - y.f);
    h = fnv_step(h, x.d * y.e);
    h = fnv_step(h, x.e + y.d);
    h = fnv_step(h, x.f ^ y.c);
    h = fnv_step(h, x.g - y.b);
    h = fnv_step(h, x.h * y.a);
    return h;
}

static void isort(int32_t *arr, int n) {
    for (int i = 1; i < n; i++) {
        int32_t k = arr[i];
        int j = i - 1;
        while (j >= 0 && arr[j] > k) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = k;
    }
}

static uint32_t crc32_bytes(const uint8_t *buf, int len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (int i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            uint32_t m = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & m);
        }
    }
    return ~crc;
}

static uint32_t bswap32_inline(uint32_t v) {
    uint32_t r;
    __asm__ volatile("stwbrx %1, 0, %2; lwz %0, 0(%2)" : "=r"(r) : "r"(v), "b"((volatile uint32_t *)0x00008300));
    return r;
}

static uint16_t bswap16_inline(uint16_t v) {
    uint32_t r;
    __asm__ volatile("sthbrx %1, 0, %2; lhz %0, 0(%2)" : "=r"(r) : "r"(v), "b"((volatile uint32_t *)0x00008308));
    return (uint16_t)r;
}

static uint32_t dispatch(int k, uint32_t x, uint32_t y) {
    switch (k & 7) {
        case 0: return x + y;
        case 1: return x - y;
        case 2: return x * y;
        case 3: return (y == 0) ? x : (uint32_t)((int32_t)x / (int32_t)y);
        case 4: return (y == 0) ? ~x : (x / y);
        case 5: return (x << (y & 31)) | (x >> ((32 - (y & 31)) & 31));
        case 6: return (uint32_t)__builtin_clz(x | 1u) ^ y;
        default: return ((int32_t)x >> (y & 31)) ^ (int32_t)(int8_t)y;
    }
}

uint32_t torture_main(void) {
    uint32_t s = 0xC0DEC0DEu;
    uint32_t h = 0x811C9DC5u;

    /* 1. 32-bit and 64-bit arithmetic */
    int64_t acc = 0x0123456789ABCDEFLL;
    for (int i = 0; i < 64; i++) {
        uint32_t a = xorshift(&s);
        uint32_t b = xorshift(&s);
        int64_t p = (int64_t)(int32_t)a * (int64_t)(int32_t)b;
        acc ^= p;
        acc += (int64_t)((uint64_t)a * (uint64_t)b);
        h = fnv_step(h, dispatch(i, a, b));
    }
    h = fnv_step(h, (uint32_t)acc);
    h = fnv_step(h, (uint32_t)((uint64_t)acc >> 32));

    /* 2. Signed sorting */
    int32_t arr[48];
    for (int i = 0; i < 48; i++) arr[i] = (int32_t)xorshift(&s);
    isort(arr, 48);
    for (int i = 0; i < 48; i++) h = fnv_step(h, (uint32_t)arr[i]);

    /* 3. Struct copy & mixing (exercises lmw/stmw) */
    struct Big b1 = {1, 2, 3, 4, 5, 6, 7, 8};
    struct Big b2 = {9, 10, 11, 12, 13, 14, 15, 16};
    for (int i = 0; i < 16; i++) {
        b1.a = xorshift(&s); b1.d = xorshift(&s); b2.c = xorshift(&s); b2.h = xorshift(&s);
        h = fnv_step(h, mix_struct(b1, b2));
        struct Big t = b1; b1 = b2; b2 = t;
    }

    /* 4. Unaligned byte/half/word accesses & CRC32 */
    uint8_t buf[100];
    for (int i = 0; i < 100; i++) buf[i] = (uint8_t)xorshift(&s);
    h = fnv_step(h, crc32_bytes(buf, 100));
    h = fnv_step(h, crc32_bytes(buf + 3, 91));
    h = fnv_step(h, bswap32_inline(h));
    h = fnv_step(h, (uint32_t)bswap16_inline((uint16_t)h));

    /* 5. Misaligned loads/stores explicitly */
    volatile uint8_t *p = buf;
    for (int off = 1; off < 12; off++) {
        uint32_t w = *(volatile const uint32_t *)(p + off);
        *(volatile uint32_t *)(p + off + 32) = w ^ 0x5A5A5A5Au;
        uint16_t hw = *(volatile const uint16_t *)(p + off + 1);
        *(volatile uint16_t *)(p + off + 64) = (uint16_t)(hw + 7u);
    }
    h = fnv_step(h, crc32_bytes(buf, 100));

    return h ? h : 1u;
}
