// Small, allocation-free text formatting helpers for the hot path (one call per CAN frame).
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

static inline char *fmt_hex(char *p, uint32_t v, int digits)
{
    static const char k_hex[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; i--) {
        p[i] = k_hex[v & 0xFu];
        v >>= 4;
    }
    return p + digits;
}

static inline char *fmt_udec(char *p, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v != 0u);
    while (n > 0) {
        *p++ = tmp[--n];
    }
    return p;
}

static inline char *fmt_str(char *p, const char *s)
{
    size_t n = strlen(s);
    memcpy(p, s, n);
    return p + n;
}

static inline char *fmt_strn(char *p, const char *s, size_t max)
{
    size_t n = strnlen(s, max);
    memcpy(p, s, n);
    return p + n;
}

// Microsecond timestamp as "seconds.micros" (candump log style), e.g. "12.003456".
static inline char *fmt_time_us(char *p, int64_t us)
{
    p = fmt_udec(p, (uint32_t)(us / 1000000));
    *p++ = '.';
    uint32_t frac = (uint32_t)(us % 1000000);
    for (uint32_t d = 100000u; d != 0u; d /= 10u) {
        *p++ = (char)('0' + (frac / d) % 10u);
    }
    return p;
}

// Microsecond timestamp as "seconds.millis", e.g. "12.003".
static inline char *fmt_time_ms(char *p, int64_t us)
{
    p = fmt_udec(p, (uint32_t)(us / 1000000));
    *p++ = '.';
    uint32_t frac = (uint32_t)((us / 1000) % 1000);
    for (uint32_t d = 100u; d != 0u; d /= 10u) {
        *p++ = (char)('0' + (frac / d) % 10u);
    }
    return p;
}
