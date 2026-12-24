#pragma once

#include <stdint.h>

#include "psyqo/fixed-point.hh"
#include "psyqo/trigonometry.hh"
#include "psyqo/vector.hh"

namespace engine {

// Shared lookup table for sines and cosines.
inline psyqo::Trig<> trig;

inline psyqo::FixedPoint<> fromRaw(int32_t raw) { return psyqo::FixedPoint<>(raw, psyqo::FixedPoint<>::RAW); }

inline psyqo::FixedPoint<> dot(const psyqo::Vec2& a, const psyqo::Vec2& b) { return a.x * b.x + a.y * b.y; }

// floor(sqrt(x)), no divisions.
inline uint32_t isqrt(uint32_t x) {
    uint32_t result = 0;
    uint32_t bit = 1u << 30;
    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= result + bit) {
            x -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return result;
}

// Length of a vector. Components are scaled down first so the squares fit in 32 bits.
inline psyqo::FixedPoint<> length(const psyqo::Vec2& v) {
    int32_t x = v.x.raw(), y = v.y.raw();
    uint32_t ax = x < 0 ? -x : x;
    uint32_t ay = y < 0 ? -y : y;
    unsigned shift = 0;
    while ((ax | ay) > 0x7fff) {
        ax >>= 1;
        ay >>= 1;
        shift++;
    }
    return fromRaw(int32_t(isqrt(ax * ax + ay * ay) << shift));
}

// Writes the unit vector and the length. Returns false if v is too short to have a direction.
inline bool normalize(const psyqo::Vec2& v, psyqo::Vec2& unit, psyqo::FixedPoint<>& len) {
    len = length(v);
    int32_t l = len.raw();
    if (l < 16) return false;
    int32_t x = v.x.raw(), y = v.y.raw();
    while (l > 0x3ffff) {  // keeps x * 4096 inside 32 bits
        l /= 2;
        x /= 2;
        y /= 2;
    }
    unit.x = fromRaw(x * 4096 / l);
    unit.y = fromRaw(y * 4096 / l);
    return true;
}

}  // namespace engine