// Copyright (c) 2025 -  Dumitru Petrusca
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#ifndef FLUIDNC_FLOAT_H
#define FLUIDNC_FLOAT_H
#include <algorithm>
#include <cstdint>
#include <type_traits>

// SIGN (1), INTEGER (19), FRACTION (12)
// Range -524288 to +524288
//
// Everything here is integer-only and safe in ISRs, except fromDouble() and
// toDouble(), whose names say they use floating point (no FPU in ESP32 ISRs;
// soft-double helpers live in flash).  Implicit or explicit construction from
// float/double, and mixing floating-point values into Float arithmetic, are
// compile errors, so a floating-point operation can't slip into ISR code.
#define FRACTION_BITS 12
#define MULTIPLIER (1 << FRACTION_BITS)
#define INLINEOP __attribute__((always_inline)) inline
#define i64(x) static_cast<int64_t>((x))
#define i32(x) static_cast<int32_t>((x))

template <typename T>
using EnableIfIntegral = std::enable_if_t<std::is_integral_v<T>, int>;
template <typename T>
using EnableIfFloating = std::enable_if_t<std::is_floating_point_v<T>, int>;

struct Float {
    std::int32_t v;

    constexpr Float() : v(0) {}
    // Integer value, ISR-safe (Float x = 1; x = 0;)
    template <typename T, EnableIfIntegral<T> = 0>
    constexpr Float(const T i) : v(static_cast<int32_t>(i) * MULTIPLIER) {}
    // No floating point: use fromDouble() outside ISRs
    template <typename T, EnableIfFloating<T> = 0>
    Float(T) = delete;
    // Raw Q19.12 bits, ISR-safe
    constexpr Float(const int32_t raw, int) : v(raw) {}

    INLINEOP static Float wrap(const int32_t raw) { return { raw, 0 }; }

    // NOT ISR-safe at run time (fine in tasks and constant expressions)
    static constexpr Float fromDouble(const double d) { return { static_cast<int32_t>(d * MULTIPLIER), 0 }; }

    INLINEOP Float operator-() const { return wrap(-v); }  // unary -

    [[nodiscard]] INLINEOP Float   abs() const { return v < 0 ? wrap(-v) : wrap(v); }
    [[nodiscard]] INLINEOP int32_t toInt() const { return v >> FRACTION_BITS; }  // floor
    // NOT ISR-safe (for logging)
    [[nodiscard]] double toDouble() const { return static_cast<double>(v) / MULTIPLIER; }
};

// Floating-point operands are rejected instead of being silently truncated to int
#define FLOAT_NO_FP_OP(op)                                  \
    template <typename T, EnableIfFloating<T> = 0>          \
    Float operator op(const Float, const T) = delete;       \
    template <typename T, EnableIfFloating<T> = 0>          \
    Float operator op(const T, const Float) = delete;
FLOAT_NO_FP_OP(*)
FLOAT_NO_FP_OP(/)
FLOAT_NO_FP_OP(+)
FLOAT_NO_FP_OP(-)
FLOAT_NO_FP_OP(<)
FLOAT_NO_FP_OP(>)
FLOAT_NO_FP_OP(<=)
FLOAT_NO_FP_OP(>=)
FLOAT_NO_FP_OP(!=)
#undef FLOAT_NO_FP_OP
template <typename T, EnableIfFloating<T> = 0>
Float operator+=(Float&, const T) = delete;
template <typename T, EnableIfFloating<T> = 0>
Float operator-=(Float&, const T) = delete;

// Float - Float operators (* / + - < > <= >= !=)

INLINEOP Float operator*(const Float lhs, const Float rhs) {
    return Float::wrap((i64(lhs.v) * rhs.v) >> FRACTION_BITS);
}
INLINEOP Float operator/(const Float lhs, const Float rhs) {
    return Float::wrap((i64(lhs.v) << FRACTION_BITS) / rhs.v);
}
INLINEOP Float operator+(const Float lhs, const Float rhs) {
    return Float::wrap(i64(lhs.v) + rhs.v);
}
INLINEOP Float operator-(const Float lhs, const Float rhs) {
    return Float::wrap(i64(lhs.v) - rhs.v);
}
INLINEOP bool operator<(const Float lhs, const Float rhs) {
    return lhs.v < rhs.v;
}
INLINEOP bool operator>(const Float lhs, const Float rhs) {
    return lhs.v > rhs.v;
}
INLINEOP bool operator<=(const Float lhs, const Float rhs) {
    return lhs.v <= rhs.v;
}
INLINEOP bool operator>=(const Float lhs, const Float rhs) {
    return lhs.v >= rhs.v;
}
INLINEOP bool operator!=(const Float lhs, const Float rhs) {
    return lhs.v != rhs.v;
}

// Float - int operators

INLINEOP Float operator*(const Float lhs, const int32_t rhs) {
    return Float::wrap(i64(lhs.v) * rhs);
}
INLINEOP Float operator/(const Float lhs, const int32_t rhs) {
    return Float::wrap(i64(lhs.v) / rhs);
}
INLINEOP Float operator+(const Float lhs, const int32_t rhs) {
    return Float::wrap(i64(lhs.v) + (rhs << FRACTION_BITS));
}
INLINEOP Float operator-(const Float lhs, const int32_t rhs) {
    return Float::wrap(i64(lhs.v) - (rhs << FRACTION_BITS));
}
INLINEOP bool operator<(const Float lhs, const int32_t rhs) {
    return i64(lhs.v) < rhs << FRACTION_BITS;
}
INLINEOP bool operator>(const Float lhs, const int32_t rhs) {
    return i64(lhs.v) > rhs << FRACTION_BITS;
}
INLINEOP bool operator<=(const Float lhs, const int32_t rhs) {
    return i64(lhs.v) <= rhs << FRACTION_BITS;
}
INLINEOP bool operator>=(const Float lhs, const int32_t rhs) {
    return i64(lhs.v) >= rhs << FRACTION_BITS;
}
INLINEOP bool operator!=(const Float lhs, const int32_t rhs) {
    return i64(lhs.v) != rhs << FRACTION_BITS;
}

// int - Float operators

INLINEOP Float operator*(const int32_t lhs, const Float rhs) {
    return rhs * lhs;
}
INLINEOP Float operator/(const int32_t lhs, const Float rhs) {
    return Float::wrap(((i64(lhs) << FRACTION_BITS) << FRACTION_BITS) / rhs.v);
}
INLINEOP Float operator+(const int32_t lhs, const Float rhs) {
    return rhs + lhs;
}
INLINEOP Float operator-(const int32_t lhs, const Float rhs) {
    return Float::wrap((lhs << FRACTION_BITS) - rhs.v);
}

// Assignment Operators

INLINEOP Float operator+=(Float& lhs, const Float rhs) {
    lhs.v += rhs.v;
    return lhs;
}
INLINEOP Float operator-=(Float& lhs, const Float rhs) {
    lhs.v -= rhs.v;
    return lhs;
}
INLINEOP Float operator+=(Float& lhs, const int32_t rhs) {
    lhs.v += rhs << FRACTION_BITS;
    return lhs;
}
INLINEOP Float operator-=(Float& lhs, const int32_t rhs) {
    lhs.v -= rhs << FRACTION_BITS;
    return lhs;
}

#endif  //FLUIDNC_FLOAT_H
