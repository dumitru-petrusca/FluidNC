// Tests for the Q19.12 fixed-point Float used by the MPG step ISR
#include "gtest/gtest.h"
#include "Machine/Float.h"

namespace {

    constexpr double EPS = 0.001;

    // Floating point must not reach Float implicitly (ISR safety); integers may
    static_assert(!std::is_constructible_v<Float, double>, "Float(double) must not compile");
    static_assert(!std::is_constructible_v<Float, float>, "Float(float) must not compile");
    static_assert(!std::is_convertible_v<double, Float>, "double must not convert to Float");
    static_assert(std::is_convertible_v<int, Float>, "int converts to Float");
    static_assert(std::is_convertible_v<int16_t, Float>, "int16_t converts to Float");

    TEST(Float, IntegerConstructor) {
        Float a = 3;
        EXPECT_EQ(a.v, 3 * 4096);
        Float b = int16_t(-2);
        EXPECT_EQ(b.toInt(), -2);
        a = 0;
        EXPECT_EQ(a.v, 0);
        EXPECT_EQ(Float::fromDouble(0.25).v, 1024);
    }

    TEST(Float, ConstructorsAndConversions) {
        Float f0;
        EXPECT_NEAR(f0.toDouble(), 0.0, EPS);
        EXPECT_EQ(f0.v, 0);

        Float f1 = Float::fromDouble(1.0);
        EXPECT_NEAR(f1.toDouble(), 1.0, EPS);
        EXPECT_EQ(f1.v, 4096);  // 1 * 4096

        EXPECT_NEAR(Float::fromDouble(1.5).toDouble(), 1.5, EPS);
        EXPECT_NEAR(Float::fromDouble(-2.5).toDouble(), -2.5, EPS);
        EXPECT_NEAR(Float::wrap(8192).toDouble(), 2.0, EPS);

        EXPECT_EQ(f1.toInt(), 1);
        EXPECT_EQ(Float::fromDouble(1.5).toInt(), 1);   // floor
        EXPECT_EQ(Float::fromDouble(1.99).toInt(), 1);
        EXPECT_EQ(Float::fromDouble(-1.5).toInt(), -2);  // arithmetic shift floors negatives
        EXPECT_EQ(Float::fromDouble(-0.5).toInt(), -1);
    }

    TEST(Float, UnaryOperators) {
        EXPECT_NEAR((-Float::fromDouble(1.5)).toDouble(), -1.5, EPS);
        EXPECT_NEAR(Float::fromDouble(-2.0).abs().toDouble(), 2.0, EPS);
        EXPECT_NEAR(Float::fromDouble(3.0).abs().toDouble(), 3.0, EPS);
    }

    TEST(Float, FloatFloatArithmetic) {
        Float f2 = Float::fromDouble(2.0), f3 = Float::fromDouble(3.0), f4 = Float::fromDouble(4.0), f0_5 = Float::fromDouble(0.5);

        EXPECT_NEAR((f2 + f3).toDouble(), 5.0, EPS);
        EXPECT_NEAR((f2 + Float::fromDouble(-1.0)).toDouble(), 1.0, EPS);
        EXPECT_NEAR((f4 - f2).toDouble(), 2.0, EPS);
        EXPECT_NEAR((f2 - f4).toDouble(), -2.0, EPS);
        EXPECT_NEAR((f2 * f3).toDouble(), 6.0, EPS);
        EXPECT_NEAR((f2 * f0_5).toDouble(), 1.0, EPS);
        EXPECT_NEAR((Float::fromDouble(-2.0) * f3).toDouble(), -6.0, EPS);
        EXPECT_NEAR((f4 / f2).toDouble(), 2.0, EPS);
        EXPECT_NEAR((f3 / f2).toDouble(), 1.5, EPS);
        EXPECT_NEAR((f4 / f0_5).toDouble(), 8.0, EPS);
    }

    TEST(Float, MixedArithmetic) {
        Float f2 = Float::fromDouble(2.0), f3 = Float::fromDouble(3.0);
        int   i2 = 2, i3 = 3;

        EXPECT_NEAR((f2 * i3).toDouble(), 6.0, EPS);
        EXPECT_NEAR((f3 / i2).toDouble(), 1.5, EPS);
        EXPECT_NEAR((f2 + i3).toDouble(), 5.0, EPS);
        EXPECT_NEAR((f2 - i3).toDouble(), -1.0, EPS);

        EXPECT_NEAR((i3 * f2).toDouble(), 6.0, EPS);
        EXPECT_NEAR((i3 / f2).toDouble(), 1.5, EPS);
        EXPECT_NEAR((i3 + f2).toDouble(), 5.0, EPS);
        EXPECT_NEAR((i3 - f2).toDouble(), 1.0, EPS);
    }

    TEST(Float, Comparisons) {
        Float f1 = Float::fromDouble(1.0), f2 = Float::fromDouble(2.0), f1_dup = Float::fromDouble(1.0);

        EXPECT_TRUE(f1 < f2);
        EXPECT_FALSE(f2 < f1);
        EXPECT_TRUE(f2 > f1);
        EXPECT_TRUE(f1 <= f2);
        EXPECT_TRUE(f1 <= f1_dup);
        EXPECT_TRUE(f1 >= f1_dup);
        EXPECT_TRUE(f1 != f2);
        EXPECT_FALSE(f1 != f1_dup);

        EXPECT_TRUE(f1 < 2);
        EXPECT_TRUE(f1 > 0);
        EXPECT_TRUE(f2 <= 2);
        EXPECT_TRUE(f2 >= 2);
        EXPECT_TRUE(f1 != 2);
        EXPECT_FALSE(f2 != 2);
    }

    TEST(Float, CompoundAssignment) {
        Float f = Float::fromDouble(1.0);
        f += Float::fromDouble(2.0);
        EXPECT_NEAR(f.toDouble(), 3.0, EPS);
        f -= Float::fromDouble(1.0);
        EXPECT_NEAR(f.toDouble(), 2.0, EPS);
        f += 2;
        EXPECT_NEAR(f.toDouble(), 4.0, EPS);
        f -= 1;
        EXPECT_NEAR(f.toDouble(), 3.0, EPS);

        Float f2;
        f2 = 5;  // integer constructor: whole number
        EXPECT_NEAR(f2.toDouble(), 5.0, EPS);
    }

}
