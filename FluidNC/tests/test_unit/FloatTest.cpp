// Tests for the Q19.12 fixed-point Float used by the MPG step ISR
#include "gtest/gtest.h"
#include "Machine/Float.h"

namespace {

    constexpr double EPS = 0.001;

    TEST(Float, ConstructorsAndConversions) {
        Float f0;
        EXPECT_NEAR(f0.toFloat(), 0.0, EPS);
        EXPECT_EQ(f0.v, 0);

        Float f1(1.0);
        EXPECT_NEAR(f1.toFloat(), 1.0, EPS);
        EXPECT_EQ(f1.v, 4096);  // 1 * 4096

        EXPECT_NEAR(Float(1.5).toFloat(), 1.5, EPS);
        EXPECT_NEAR(Float(-2.5).toFloat(), -2.5, EPS);
        EXPECT_NEAR(Float::wrap(8192).toFloat(), 2.0, EPS);

        EXPECT_EQ(f1.toInt(), 1);
        EXPECT_EQ(Float(1.5).toInt(), 1);   // floor
        EXPECT_EQ(Float(1.99).toInt(), 1);
        EXPECT_EQ(Float(-1.5).toInt(), -2);  // arithmetic shift floors negatives
        EXPECT_EQ(Float(-0.5).toInt(), -1);
    }

    TEST(Float, UnaryOperators) {
        EXPECT_NEAR((-Float(1.5)).toFloat(), -1.5, EPS);
        EXPECT_NEAR(Float(-2.0).abs().toFloat(), 2.0, EPS);
        EXPECT_NEAR(Float(3.0).abs().toFloat(), 3.0, EPS);
    }

    TEST(Float, FloatFloatArithmetic) {
        Float f2(2.0), f3(3.0), f4(4.0), f0_5(0.5);

        EXPECT_NEAR((f2 + f3).toFloat(), 5.0, EPS);
        EXPECT_NEAR((f2 + Float(-1.0)).toFloat(), 1.0, EPS);
        EXPECT_NEAR((f4 - f2).toFloat(), 2.0, EPS);
        EXPECT_NEAR((f2 - f4).toFloat(), -2.0, EPS);
        EXPECT_NEAR((f2 * f3).toFloat(), 6.0, EPS);
        EXPECT_NEAR((f2 * f0_5).toFloat(), 1.0, EPS);
        EXPECT_NEAR((Float(-2.0) * f3).toFloat(), -6.0, EPS);
        EXPECT_NEAR((f4 / f2).toFloat(), 2.0, EPS);
        EXPECT_NEAR((f3 / f2).toFloat(), 1.5, EPS);
        EXPECT_NEAR((f4 / f0_5).toFloat(), 8.0, EPS);
    }

    TEST(Float, MixedArithmetic) {
        Float f2(2.0), f3(3.0);
        int   i2 = 2, i3 = 3;

        EXPECT_NEAR((f2 * i3).toFloat(), 6.0, EPS);
        EXPECT_NEAR((f3 / i2).toFloat(), 1.5, EPS);
        EXPECT_NEAR((f2 + i3).toFloat(), 5.0, EPS);
        EXPECT_NEAR((f2 - i3).toFloat(), -1.0, EPS);

        EXPECT_NEAR((i3 * f2).toFloat(), 6.0, EPS);
        EXPECT_NEAR((i3 / f2).toFloat(), 1.5, EPS);
        EXPECT_NEAR((i3 + f2).toFloat(), 5.0, EPS);
        EXPECT_NEAR((i3 - f2).toFloat(), 1.0, EPS);
    }

    TEST(Float, Comparisons) {
        Float f1(1.0), f2(2.0), f1_dup(1.0);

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
        Float f(1.0);
        f += Float(2.0);
        EXPECT_NEAR(f.toFloat(), 3.0, EPS);
        f -= Float(1.0);
        EXPECT_NEAR(f.toFloat(), 2.0, EPS);
        f += 2;
        EXPECT_NEAR(f.toFloat(), 4.0, EPS);
        f -= 1;
        EXPECT_NEAR(f.toFloat(), 3.0, EPS);

        Float f2;
        f2 = 5;  // operator=(int32_t) shifts into the integer part
        EXPECT_NEAR(f2.toFloat(), 5.0, EPS);
    }

}
