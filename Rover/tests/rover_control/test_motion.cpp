#include <gtest/gtest.h>

#include <limits>

#include "motion.hpp"
using namespace rover_control;

TEST(Motion, InitialAndCombinedRampAndReversal) {
  MotionLimiter limiter;
  EXPECT_DOUBLE_EQ(limiter.tick(0).linear, 0);
  MotionCommand prev{};
  for (int i = 1; i <= 100; ++i) {
    const double now = i * 0.05;
    limiter.receive(i <= 30 ? MotionCommand{9, 9} : MotionCommand{-9, -9}, {}, now);
    const auto out = limiter.tick(now);
    EXPECT_LE(std::abs(out.linear - prev.linear), 0.015 + 1e-12);
    EXPECT_LE(std::abs(out.angular - prev.angular), 0.0375 + 1e-12);
    EXPECT_LE(std::abs(out.linear), 0.3);
    EXPECT_LE(std::abs(out.angular), 0.75);
    if (i == 30) EXPECT_DOUBLE_EQ(out.linear, 0.3);
    if (i == 50) EXPECT_NEAR(out.linear, 0, 1e-12);
    prev = out;
  }
  EXPECT_DOUBLE_EQ(prev.linear, -0.3);
  EXPECT_DOUBLE_EQ(prev.angular, -0.75);
}

TEST(Motion, TimeoutRampsAndValidInputRecovers) {
  MotionLimiter limiter;
  limiter.tick(0);
  for (int i = 1; i <= 20; ++i) {
    limiter.receive({0.3, 0.75}, {}, i * .05);
    limiter.tick(i * .05);
  }
  EXPECT_TRUE(limiter.fresh(1.249));
  EXPECT_FALSE(limiter.fresh(1.25));
  EXPECT_NEAR(limiter.tick(1.25).linear, .27, 1e-12);
  for (int i = 26; i <= 50; ++i) limiter.tick(i * .05);
  EXPECT_DOUBLE_EQ(limiter.tick(2.55).linear, 0);
  limiter.receive({-.3, -.75}, {}, 2.6);
  EXPECT_LT(limiter.tick(2.6).linear, 0);
}

TEST(Motion, InvalidInputImmediatelyTargetsZeroAndDoesNotRefresh) {
  MotionLimiter limiter;
  limiter.tick(0);
  limiter.receive({.3, 0}, {}, .05);
  EXPECT_GT(limiter.tick(.05).linear, 0);
  for (double bad :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(limiter.receive({bad, 0}, {}, .06));
    EXPECT_FALSE(limiter.fresh(.06));
  }
  EXPECT_FALSE(limiter.receive({.3, 0}, {1, 0, 0, 0}, .07));
  EXPECT_FALSE(limiter.receive({.3, 0}, {}, .08, false));
  EXPECT_DOUBLE_EQ(limiter.tick(.10).linear, 0);
}

TEST(Motion, AsymmetricBoundsAndConservativeTime) {
  Limits limits;
  limits.linear_acceleration = {-.1, .2};
  MotionLimiter limiter(limits);
  limiter.receive({.3, 0}, {}, 0);
  EXPECT_DOUBLE_EQ(limiter.tick(0).linear, 0);
  EXPECT_DOUBLE_EQ(limiter.tick(0).linear, 0);
  EXPECT_DOUBLE_EQ(limiter.tick(-1).linear, 0);
  limiter.receive({.3, 0}, {}, 10);
  EXPECT_NEAR(limiter.tick(10).linear, .02, 1e-12);
  limiter.receive({-.3, 0}, {}, 10.05);
  EXPECT_NEAR(limiter.tick(10.05).linear, .015, 1e-12);
}

TEST(Motion, InvalidConfiguration) {
  Limits limits;
  limits.linear_velocity.min = 0;
  EXPECT_THROW(MotionLimiter{limits}, std::invalid_argument);
  limits = Limits{};
  limits.publish_rate = 0;
  EXPECT_THROW(MotionLimiter{limits}, std::invalid_argument);
  limits = Limits{};
  limits.controller_timeout = .01;
  EXPECT_THROW(MotionLimiter{limits}, std::invalid_argument);
  limits = Limits{};
  limits.source_timeout = std::numeric_limits<double>::infinity();
  EXPECT_THROW(MotionLimiter{limits}, std::invalid_argument);
}
