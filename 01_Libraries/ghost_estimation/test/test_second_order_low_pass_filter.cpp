#include <cmath>

#include "ghost_estimation/filters/second_order_low_pass_filter.hpp"
#include "gtest/gtest.h"

using ghost_estimation::SecondOrderLowPassFilter;

namespace
{

// Continuous unit step response of w0^2 / (s^2 + 2 zeta w0 s + w0^2) for 0 <= zeta < 1.
double analyticStepResponse(double w0, double zeta, double t)
{
  const double wd = w0 * std::sqrt(1.0 - zeta * zeta);
  return 1.0 - std::exp(-zeta * w0 * t) / std::sqrt(1.0 - zeta * zeta) *
         std::sin(wd * t + std::acos(zeta));
}

}  // namespace

class TestSecondOrderLowPassFilter : public ::testing::Test
{
};

TEST_F(TestSecondOrderLowPassFilter, testDefaultConfig) {
  SecondOrderLowPassFilter::Config config;
  EXPECT_FLOAT_EQ(100.0, config.cutoff_frequency);
  EXPECT_FLOAT_EQ(0.707, config.damping_ratio);
  EXPECT_FLOAT_EQ(0.01, config.timestep);
}

TEST_F(TestSecondOrderLowPassFilter, testConfigEquality) {
  SecondOrderLowPassFilter::Config a;
  SecondOrderLowPassFilter::Config b;
  EXPECT_TRUE(a == b);
  b.cutoff_frequency = 50.0;
  EXPECT_FALSE(a == b);
  b = a;
  b.damping_ratio = 0.5;
  EXPECT_FALSE(a == b);
  b = a;
  b.timestep = 0.005;
  EXPECT_FALSE(a == b);
}

TEST_F(TestSecondOrderLowPassFilter, testConfigConstructorMatchesParamConstructor) {
  SecondOrderLowPassFilter::Config config;
  config.cutoff_frequency = 12.0;
  config.damping_ratio = 0.4;
  config.timestep = 0.002;
  SecondOrderLowPassFilter from_config(config);
  SecondOrderLowPassFilter from_params(12.0, 0.4, 0.002);
  for (int n = 0; n < 200; n++) {
    float u = std::sin(0.05 * n) + ((n / 20) % 2);
    EXPECT_FLOAT_EQ(from_params.updateFilter(u), from_config.updateFilter(u));
  }
}

TEST_F(TestSecondOrderLowPassFilter, testInitialStateIsZero) {
  SecondOrderLowPassFilter filter(10.0, 0.707, 0.01);
  EXPECT_FLOAT_EQ(0.0, filter.getCurrentState());
}

TEST_F(TestSecondOrderLowPassFilter, testNoDirectFeedthrough) {
  // ZOH discretization of a strictly proper system: first output after a step is zero.
  SecondOrderLowPassFilter filter(10.0, 0.707, 0.01);
  EXPECT_NEAR(0.0, filter.updateFilter(1.0), 1e-6);
  EXPECT_GT(filter.updateFilter(1.0), 0.0);
}

TEST_F(TestSecondOrderLowPassFilter, testStepResponseMatchesSampledContinuous) {
  // The ZOH discretization is exact at sample instants: n-th output == s((n - 1) * ts).
  struct Case { float w0; float zeta; float ts; };
  for (const Case & c : {Case{10.0, 0.707, 0.01}, Case{100.0, 0.707, 0.01}, Case{5.0, 0.2, 0.01},
      Case{2.0, 0.9, 0.005}, Case{10.0, 0.0, 0.01}})
  {
    SecondOrderLowPassFilter filter(c.w0, c.zeta, c.ts);
    for (int n = 1; n <= 300; n++) {
      float out = filter.updateFilter(1.0);
      EXPECT_NEAR(analyticStepResponse(c.w0, c.zeta, (n - 1) * c.ts), out, 2e-3) <<
        "w0=" << c.w0 << " zeta=" << c.zeta << " n=" << n;
    }
  }
}

TEST_F(TestSecondOrderLowPassFilter, testUpdateReturnsCurrentState) {
  SecondOrderLowPassFilter filter(10.0, 0.5, 0.01);
  for (int n = 0; n < 20; n++) {
    float out = filter.updateFilter(static_cast<float>(n));
    EXPECT_FLOAT_EQ(out, filter.getCurrentState());
  }
}

TEST_F(TestSecondOrderLowPassFilter, testSteadyStateUnityGain) {
  for (float input : {-2.0f, 0.0f, 1.0f, 25.0f}) {
    SecondOrderLowPassFilter filter(20.0, 0.707, 0.01);
    for (int n = 0; n < 2000; n++) {
      filter.updateFilter(input);
    }
    EXPECT_NEAR(input, filter.getCurrentState(), 1e-3 * std::max(1.0f, std::fabs(input)));
  }
}

TEST_F(TestSecondOrderLowPassFilter, testOvershootMatchesDampingRatio) {
  // Peak overshoot of an underdamped 2nd order system: exp(-zeta * pi / sqrt(1 - zeta^2)).
  for (float zeta : {0.2f, 0.5f, 0.707f}) {
    SecondOrderLowPassFilter filter(10.0, zeta, 0.001);
    float peak = 0.0;
    for (int n = 0; n < 5000; n++) {
      peak = std::max(peak, filter.updateFilter(1.0));
    }
    const double expected = 1.0 + std::exp(-zeta * M_PI / std::sqrt(1.0 - zeta * zeta));
    EXPECT_NEAR(expected, peak, 2e-3) << "zeta=" << zeta;
  }
}

TEST_F(TestSecondOrderLowPassFilter, testHighFrequencyAttenuation) {
  SecondOrderLowPassFilter filter(2.0, 0.707, 0.01);
  float max_abs = 0.0;
  for (int n = 0; n < 2000; n++) {
    float out = filter.updateFilter((n % 2) ? 1.0 : -1.0);
    if (n > 1000) {
      max_abs = std::max(max_abs, std::fabs(out));
    }
  }
  EXPECT_LT(max_abs, 1e-3);
}

TEST_F(TestSecondOrderLowPassFilter, testUndampedOscillatesWithoutDecay) {
  // zeta = 0: step response oscillates between 0 and 2 forever.
  SecondOrderLowPassFilter filter(10.0, 0.0, 0.001);
  float late_peak = 0.0;
  float late_min = 2.0;
  for (int n = 0; n < 20000; n++) {
    float out = filter.updateFilter(1.0);
    if (n > 15000) {
      late_peak = std::max(late_peak, out);
      late_min = std::min(late_min, out);
    }
  }
  EXPECT_NEAR(2.0, late_peak, 1e-2);
  EXPECT_NEAR(0.0, late_min, 1e-2);
}

TEST_F(TestSecondOrderLowPassFilter, testResetByReconstruction) {
  SecondOrderLowPassFilter filter(10.0, 0.707, 0.01);
  for (int n = 0; n < 50; n++) {
    filter.updateFilter(5.0);
  }
  ASSERT_GT(filter.getCurrentState(), 1.0);
  filter = SecondOrderLowPassFilter(10.0, 0.707, 0.01);
  EXPECT_FLOAT_EQ(0.0, filter.getCurrentState());
  EXPECT_NEAR(0.0, filter.updateFilter(1.0), 1e-6);
}

TEST_F(TestSecondOrderLowPassFilter, testZeroTimestepHoldsState) {
  SecondOrderLowPassFilter filter(10.0, 0.707, 0.0);
  for (int n = 0; n < 10; n++) {
    float out = filter.updateFilter(100.0);
    ASSERT_TRUE(std::isfinite(out)) << "n=" << n;
    EXPECT_NEAR(0.0, out, 1e-3) << "n=" << n;
  }
}

// BUG: w0 == 0 gives wd_ = 0 and computes wd_ / w0_ and w0_ / wd_ (0/0 = NaN) in
// second_order_low_pass_filter.cpp:47,54-56, so every output is NaN.
TEST_F(TestSecondOrderLowPassFilter, DISABLED_testZeroCutoffHoldsState) {
  SecondOrderLowPassFilter filter(0.0, 0.707, 0.01);
  for (int n = 0; n < 10; n++) {
    float out = filter.updateFilter(100.0);
    ASSERT_TRUE(std::isfinite(out)) << "n=" << n;
    EXPECT_FLOAT_EQ(0.0, out);
  }
}

// BUG: header documents zeta in [0.0, 1.0], but zeta == 1 (critical damping) gives
// wd = 0 and the coefficients divide by wd, so every output is NaN.
TEST_F(TestSecondOrderLowPassFilter, DISABLED_testCriticallyDampedIsFinite) {
  SecondOrderLowPassFilter filter(10.0, 1.0, 0.01);
  float prev = 0.0;
  for (int n = 0; n < 500; n++) {
    float out = filter.updateFilter(1.0);
    ASSERT_TRUE(std::isfinite(out)) << "n=" << n;
    EXPECT_GE(out, prev - 1e-6);  // critically damped: no overshoot
    EXPECT_LE(out, 1.0 + 1e-6);
    prev = out;
  }
  EXPECT_NEAR(1.0, prev, 1e-3);
}

// BUG: zeta > 1 (overdamped) computes sqrt(1 - zeta^2) and acos(zeta) in
// second_order_low_pass_filter.cpp:43-44, producing NaN coefficients and outputs.
TEST_F(TestSecondOrderLowPassFilter, DISABLED_testOverdampedIsFinite) {
  SecondOrderLowPassFilter filter(10.0, 1.5, 0.01);
  float prev = 0.0;
  for (int n = 0; n < 500; n++) {
    float out = filter.updateFilter(1.0);
    ASSERT_TRUE(std::isfinite(out)) << "n=" << n;
    EXPECT_GE(out, prev - 1e-6);  // overdamped: no overshoot
    EXPECT_LE(out, 1.0 + 1e-6);
    prev = out;
  }
  EXPECT_NEAR(1.0, prev, 1e-2);
}
