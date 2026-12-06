#include <cmath>
#include <limits>

#include "ghost_estimation/filters/first_order_low_pass_filter.hpp"
#include "gtest/gtest.h"

using ghost_estimation::FirstOrderLowPassFilter;

class TestFirstOrderLowPassFilter : public ::testing::Test
{
protected:
  static constexpr float kW0 = 10.0;
  static constexpr float kTs = 0.01;
};

TEST_F(TestFirstOrderLowPassFilter, testInitialStateIsZero) {
  FirstOrderLowPassFilter filter(kW0, kTs);
  EXPECT_FLOAT_EQ(0.0, filter.getCurrentState());
}

TEST_F(TestFirstOrderLowPassFilter, testUpdateReturnsCurrentState) {
  FirstOrderLowPassFilter filter(kW0, kTs);
  for (int i = 0; i < 10; i++) {
    float out = filter.updateFilter(static_cast<float>(i));
    EXPECT_FLOAT_EQ(out, filter.getCurrentState());
  }
}

TEST_F(TestFirstOrderLowPassFilter, testStepResponseMatchesClosedForm) {
  // y[n] = 1 - exp(-w0 * ts * n) for a unit step applied at n = 1
  FirstOrderLowPassFilter filter(kW0, kTs);
  for (int n = 1; n <= 200; n++) {
    float out = filter.updateFilter(1.0);
    EXPECT_NEAR(1.0 - std::exp(-kW0 * kTs * n), out, 1e-5) << "n=" << n;
  }
}

TEST_F(TestFirstOrderLowPassFilter, testStepResponseIsMonotonicWithoutOvershoot) {
  FirstOrderLowPassFilter filter(kW0, kTs);
  float prev = filter.getCurrentState();
  for (int n = 0; n < 500; n++) {
    float out = filter.updateFilter(1.0);
    EXPECT_GE(out, prev);
    EXPECT_LE(out, 1.0);
    prev = out;
  }
}

TEST_F(TestFirstOrderLowPassFilter, testTimeConstant) {
  // After one time constant (1 / w0 seconds), output reaches 1 - 1/e of the step.
  FirstOrderLowPassFilter filter(kW0, kTs);
  const int steps = static_cast<int>(std::round(1.0 / (kW0 * kTs)));
  for (int n = 0; n < steps; n++) {
    filter.updateFilter(1.0);
  }
  EXPECT_NEAR(1.0 - std::exp(-1.0), filter.getCurrentState(), 1e-4);
}

TEST_F(TestFirstOrderLowPassFilter, testSteadyStateUnityGain) {
  for (float input : {-3.5f, 0.0f, 1.0f, 42.0f}) {
    FirstOrderLowPassFilter filter(kW0, kTs);
    for (int n = 0; n < 2000; n++) {
      filter.updateFilter(input);
    }
    EXPECT_NEAR(input, filter.getCurrentState(), 1e-4 * std::max(1.0f, std::fabs(input)));
  }
}

TEST_F(TestFirstOrderLowPassFilter, testLinearity) {
  FirstOrderLowPassFilter a(kW0, kTs);
  FirstOrderLowPassFilter b(kW0, kTs);
  FirstOrderLowPassFilter sum(kW0, kTs);
  for (int n = 0; n < 100; n++) {
    float ua = std::sin(0.1 * n);
    float ub = (n % 7 == 0) ? 2.0 : -1.0;
    float ya = a.updateFilter(ua);
    float yb = b.updateFilter(ub);
    float ys = sum.updateFilter(2.0 * ua + ub);
    EXPECT_NEAR(2.0 * ya + yb, ys, 1e-5);
  }
}

TEST_F(TestFirstOrderLowPassFilter, testHighFrequencyAttenuation) {
  // Alternating +/-1 input (Nyquist) is heavily attenuated by a low cutoff.
  FirstOrderLowPassFilter filter(1.0, kTs);
  float max_abs = 0.0;
  for (int n = 0; n < 1000; n++) {
    float out = filter.updateFilter((n % 2) ? 1.0 : -1.0);
    if (n > 500) {
      max_abs = std::max(max_abs, std::fabs(out));
    }
  }
  EXPECT_LT(max_abs, 0.01);
}

TEST_F(TestFirstOrderLowPassFilter, testHigherCutoffRespondsFaster) {
  FirstOrderLowPassFilter slow(1.0, kTs);
  FirstOrderLowPassFilter fast(50.0, kTs);
  for (int n = 0; n < 10; n++) {
    slow.updateFilter(1.0);
    fast.updateFilter(1.0);
  }
  EXPECT_GT(fast.getCurrentState(), slow.getCurrentState());
}

TEST_F(TestFirstOrderLowPassFilter, testResetByReconstruction) {
  FirstOrderLowPassFilter filter(kW0, kTs);
  for (int n = 0; n < 50; n++) {
    filter.updateFilter(5.0);
  }
  ASSERT_GT(filter.getCurrentState(), 1.0);
  filter = FirstOrderLowPassFilter(kW0, kTs);
  EXPECT_FLOAT_EQ(0.0, filter.getCurrentState());
  EXPECT_NEAR(1.0 - std::exp(-kW0 * kTs), filter.updateFilter(1.0), 1e-6);
}

TEST_F(TestFirstOrderLowPassFilter, testZeroCutoffHoldsState) {
  // w0 = 0 -> exp(0) = 1, filter ignores input entirely.
  FirstOrderLowPassFilter filter(0.0, kTs);
  for (int n = 0; n < 10; n++) {
    EXPECT_FLOAT_EQ(0.0, filter.updateFilter(100.0));
  }
}

TEST_F(TestFirstOrderLowPassFilter, testZeroTimestepHoldsState) {
  FirstOrderLowPassFilter filter(kW0, 0.0);
  for (int n = 0; n < 10; n++) {
    EXPECT_FLOAT_EQ(0.0, filter.updateFilter(100.0));
  }
}

TEST_F(TestFirstOrderLowPassFilter, testVeryHighCutoffPassesThrough) {
  // w0 * ts >> 1 -> exp(-w0 * ts) ~ 0, output tracks input immediately.
  FirstOrderLowPassFilter filter(1e5, kTs);
  EXPECT_NEAR(3.0, filter.updateFilter(3.0), 1e-6);
  EXPECT_NEAR(-7.0, filter.updateFilter(-7.0), 1e-6);
}

TEST_F(TestFirstOrderLowPassFilter, testOutputFiniteForLargeInputs) {
  FirstOrderLowPassFilter filter(kW0, kTs);
  const float big = 1e30;
  for (int n = 0; n < 1000; n++) {
    float out = filter.updateFilter(big);
    ASSERT_TRUE(std::isfinite(out));
  }
  EXPECT_NEAR(1.0, filter.getCurrentState() / big, 1e-4);
}
