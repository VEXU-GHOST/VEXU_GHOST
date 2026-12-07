#include <cmath>

#include "eigen3/Eigen/Core"
#include "ghost_tank/control/path_generators.hpp"
#include "gtest/gtest.h"

using ghost_tank::motion_planning::Trajectory;
using ghost_tank::motion_planning::generateCubicBezierCurve;
using ghost_tank::motion_planning::generateQuadraticBezierCurve;
using ghost_tank::motion_planning::TRAJECTORY_STRING_ENUM_MAP;
using ghost_tank::motion_planning::trajectory_type_e;

namespace
{

double polylineLength(const Trajectory & path)
{
  double length = 0.0;
  for (int i = 1; i < path.size(); i++) {
    length += std::hypot(path.x[i] - path.x[i - 1], path.y[i] - path.y[i - 1]);
  }
  return length;
}

void expectConsistentSizes(const Trajectory & path, int n)
{
  ASSERT_EQ(path.size(), n);
  EXPECT_EQ(static_cast<int>(path.x.size()), n);
  EXPECT_EQ(static_cast<int>(path.y.size()), n);
  EXPECT_EQ(static_cast<int>(path.theta.size()), n);
  EXPECT_EQ(static_cast<int>(path.omega.size()), n);
  EXPECT_EQ(static_cast<int>(path.remaining_path_length.size()), n);
}

void expectRemainingLengthMonotonic(const Trajectory & path)
{
  for (int i = 1; i < path.size(); i++) {
    EXPECT_GE(path.remaining_path_length[i - 1], path.remaining_path_length[i]) << i;
  }
  EXPECT_DOUBLE_EQ(path.remaining_path_length.back(), 0.0);
  EXPECT_NEAR(path.remaining_path_length.front(), polylineLength(path), 1e-9);
}

}  // namespace

TEST(BezierCurveTest, CubicSizeAndParameterization) {
  const int n = 100;
  auto path = generateCubicBezierCurve({0.0, 0.0}, 0.0, {1.0, 1.0}, M_PI / 2, 0.5, n);
  expectConsistentSizes(path, n);
  for (int i = 0; i < n; i++) {
    EXPECT_DOUBLE_EQ(path.t[i], static_cast<double>(i) / n);
  }
  // t samples [0, 1): the curve end point (t == 1) is never emitted.
  EXPECT_DOUBLE_EQ(path.t.back(), 0.99);
  EXPECT_FALSE(path.backwards);
}

TEST(BezierCurveTest, DefaultNumPoints) {
  EXPECT_EQ(generateCubicBezierCurve({0.0, 0.0}, 0.0, {1.0, 0.0}, 0.0, 0.2).size(), 250);
  EXPECT_EQ(generateQuadraticBezierCurve({0.0, 0.0}, {1.0, 0.0}, 0.0, 0.2).size(), 250);
}

TEST(BezierCurveTest, CubicStartsAtStartPointWithStartHeading) {
  const Eigen::Vector2d start(0.3, -0.2);
  const double start_angle = 0.7;
  auto path = generateCubicBezierCurve(start, start_angle, {2.0, 1.5}, -0.4, 0.6, 250);
  EXPECT_DOUBLE_EQ(path.x[0], start.x());
  EXPECT_DOUBLE_EQ(path.y[0], start.y());
  EXPECT_NEAR(path.theta[0], start_angle, 1e-12);
}

TEST(BezierCurveTest, CubicEndPointExcludedButApproached) {
  const Eigen::Vector2d end(2.0, 1.5);
  const double end_angle = -0.4;
  auto path = generateCubicBezierCurve({0.3, -0.2}, 0.7, end, end_angle, 0.6, 250);
  const double gap = std::hypot(path.x.back() - end.x(), path.y.back() - end.y());
  EXPECT_GT(gap, 1e-6);
  EXPECT_LT(gap, 0.05);
  EXPECT_NEAR(path.theta.back(), end_angle, 0.05);
}

TEST(BezierCurveTest, CubicRemainingPathLengthMonotonic) {
  auto path = generateCubicBezierCurve({0.0, 0.0}, 0.0, {1.5, 1.0}, M_PI / 2, 0.8, 120);
  expectRemainingLengthMonotonic(path);
  // Arc length is at least the chord to the last sample.
  EXPECT_GE(path.remaining_path_length[0], std::hypot(path.x.back(), path.y.back()));
}

TEST(BezierCurveTest, CubicStraightLine) {
  auto path = generateCubicBezierCurve({0.0, 0.0}, 0.0, {2.0, 0.0}, 0.0, 0.5, 50);
  for (int i = 0; i < path.size(); i++) {
    EXPECT_NEAR(path.y[i], 0.0, 1e-12) << i;
    EXPECT_NEAR(path.theta[i], 0.0, 1e-12) << i;
    EXPECT_NEAR(path.omega[i], 0.0, 1e-12) << i;
    if (i > 0) {
      EXPECT_GT(path.x[i], path.x[i - 1]) << i;
    }
  }
  EXPECT_NEAR(path.remaining_path_length[0], path.x.back(), 1e-12);
}

TEST(BezierCurveTest, CubicCurvatureSignFollowsTurnDirection) {
  auto left = generateCubicBezierCurve({0.0, 0.0}, 0.0, {1.0, 1.0}, M_PI / 2, 0.5, 100);
  auto right = generateCubicBezierCurve({0.0, 0.0}, 0.0, {1.0, -1.0}, -M_PI / 2, 0.5, 100);
  for (int i = 0; i < 100; i++) {
    EXPECT_GT(left.omega[i], 0.0) << i;
    EXPECT_LT(right.omega[i], 0.0) << i;
    // Mirror image about the x axis.
    EXPECT_NEAR(left.y[i], -right.y[i], 1e-12) << i;
    EXPECT_NEAR(left.theta[i], -right.theta[i], 1e-12) << i;
  }
  for (int i = 1; i < 100; i++) {
    EXPECT_GT(left.theta[i], left.theta[i - 1]) << i;
  }
}

TEST(BezierCurveTest, QuadraticStartsAtStartPointHeadingToControlPoint) {
  const int n = 80;
  auto path = generateQuadraticBezierCurve({0.0, 0.0}, {1.0, 1.0}, M_PI / 2, 0.5, n);
  expectConsistentSizes(path, n);
  EXPECT_DOUBLE_EQ(path.x[0], 0.0);
  EXPECT_DOUBLE_EQ(path.y[0], 0.0);
  // Control point is end - lead * (cos, sin)(end_angle) = (1.0, 0.5).
  EXPECT_NEAR(path.theta[0], std::atan2(0.5, 1.0), 1e-12);
  EXPECT_DOUBLE_EQ(path.t.back(), static_cast<double>(n - 1) / n);
  const double gap = std::hypot(path.x.back() - 1.0, path.y.back() - 1.0);
  EXPECT_GT(gap, 1e-6);
  EXPECT_LT(gap, 0.05);
  EXPECT_NEAR(path.theta.back(), M_PI / 2, 0.05);
  expectRemainingLengthMonotonic(path);
}

TEST(BezierCurveTest, QuadraticStraightLine) {
  auto path = generateQuadraticBezierCurve({0.0, 0.0}, {2.0, 0.0}, 0.0, 0.5, 40);
  for (int i = 0; i < path.size(); i++) {
    EXPECT_NEAR(path.y[i], 0.0, 1e-12) << i;
    EXPECT_NEAR(path.theta[i], 0.0, 1e-12) << i;
    EXPECT_NEAR(path.omega[i], 0.0, 1e-12) << i;
  }
  expectRemainingLengthMonotonic(path);
}

TEST(BezierCurveTest, TrajectoryTypeStringMap) {
  ASSERT_EQ(TRAJECTORY_STRING_ENUM_MAP.size(), 2u);
  EXPECT_EQ(TRAJECTORY_STRING_ENUM_MAP.at("CUBIC_BEZIER"), trajectory_type_e::CUBIC_BEZIER);
  EXPECT_EQ(TRAJECTORY_STRING_ENUM_MAP.at("QUADRATIC_BEZIER"), trajectory_type_e::QUADRATIC_BEZIER);
  EXPECT_EQ(TRAJECTORY_STRING_ENUM_MAP.count("cubic_bezier"), 0u);
}
