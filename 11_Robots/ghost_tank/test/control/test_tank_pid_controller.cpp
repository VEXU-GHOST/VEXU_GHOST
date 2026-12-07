#include <cmath>

#include "ghost_tank/control/tank_pid_controller.hpp"
#include "gtest/gtest.h"

using ghost_tank::TankPIDController;
using ghost_tank::TankState;

namespace
{
ghost_control::PIDConfig pGains(double kp, double kd = 0.0)
{
  ghost_control::PIDConfig config;
  config.kp = kp;
  config.kd = kd;
  return config;
}
}  // namespace

TEST(TestTankState, SubtractionWrapsAngle) {
  TankState a(3.0, 1.0, 0.1, 0.5);
  TankState b(1.0, 0.25, 2.0 * M_PI - 0.1, 0.2);
  auto diff = a - b;
  EXPECT_DOUBLE_EQ(diff.position, 2.0);
  EXPECT_DOUBLE_EQ(diff.velocity, 0.75);
  EXPECT_NEAR(diff.angle, 0.2, 1e-9);
  EXPECT_DOUBLE_EQ(diff.angular_velocity, 0.3);
}

TEST(TestTankPIDController, ProportionalForwardAndTurn) {
  TankPIDController controller(pGains(0.5), pGains(0.25));
  auto cmd = controller.calculateDriveCommand(
    TankState(0.0, 0.0, 0.0, 0.0), TankState(1.0, 0.0, 1.0, 0.0), false);
  EXPECT_NEAR(cmd.x(), 0.5, 1e-9);
  EXPECT_NEAR(cmd.y(), 0.25, 1e-9);
}

TEST(TestTankPIDController, DerivativeTermUsesVelocityError) {
  TankPIDController controller(pGains(0.0, 0.5), pGains(0.0, 0.1));
  auto cmd = controller.calculateDriveCommand(
    TankState(0.0, 0.2, 0.0, 1.0), TankState(0.0, 1.0, 0.0, 3.0), false);
  EXPECT_NEAR(cmd.x(), 0.4, 1e-9);
  EXPECT_NEAR(cmd.y(), 0.2, 1e-9);
}

TEST(TestTankPIDController, OutputsClampedToUnitRange) {
  TankPIDController controller(pGains(100.0), pGains(100.0));
  auto cmd = controller.calculateDriveCommand(
    TankState(0.0, 0.0, 0.0, 0.0), TankState(5.0, 0.0, 1.0, 0.0), false);
  EXPECT_DOUBLE_EQ(cmd.x(), 1.0);
  EXPECT_DOUBLE_EQ(cmd.y(), 1.0);
  cmd = controller.calculateDriveCommand(
    TankState(5.0, 0.0, 1.0, 0.0), TankState(0.0, 0.0, 0.0, 0.0), false);
  EXPECT_DOUBLE_EQ(cmd.x(), -1.0);
  EXPECT_DOUBLE_EQ(cmd.y(), -1.0);
}

TEST(TestTankPIDController, BackwardsFlipsHeadingAndNegatesLinear) {
  TankPIDController controller(pGains(0.5), pGains(1.0));
  // Robot facing pi, desired heading 0 while reversing: flipped target equals current heading.
  auto cmd = controller.calculateDriveCommand(
    TankState(0.0, 0.0, M_PI, 0.0), TankState(1.0, 0.0, 0.0, 0.0), true);
  EXPECT_NEAR(cmd.x(), -0.5, 1e-9);
  EXPECT_NEAR(cmd.y(), 0.0, 1e-9);
}

TEST(TestTankPIDController, IgnoreLateralErrorProjectsPositionError) {
  TankPIDController controller(pGains(1.0), pGains(0.0));
  auto cmd = controller.calculateDriveCommand(
    TankState(0.0, 0.0, 0.0, 0.0), TankState(0.8, 0.0, M_PI / 3, 0.0), false, true);
  EXPECT_NEAR(cmd.x(), 0.8 * std::cos(M_PI / 3), 1e-9);
  // Error perpendicular to heading yields no forward command.
  cmd = controller.calculateDriveCommand(
    TankState(0.0, 0.0, 0.0, 0.0), TankState(0.8, 0.0, M_PI / 2, 0.0), false, true);
  EXPECT_NEAR(cmd.x(), 0.0, 1e-9);
}

TEST(TestTankPIDController, ResetClearsIntegralState) {
  ghost_control::PIDConfig gains;
  gains.ki = 1.0;
  TankPIDController controller(gains, gains, 0.1);
  TankState cur(0.0, 0.0, 0.0, 0.0);
  TankState des(1.0, 0.0, 0.0, 0.0);
  auto first = controller.calculateDriveCommand(cur, des, false);
  auto second = controller.calculateDriveCommand(cur, des, false);
  EXPECT_GT(second.x(), first.x());
  controller.reset();
  auto after_reset = controller.calculateDriveCommand(cur, des, false);
  EXPECT_NEAR(after_reset.x(), first.x(), 1e-9);
}
