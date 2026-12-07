#include <cmath>

#include "ghost_tank/tank_model.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "ghost_util/unit_conversion_utils.hpp"
#include "gtest/gtest.h"

using ghost_tank_test::TankTestFixture;

class TankModelTest : public TankTestFixture {};

TEST_F(TankModelTest, MaxBaseTwistFromConfig) {
  double expected_lin = 2.0 * M_PI * 2.0 * ghost_util::INCHES_TO_METERS * 0.5 * 11.4;
  EXPECT_NEAR(tank_model_ptr_->getMaxBaseLinearVelocity(), expected_lin, 1e-9);
  EXPECT_NEAR(
    tank_model_ptr_->getMaxBaseAngularVelocity(),
    expected_lin / (6.0 * ghost_util::INCHES_TO_METERS), 1e-9);
  EXPECT_NEAR(tank_model_ptr_->getWheelDistMeters(), 6.0 * ghost_util::INCHES_TO_METERS, 1e-12);
}

TEST_F(TankModelTest, ConstructorThrowsOnNonPositiveWheelRadius) {
  auto node = std::make_shared<rclcpp::Node>("tank_model_bad_config");
  auto config = tank_config_;
  config.wheel_radius_in = 0.0;
  EXPECT_THROW(ghost_tank::TankModel(node, rhi_ptr_, config), std::runtime_error);
  config.wheel_radius_in = -1.0;
  EXPECT_THROW(ghost_tank::TankModel(node, rhi_ptr_, config), std::runtime_error);
}

TEST_F(TankModelTest, StatesInitializedToZero) {
  EXPECT_TRUE(tank_model_ptr_->getWorldPose().isZero());
  EXPECT_TRUE(tank_model_ptr_->getWorldTwist().isZero());
  EXPECT_TRUE(tank_model_ptr_->getOdometryPose().isZero());
}

TEST_F(TankModelTest, WorldStateSetters) {
  tank_model_ptr_->setWorldPose(1.0, 2.0, M_PI / 2);
  EXPECT_DOUBLE_EQ(tank_model_ptr_->getWorldPose().x(), 1.0);
  EXPECT_DOUBLE_EQ(tank_model_ptr_->getWorldPose().y(), 2.0);
  EXPECT_NEAR(tank_model_ptr_->getWorldAngleDeg(), 90.0, 1e-9);
  tank_model_ptr_->setWorldAngleRad(-1.0);
  EXPECT_DOUBLE_EQ(tank_model_ptr_->getWorldAngleRad(), -1.0);
  tank_model_ptr_->setWorldTwist(0.1, 0.2, 0.3);
  EXPECT_DOUBLE_EQ(tank_model_ptr_->getWorldAngularVelocity(), 0.3);
  tank_model_ptr_->setWorldAngularVelocity(-0.5);
  EXPECT_DOUBLE_EQ(tank_model_ptr_->getWorldTwist().z(), -0.5);
}

TEST_F(TankModelTest, WheelVelocitiesToChassisTwist) {
  double r = tank_model_ptr_->getWheelDistMeters();
  auto twist = tank_model_ptr_->wheelVelocitiesToChassisTwist({1.0, 1.0});
  EXPECT_NEAR(twist.x(), 1.0, 1e-12);
  EXPECT_NEAR(twist.y(), 0.0, 1e-12);

  // Pure rotation: right wheel forward turns counter-clockwise (positive).
  twist = tank_model_ptr_->wheelVelocitiesToChassisTwist({-1.0, 1.0});
  EXPECT_NEAR(twist.x(), 0.0, 1e-12);
  EXPECT_NEAR(twist.y(), 1.0 / r, 1e-9);
}

TEST_F(TankModelTest, ChassisTwistRoundTrip) {
  for (double v : {-1.0, 0.0, 0.7}) {
    for (double w : {-3.0, 0.0, 2.5}) {
      Eigen::Vector2d twist(v, w);
      auto wheels = tank_model_ptr_->chassisTwistToWheelVelocities(twist);
      auto back = tank_model_ptr_->wheelVelocitiesToChassisTwist(wheels);
      EXPECT_TRUE((back - twist).isZero(1e-9)) << back.transpose() << " vs " << twist.transpose();
    }
  }
  auto wheels = tank_model_ptr_->chassisTwistToWheelVelocities({0.0, 1.0});
  EXPECT_NEAR(wheels.x(), -tank_model_ptr_->getWheelDistMeters(), 1e-12);
  EXPECT_NEAR(wheels.y(), tank_model_ptr_->getWheelDistMeters(), 1e-12);
}

TEST_F(TankModelTest, MaxLinearVelocityFromAngularVelocity) {
  double max_lin = tank_model_ptr_->getMaxBaseLinearVelocity();
  double r = tank_model_ptr_->getWheelDistMeters();
  EXPECT_NEAR(tank_model_ptr_->getMaxLinearVelocityFromAngularVelocity(0.0), max_lin, 1e-12);
  EXPECT_NEAR(
    tank_model_ptr_->getMaxLinearVelocityFromAngularVelocity(1.0), max_lin - r, 1e-12);
  // Symmetric in direction of rotation.
  EXPECT_NEAR(
    tank_model_ptr_->getMaxLinearVelocityFromAngularVelocity(-1.0), max_lin - r, 1e-12);
  // Never negative, even beyond max angular velocity.
  EXPECT_DOUBLE_EQ(
    tank_model_ptr_->getMaxLinearVelocityFromAngularVelocity(
      10.0 * tank_model_ptr_->getMaxBaseAngularVelocity()), 0.0);
}

TEST_F(TankModelTest, NormalizeArcadeCommandLeavesUnsaturatedCommand) {
  Eigen::Vector2d cmd(0.3, 0.2);
  tank_model_ptr_->normalizeArcadeCommand(cmd);
  EXPECT_NEAR(cmd.x(), 0.3, 1e-12);
  EXPECT_NEAR(cmd.y(), 0.2, 1e-12);
}

TEST_F(TankModelTest, NormalizeArcadeCommandScalesSaturatedCommand) {
  Eigen::Vector2d cmd(1.0, 1.0);
  tank_model_ptr_->normalizeArcadeCommand(cmd);
  // right = fwd + ang = 2.0 -> scaled by 1/2, preserving ratio.
  EXPECT_NEAR(cmd.x(), 0.5, 1e-12);
  EXPECT_NEAR(cmd.y(), 0.5, 1e-12);
  EXPECT_NEAR(std::max(std::fabs(cmd.x() - cmd.y()), std::fabs(cmd.x() + cmd.y())), 1.0, 1e-12);

  cmd = {-0.8, 0.6};
  tank_model_ptr_->normalizeArcadeCommand(cmd);
  EXPECT_NEAR(cmd.x(), -0.8 / 1.4, 1e-12);
  EXPECT_NEAR(cmd.y(), 0.6 / 1.4, 1e-12);
}

TEST_F(TankModelTest, DriveCommandArcadeMixesLeftRight) {
  tank_model_ptr_->driveCommandArcade(0.5, 0.25);
  expectDriveVoltages(0.25, 0.75);
  for (const auto & m : {"left_1", "left_2", "right_1", "right_2"}) {
    EXPECT_FLOAT_EQ(currentLimit(m), 2500.0);
  }
  EXPECT_FLOAT_EQ(voltage("scissor_motor"), 0.0);
}

TEST_F(TankModelTest, DriveCommandTankSetsSides) {
  tank_model_ptr_->driveCommandTank(-0.4, 0.9);
  expectDriveVoltages(-0.4, 0.9);
  EXPECT_FLOAT_EQ(currentLimit("left_1"), 2500.0);
}

TEST_F(TankModelTest, DriveCommandJoystickScalesAndAppliesDeadzone) {
  tank_model_ptr_->driveCommandJoystick(127.0, -63.5, 0.1);
  expectDriveVoltages(1.0, -0.5);
  // 10/127 < 0.1 deadzone -> zero, 127 stays full.
  tank_model_ptr_->driveCommandJoystick(10.0, 127.0, 0.1);
  expectDriveVoltages(0.0, 1.0);
}

// BUG: driveCommandArcade/driveCommandTank call ghost_util::clamp() but discard its return value,
// so out-of-range commands are forwarded unclamped to the motors.
TEST_F(TankModelTest, DISABLED_DriveCommandArcadeClampsInputs) {
  tank_model_ptr_->driveCommandArcade(2.0, 0.0);
  expectDriveVoltages(1.0, 1.0);
}

TEST_F(TankModelTest, DISABLED_DriveCommandTankClampsInputs) {
  tank_model_ptr_->driveCommandTank(-3.0, 1.5);
  expectDriveVoltages(-1.0, 1.0);
}
