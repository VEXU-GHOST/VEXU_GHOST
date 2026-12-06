#include <string>

#include "ghost_tank/tank_tree.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "gtest/gtest.h"

using ghost_tank_test::ScriptedChild;
using ghost_tank_test::TankTestFixture;

class BTControlNodeTest : public TankTestFixture
{
public:
  void SetUp() override
  {
    TankTestFixture::SetUp();
    factory_.registerNodeType<ghost_tank::AutonTimer>("AutonTimer");
    factory_.registerNodeType<ghost_tank::BoundaryCheck>("BoundaryCheck");
    factory_.registerNodeType<ghost_tank::WaitCmd>("WaitCmd");
    factory_.registerNodeType<ghost_tank::NeutralStakeCmd>("NeutralStakeCmd");
    factory_.registerNodeType<ghost_tank::DistanceThreshold>("DistanceThreshold");
    factory_.registerNodeType<ghost_tank::GoalDetected>("GoalDetected");
  }

  void setTime(double seconds)
  {
    blackboard_->set<double>("auton_time_elapsed", seconds);
  }

  static constexpr double kTile = 0.6096;
  const std::string boundary_ =
    "<BoundaryCheck x_lower_bound_tiles=\"-1\" x_upper_bound_tiles=\"2\" "
    "y_lower_bound_tiles=\"0\" y_upper_bound_tiles=\"1\"><ScriptedChild/></BoundaryCheck>";
};

TEST_F(BTControlNodeTest, AutonTimerPassesChildStatusBeforeTimeout) {
  auto tree = createTree("<AutonTimer seconds=\"5.0\"><ScriptedChild/></AutonTimer>");
  setTime(1.0);
  ScriptedChild::next_status = BT::NodeStatus::RUNNING;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ScriptedChild::next_status = BT::NodeStatus::SUCCESS;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  ScriptedChild::next_status = BT::NodeStatus::FAILURE;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(ScriptedChild::ticks, 3);
}

TEST_F(BTControlNodeTest, AutonTimerFailsAfterTimeoutWithoutTickingChild) {
  auto tree = createTree("<AutonTimer seconds=\"5.0\"><ScriptedChild/></AutonTimer>");
  setTime(5.0);  // Boundary is inclusive: not yet expired.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(ScriptedChild::ticks, 1);
  setTime(5.01);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(ScriptedChild::ticks, 1);
}

TEST_F(BTControlNodeTest, BoundaryCheckInsideDelegatesToChild) {
  auto tree = createTree(boundary_);
  tank_model_ptr_->setWorldPose(0.5 * kTile, 0.5 * kTile, 0.0);
  ScriptedChild::next_status = BT::NodeStatus::RUNNING;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ScriptedChild::next_status = BT::NodeStatus::SUCCESS;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  ScriptedChild::next_status = BT::NodeStatus::FAILURE;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(ScriptedChild::ticks, 3);
}

TEST_F(BTControlNodeTest, BoundaryCheckBoundsAreInclusive) {
  auto tree = createTree(boundary_);
  tank_model_ptr_->setWorldPose(-1.0 * kTile, 1.0 * kTile, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  tank_model_ptr_->setWorldPose(2.0 * kTile, 0.0, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, BoundaryCheckFailsOutsideAndHaltsRunningChild) {
  auto tree = createTree(boundary_);
  tank_model_ptr_->setWorldPose(0.0, 0.5 * kTile, 0.0);
  ScriptedChild::next_status = BT::NodeStatus::RUNNING;
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);

  const double outside[][2] = {
    {-1.01 * kTile, 0.5 * kTile}, {2.01 * kTile, 0.5 * kTile},
    {0.0, -0.01 * kTile}, {0.0, 1.01 * kTile}};
  for (const auto & p : outside) {
    tank_model_ptr_->setWorldPose(p[0], p[1], 0.0);
    EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE) << p[0] << ", " << p[1];
  }
  EXPECT_EQ(ScriptedChild::ticks, 1);
  EXPECT_GE(ScriptedChild::halts, 1);
}

TEST_F(BTControlNodeTest, WaitCmdUsesAutonClock) {
  setTime(10.0);
  auto tree = createTree("<WaitCmd seconds=\"1.5\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  setTime(11.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  setTime(11.5);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, WaitCmdShutoffMotors) {
  auto tree = createTree("<WaitCmd seconds=\"1.0\" shutoff_motors=\"true\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  tank_model_ptr_->driveCommandTank(0.5, 0.5);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTControlNodeTest, WaitCmdLeavesMotorsByDefault) {
  auto tree = createTree("<WaitCmd seconds=\"1.0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  tank_model_ptr_->driveCommandTank(0.5, 0.5);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.5, 0.5);
}

TEST_F(BTControlNodeTest, NeutralStakeRunsUntilSettled) {
  blackboard_->set<bool>("neutral_stake_settled", false);
  auto tree = createTree("<NeutralStakeCmd state=\"2\" timeout_ms=\"500\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  setTime(0.2);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(bb<int>("neutral_stake_pos"), 2);
  blackboard_->set<bool>("neutral_stake_settled", true);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, NeutralStakeTimesOut) {
  blackboard_->set<bool>("neutral_stake_settled", false);
  auto tree = createTree("<NeutralStakeCmd state=\"1\" timeout_ms=\"500\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  setTime(0.5);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  setTime(0.51);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb<int>("neutral_stake_pos"), 1);
}

TEST_F(BTControlNodeTest, DistanceThresholdFailsWithoutReading) {
  auto tree = createTree("<DistanceThreshold sensor_name=\"left\" min_mm=\"0\" max_mm=\"10000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, GoalDetectedFailsWithoutReading) {
  auto tree = createTree("<GoalDetected threshold=\"0.5\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}
