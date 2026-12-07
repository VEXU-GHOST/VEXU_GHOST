#include <string>

#include "ghost_tank/tank_tree.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "gtest/gtest.h"

using ghost_tank_test::ScriptedChild;
using ghost_tank_test::TankTestFixture;

// BUG: ghost_tank::IsHanging does not override StatefulActionNode::onHalted(), so the class is
// abstract and cannot be instantiated or registered. This test-only subclass supplies a no-op
// onHalted() so the node's own onStart()/onRunning()/ekfCallback() logic can be exercised.
class ConcreteIsHanging : public ghost_tank::IsHanging
{
public:
  using ghost_tank::IsHanging::IsHanging;

  void onHalted() override {}
};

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
    factory_.registerNodeType<ghost_tank::GoalRushDetected>("GoalRushDetected");
    factory_.registerNodeType<ConcreteIsHanging>("IsHanging");
  }

  static ghost_msgs::msg::DistanceSensorState::SharedPtr distance(int mm, int status = 0)
  {
    auto msg = std::make_shared<ghost_msgs::msg::DistanceSensorState>();
    msg->distance_mm = mm;
    msg->range_status = status;
    return msg;
  }

  static std_msgs::msg::Float32::SharedPtr prox(float value)
  {
    auto msg = std::make_shared<std_msgs::msg::Float32>();
    msg->data = value;
    return msg;
  }

  static nav_msgs::msg::Odometry::SharedPtr angularTwist(double x, double y)
  {
    auto msg = std::make_shared<nav_msgs::msg::Odometry>();
    msg->twist.twist.angular.x = x;
    msg->twist.twist.angular.y = y;
    return msg;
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

TEST_F(BTControlNodeTest, DistanceThresholdInRangeSucceeds) {
  auto tree = createTree("<DistanceThreshold sensor_name=\"left\" min_mm=\"100\" max_mm=\"200\"/>");
  // The first tick binds the subscription; readings delivered afterwards are used.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  auto * node = findNode<ghost_tank::DistanceThreshold>(tree);
  ASSERT_NE(node, nullptr);
  node->distanceUpdate(distance(150));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, DistanceThresholdBoundsAreInclusive) {
  auto tree = createTree("<DistanceThreshold sensor_name=\"left\" min_mm=\"100\" max_mm=\"200\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  auto * node = findNode<ghost_tank::DistanceThreshold>(tree);
  ASSERT_NE(node, nullptr);
  node->distanceUpdate(distance(100));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  node->distanceUpdate(distance(200));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  node->distanceUpdate(distance(99));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->distanceUpdate(distance(201));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, DistanceThresholdOutOfRangeFails) {
  auto tree = createTree("<DistanceThreshold sensor_name=\"left\" min_mm=\"100\" max_mm=\"200\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  auto * node = findNode<ghost_tank::DistanceThreshold>(tree);
  ASSERT_NE(node, nullptr);
  node->distanceUpdate(distance(0));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->distanceUpdate(distance(8000));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, DistanceThresholdInvalidRangeStatusFails) {
  auto tree = createTree("<DistanceThreshold sensor_name=\"left\" min_mm=\"100\" max_mm=\"200\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  auto * node = findNode<ghost_tank::DistanceThreshold>(tree);
  ASSERT_NE(node, nullptr);
  node->distanceUpdate(distance(150, 2));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->distanceUpdate(distance(150, 0));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, DistanceThresholdSensorChangeDiscardsOldReading) {
  blackboard_->set<std::string>("sensor", "left");
  auto tree = createTree("<DistanceThreshold sensor_name=\"{sensor}\" min_mm=\"100\" max_mm=\"200\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  auto * node = findNode<ghost_tank::DistanceThreshold>(tree);
  ASSERT_NE(node, nullptr);
  node->distanceUpdate(distance(150));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  blackboard_->set<std::string>("sensor", "right");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->distanceUpdate(distance(150));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, GoalDetectedComparesProximityStrictlyAboveThreshold) {
  auto tree = createTree("<GoalDetected threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::GoalDetected>(tree);
  ASSERT_NE(node, nullptr);
  node->proxUpdate(prox(0.6f));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  node->proxUpdate(prox(0.5f));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->proxUpdate(prox(0.1f));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  // Mirroring does not affect the single goal clamp sensor.
  blackboard_->set<bool>("mirrored", true);
  node->proxUpdate(prox(0.9f));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, GoalRushDetectedFailsWithoutReading) {
  auto tree = createTree("<GoalRushDetected threshold=\"0.5\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  blackboard_->set<bool>("mirrored", true);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, GoalRushDetectedUsesRightSensorUnmirrored) {
  auto tree = createTree("<GoalRushDetected threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::GoalRushDetected>(tree);
  ASSERT_NE(node, nullptr);
  node->proxUpdate(prox(0.9f), false);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->proxUpdate(prox(0.9f), true);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  node->proxUpdate(prox(0.5f), true);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, GoalRushDetectedUsesLeftSensorMirrored) {
  blackboard_->set<bool>("mirrored", true);
  auto tree = createTree("<GoalRushDetected threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::GoalRushDetected>(tree);
  ASSERT_NE(node, nullptr);
  node->proxUpdate(prox(0.9f), true);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  node->proxUpdate(prox(0.9f), false);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  node->proxUpdate(prox(0.2f), false);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, IsHangingRunsUntilTestDurationElapses) {
  auto tree = createTree("<IsHanging test_duration=\"1000\" threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::IsHanging>(tree);
  ASSERT_NE(node, nullptr);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  node->ekfCallback(angularTwist(1.0, 0.0));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
}

TEST_F(BTControlNodeTest, IsHangingFailsWithoutTilt) {
  auto tree = createTree("<IsHanging test_duration=\"0\" threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::IsHanging>(tree);
  ASSERT_NE(node, nullptr);
  // At (not above) the threshold on both axes.
  node->ekfCallback(angularTwist(0.5, 0.5));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BTControlNodeTest, IsHangingDetectsRollAboveThreshold) {
  auto tree = createTree("<IsHanging test_duration=\"0\" threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::IsHanging>(tree);
  ASSERT_NE(node, nullptr);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  node->ekfCallback(angularTwist(0.51, 0.0));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTControlNodeTest, IsHangingDetectsPitchAboveThresholdAndLatches) {
  auto tree = createTree("<IsHanging test_duration=\"0\" threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::IsHanging>(tree);
  ASSERT_NE(node, nullptr);
  node->ekfCallback(angularTwist(0.0, 0.8));
  node->ekfCallback(angularTwist(0.0, 0.0));  // A later calm reading does not clear it.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

// BUG: IsHanging::ekfCallback compares the signed angular rates against the threshold, so tilting
// in the negative roll/pitch direction is never detected.
TEST_F(BTControlNodeTest, DISABLED_IsHangingDetectsNegativeTilt) {
  auto tree = createTree("<IsHanging test_duration=\"0\" threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::IsHanging>(tree);
  ASSERT_NE(node, nullptr);
  node->ekfCallback(angularTwist(-1.0, -1.0));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

// BUG: IsHanging never resets hanging_ in onStart(), so once it has latched, every later run of
// the node reports SUCCESS regardless of the readings during that run.
TEST_F(BTControlNodeTest, DISABLED_IsHangingResetsBetweenRuns) {
  auto tree = createTree("<IsHanging test_duration=\"0\" threshold=\"0.5\"/>");
  auto * node = findNode<ghost_tank::IsHanging>(tree);
  ASSERT_NE(node, nullptr);
  node->ekfCallback(angularTwist(1.0, 0.0));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}
