#include <cmath>
#include <string>

#include "ghost_tank/tank_tree.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "gtest/gtest.h"

using ghost_tank_test::TankTestFixture;

// Motion nodes are StatefulActionNodes: tick 1 runs onStart(), later ticks run onRunning().
// Timeouts are either very large (never reached) or negative (already expired), so no test
// depends on wall-clock time.
class BTMotionNodeTest : public TankTestFixture
{
public:
  void SetUp() override
  {
    TankTestFixture::SetUp();
    factory_.registerNodeType<ghost_tank::MoveVoltage>("MoveVoltage");
    factory_.registerNodeType<ghost_tank::MoveScissor>("MoveScissor");
    factory_.registerNodeType<ghost_tank::MoveToPoint>("MoveToPoint");
    factory_.registerNodeType<ghost_tank::TurnToPoint>("TurnToPoint");
    factory_.registerNodeType<ghost_tank::ArcturnToPoint>("ArcturnToPoint");
    factory_.registerNodeType<ghost_tank::ActuallyMoveToPoint>("ActuallyMoveToPoint");
  }

  // Puts a non-zero command on the drive so tests can observe nodes zeroing it.
  void preloadDrive()
  {
    tank_model_ptr_->driveCommandTank(0.3, -0.3);
  }

  static constexpr double kTile = 0.6096;
  static constexpr double kScissorDegPerInch = 360.0;
};

TEST_F(BTMotionNodeTest, MoveVoltageAppliesArcadeCommandUntilHalted) {
  auto tree = createTree(
    "<MoveVoltage forward_effort=\"0.4\" angular_effort=\"0.1\" timeout_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.3, 0.5);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.3, 0.5);
  tree.haltTree();
  expectDriveVoltages(0.0, 0.0);
  EXPECT_EQ(tree.rootNode()->status(), BT::NodeStatus::IDLE);
}

TEST_F(BTMotionNodeTest, MoveVoltageNegativeEffortsReverseAndSpin) {
  auto tree = createTree(
    "<MoveVoltage forward_effort=\"-0.2\" angular_effort=\"-0.3\" timeout_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.1, -0.5);
}

TEST_F(BTMotionNodeTest, MoveScissorDrivesUpTowardTarget) {
  setMotorPosition("scissor_motor", 0.0);
  auto tree = createTree(
    "<MoveScissor scissor_position_in=\"1.0\" offset=\"0.1\" timeout_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_FLOAT_EQ(voltage("scissor_motor"), 1.0);
  EXPECT_FLOAT_EQ(currentLimit("scissor_motor"), 2500);
}

TEST_F(BTMotionNodeTest, MoveScissorDrivesDownTowardTarget) {
  setMotorPosition("scissor_motor", 2.0 * kScissorDegPerInch);
  auto tree = createTree(
    "<MoveScissor scissor_position_in=\"1.0\" offset=\"0.1\" timeout_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_FLOAT_EQ(voltage("scissor_motor"), -1.0);
  EXPECT_FLOAT_EQ(currentLimit("scissor_motor"), 2500);
}

TEST_F(BTMotionNodeTest, MoveScissorStopsWithinTolerance) {
  setMotorPosition("scissor_motor", 0.0);
  auto tree = createTree(
    "<MoveScissor scissor_position_in=\"1.0\" offset=\"0.1\" timeout_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ASSERT_FLOAT_EQ(voltage("scissor_motor"), 1.0);

  // 0.95 in: error 0.05 in, inside the 0.1 in tolerance.
  setMotorPosition("scissor_motor", 0.95 * kScissorDegPerInch);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_FLOAT_EQ(voltage("scissor_motor"), 0.0);
  EXPECT_FLOAT_EQ(currentLimit("scissor_motor"), 0);
}

TEST_F(BTMotionNodeTest, MoveScissorToleranceIsInclusive) {
  // Exactly on the tolerance edge (0.25 in below the 1 in target) counts as reached.
  setMotorPosition("scissor_motor", 0.75 * kScissorDegPerInch);
  auto tree = createTree(
    "<MoveScissor scissor_position_in=\"1.0\" offset=\"0.25\" timeout_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_FLOAT_EQ(voltage("scissor_motor"), 0.0);
  // Just outside the tolerance still moves.
  setMotorPosition("scissor_motor", 0.74 * kScissorDegPerInch);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_FLOAT_EQ(voltage("scissor_motor"), 1.0);
}

TEST_F(BTMotionNodeTest, MoveToPointProportionalCommand) {
  auto tree = createTree(
    "<MoveToPoint kp=\"0.5\" kd=\"0.0\" max_effort_percent=\"1.0\" timeout_ms=\"100000\" "
    "distance_tiles=\"1.0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.5 * kTile, 0.5 * kTile);
  EXPECT_NEAR(bb<double>("fwd_cmd"), 0.5 * kTile, 1e-9);

  // Halfway there: the error (and command) halves.
  tank_model_ptr_->setWorldPose(0.5 * kTile, 0.0, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.25 * kTile, 0.25 * kTile);
}

TEST_F(BTMotionNodeTest, MoveToPointDerivativeDampsWithSpeed) {
  tank_model_ptr_->setWorldTwist(0.3, 0.4, 0.0);
  auto tree = createTree(
    "<MoveToPoint kp=\"1.0\" kd=\"0.2\" max_effort_percent=\"1.0\" timeout_ms=\"100000\" "
    "distance_tiles=\"1.0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(kTile - 0.2 * 0.5, kTile - 0.2 * 0.5);
}

TEST_F(BTMotionNodeTest, MoveToPointClampsToMaxEffort) {
  auto tree = createTree(
    "<MoveToPoint kp=\"10.0\" kd=\"0.0\" max_effort_percent=\"0.4\" timeout_ms=\"100000\" "
    "distance_tiles=\"2.0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.4, 0.4);
  EXPECT_NEAR(bb<double>("fwd_cmd"), 0.4, 1e-9);
}

TEST_F(BTMotionNodeTest, MoveToPointBackwardsNegatesCommand) {
  auto tree = createTree(
    "<MoveToPoint kp=\"10.0\" kd=\"0.0\" max_effort_percent=\"0.4\" timeout_ms=\"100000\" "
    "distance_tiles=\"2.0\" backwards=\"true\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(-0.4, -0.4);
  EXPECT_NEAR(bb<double>("fwd_cmd"), -0.4, 1e-9);
}

TEST_F(BTMotionNodeTest, MoveToPointSucceedsOncePastDistanceInAnyDirection) {
  tank_model_ptr_->setWorldPose(1.0, 1.0, 0.0);
  auto tree = createTree(
    "<MoveToPoint kp=\"0.5\" kd=\"0.0\" max_effort_percent=\"1.0\" timeout_ms=\"100000\" "
    "distance_tiles=\"0.5\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  // Distance is measured from the start pose, not along the heading.
  tank_model_ptr_->setWorldPose(1.0, 1.0 - 0.51 * kTile, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTMotionNodeTest, MoveToPointExpiredTimeoutStopsImmediately) {
  preloadDrive();
  auto tree = createTree(
    "<MoveToPoint kp=\"0.5\" kd=\"0.0\" max_effort_percent=\"1.0\" timeout_ms=\"-1\" "
    "distance_tiles=\"1.0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTMotionNodeTest, TurnToPointSucceedsWhenAlreadyFacingTarget) {
  preloadDrive();
  tank_model_ptr_->setWorldPose(0.0, 0.0, M_PI / 4 + 0.05);
  auto tree = createTree(
    "<TurnToPoint posX_tiles=\"1\" posY_tiles=\"1\" backwards=\"false\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTMotionNodeTest, TurnToPointCommandsProportionalTurn) {
  auto tree = createTree(
    "<TurnToPoint posX_tiles=\"1\" posY_tiles=\"1\" backwards=\"false\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  const double cmd = kArcTurnKp * M_PI / 4;  // Counter-clockwise turn: right side forward.
  expectDriveVoltages(-cmd, cmd);

  tank_model_ptr_->setWorldPose(0.0, 0.0, M_PI / 2);  // Overshot: turn back clockwise.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(cmd, -cmd);
}

TEST_F(BTMotionNodeTest, TurnToPointBackwardsFacesAway) {
  // Rear facing (1, 1) means heading -3pi/4.
  tank_model_ptr_->setWorldPose(0.0, 0.0, -3 * M_PI / 4);
  auto tree = createTree(
    "<TurnToPoint posX_tiles=\"1\" posY_tiles=\"1\" backwards=\"true\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);

  tank_model_ptr_->setWorldPose(0.0, 0.0, -M_PI / 2);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  const double cmd = kArcTurnKp * M_PI / 4;  // Needs a clockwise turn.
  expectDriveVoltages(cmd, -cmd);
}

TEST_F(BTMotionNodeTest, TurnToPointMirroredReflectsTargetX) {
  // From the field center line, target x=2 tiles mirrors to x=4 tiles.
  blackboard_->set<bool>("mirrored", true);
  tank_model_ptr_->setWorldPose(3.0 * kTile, 0.0, M_PI / 4);
  auto tree = createTree(
    "<TurnToPoint posX_tiles=\"2\" posY_tiles=\"1\" backwards=\"false\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);

  blackboard_->set<bool>("mirrored", false);
  auto unmirrored = createTree(
    "<TurnToPoint posX_tiles=\"2\" posY_tiles=\"1\" backwards=\"false\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\"/>");
  EXPECT_EQ(unmirrored.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(unmirrored.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  const double cmd = kArcTurnKp * M_PI / 2;  // 3pi/4 target, pi/4 heading.
  expectDriveVoltages(-cmd, cmd);
}

TEST_F(BTMotionNodeTest, TurnToPointExpiredTimeoutStops) {
  preloadDrive();
  auto tree = createTree(
    "<TurnToPoint posX_tiles=\"0\" posY_tiles=\"1\" backwards=\"false\" timeout_ms=\"-1\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTMotionNodeTest, TurnToPointSettleTimeKeepsRunning) {
  tank_model_ptr_->setWorldPose(0.0, 0.0, M_PI / 4);
  auto tree = createTree(
    "<TurnToPoint posX_tiles=\"1\" posY_tiles=\"1\" backwards=\"false\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" angle_settle_ms=\"100000\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.0, 0.0);
}

const char * const kArcturn =
  "<ArcturnToPoint posX_tiles=\"1\" posY_tiles=\"1\" timeout_ms=\"100000\" "
  "angle_exit_threshold_deg=\"5\" ang_vel_exit_threshold_dps=\"10\" ";

TEST_F(BTMotionNodeTest, ArcturnToPointSucceedsWhenAimedAndStill) {
  preloadDrive();
  tank_model_ptr_->setWorldPose(0.0, 0.0, M_PI / 4);
  auto tree = createTree(
    std::string(kArcturn) + "face_backwards=\"false\" drive_backwards=\"false\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTMotionNodeTest, ArcturnToPointWaitsForAngularVelocityToSettle) {
  tank_model_ptr_->setWorldPose(0.0, 0.0, M_PI / 4);
  tank_model_ptr_->setWorldTwist(0.0, 0.0, 1.0);
  auto tree = createTree(
    std::string(kArcturn) + "face_backwards=\"false\" drive_backwards=\"false\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  tank_model_ptr_->setWorldTwist(0.0, 0.0, 0.1);  // 5.7 dps < 10 dps.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTMotionNodeTest, ArcturnToPointCounterClockwiseUsesRightSide) {
  auto tree = createTree(
    std::string(kArcturn) + "face_backwards=\"false\" drive_backwards=\"false\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.0, kArcTurnKp * M_PI / 4);
}

TEST_F(BTMotionNodeTest, ArcturnToPointDriveBackwardsUsesLeftSideInReverse) {
  auto tree = createTree(
    std::string(kArcturn) + "face_backwards=\"false\" drive_backwards=\"true\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(-kArcTurnKp * M_PI / 4, 0.0);
}

TEST_F(BTMotionNodeTest, ArcturnToPointFaceBackwardsClockwiseUsesLeftSide) {
  // Rear toward (1, 1) is -3pi/4; from -pi/2 that is a clockwise turn.
  tank_model_ptr_->setWorldPose(0.0, 0.0, -M_PI / 2);
  auto tree = createTree(
    std::string(kArcturn) + "face_backwards=\"true\" drive_backwards=\"false\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(kArcTurnKp * M_PI / 4, 0.0);

  tank_model_ptr_->setWorldPose(0.0, 0.0, -3 * M_PI / 4);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTMotionNodeTest, ArcturnToPointMirroredReflectsTargetX) {
  blackboard_->set<bool>("mirrored", true);
  tank_model_ptr_->setWorldPose(3.0 * kTile, 0.0, M_PI / 4);
  auto tree = createTree(
    "<ArcturnToPoint posX_tiles=\"2\" posY_tiles=\"1\" timeout_ms=\"100000\" "
    "angle_exit_threshold_deg=\"5\" ang_vel_exit_threshold_dps=\"10\" "
    "face_backwards=\"false\" drive_backwards=\"false\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(BTMotionNodeTest, ArcturnToPointExpiredTimeoutStops) {
  preloadDrive();
  auto tree = createTree(
    "<ArcturnToPoint posX_tiles=\"0\" posY_tiles=\"1\" timeout_ms=\"-1\" "
    "angle_exit_threshold_deg=\"5\" ang_vel_exit_threshold_dps=\"10\" "
    "face_backwards=\"false\" drive_backwards=\"false\"/>");
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

std::string actuallyMove(
  const std::string & x, const std::string & y, const std::string & extra,
  const std::string & turn_timeout = "100000", const std::string & move_timeout = "100000")
{
  return "<ActuallyMoveToPoint posX_tiles=\"" + x + "\" posY_tiles=\"" + y + "\" turn_timeout_ms=\"" +
         turn_timeout + "\" move_timeout_ms=\"" + move_timeout +
         "\" angle_exit_threshold_deg=\"5\" angle_settle_ms=\"0\" kp=\"0.5\" kd=\"0.0\" "
         "max_effort_percent=\"0.4\" " + extra + "/>";
}

TEST_F(BTMotionNodeTest, ActuallyMoveToPointTurnsThenDrivesThenStops) {
  auto tree = createTree(actuallyMove("0", "1", ""));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  // Turning phase: target straight left (pi/2).
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  const double cmd = kArcTurnKp * M_PI / 2;
  expectDriveVoltages(-cmd, cmd);

  // Aimed: switch to driving (motors zeroed for the transition tick).
  tank_model_ptr_->setWorldPose(0.0, 0.0, M_PI / 2);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.0, 0.0);

  // Driving phase: kp * 1 tile = 0.30 < 0.4 max effort.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.5 * kTile, 0.5 * kTile);
  EXPECT_NEAR(bb<double>("fwd_cmd"), 0.5 * kTile, 1e-9);

  tank_model_ptr_->setWorldPose(0.0, 1.01 * kTile, M_PI / 2);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTMotionNodeTest, ActuallyMoveToPointClampsDriveEffort) {
  auto tree = createTree(actuallyMove("3", "0", ""));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);  // Already aimed: to DRIVING.
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.4, 0.4);  // kp * 3 tiles = 0.91, clamped.
}

TEST_F(BTMotionNodeTest, ActuallyMoveToPointBackwardsReversesDrive) {
  // Target behind the robot: rear already faces it, so the drive is reversed.
  auto tree = createTree(actuallyMove("-3", "0", "backwards=\"true\""));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.0, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(-0.4, -0.4);
  EXPECT_NEAR(bb<double>("fwd_cmd"), -0.4, 1e-9);
}

TEST_F(BTMotionNodeTest, ActuallyMoveToPointMirroredReflectsTargetX) {
  tank_model_ptr_->setWorldPose(3.0 * kTile, 0.0, M_PI / 4);
  blackboard_->set<bool>("mirrored", true);
  auto tree = createTree(actuallyMove("2", "1", ""));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);  // (4, 1) is dead ahead.
  expectDriveVoltages(0.0, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  expectDriveVoltages(0.4, 0.4);  // kp * sqrt(2) tiles = 0.43, clamped.

  blackboard_->set<bool>("mirrored", false);
  auto unmirrored = createTree(actuallyMove("2", "1", ""));
  EXPECT_EQ(unmirrored.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(unmirrored.tickExactlyOnce(), BT::NodeStatus::RUNNING);  // (2, 1) needs a turn.
  const double cmd = kArcTurnKp * M_PI / 2;
  expectDriveVoltages(-cmd, cmd);
}

TEST_F(BTMotionNodeTest, ActuallyMoveToPointExpiredTimeoutsSkipPhases) {
  preloadDrive();
  auto tree = createTree(actuallyMove("0", "1", "", "-1", "-1"));
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);  // Turn timed out: to DRIVING.
  expectDriveVoltages(0.0, 0.0);
  EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);  // Drive timed out.
  expectDriveVoltages(0.0, 0.0);
}
