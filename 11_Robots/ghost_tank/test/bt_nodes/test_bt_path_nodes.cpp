#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

#include "ghost_tank/control/path_generators.hpp"
#include "ghost_tank/tank_tree.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "ghost_util/angle_util.hpp"
#include "ghost_util/unit_conversion_utils.hpp"
#include "gtest/gtest.h"

using ghost_tank::motion_planning::Trajectory;
using ghost_tank::motion_planning::generateCubicBezierCurve;
using ghost_tank::motion_planning::generateQuadraticBezierCurve;
using ghost_tank_test::TankTestFixture;

namespace
{
constexpr double kTile = ghost_util::TILES_TO_METERS;

void expectTrajectoriesNear(const Trajectory & actual, const Trajectory & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (int i = 0; i < expected.size(); i++) {
    EXPECT_NEAR(actual.t[i], expected.t[i], 1e-9) << i;
    EXPECT_NEAR(actual.x[i], expected.x[i], 1e-9) << i;
    EXPECT_NEAR(actual.y[i], expected.y[i], 1e-9) << i;
    EXPECT_NEAR(actual.theta[i], expected.theta[i], 1e-9) << i;
    EXPECT_NEAR(actual.remaining_path_length[i], expected.remaining_path_length[i], 1e-9) << i;
  }
}

void expectAngleNear(double actual, double expected)
{
  EXPECT_NEAR(ghost_util::SmallestAngleDistRad(actual, expected), 0.0, 1e-9)
    << actual << " vs " << expected;
}
}  // namespace

class BTPathNodeTest : public TankTestFixture
{
public:
  void SetUp() override
  {
    TankTestFixture::SetUp();
    factory_.registerNodeType<ghost_tank::GenerateBezierPath>("GenerateBezierPath");
    factory_.registerNodeType<ghost_tank::LoadPathFromCSV>("LoadPathFromCSV");

    config_dir_ = std::filesystem::temp_directory_path() /
      ("ghost_tank_path_test_" + std::to_string(::getpid()));
    std::filesystem::create_directories(config_dir_);
    blackboard_->set<std::string>("config_path", config_dir_.string());
  }

  void TearDown() override
  {
    std::filesystem::remove_all(config_dir_);
  }

  // Both path nodes are StatefulActionNodes: the first tick only enters onStart().
  BT::NodeStatus runPathNode(const std::string & body)
  {
    auto tree = createTree(body);
    EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
    return tree.tickExactlyOnce();
  }

  void writeCsv(const std::string & name, const std::string & contents)
  {
    std::ofstream file(config_dir_ / name);
    file << contents;
  }

  // Rows are "y_cm,x_cm,speed,theta_deg" in field-centered coordinates; readPathFromFile maps
  // them to (x, y, theta) = (3, 3, pi/2), (4, 4, pi), (3, 5, pi) tiles/rad. The third row omits
  // theta, so it keeps the previous heading.
  void writeTestPath()
  {
    writeCsv(
      "path.csv",
      "# metadata\n"
      "0,0,50,90\n"
      "60.96,-60.96,50,0\n"
      "121.92,0,50\n");
  }

  std::filesystem::path config_dir_;

  const Eigen::Vector2d start_pos_{0.5 * kTile, 0.5 * kTile};
  const double start_angle_ = 0.3;
  const std::string bezier_ports_ =
    "end_x_tiles=\"2\" end_y_tiles=\"1\" end_theta_deg=\"60\" lead_tiles=\"0.5\" num_points=\"40\"";
};

TEST_F(BTPathNodeTest, GenerateBezierCubicFromCurrentPose) {
  tank_model_ptr_->setWorldPose(start_pos_.x(), start_pos_.y(), start_angle_);
  EXPECT_EQ(runPathNode("<GenerateBezierPath " + bezier_ports_ + "/>"), BT::NodeStatus::SUCCESS);
  auto expected = generateCubicBezierCurve(
    start_pos_, start_angle_, {2.0 * kTile, 1.0 * kTile}, M_PI / 3, 0.5 * kTile, 40);
  expectTrajectoriesNear(*tank_trajectory_ptr_, expected);
  EXPECT_FALSE(tank_trajectory_ptr_->backwards);
  EXPECT_DOUBLE_EQ(tank_trajectory_ptr_->x[0], start_pos_.x());
  EXPECT_DOUBLE_EQ(tank_trajectory_ptr_->y[0], start_pos_.y());
}

TEST_F(BTPathNodeTest, GenerateBezierQuadratic) {
  tank_model_ptr_->setWorldPose(start_pos_.x(), start_pos_.y(), start_angle_);
  EXPECT_EQ(
    runPathNode("<GenerateBezierPath " + bezier_ports_ + " type=\"QUADRATIC_BEZIER\"/>"),
    BT::NodeStatus::SUCCESS);
  auto expected = generateQuadraticBezierCurve(
    start_pos_, {2.0 * kTile, 1.0 * kTile}, M_PI / 3, 0.5 * kTile, 40);
  expectTrajectoriesNear(*tank_trajectory_ptr_, expected);
  auto cubic = generateCubicBezierCurve(
    start_pos_, start_angle_, {2.0 * kTile, 1.0 * kTile}, M_PI / 3, 0.5 * kTile, 40);
  EXPECT_GT(std::fabs(tank_trajectory_ptr_->theta[0] - cubic.theta[0]), 1e-3);
}

TEST_F(BTPathNodeTest, GenerateBezierUnknownTypeFallsBackToCubic) {
  tank_model_ptr_->setWorldPose(start_pos_.x(), start_pos_.y(), start_angle_);
  EXPECT_EQ(
    runPathNode("<GenerateBezierPath " + bezier_ports_ + " type=\"SPLINE\"/>"),
    BT::NodeStatus::SUCCESS);
  auto expected = generateCubicBezierCurve(
    start_pos_, start_angle_, {2.0 * kTile, 1.0 * kTile}, M_PI / 3, 0.5 * kTile, 40);
  expectTrajectoriesNear(*tank_trajectory_ptr_, expected);
}

TEST_F(BTPathNodeTest, GenerateBezierNumPointsPort) {
  EXPECT_EQ(
    runPathNode(
      "<GenerateBezierPath end_x_tiles=\"1\" end_y_tiles=\"0\" end_theta_deg=\"0\" "
      "lead_tiles=\"0.2\" num_points=\"7\"/>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tank_trajectory_ptr_->size(), 7);
  EXPECT_EQ(
    runPathNode(
      "<GenerateBezierPath end_x_tiles=\"1\" end_y_tiles=\"0\" end_theta_deg=\"0\" "
      "lead_tiles=\"0.2\"/>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tank_trajectory_ptr_->size(), 250);
}

TEST_F(BTPathNodeTest, GenerateBezierMirroredReflectsEndPose) {
  blackboard_->set<bool>("mirrored", true);
  tank_model_ptr_->setWorldPose(start_pos_.x(), start_pos_.y(), start_angle_);
  EXPECT_EQ(runPathNode("<GenerateBezierPath " + bezier_ports_ + "/>"), BT::NodeStatus::SUCCESS);
  // End x is reflected about the field center line (x = 3 tiles), heading about the y axis.
  const double mirrored_end_theta = ghost_util::WrapAngle2PI(M_PI - M_PI / 3);
  auto expected = generateCubicBezierCurve(
    start_pos_, start_angle_, {4.0 * kTile, 1.0 * kTile}, mirrored_end_theta, 0.5 * kTile, 40);
  expectTrajectoriesNear(*tank_trajectory_ptr_, expected);
  // The path now ends on the far side of the center line, heading up and to the left.
  EXPECT_GT(tank_trajectory_ptr_->x.back(), 3.5 * kTile);
  EXPECT_GT(tank_trajectory_ptr_->theta.back(), M_PI / 2);
  EXPECT_LT(tank_trajectory_ptr_->theta.back(), M_PI);
}

TEST_F(BTPathNodeTest, GenerateBezierBackwardsFlipsHeadingsAndSetsFlag) {
  tank_model_ptr_->setWorldPose(start_pos_.x(), start_pos_.y(), start_angle_);
  EXPECT_EQ(
    runPathNode("<GenerateBezierPath " + bezier_ports_ + " backwards=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  auto expected = generateCubicBezierCurve(
    start_pos_, ghost_util::FlipAnglePI(start_angle_), {2.0 * kTile, 1.0 * kTile},
    ghost_util::FlipAnglePI(M_PI / 3), 0.5 * kTile, 40);
  expectTrajectoriesNear(*tank_trajectory_ptr_, expected);
  EXPECT_TRUE(tank_trajectory_ptr_->backwards);
  expectAngleNear(tank_trajectory_ptr_->theta[0], start_angle_ + M_PI);

  // A following forward path clears the flag on the shared trajectory.
  EXPECT_EQ(runPathNode("<GenerateBezierPath " + bezier_ports_ + "/>"), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(tank_trajectory_ptr_->backwards);
}

TEST_F(BTPathNodeTest, GenerateBezierMissingInputThrows) {
  EXPECT_THROW(
    runPathNode("<GenerateBezierPath end_y_tiles=\"1\" end_theta_deg=\"0\" lead_tiles=\"0.5\"/>"),
    std::exception);
}

TEST_F(BTPathNodeTest, LoadPathFromCSVReadsPoints) {
  writeTestPath();
  EXPECT_EQ(runPathNode("<LoadPathFromCSV file_path=\"path.csv\"/>"), BT::NodeStatus::SUCCESS);
  const auto & traj = *tank_trajectory_ptr_;
  ASSERT_EQ(traj.size(), 3);
  const double xs[] = {3.0, 4.0, 3.0};
  const double ys[] = {3.0, 4.0, 5.0};
  const double thetas[] = {M_PI / 2, M_PI, M_PI};
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(traj.x[i], xs[i] * kTile, 1e-9) << i;
    EXPECT_NEAR(traj.y[i], ys[i] * kTile, 1e-9) << i;
    expectAngleNear(traj.theta[i], thetas[i]);
    EXPECT_DOUBLE_EQ(traj.t[i], i / 3.0);
  }
  EXPECT_NEAR(traj.remaining_path_length[0], 2.0 * std::sqrt(2.0) * kTile, 1e-9);
  EXPECT_NEAR(traj.remaining_path_length[1], std::sqrt(2.0) * kTile, 1e-9);
  EXPECT_DOUBLE_EQ(traj.remaining_path_length[2], 0.0);
  EXPECT_FALSE(traj.backwards);
}

TEST_F(BTPathNodeTest, LoadPathFromCSVMirrored) {
  writeTestPath();
  blackboard_->set<bool>("mirrored", true);
  EXPECT_EQ(runPathNode("<LoadPathFromCSV file_path=\"path.csv\"/>"), BT::NodeStatus::SUCCESS);
  const auto & traj = *tank_trajectory_ptr_;
  ASSERT_EQ(traj.size(), 3);
  const double xs[] = {3.0, 2.0, 3.0};
  const double ys[] = {3.0, 4.0, 5.0};
  const double thetas[] = {M_PI / 2, 0.0, 0.0};
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(traj.x[i], xs[i] * kTile, 1e-9) << i;
    EXPECT_NEAR(traj.y[i], ys[i] * kTile, 1e-9) << i;
    expectAngleNear(traj.theta[i], thetas[i]);
  }
}

TEST_F(BTPathNodeTest, LoadPathFromCSVBackwardsSetsFlag) {
  writeTestPath();
  EXPECT_EQ(
    runPathNode("<LoadPathFromCSV file_path=\"path.csv\" backwards=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(tank_trajectory_ptr_->backwards);
  ASSERT_EQ(tank_trajectory_ptr_->size(), 3);
  EXPECT_NEAR(tank_trajectory_ptr_->x[1], 4.0 * kTile, 1e-9);
}

TEST_F(BTPathNodeTest, LoadPathFromCSVMissingFileThrows) {
  EXPECT_THROW(runPathNode("<LoadPathFromCSV file_path=\"missing.csv\"/>"), std::exception);
}

// BUG: LoadPathFromCSV only ever sets trajectory.backwards = true and never clears it, so a
// forward CSV path loaded after a backwards one (shared tank_trajectory_ptr) is followed in
// reverse.
TEST_F(BTPathNodeTest, DISABLED_LoadPathFromCSVForwardClearsBackwardsFlag) {
  writeTestPath();
  EXPECT_EQ(
    runPathNode("<LoadPathFromCSV file_path=\"path.csv\" backwards=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_EQ(runPathNode("<LoadPathFromCSV file_path=\"path.csv\"/>"), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(tank_trajectory_ptr_->backwards);
}

// BUG: LoadPathFromCSV applies the backwards heading flip only inside the mirrored branch, so a
// backwards path's headings are flipped on one side of the field but not the other; the mirrored
// path is not the reflection of the unmirrored one.
TEST_F(BTPathNodeTest, DISABLED_LoadPathFromCSVBackwardsMirroredIsReflection) {
  writeTestPath();
  EXPECT_EQ(
    runPathNode("<LoadPathFromCSV file_path=\"path.csv\" backwards=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  const auto unmirrored = *tank_trajectory_ptr_;
  blackboard_->set<bool>("mirrored", true);
  EXPECT_EQ(
    runPathNode("<LoadPathFromCSV file_path=\"path.csv\" backwards=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  ASSERT_EQ(tank_trajectory_ptr_->size(), unmirrored.size());
  for (int i = 0; i < unmirrored.size(); i++) {
    expectAngleNear(tank_trajectory_ptr_->theta[i], M_PI - unmirrored.theta[i]);
  }
}
