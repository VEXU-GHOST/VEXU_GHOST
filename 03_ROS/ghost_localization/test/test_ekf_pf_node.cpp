/*
 *   Copyright (c) 2024 Maxx Wilson
 *   All rights reserved.

 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

// Smoke/integration tests for EkfPfNode: construct it with a real map and a fake
// base_link->lidar_link TF, then drive it with odometry, set-pose and laser messages.
// All initial sigmas and motion-noise gains are zero so the particle filter is deterministic.

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "ghost_estimation/particle_filter/particle_filter.hpp"
#include "ghost_localization/ekf_pf_node.hpp"
#include "ros_test_isolation.hpp"

using ghost_localization::EkfPfNode;
using namespace std::chrono_literals;

namespace
{

constexpr double kInitX = 1.0;
constexpr double kInitY = 2.0;
constexpr double kInitR = 0.5;
constexpr double kLidarX = 0.1;
constexpr double kLidarY = -0.05;
constexpr double kLidarYaw = 0.3;
constexpr int kNumParticles = 10;
constexpr double kRangeMin = 0.1;
constexpr double kRangeMax = 5.0;

// True robot pose for the laser-update tests: inside GDC1 with walls in range of most rays.
constexpr double kTrueX = 0.3;
constexpr double kTrueY = 12.3;
constexpr double kTrueR = 0.4;
// Initial estimate for those tests, slightly off the true pose.
constexpr double kOffX = kTrueX + 0.15;
constexpr double kOffY = kTrueY - 0.1;
constexpr double kOffR = kTrueR + 0.05;
constexpr int kInitialUpdateCycles = 5;
constexpr int kScansToSend = 20;

std::string mapPath()
{
  return std::string(GHOST_LOCALIZATION_MAPS_DIR) + "/GDC1.txt";
}

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return 2.0 * std::atan2(q.z, q.w);
}

double angleDiff(double a, double b)
{
  return std::atan2(std::sin(a - b), std::cos(a - b));
}

}  // namespace

class EkfPfNodeTest : public ::testing::Test
{
protected:
  void startNode(const std::vector<std::string> & extra_params)
  {
    std::vector<std::string> params = {
      "particle_filter.world_frame:=map",
      "particle_filter.map:=" + mapPath(),
      "particle_filter.init_x:=" + std::to_string(kInitX),
      "particle_filter.init_y:=" + std::to_string(kInitY),
      "particle_filter.init_r:=" + std::to_string(kInitR),
      "particle_filter.num_particles:=" + std::to_string(kNumParticles),
      "particle_filter.resize_factor:=10.0",
      "particle_filter.range_min:=" + std::to_string(kRangeMin),
      "particle_filter.range_max:=" + std::to_string(kRangeMax),
      "particle_filter.publish_tf:=true",
    };
    params.insert(params.end(), extra_params.begin(), extra_params.end());

    std::vector<std::string> args = {"test_ekf_pf_node", "--ros-args"};
    for (const auto & p : params) {
      args.push_back("-p");
      args.push_back(p);
    }
    ghost_localization_test::initIsolatedRos(args);

    helper_ = std::make_shared<rclcpp::Node>("ekf_pf_node_test_helper");

    // Published before the node is constructed so its blocking TF lookup succeeds immediately.
    static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
    geometry_msgs::msg::TransformStamped lidar_tf;
    lidar_tf.header.stamp = helper_->now();
    lidar_tf.header.frame_id = "base_link";
    lidar_tf.child_frame_id = "lidar_link";
    lidar_tf.transform.translation.x = kLidarX;
    lidar_tf.transform.translation.y = kLidarY;
    lidar_tf.transform.rotation.z = std::sin(kLidarYaw / 2.0);
    lidar_tf.transform.rotation.w = std::cos(kLidarYaw / 2.0);
    static_broadcaster_->sendTransform(lidar_tf);

    odom_pub_ = helper_->create_publisher<nav_msgs::msg::Odometry>("/odom_ekf/odometry", 10);
    laser_pub_ = helper_->create_publisher<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS());
    rclcpp::QoS set_pose_qos(1);
    set_pose_qos.transient_local();
    set_pose_pub_ = helper_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/set_pf_pose", set_pose_qos);

    pose_sub_ = helper_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "estimation/pose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {last_pose_ = msg;});
    tf_sub_ = helper_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 10, [this](tf2_msgs::msg::TFMessage::SharedPtr msg) {
        for (const auto & t : msg->transforms) {
          if (t.header.frame_id == "map" && t.child_frame_id == "base_link") {
            last_tf_ = std::make_shared<geometry_msgs::msg::TransformStamped>(t);
          }
        }
      });
    cloud_sub_ = helper_->create_subscription<geometry_msgs::msg::PoseArray>(
      "particle_cloud", 10,
      [this](geometry_msgs::msg::PoseArray::SharedPtr msg) {last_cloud_ = msg;});
    debug_sub_ = helper_->create_subscription<visualization_msgs::msg::MarkerArray>(
      "estimation_debug", 10,
      [this](visualization_msgs::msg::MarkerArray::SharedPtr msg) {
        last_debug_ = msg;
        if (msg->markers.size() == 2) {
          scan_debug_count_++;
        }
      });

    node_ = std::make_shared<EkfPfNode>();
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
  }

  void TearDown() override
  {
    executor_.reset();
    node_.reset();
    pose_sub_.reset();
    tf_sub_.reset();
    cloud_sub_.reset();
    debug_sub_.reset();
    odom_pub_.reset();
    laser_pub_.reset();
    set_pose_pub_.reset();
    static_broadcaster_.reset();
    helper_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  // Spins until done() holds, calling each_iteration() before every spin (used to re-publish
  // idempotent inputs until discovery has matched the endpoints).
  bool spinUntil(const std::function<bool()> & done, const std::function<void()> & each_iteration)
  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (std::chrono::steady_clock::now() < deadline) {
      each_iteration();
      executor_->spin_once(20ms);
      if (done()) {
        return true;
      }
    }
    return false;
  }

  static nav_msgs::msg::Odometry odom(double x, double y, double yaw)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw / 2.0);
    return msg;
  }

  // Feeds the same odometry until the published pose matches (x, y, yaw).
  bool driveOdomUntilPose(const nav_msgs::msg::Odometry & msg, double x, double y, double yaw)
  {
    return spinUntil(
      [&]() {
        return last_pose_ && std::abs(last_pose_->pose.pose.position.x - x) < 1e-4 &&
        std::abs(last_pose_->pose.pose.position.y - y) < 1e-4 &&
        std::abs(angleDiff(yawOf(last_pose_->pose.pose.orientation), yaw)) < 1e-4;
      },
      [&]() {odom_pub_->publish(msg);});
  }

  static Pose2D poseOf(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    return {msg.pose.pose.position.x, msg.pose.pose.position.y, yawOf(msg.pose.pose.orientation)};
  }

  static double positionError(const Pose2D & p)
  {
    return std::hypot(p.x - kTrueX, p.y - kTrueY);
  }

  static double yawError(const Pose2D & p)
  {
    return std::abs(angleDiff(p.yaw, kTrueR));
  }

  // Parameters for the laser-update tests: a 1000-particle cloud around the offset pose, the sensor
  // model from config/ekf_pf_node.yaml and kInitialUpdateCycles forced updates. Particles stay put
  // between scans (zero motion noise, no odometry motion), so exactly kInitialUpdateCycles updates
  // run no matter how many scans arrive.
  static std::vector<std::string> laserUpdateParams(bool set_max_update_velocities)
  {
    std::vector<std::string> params = {
      "particle_filter.init_x:=" + std::to_string(kOffX),
      "particle_filter.init_y:=" + std::to_string(kOffY),
      "particle_filter.init_r:=" + std::to_string(kOffR),
      "particle_filter.init_x_sigma:=0.15",
      "particle_filter.init_y_sigma:=0.15",
      "particle_filter.init_r_sigma:=0.08",
      "particle_filter.num_particles:=1000",
      "particle_filter.sigma_observation:=0.1",
      "particle_filter.gamma:=0.09",
      "particle_filter.dist_short:=0.24",
      "particle_filter.dist_long:=0.28",
      "particle_filter.resample_frequency:=1",
      "particle_filter.min_update_dist:=0.0",
      "particle_filter.min_update_angle:=0.0",
      "particle_filter.initial_update_cycles:=" + std::to_string(kInitialUpdateCycles),
    };
    if (set_max_update_velocities) {
      params.push_back("particle_filter.max_update_yaw_velocity:=1.0");
      params.push_back("particle_filter.max_update_tilt_velocity:=1.0");
    }
    return params;
  }

  // 360-ray scan the lidar would see from (x, y, yaw) in GDC1, ray-cast at full resolution with the
  // particle filter's own map model.
  static sensor_msgs::msg::LaserScan syntheticScan(double x, double y, double yaw)
  {
    constexpr std::size_t kNumRays = 360;
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "lidar_link";
    scan.angle_min = -M_PI;
    scan.angle_increment = 2.0 * M_PI / kNumRays;
    scan.angle_max = scan.angle_min + (kNumRays - 1) * scan.angle_increment;
    scan.range_min = kRangeMin;
    scan.range_max = kRangeMax;

    particle_filter::ParticleFilterConfig config{};
    config.num_particles = 1;
    config.resize_factor = 1.0;
    config.range_min = kRangeMin;
    config.range_max = kRangeMax;
    config.laser_offset_x = kLidarX;
    config.laser_offset_y = kLidarY;
    particle_filter::ParticleFilter pf(config);
    const Eigen::Vector2f loc(x, y);
    pf.Initialize(mapPath(), loc, yaw);

    std::vector<Eigen::Vector2f> points;
    pf.GetPredictedPointCloud(
      loc, yaw, kNumRays, kRangeMin, kRangeMax,
      scan.angle_min + kLidarYaw, scan.angle_max + kLidarYaw, &points);
    const Eigen::Vector2f sensor = pf.BaseLinkToSensorFrame(loc, yaw);
    for (const auto & p : points) {
      scan.ranges.push_back((p - sensor).norm());
    }
    return scan;
  }

  // Feeds one EKF odometry message (at the odom origin, so no motion) and then the synthetic scan
  // from the true pose until the node has handled kScansToSend scans. Returns the published
  // estimate before and after the scans.
  void runLaserUpdate(const nav_msgs::msg::Odometry & odom_msg, Pose2D * before, Pose2D * after)
  {
    ASSERT_TRUE(
      spinUntil([&]() {return last_pose_ != nullptr;}, [&]() {odom_pub_->publish(odom_msg);}));
    *before = poseOf(*last_pose_);

    const auto scan = syntheticScan(kTrueX, kTrueY, kTrueR);
    ASSERT_EQ(360u, scan.ranges.size());
    ASSERT_TRUE(
      spinUntil(
        [&]() {return scan_debug_count_ >= kScansToSend;},
        [&]() {laser_pub_->publish(scan);}));
    *after = poseOf(*last_pose_);
  }

  std::shared_ptr<rclcpp::Node> helper_;
  std::shared_ptr<EkfPfNode> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr set_pose_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr cloud_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr debug_sub_;

  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr last_pose_;
  std::shared_ptr<geometry_msgs::msg::TransformStamped> last_tf_;
  geometry_msgs::msg::PoseArray::SharedPtr last_cloud_;
  visualization_msgs::msg::MarkerArray::SharedPtr last_debug_;
  // Debug messages carrying scan markers, i.e. published after a laser scan was received.
  int scan_debug_count_ = 0;
};

TEST_F(EkfPfNodeTest, publishesInitialPoseOnFirstOdometry) {
  startNode({});

  // EKF odometry at its origin: no motion, so the estimate is the configured initial pose.
  ASSERT_TRUE(driveOdomUntilPose(odom(0.0, 0.0, 0.0), kInitX, kInitY, kInitR));

  EXPECT_EQ("map", last_pose_->header.frame_id);
  EXPECT_DOUBLE_EQ(0.0, last_pose_->pose.pose.position.z);
  // Every particle is identical, so the planar variances are zero.
  EXPECT_NEAR(0.0, last_pose_->pose.covariance[0], 1e-9);
  EXPECT_NEAR(0.0, last_pose_->pose.covariance[7], 1e-9);
  EXPECT_NEAR(0.0, last_pose_->pose.covariance[35], 1e-9);

  ASSERT_TRUE(spinUntil([&]() {return last_tf_ && last_cloud_;}, []() {}));
  EXPECT_NEAR(kInitX, last_tf_->transform.translation.x, 1e-4);
  EXPECT_NEAR(kInitY, last_tf_->transform.translation.y, 1e-4);
  EXPECT_NEAR(kInitR, yawOf(last_tf_->transform.rotation), 1e-4);

  EXPECT_EQ("map", last_cloud_->header.frame_id);
  ASSERT_EQ(static_cast<std::size_t>(kNumParticles), last_cloud_->poses.size());
  for (const auto & p : last_cloud_->poses) {
    EXPECT_NEAR(kInitX, p.position.x, 1e-4);
    EXPECT_NEAR(kInitY, p.position.y, 1e-4);
    EXPECT_NEAR(kInitR, yawOf(p.orientation), 1e-4);
  }
}

TEST_F(EkfPfNodeTest, odometryDeltasMoveEstimateInRobotFrame) {
  startNode({});
  ASSERT_TRUE(driveOdomUntilPose(odom(0.0, 0.0, 0.0), kInitX, kInitY, kInitR));

  // 0.5 m forward in odom (robot faces odom +x) -> 0.5 m along the robot heading in the map.
  const double fx = kInitX + 0.5 * std::cos(kInitR);
  const double fy = kInitY + 0.5 * std::sin(kInitR);
  ASSERT_TRUE(driveOdomUntilPose(odom(0.5, 0.0, 0.0), fx, fy, kInitR))
    << "last pose: " << last_pose_->pose.pose.position.x << ", " <<
    last_pose_->pose.pose.position.y;

  // Rotate in place by 0.2 rad.
  ASSERT_TRUE(driveOdomUntilPose(odom(0.5, 0.0, 0.2), fx, fy, kInitR + 0.2));

  // 0.3 m to the robot's left (odom +y rotated by odom yaw 0.2).
  const double lx = fx + 0.3 * std::cos(kInitR + 0.2 + M_PI / 2.0);
  const double ly = fy + 0.3 * std::sin(kInitR + 0.2 + M_PI / 2.0);
  ASSERT_TRUE(
    driveOdomUntilPose(
      odom(0.5 - 0.3 * std::sin(0.2), 0.3 * std::cos(0.2), 0.2), lx, ly, kInitR + 0.2));
}

TEST_F(EkfPfNodeTest, setPoseReinitializesEstimate) {
  startNode({});
  ASSERT_TRUE(driveOdomUntilPose(odom(0.0, 0.0, 0.0), kInitX, kInitY, kInitR));

  geometry_msgs::msg::PoseWithCovarianceStamped set_pose;
  set_pose.header.frame_id = "map";
  set_pose.pose.pose.position.x = 3.0;
  set_pose.pose.pose.position.y = -1.0;
  set_pose.pose.pose.orientation.z = std::sin(-1.0 / 2.0);
  set_pose.pose.pose.orientation.w = std::cos(-1.0 / 2.0);
  set_pose_pub_->publish(set_pose);

  // Odometry has not moved, so the estimate jumps to the requested pose and stays there.
  ASSERT_TRUE(driveOdomUntilPose(odom(0.0, 0.0, 0.0), 3.0, -1.0, -1.0));
}

TEST_F(EkfPfNodeTest, laserScanProducesPredictedAndObservedScanMarkers) {
  startNode(
  {
    "particle_filter.use_skip_range:=true",
    "particle_filter.skip_index_min:=10",
    "particle_filter.skip_index_max:=19",
  });

  constexpr std::size_t kNumRays = 40;
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "lidar_link";
  scan.angle_min = -M_PI;
  scan.angle_increment = 2.0 * M_PI / kNumRays;
  scan.angle_max = scan.angle_min + (kNumRays - 1) * scan.angle_increment;
  scan.range_min = 0.1;
  scan.range_max = 5.0;
  scan.ranges.assign(kNumRays, 1.0);
  scan.ranges[5] = 0.05;  // below range_min
  scan.ranges[25] = 10.0;  // above range_max
  scan.ranges[33] = 2.5;

  ASSERT_TRUE(
    spinUntil(
      [&]() {return last_debug_ && last_debug_->markers.size() == 2;},
      [&]() {laser_pub_->publish(scan);}));

  const auto & predicted = last_debug_->markers[0];
  const auto & observed = last_debug_->markers[1];
  EXPECT_EQ(1, predicted.id);
  EXPECT_EQ(2, observed.id);
  EXPECT_EQ("map", predicted.header.frame_id);
  EXPECT_EQ("map", observed.header.frame_id);

  // 40 rays / resize_factor 10 = 4 predicted rays at raw indices 0, 10, 20, 30; index 10 is skipped.
  EXPECT_EQ(3u, predicted.points.size());

  // Observed points: raw indices 10..19 skipped, plus the two out-of-range returns.
  std::vector<Eigen::Vector2d> expected;
  const Eigen::Vector2d lidar_world(
    kInitX + std::cos(kInitR) * kLidarX - std::sin(kInitR) * kLidarY,
    kInitY + std::sin(kInitR) * kLidarX + std::cos(kInitR) * kLidarY);
  for (std::size_t i = 0; i < kNumRays; i++) {
    const float range = scan.ranges[i];
    if ((i >= 10 && i <= 19) || range < 0.1 || range > 5.0) {
      continue;
    }
    const double angle = scan.angle_min + i * scan.angle_increment + kLidarYaw + kInitR;
    expected.emplace_back(lidar_world + range * Eigen::Vector2d(std::cos(angle), std::sin(angle)));
  }
  ASSERT_EQ(28u, expected.size());
  ASSERT_EQ(expected.size(), observed.points.size());
  for (std::size_t i = 0; i < expected.size(); i++) {
    EXPECT_NEAR(expected[i].x(), observed.points[i].x, 1e-4) << i;
    EXPECT_NEAR(expected[i].y(), observed.points[i].y, 1e-4) << i;
  }
}

TEST_F(EkfPfNodeTest, skipRangeDropsEveryBucketItOverlaps) {
  // skip_index_max 25 ends mid-bucket, so the skipped range [10, 25] covers predicted rays 10 and
  // 20 and every observed bucket starting at 10 or 20 (raw indices 10..29).
  startNode(
  {
    "particle_filter.use_skip_range:=true",
    "particle_filter.skip_index_min:=10",
    "particle_filter.skip_index_max:=25",
  });

  constexpr std::size_t kNumRays = 40;
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "lidar_link";
  scan.angle_min = -M_PI;
  scan.angle_increment = 2.0 * M_PI / kNumRays;
  scan.angle_max = scan.angle_min + (kNumRays - 1) * scan.angle_increment;
  scan.range_min = 0.1;
  scan.range_max = 5.0;
  scan.ranges.assign(kNumRays, 1.0);

  ASSERT_TRUE(
    spinUntil(
      [&]() {return last_debug_ && last_debug_->markers.size() == 2;},
      [&]() {laser_pub_->publish(scan);}));

  // Predicted rays at raw indices 0, 10, 20, 30: 10 and 20 are skipped.
  EXPECT_EQ(2u, last_debug_->markers[0].points.size());
  // Observed raw indices 0..9 and 30..39 are kept.
  EXPECT_EQ(20u, last_debug_->markers[1].points.size());
}

TEST_F(EkfPfNodeTest, laserScanPullsEstimateTowardTruePose) {
  startNode(laserUpdateParams(true));
  Pose2D before{}, after{};
  runLaserUpdate(odom(0.0, 0.0, 0.0), &before, &after);
  if (HasFatalFailure()) {
    return;
  }

  // With zero motion noise the cloud can only collapse onto its best initial particle, so the
  // accuracy is bounded by how densely 1000 particles sample the initial spread.
  EXPECT_GT(positionError(before), 0.15);
  EXPECT_LT(positionError(after), 0.06);
  EXPECT_LT(positionError(after), 0.35 * positionError(before));
  EXPECT_LT(yawError(after), 0.02);
  EXPECT_LT(yawError(after), 0.5 * yawError(before));
  // The cloud contracts far below the initial 0.15 m spread.
  EXPECT_LT(last_pose_->pose.covariance[0], 0.01 * 0.15 * 0.15);
  EXPECT_LT(last_pose_->pose.covariance[7], 0.01 * 0.15 * 0.15);
}

TEST_F(EkfPfNodeTest, highYawVelocitySuppressesLaserUpdate) {
  startNode(laserUpdateParams(true));
  auto msg = odom(0.0, 0.0, 0.0);
  msg.twist.twist.angular.z = -2.0;  // |yaw rate| above max_update_yaw_velocity = 1.0
  Pose2D before{}, after{};
  runLaserUpdate(msg, &before, &after);
  if (HasFatalFailure()) {
    return;
  }

  // Scans were received and published but no particle was reweighted or resampled.
  EXPECT_GE(scan_debug_count_, kScansToSend);
  EXPECT_NEAR(before.x, after.x, 1e-6);
  EXPECT_NEAR(before.y, after.y, 1e-6);
  EXPECT_NEAR(before.yaw, after.yaw, 1e-6);
  EXPECT_GT(positionError(after), 0.1);
}

TEST_F(EkfPfNodeTest, highTiltVelocitySuppressesLaserUpdate) {
  startNode(laserUpdateParams(true));
  auto msg = odom(0.0, 0.0, 0.0);
  msg.twist.twist.angular.y = -2.0;  // |tilt rate| above max_update_tilt_velocity = 1.0
  Pose2D before{}, after{};
  runLaserUpdate(msg, &before, &after);
  if (HasFatalFailure()) {
    return;
  }

  EXPECT_GE(scan_debug_count_, kScansToSend);
  EXPECT_NEAR(before.x, after.x, 1e-6);
  EXPECT_NEAR(before.y, after.y, 1e-6);
  EXPECT_NEAR(before.yaw, after.yaw, 1e-6);
}

// BUG: max_update_yaw_velocity / max_update_tilt_velocity default to 0.0 (src/ekf_pf_node.cpp
// LoadROSParams) and config/ekf_pf_node.yaml does not set them, so ParticleFilter::ObserveLaser's
// |velocity| < max gate is never true and the laser never corrects the estimate.
TEST_F(EkfPfNodeTest, DISABLED_defaultMaxUpdateVelocitiesAllowLaserUpdate) {
  startNode(laserUpdateParams(false));
  Pose2D before{}, after{};
  runLaserUpdate(odom(0.0, 0.0, 0.0), &before, &after);
  if (HasFatalFailure()) {
    return;
  }
  EXPECT_LT(positionError(after), 0.3 * positionError(before));
}

// BUG: ParticleFilter starts with prev_odom_loc_ = (0, 0), prev_odom_angle_ = 0 and never seeds
// them from the first odometry message (odom_initialized_ is unused), so the first EKF pose is
// applied as a motion from the odom origin and teleports the estimate away from init_x/y/r.
TEST_F(EkfPfNodeTest, DISABLED_firstOdometryMessageDoesNotMoveEstimate) {
  startNode({});
  ASSERT_TRUE(
    spinUntil(
      [&]() {return last_pose_ != nullptr;}, [&]() {odom_pub_->publish(odom(2.0, 1.0, 0.5));}));
  EXPECT_NEAR(kInitX, last_pose_->pose.pose.position.x, 1e-4);
  EXPECT_NEAR(kInitY, last_pose_->pose.pose.position.y, 1e-4);
  EXPECT_NEAR(kInitR, yawOf(last_pose_->pose.pose.orientation), 1e-4);
}

// BUG: particle_filter.resize_factor defaults to 0.0 and is not validated. The particle filter
// then computes (int)(num_ranges / 0.0) (undefined behaviour) on the first scan, and
// observedRayLaserIndex divides by it too. The node should reject a non-positive factor.
TEST_F(EkfPfNodeTest, DISABLED_rejectsNonPositiveResizeFactor) {
  EXPECT_ANY_THROW(startNode({"particle_filter.resize_factor:=0.0"}));
}
