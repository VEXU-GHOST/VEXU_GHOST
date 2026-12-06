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

#include <algorithm>
#include <cmath>
#include <iterator>

#include "ghost_localization/localization_util.hpp"
#include "gtest/gtest.h"

using namespace ghost_localization;

TEST(TestLocalizationUtil, yawQuaternionRoundTrip) {
  for (double yaw : {-3.0, -M_PI / 2.0, -0.3, 0.0, 0.3, 1.0, M_PI / 2.0, 3.0}) {
    double z = 0.0, w = 0.0;
    yawToPlanarQuaternion(yaw, z, w);
    EXPECT_NEAR(1.0, z * z + w * w, 1e-12);
    EXPECT_NEAR(yaw, yawFromPlanarQuaternion(z, w), 1e-12);
  }
}

TEST(TestLocalizationUtil, yawToPlanarQuaternionKnownValues) {
  double z = 0.0, w = 0.0;
  yawToPlanarQuaternion(0.0, z, w);
  EXPECT_DOUBLE_EQ(0.0, z);
  EXPECT_DOUBLE_EQ(1.0, w);

  yawToPlanarQuaternion(M_PI / 2.0, z, w);
  EXPECT_NEAR(std::sqrt(0.5), z, 1e-12);
  EXPECT_NEAR(std::sqrt(0.5), w, 1e-12);

  yawToPlanarQuaternion(M_PI, z, w);
  EXPECT_NEAR(1.0, z, 1e-12);
  EXPECT_NEAR(0.0, w, 1e-12);
}

TEST(TestLocalizationUtil, yawFromPlanarQuaternionIgnoresScale) {
  double z = 0.0, w = 0.0;
  yawToPlanarQuaternion(0.7, z, w);
  EXPECT_NEAR(0.7, yawFromPlanarQuaternion(5.0 * z, 5.0 * w), 1e-12);
}

TEST(TestLocalizationUtil, yawFromPlanarQuaternionNegatedQuaternionIsSameRotation) {
  // q and -q are the same rotation; the result is not wrapped, so it differs by exactly 2*pi.
  double z = 0.0, w = 0.0;
  yawToPlanarQuaternion(0.4, z, w);
  const double yaw_neg = yawFromPlanarQuaternion(-z, -w);
  EXPECT_NEAR(0.4 - 2.0 * M_PI, yaw_neg, 1e-12);
  EXPECT_NEAR(std::cos(0.4), std::cos(yaw_neg), 1e-12);
  EXPECT_NEAR(std::sin(0.4), std::sin(yaw_neg), 1e-12);
}

TEST(TestLocalizationUtil, isLaserIndexKeptWithoutSkipRangeKeepsAll) {
  for (int i = -5; i < 50; i++) {
    EXPECT_TRUE(isLaserIndexKept(i, false, 10, 20));
  }
}

TEST(TestLocalizationUtil, isLaserIndexKeptDropsInclusiveSkipRange) {
  EXPECT_TRUE(isLaserIndexKept(0, true, 10, 20));
  EXPECT_TRUE(isLaserIndexKept(9, true, 10, 20));
  EXPECT_FALSE(isLaserIndexKept(10, true, 10, 20));
  EXPECT_FALSE(isLaserIndexKept(15, true, 10, 20));
  EXPECT_FALSE(isLaserIndexKept(20, true, 10, 20));
  EXPECT_TRUE(isLaserIndexKept(21, true, 10, 20));
}

TEST(TestLocalizationUtil, isLaserIndexKeptEmptySkipRangeKeepsAll) {
  // min > max means nothing is skipped.
  for (int i = 0; i < 30; i++) {
    EXPECT_TRUE(isLaserIndexKept(i, true, 20, 10));
  }
}

TEST(TestLocalizationUtil, predictedRayLaserIndexScalesByResizeFactor) {
  EXPECT_EQ(0, predictedRayLaserIndex(0, 10.0));
  EXPECT_EQ(10, predictedRayLaserIndex(1, 10.0));
  EXPECT_EQ(370, predictedRayLaserIndex(37, 10.0));
  EXPECT_EQ(5, predictedRayLaserIndex(5, 1.0));
  // Fractional factors truncate toward zero.
  EXPECT_EQ(7, predictedRayLaserIndex(3, 2.5));
  EXPECT_EQ(10, predictedRayLaserIndex(4, 2.5));
}

TEST(TestLocalizationUtil, observedRayLaserIndexBucketsToRayStart) {
  for (std::size_t i = 0; i < 10; i++) {
    EXPECT_EQ(0, observedRayLaserIndex(i, 10.0));
  }
  for (std::size_t i = 10; i < 20; i++) {
    EXPECT_EQ(10, observedRayLaserIndex(i, 10.0));
  }
  EXPECT_EQ(250, observedRayLaserIndex(259, 10.0));
  EXPECT_EQ(7, observedRayLaserIndex(7, 1.0));
}

TEST(TestLocalizationUtil, observedAndPredictedIndicesAgreeOnRayStarts) {
  // A raw scan index that starts a predicted ray buckets to itself, so the predicted and observed
  // scans apply the same skip range.
  for (double resize : {1.0, 2.0, 5.0, 10.0}) {
    for (std::size_t ray = 0; ray < 50; ray++) {
      const int raw = predictedRayLaserIndex(ray, resize);
      EXPECT_EQ(raw, observedRayLaserIndex(raw, resize));
    }
  }
}

TEST(TestLocalizationUtil, laserPointToWorldAtOrigin) {
  const Eigen::Vector2f zero(0.0, 0.0);
  Eigen::Vector2f p = laserPointToWorld(2.0, 0.0, zero, 0.0, zero);
  EXPECT_NEAR(2.0, p.x(), 1e-6);
  EXPECT_NEAR(0.0, p.y(), 1e-6);

  p = laserPointToWorld(2.0, M_PI / 2.0, zero, 0.0, zero);
  EXPECT_NEAR(0.0, p.x(), 1e-6);
  EXPECT_NEAR(2.0, p.y(), 1e-6);
}

TEST(TestLocalizationUtil, laserPointToWorldRotatesLaserOffsetByRobotYaw) {
  // Robot at (1, 2) facing +y, lidar 0.5 m ahead of base_link -> lidar at (1, 2.5) in world.
  const Eigen::Vector2f robot_loc(1.0, 2.0);
  const Eigen::Vector2f laser_offset(0.5, 0.0);
  const float robot_angle = M_PI / 2.0;

  Eigen::Vector2f p = laserPointToWorld(0.0, 0.0, robot_loc, robot_angle, laser_offset);
  EXPECT_NEAR(1.0, p.x(), 1e-6);
  EXPECT_NEAR(2.5, p.y(), 1e-6);

  // Ray pointing world -x for 1.5 m from the lidar.
  p = laserPointToWorld(1.5, M_PI, robot_loc, robot_angle, laser_offset);
  EXPECT_NEAR(-0.5, p.x(), 1e-6);
  EXPECT_NEAR(2.5, p.y(), 1e-6);
}

TEST(TestLocalizationUtil, laserPointToWorldGeneralPose) {
  const Eigen::Vector2f robot_loc(-3.0, 0.25);
  const Eigen::Vector2f laser_offset(0.1, -0.2);
  const float robot_angle = -0.8;
  const float range = 1.7;
  const float beam = 2.1;

  const Eigen::Vector2f p = laserPointToWorld(range, beam, robot_loc, robot_angle, laser_offset);
  const double c = std::cos(robot_angle), s = std::sin(robot_angle);
  const double expected_x = range * std::cos(beam) + robot_loc.x() +
    c * laser_offset.x() - s * laser_offset.y();
  const double expected_y = range * std::sin(beam) + robot_loc.y() +
    s * laser_offset.x() + c * laser_offset.y();
  EXPECT_NEAR(expected_x, p.x(), 1e-5);
  EXPECT_NEAR(expected_y, p.y(), 1e-5);

  // Distance from the lidar position to the point is the range.
  const Eigen::Vector2f lidar = laserPointToWorld(0.0, beam, robot_loc, robot_angle, laser_offset);
  EXPECT_NEAR(range, (p - lidar).norm(), 1e-5);
}

TEST(TestLocalizationUtil, projectOdometryTo2DCopiesPlanarCovarianceOnly) {
  nav_msgs::msg::Odometry msg;
  msg.header.frame_id = "odom";
  msg.header.stamp.sec = 12;
  msg.header.stamp.nanosec = 345;
  msg.child_frame_id = "base_link";
  msg.pose.pose.position.x = 1.0;
  msg.pose.pose.position.y = -2.0;
  msg.pose.pose.position.z = 3.0;
  msg.pose.pose.orientation.z = 0.6;
  msg.pose.pose.orientation.w = 0.8;
  msg.twist.twist.linear.x = 0.5;
  msg.twist.twist.angular.z = -0.25;
  for (std::size_t i = 0; i < 36; i++) {
    msg.pose.covariance[i] = 1.0 + i;
    msg.twist.covariance[i] = 100.0 + i;
  }

  const nav_msgs::msg::Odometry out = projectOdometryTo2D(msg);

  EXPECT_EQ(msg.header, out.header);
  EXPECT_EQ("base_link", out.child_frame_id);
  EXPECT_EQ(msg.pose.pose, out.pose.pose);
  EXPECT_EQ(msg.twist.twist, out.twist.twist);

  // Row-major 6x6 over (x, y, z, roll, pitch, yaw): keep the (x, y, yaw) block.
  const std::size_t planar[] = {0, 1, 5};
  for (std::size_t row = 0; row < 6; row++) {
    for (std::size_t col = 0; col < 6; col++) {
      const std::size_t idx = row * 6 + col;
      const bool kept = std::find(std::begin(planar), std::end(planar), row) != std::end(planar) &&
        std::find(std::begin(planar), std::end(planar), col) != std::end(planar);
      EXPECT_DOUBLE_EQ(kept ? msg.pose.covariance[idx] : 0.0, out.pose.covariance[idx]) << idx;
      EXPECT_DOUBLE_EQ(kept ? msg.twist.covariance[idx] : 0.0, out.twist.covariance[idx]) << idx;
    }
  }
}
