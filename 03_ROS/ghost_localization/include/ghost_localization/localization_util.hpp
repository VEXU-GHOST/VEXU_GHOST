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

#pragma once

#include <cmath>
#include <cstddef>

#include "eigen3/Eigen/Dense"
#include "eigen3/Eigen/Geometry"
#include "nav_msgs/msg/odometry.hpp"

namespace ghost_localization
{

// Yaw (rad) of a planar quaternion, i.e. one that only rotates about z.
inline double yawFromPlanarQuaternion(double z, double w)
{
  return 2.0 * std::atan2(z, w);
}

// Planar quaternion (rotation about z only) for a yaw angle in radians.
inline void yawToPlanarQuaternion(double yaw, double & z, double & w)
{
  z = std::sin(yaw * 0.5);
  w = std::cos(yaw * 0.5);
}

// True if a lidar ray index should be used, i.e. it is not in the ignored [skip_min, skip_max] range.
inline bool isLaserIndexKept(int laser_index, bool use_skip_range, int skip_min, int skip_max)
{
  return !use_skip_range || (laser_index < skip_min) || (laser_index > skip_max);
}

// Raw scan index of the i-th downsampled (predicted) ray. Fractional products truncate toward zero.
// resize_factor must be > 0 (0 maps every ray to index 0).
inline int predictedRayLaserIndex(std::size_t ray_index, double resize_factor)
{
  return ray_index * resize_factor;
}

// Raw scan index rounded down to the start of its resize_factor-sized bucket. resize_factor must
// be > 0: 0 divides by zero and the inf -> int conversion is undefined behaviour.
inline int observedRayLaserIndex(std::size_t scan_index, double resize_factor)
{
  return ((int) (scan_index / resize_factor)) * resize_factor;
}

// World-frame point hit by a lidar ray. beam_angle_world is the ray angle in the world frame and
// laser_offset is the lidar position in base_link.
inline Eigen::Vector2f laserPointToWorld(
  float range,
  float beam_angle_world,
  const Eigen::Vector2f & robot_loc,
  float robot_angle,
  const Eigen::Vector2f & laser_offset)
{
  auto rot_bl_to_world = Eigen::Rotation2D<float>(robot_angle).toRotationMatrix();
  return Eigen::Vector2f(range * cos(beam_angle_world), range * sin(beam_angle_world)) +
         robot_loc + rot_bl_to_world * laser_offset;
}

// Copies an Odometry msg, keeping only the planar (x, y, yaw) entries of the 6x6 covariances.
inline nav_msgs::msg::Odometry projectOdometryTo2D(const nav_msgs::msg::Odometry & msg)
{
  nav_msgs::msg::Odometry msg_2d{};
  msg_2d.header = msg.header;
  msg_2d.child_frame_id = msg.child_frame_id;
  msg_2d.pose.pose = msg.pose.pose;
  msg_2d.twist.twist = msg.twist.twist;

  msg_2d.pose.covariance[0] = msg.pose.covariance[0];
  msg_2d.pose.covariance[1] = msg.pose.covariance[1];
  msg_2d.pose.covariance[5] = msg.pose.covariance[5];
  msg_2d.pose.covariance[6] = msg.pose.covariance[6];
  msg_2d.pose.covariance[7] = msg.pose.covariance[7];
  msg_2d.pose.covariance[11] = msg.pose.covariance[11];
  msg_2d.pose.covariance[30] = msg.pose.covariance[30];
  msg_2d.pose.covariance[31] = msg.pose.covariance[31];
  msg_2d.pose.covariance[35] = msg.pose.covariance[35];

  msg_2d.twist.covariance[0] = msg.twist.covariance[0];
  msg_2d.twist.covariance[1] = msg.twist.covariance[1];
  msg_2d.twist.covariance[5] = msg.twist.covariance[5];
  msg_2d.twist.covariance[6] = msg.twist.covariance[6];
  msg_2d.twist.covariance[7] = msg.twist.covariance[7];
  msg_2d.twist.covariance[11] = msg.twist.covariance[11];
  msg_2d.twist.covariance[30] = msg.twist.covariance[30];
  msg_2d.twist.covariance[31] = msg.twist.covariance[31];
  msg_2d.twist.covariance[35] = msg.twist.covariance[35];
  return msg_2d;
}

}  // namespace ghost_localization
