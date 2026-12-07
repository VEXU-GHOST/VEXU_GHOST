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

#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ghost_localization/covariance_2d_publisher.hpp"
#include "ros_test_isolation.hpp"

using ghost_localization::Covariance2DPublisher;
using namespace std::chrono_literals;

namespace
{

void initWithArgs(const std::vector<std::string> & args)
{
  std::vector<std::string> argv{"test_covariance_2d_publisher"};
  argv.insert(argv.end(), args.begin(), args.end());
  ghost_localization_test::initIsolatedRos(argv);
}

bool spinUntil(
  rclcpp::Executor & executor, const std::function<bool()> & done,
  const std::function<void()> & each_iteration)
{
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (std::chrono::steady_clock::now() < deadline) {
    each_iteration();
    executor.spin_once(20ms);
    if (done()) {
      return true;
    }
  }
  return false;
}

}  // namespace

class Covariance2DPublisherTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(Covariance2DPublisherTest, throwsWhenNoInputTopics) {
  initWithArgs({});
  EXPECT_THROW(std::make_shared<Covariance2DPublisher>(), std::runtime_error);
}

TEST_F(Covariance2DPublisherTest, republishesEachInputWithPlanarCovariance) {
  initWithArgs({"--ros-args", "-p", "input_topic_names:=[/test_odom_a, /test_odom_b]"});
  auto node = std::make_shared<Covariance2DPublisher>();
  auto helper = std::make_shared<rclcpp::Node>("covariance_2d_publisher_test_helper");

  auto pub_a = helper->create_publisher<nav_msgs::msg::Odometry>("/test_odom_a", 10);
  nav_msgs::msg::Odometry::SharedPtr out_a, out_b;
  auto sub_a = helper->create_subscription<nav_msgs::msg::Odometry>(
    "/test_odom_a/pose_2d", 10, [&](nav_msgs::msg::Odometry::SharedPtr msg) {out_a = msg;});
  auto sub_b = helper->create_subscription<nav_msgs::msg::Odometry>(
    "/test_odom_b/pose_2d", 10, [&](nav_msgs::msg::Odometry::SharedPtr msg) {out_b = msg;});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(helper);

  nav_msgs::msg::Odometry in;
  in.header.frame_id = "odom";
  in.child_frame_id = "base_link";
  in.pose.pose.position.x = 1.5;
  in.pose.pose.position.y = -0.5;
  in.pose.pose.orientation.w = 1.0;
  in.twist.twist.linear.x = 0.2;
  for (std::size_t i = 0; i < 36; i++) {
    in.pose.covariance[i] = 1.0 + i;
    in.twist.covariance[i] = -1.0 - i;
  }

  ASSERT_TRUE(spinUntil(executor, [&]() {return out_a != nullptr;}, [&]() {pub_a->publish(in);}));

  EXPECT_EQ("odom", out_a->header.frame_id);
  EXPECT_EQ("base_link", out_a->child_frame_id);
  EXPECT_EQ(in.pose.pose, out_a->pose.pose);
  EXPECT_EQ(in.twist.twist, out_a->twist.twist);
  for (std::size_t idx : {0, 1, 5, 6, 7, 11, 30, 31, 35}) {
    EXPECT_DOUBLE_EQ(in.pose.covariance[idx], out_a->pose.covariance[idx]) << idx;
    EXPECT_DOUBLE_EQ(in.twist.covariance[idx], out_a->twist.covariance[idx]) << idx;
  }
  for (std::size_t idx : {2, 3, 4, 8, 14, 21, 28, 29, 34}) {
    EXPECT_DOUBLE_EQ(0.0, out_a->pose.covariance[idx]) << idx;
    EXPECT_DOUBLE_EQ(0.0, out_a->twist.covariance[idx]) << idx;
  }

  // Topics are independent: nothing was sent on /test_odom_b.
  EXPECT_EQ(nullptr, out_b);
}
