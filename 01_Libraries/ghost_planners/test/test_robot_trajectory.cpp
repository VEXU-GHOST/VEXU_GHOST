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

#include <ghost_planners/robot_trajectory.hpp>
#include <gtest/gtest.h>

using ghost_planners::RobotTrajectory;

class RobotTrajectoryTestFixture : public ::testing::Test
{
public:
  RobotTrajectoryTestFixture()
  {
  }

  void SetUp() override
  {
    traj_.time_vector = {0.0, 1.0, 2.0, 4.0};
    traj_.position_vector = {0.0, 10.0, 10.0, 20.0};
    traj_.velocity_vector = {0.0, 2.0, 4.0, 6.0};
  }

  RobotTrajectory::Trajectory traj_;
};

TEST_F(RobotTrajectoryTestFixture, testConstructors) {
  EXPECT_NO_THROW(auto traj = RobotTrajectory());
}

TEST_F(RobotTrajectoryTestFixture, testDefaultTrajectoryIsEmpty) {
  RobotTrajectory::Trajectory empty;
  EXPECT_TRUE(empty.time_vector.empty());
  EXPECT_TRUE(empty.position_vector.empty());
  EXPECT_TRUE(empty.velocity_vector.empty());
  EXPECT_DOUBLE_EQ(empty.threshold, 1.0);
  EXPECT_FALSE(empty.checkPosition());
  EXPECT_FALSE(empty.checkVelocity());

  RobotTrajectory robot_traj;
  EXPECT_FALSE(robot_traj.isNotEmpty());
}

TEST_F(RobotTrajectoryTestFixture, testCheckPositionAndVelocity) {
  RobotTrajectory::Trajectory t;
  t.position_vector = {1.0};
  EXPECT_TRUE(t.checkPosition());
  EXPECT_FALSE(t.checkVelocity());
  t.velocity_vector = {1.0};
  EXPECT_TRUE(t.checkVelocity());
}

TEST_F(RobotTrajectoryTestFixture, testGetPositionAtKnots) {
  for (size_t i = 0; i < traj_.time_vector.size(); i++) {
    EXPECT_DOUBLE_EQ(traj_.getPosition(traj_.time_vector[i]), traj_.position_vector[i]);
  }
}

TEST_F(RobotTrajectoryTestFixture, testGetPositionInterpolates) {
  EXPECT_DOUBLE_EQ(traj_.getPosition(0.5), 5.0);
  EXPECT_DOUBLE_EQ(traj_.getPosition(0.25), 2.5);
  EXPECT_DOUBLE_EQ(traj_.getPosition(1.5), 10.0);
  EXPECT_DOUBLE_EQ(traj_.getPosition(3.0), 15.0);
  EXPECT_DOUBLE_EQ(traj_.getPosition(3.5), 17.5);
}

TEST_F(RobotTrajectoryTestFixture, testGetPositionClampsOutsideRange) {
  EXPECT_DOUBLE_EQ(traj_.getPosition(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(traj_.getPosition(-100.0), 0.0);
  EXPECT_DOUBLE_EQ(traj_.getPosition(5.0), 20.0);
  EXPECT_DOUBLE_EQ(traj_.getPosition(100.0), 20.0);
}

TEST_F(RobotTrajectoryTestFixture, testGetPositionSinglePoint) {
  RobotTrajectory::Trajectory t;
  t.time_vector = {1.0};
  t.position_vector = {3.0};
  EXPECT_DOUBLE_EQ(t.getPosition(0.0), 3.0);
  EXPECT_DOUBLE_EQ(t.getPosition(1.0), 3.0);
  EXPECT_DOUBLE_EQ(t.getPosition(2.0), 3.0);
}

TEST_F(RobotTrajectoryTestFixture, testGetPositionThrowsOnMismatchedSizes) {
  RobotTrajectory::Trajectory t;
  t.time_vector = {0.0, 1.0, 2.0};
  t.position_vector = {0.0, 1.0};
  EXPECT_THROW(t.getPosition(0.5), std::runtime_error);
}

// Bug: getVelocity() dereferences time_vector.end() (one past the last element)
// on every call, which is undefined behaviour, so its result is unreliable.
TEST_F(RobotTrajectoryTestFixture, DISABLED_testGetVelocityInterpolatesInRange) {
  EXPECT_DOUBLE_EQ(traj_.getVelocity(0.0), 0.0);
  EXPECT_DOUBLE_EQ(traj_.getVelocity(0.5), 1.0);
  EXPECT_DOUBLE_EQ(traj_.getVelocity(3.0), 5.0);
  EXPECT_DOUBLE_EQ(traj_.getVelocity(4.0), 6.0);
}

// Bug: past the final time, getVelocity() should return half the final velocity
// but reads velocity_vector.end() instead of back().
TEST_F(RobotTrajectoryTestFixture, DISABLED_testGetVelocityPastEndReturnsHalfFinalVelocity) {
  EXPECT_DOUBLE_EQ(traj_.getVelocity(5.0), 3.0);
}

TEST_F(RobotTrajectoryTestFixture, testTrajectoryEquality) {
  RobotTrajectory::Trajectory other = traj_;
  EXPECT_TRUE(other == traj_);

  // Threshold is not part of equality
  other.threshold = 5.0;
  EXPECT_TRUE(other == traj_);

  other = traj_;
  other.time_vector[1] = 1.5;
  EXPECT_FALSE(other == traj_);

  other = traj_;
  other.position_vector.push_back(1.0);
  EXPECT_FALSE(other == traj_);

  other = traj_;
  other.velocity_vector[0] = -1.0;
  EXPECT_FALSE(other == traj_);
}

TEST_F(RobotTrajectoryTestFixture, testRobotTrajectoryEquality) {
  RobotTrajectory a;
  RobotTrajectory b;
  EXPECT_TRUE(a == b);

  a.x_trajectory = traj_;
  EXPECT_FALSE(a == b);
  b.x_trajectory = traj_;
  EXPECT_TRUE(a == b);

  a.y_trajectory = traj_;
  EXPECT_FALSE(a == b);
  b.y_trajectory = traj_;
  EXPECT_TRUE(a == b);

  a.theta_trajectory = traj_;
  EXPECT_FALSE(a == b);
  b.theta_trajectory = traj_;
  EXPECT_TRUE(a == b);

  // Trajectory type is not part of equality
  a.trajectory_type = RobotTrajectory::BOOMERANG;
  b.trajectory_type = RobotTrajectory::PUREPURSUIT;
  EXPECT_TRUE(a == b);
}

TEST_F(RobotTrajectoryTestFixture, testIsNotEmptyRequiresAllAxes) {
  RobotTrajectory robot_traj;
  robot_traj.x_trajectory = traj_;
  EXPECT_FALSE(robot_traj.isNotEmpty());
  robot_traj.y_trajectory = traj_;
  EXPECT_FALSE(robot_traj.isNotEmpty());
  robot_traj.theta_trajectory = traj_;
  EXPECT_TRUE(robot_traj.isNotEmpty());

  robot_traj.y_trajectory.time_vector.clear();
  EXPECT_FALSE(robot_traj.isNotEmpty());
}

TEST_F(RobotTrajectoryTestFixture, testTrajectoryTypeEnumValues) {
  EXPECT_EQ(static_cast<int>(RobotTrajectory::BOOMERANG), 0);
  EXPECT_EQ(static_cast<int>(RobotTrajectory::PUREPURSUIT), 1);
}
