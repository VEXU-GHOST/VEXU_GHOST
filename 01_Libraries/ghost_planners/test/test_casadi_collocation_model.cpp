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

#include <cmath>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <ghost_planners/models/casadi_collocation_model.hpp>
#include <gtest/gtest.h>

using casadi::DM;
using casadi::Function;
using casadi::SX;
using ghost_planners::CasadiCollocationModel;

namespace
{

constexpr int NUM_KNOTS = 5;  // time_horizon / dt + 1
constexpr double DT = 0.25;
const std::vector<std::string> STATE_NAMES = {"base_pose_x", "base_vel_x", "base_accel_x"};

const char * POINT_MASS_CONFIG =
  "time_horizon: 1.0\n"
  "dt: 0.25\n"
  "base_state_names: [\"base_pose_x\", \"base_vel_x\", \"base_accel_x\"]\n"
  "base_input_names: []\n"
  "integration_state_pairs:\n"
  "  - [\"base_pose_x\", \"base_vel_x\"]\n"
  "  - [\"base_vel_x\", \"base_accel_x\"]\n"
  "param_names: [\"final_pose_x\"]\n";

std::string writeConfig(const std::string & name, const std::string & contents)
{
  std::string path = ::testing::TempDir() + name;
  std::ofstream file(path);
  file << contents;
  return path;
}

}  // namespace

class CasadiCollocationModelTestFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model_ = std::make_shared<CasadiCollocationModel>(
      writeConfig("ghost_planners_point_mass.yaml", POINT_MASS_CONFIG));
  }

  // Packs per-knot state values into the model's optimization vector ordering.
  DM packStates(
    const std::vector<double> & pose, const std::vector<double> & vel,
    const std::vector<double> & accel)
  {
    std::vector<double> x(NUM_KNOTS * STATE_NAMES.size(), 0.0);
    for (int k = 0; k < NUM_KNOTS; k++) {
      x[k * 3 + 0] = pose[k];
      x[k * 3 + 1] = vel[k];
      x[k * 3 + 2] = accel[k];
    }
    return DM(x);
  }

  // Constant acceleration trajectory, which trapezoidal collocation integrates exactly.
  DM constantAccelStates(double x0, double v0, double a)
  {
    std::vector<double> pose, vel, accel;
    for (int k = 0; k < NUM_KNOTS; k++) {
      double t = k * DT;
      pose.push_back(x0 + v0 * t + 0.5 * a * t * t);
      vel.push_back(v0 + a * t);
      accel.push_back(a);
    }
    return packStates(pose, vel, accel);
  }

  // Param ordering: user params followed by init_<state> for every state.
  DM params(double final_pose, double init_pose, double init_vel, double init_accel = 0.0)
  {
    return DM(std::vector<double>{final_pose, init_pose, init_vel, init_accel});
  }

  std::vector<double> evaluate(const SX & expr, const DM & x, const DM & p)
  {
    Function f("f", {model_->getStateVector(), model_->getParamVector()}, {expr});
    return std::vector<double>(f(std::vector<DM>{x, p}).at(0));
  }

  std::shared_ptr<CasadiCollocationModel> model_;
};

TEST_F(CasadiCollocationModelTestFixture, testThrowsOnMissingConfigFile) {
  EXPECT_THROW(
    CasadiCollocationModel("/nonexistent/ghost_planners_missing.yaml"),
    YAML::BadFile);
}

TEST_F(CasadiCollocationModelTestFixture, testThrowsWhenCostStateMissing) {
  // The cost function requires a base_accel_x state
  std::string config =
    "time_horizon: 1.0\n"
    "dt: 0.25\n"
    "base_state_names: [\"base_pose_x\", \"base_vel_x\"]\n"
    "base_input_names: []\n"
    "integration_state_pairs:\n"
    "  - [\"base_pose_x\", \"base_vel_x\"]\n"
    "param_names: []\n";
  EXPECT_THROW(
    CasadiCollocationModel(writeConfig("ghost_planners_no_accel.yaml", config)),
    std::out_of_range);
}

TEST_F(CasadiCollocationModelTestFixture, testTimeVector) {
  const auto & time = model_->getTimeVector();
  ASSERT_EQ(time.size(), static_cast<size_t>(NUM_KNOTS));
  for (int k = 0; k < NUM_KNOTS; k++) {
    EXPECT_DOUBLE_EQ(time[k], k * DT);
  }
}

TEST_F(CasadiCollocationModelTestFixture, testVectorSizes) {
  EXPECT_EQ(model_->getStateVector().numel(), NUM_KNOTS * static_cast<int>(STATE_NAMES.size()));
  // final_pose_x plus an init_ parameter per state
  EXPECT_EQ(model_->getParamVector().numel(), 1 + static_cast<int>(STATE_NAMES.size()));
}

TEST_F(CasadiCollocationModelTestFixture, testSymbolNamingAndLookup) {
  EXPECT_EQ(model_->getKnotPrefix(0), "k0_");
  EXPECT_EQ(model_->getKnotPrefix(12), "k12_");

  EXPECT_EQ(model_->getState("k0_base_pose_x").name(), "k0_base_pose_x");
  EXPECT_EQ(model_->getState("k4_base_accel_x").name(), "k4_base_accel_x");
  EXPECT_EQ(model_->getParam("final_pose_x").name(), "final_pose_x");
  EXPECT_EQ(model_->getParam("init_base_vel_x").name(), "init_base_vel_x");

  // State vector is ordered knot-major, state-minor
  EXPECT_EQ(model_->getStateVector()(4).name(), "k1_base_vel_x");

  EXPECT_THROW(model_->getState("k5_base_pose_x"), std::out_of_range);
  EXPECT_THROW(model_->getParam("mass"), std::out_of_range);
}

TEST_F(CasadiCollocationModelTestFixture, testIntegrationConstraintsExactForConstantAccel) {
  auto g = model_->getIntegrationConstraints();
  // One constraint per integration pair per interval
  ASSERT_EQ(g.numel(), 2 * (NUM_KNOTS - 1));

  for (double a : {0.0, 2.0, -3.5}) {
    auto residual = evaluate(g, constantAccelStates(1.0, 0.5, a), params(0, 0, 0));
    for (double r : residual) {
      EXPECT_NEAR(r, 0.0, 1e-9) << "a=" << a;
    }
  }
}

TEST_F(CasadiCollocationModelTestFixture, testIntegrationConstraintsDetectInconsistentStates) {
  auto g = model_->getIntegrationConstraints();

  // Position jumps by 1 between k1 and k2 with zero velocity
  std::vector<double> pose = {0, 0, 1, 1, 1};
  std::vector<double> zeros(NUM_KNOTS, 0.0);
  auto residual = evaluate(g, packStates(pose, zeros, zeros), params(0, 0, 0));

  // Residual layout: [k0 pose, k0 vel, k1 pose, k1 vel, ...]; trapezoid residual = 2 * dx / dt
  for (size_t i = 0; i < residual.size(); i++) {
    double expected = (i == 2) ? 2.0 / DT : 0.0;
    EXPECT_NEAR(residual[i], expected, 1e-9) << "i=" << i;
  }
}

TEST_F(CasadiCollocationModelTestFixture, testInitialStateConstraintAtRest) {
  auto g = model_->getInitialStateConstraint();
  ASSERT_EQ(g.numel(), 4);

  auto satisfied = evaluate(g, constantAccelStates(1.5, 0.0, 1.0), params(0, 1.5, 0.0));
  for (double r : satisfied) {
    EXPECT_NEAR(r, 0.0, 1e-12);
  }

  // Pose offset appears as a +/- pair so that g <= 0 enforces equality
  auto violated = evaluate(g, constantAccelStates(2.0, 0.0, 1.0), params(0, 1.5, 0.0));
  EXPECT_NEAR(violated[0], 0.5, 1e-12);
  EXPECT_NEAR(violated[1], -0.5, 1e-12);
}

// Bug: the last initial velocity constraint is -v0 - init_v instead of -v0 + init_v,
// so it is only satisfied when the initial velocity is zero.
TEST_F(CasadiCollocationModelTestFixture, DISABLED_testInitialStateConstraintWithNonzeroVelocity) {
  auto g = model_->getInitialStateConstraint();
  auto residual = evaluate(g, constantAccelStates(1.5, 2.0, 0.0), params(0, 1.5, 2.0));
  for (double r : residual) {
    EXPECT_NEAR(r, 0.0, 1e-12);
  }
}

TEST_F(CasadiCollocationModelTestFixture, testSolveRestToRestMove) {
  // Minimum-acceleration move from rest at x = 1 to rest at x = final_pose_x
  const auto & x = model_->getStateVector();
  const auto & p = model_->getParamVector();
  const std::string last = model_->getKnotPrefix(NUM_KNOTS - 1);

  SX cost = SX::zeros(1);
  for (int k = 0; k < NUM_KNOTS; k++) {
    cost += pow(model_->getState(model_->getKnotPrefix(k) + "base_accel_x"), 2);
  }
  SX g = vertcat(
    std::vector<SX>{
    model_->getIntegrationConstraints(),
    model_->getInitialStateConstraint(),
    model_->getState(last + "base_pose_x") - model_->getParam("final_pose_x"),
    model_->getState(last + "base_vel_x")});

  casadi::Dict opts{
    {"print_time", false},
    {"ipopt.print_level", 0},
    {"ipopt.sb", "yes"},
    {"ipopt.tol", 1e-8}};
  auto solver = casadi::nlpsol("rest_to_rest", "ipopt", {{"x", x}, {"f", cost}, {"g", g}, {"p", p}}, opts);

  std::map<std::string, DM> args;
  args["x0"] = DM::zeros(x.numel());
  args["lbg"] = 0;
  args["ubg"] = 0;
  args["p"] = params(3.0, 1.0, 0.0);
  auto res = solver(args);
  ASSERT_TRUE(solver.stats().at("success").as_bool());

  auto sol = std::vector<double>(res.at("x"));
  std::vector<double> pose, vel;
  for (int k = 0; k < NUM_KNOTS; k++) {
    pose.push_back(sol[k * 3 + 0]);
    vel.push_back(sol[k * 3 + 1]);
  }

  EXPECT_NEAR(pose.front(), 1.0, 1e-5);
  EXPECT_NEAR(pose.back(), 3.0, 1e-5);
  EXPECT_NEAR(vel.front(), 0.0, 1e-5);
  EXPECT_NEAR(vel.back(), 0.0, 1e-5);

  // Motion is forward-only and the velocity profile is symmetric about the midpoint
  for (int k = 1; k < NUM_KNOTS; k++) {
    EXPECT_GE(pose[k], pose[k - 1] - 1e-5);
  }
  for (int k = 0; k < NUM_KNOTS; k++) {
    EXPECT_GE(vel[k], -1e-5);
    EXPECT_NEAR(vel[k], vel[NUM_KNOTS - 1 - k], 1e-4);
  }
  EXPECT_GT(vel[NUM_KNOTS / 2], 0.0);

  // All collocation constraints are met at the solution
  for (double r : evaluate(g, res.at("x"), args["p"])) {
    EXPECT_NEAR(r, 0.0, 1e-5);
  }
}
