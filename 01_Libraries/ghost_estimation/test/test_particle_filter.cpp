#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "eigen3/Eigen/Dense"
#include "ghost_estimation/particle_filter/particle_filter.hpp"
#include "gtest/gtest.h"

using Eigen::Vector2f;
using particle_filter::Particle;
using particle_filter::ParticleFilter;
using particle_filter::ParticleFilterConfig;

namespace
{

constexpr float kHalf = 2.0;

// Distance from (x, y) inside the box [-kHalf, kHalf]^2 to the wall along angle a.
float rangeInBox(float x, float y, float a)
{
  const float c = std::cos(a);
  const float s = std::sin(a);
  float best = 1e9;
  if (std::fabs(c) > 1e-6) {
    best = std::min(best, ((c > 0 ? kHalf : -kHalf) - x) / c);
  }
  if (std::fabs(s) > 1e-6) {
    best = std::min(best, ((s > 0 ? kHalf : -kHalf) - y) / s);
  }
  return best;
}

ParticleFilterConfig makeConfig()
{
  ParticleFilterConfig c{};
  c.world_frame = "map";
  c.num_particles = 100;
  c.initial_update_cycles = 0;
  c.init_mode = 0;
  c.max_update_yaw_velocity = 1.0;
  c.max_update_tilt_velocity = 1.0;
  c.min_update_dist = 0.1;
  c.min_update_angle = 0.1;
  c.sigma_observation = 0.05;
  c.gamma = 0.5;
  c.dist_short = 0.5;
  c.dist_long = 0.5;
  c.range_min = 0.05;
  c.range_max = 10.0;
  c.resize_factor = 1.0;
  c.resample_frequency = 1;
  c.use_skip_range = false;
  return c;
}

}  // namespace

class TestParticleFilter : public ::testing::Test
{
protected:
  void SetUp() override
  {
    map_path_ = ::testing::TempDir() + "ghost_estimation_test_pf_map.txt";
    std::ofstream out(map_path_);
    // Square field with one angled obstacle that breaks the symmetry.
    out << "-2,-2,2,-2\n2,-2,2,2\n2,2,-2,2\n-2,2,-2,-2\n";
    config_ = makeConfig();
  }

  void TearDown() override
  {
    std::remove(map_path_.c_str());
  }

  std::vector<float> scanInBox(float x, float y, float theta, int n, float amin, float amax)
  {
    std::vector<float> ranges(n);
    for (int i = 0; i < n; i++) {
      ranges[i] = rangeInBox(x, y, theta + amin + (amax - amin) * i / n);
    }
    return ranges;
  }

  std::string map_path_;
  ParticleFilterConfig config_;
};

TEST_F(TestParticleFilter, testInitializeGaussianZeroSigmaIsExact) {
  config_.num_particles = 25;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0.5, -0.25), 0.3);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(25u, particles.size());
  for (const Particle & p : particles) {
    EXPECT_FLOAT_EQ(0.5, p.loc.x());
    EXPECT_FLOAT_EQ(-0.25, p.loc.y());
    EXPECT_FLOAT_EQ(0.3, p.angle);
    EXPECT_DOUBLE_EQ(1.0 / 25.0, p.weight);
  }
  EXPECT_EQ(4u, pf.GetMap().lines.size());
}

TEST_F(TestParticleFilter, testInitializeGaussianStatistics) {
  config_.num_particles = 4000;
  config_.init_x_sigma = 0.2;
  config_.init_y_sigma = 0.1;
  config_.init_r_sigma = 0.05;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(1.0, -1.0), 0.5);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(4000u, particles.size());
  double mx = 0, my = 0, mr = 0;
  for (const Particle & p : particles) {
    mx += p.loc.x();
    my += p.loc.y();
    mr += p.angle;
  }
  mx /= particles.size();
  my /= particles.size();
  mr /= particles.size();
  double vx = 0, vy = 0, vr = 0;
  for (const Particle & p : particles) {
    vx += std::pow(p.loc.x() - mx, 2);
    vy += std::pow(p.loc.y() - my, 2);
    vr += std::pow(p.angle - mr, 2);
  }
  EXPECT_NEAR(1.0, mx, 0.02);
  EXPECT_NEAR(-1.0, my, 0.01);
  EXPECT_NEAR(0.5, mr, 0.005);
  EXPECT_NEAR(0.2, std::sqrt(vx / particles.size()), 0.02);
  EXPECT_NEAR(0.1, std::sqrt(vy / particles.size()), 0.01);
  EXPECT_NEAR(0.05, std::sqrt(vr / particles.size()), 0.005);
}

TEST_F(TestParticleFilter, testInitializeUniformGrid) {
  config_.init_mode = 1;
  config_.init_spatial_tolerance_m = 0.5;
  config_.init_particles_per_tolerance = 1;
  config_.init_angles_per_position = 3;
  config_.init_uniform_center_x = 0.0;
  config_.init_uniform_center_y = 1.0;
  config_.init_uniform_width = 4.0;
  config_.init_uniform_height = 2.0;
  config_.init_r_sigma = 0.0;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(100.0, 100.0), -0.7);  // reset xy is ignored
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  // spacing 0.5 -> 8 x 4 cells x 3 angles
  ASSERT_EQ(96u, particles.size());
  for (const Particle & p : particles) {
    EXPECT_DOUBLE_EQ(1.0 / 96.0, p.weight);
    EXPECT_FLOAT_EQ(-0.7, p.angle);
    // Cell centers: x in {-1.75, ..., 1.75}, y in {0.25, ..., 1.75}
    const float ix = (p.loc.x() + 2.0) / 0.5 - 0.5;
    const float iy = p.loc.y() / 0.5 - 0.5;
    EXPECT_NEAR(std::round(ix), ix, 1e-4);
    EXPECT_NEAR(std::round(iy), iy, 1e-4);
    EXPECT_GE(p.loc.x(), -2.0);
    EXPECT_LE(p.loc.x(), 2.0);
    EXPECT_GE(p.loc.y(), 0.0);
    EXPECT_LE(p.loc.y(), 2.0);
  }
}

TEST_F(TestParticleFilter, testInitializeUniformGridClampsDegenerateConfig) {
  config_.init_mode = 1;
  config_.init_spatial_tolerance_m = 10.0;
  config_.init_particles_per_tolerance = 0;  // clamped to 1
  config_.init_angles_per_position = 0;      // clamped to 1
  config_.init_uniform_width = 4.0;
  config_.init_uniform_height = 4.0;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(1u, particles.size());
  EXPECT_NEAR(0.0, particles[0].loc.norm(), 1e-6);
}

TEST_F(TestParticleFilter, testBaseLinkToSensorFrame) {
  config_.laser_offset_x = 0.1;
  config_.laser_offset_y = 0.2;
  ParticleFilter pf(config_);
  Vector2f s = pf.BaseLinkToSensorFrame(Vector2f(1.0, 2.0), 0.0);
  EXPECT_NEAR(1.1, s.x(), 1e-6);
  EXPECT_NEAR(2.2, s.y(), 1e-6);
  s = pf.BaseLinkToSensorFrame(Vector2f(1.0, 2.0), M_PI / 2);
  EXPECT_NEAR(0.8, s.x(), 1e-6);
  EXPECT_NEAR(2.1, s.y(), 1e-6);
  s = pf.BaseLinkToSensorFrame(Vector2f(0.0, 0.0), M_PI);
  EXPECT_NEAR(-0.1, s.x(), 1e-6);
  EXPECT_NEAR(-0.2, s.y(), 1e-6);
}

TEST_F(TestParticleFilter, testRobustObservationLikelihood) {
  ParticleFilter pf(config_);
  // Outside sensor range -> ignored
  EXPECT_DOUBLE_EQ(0.0, pf.GetRobustObservationLikelihood(0.01, 1.0, 0.5, 0.7));
  EXPECT_DOUBLE_EQ(0.0, pf.GetRobustObservationLikelihood(11.0, 1.0, 0.5, 0.7));
  // Within band -> raw error
  EXPECT_NEAR(0.2, pf.GetRobustObservationLikelihood(1.2, 1.0, 0.5, 0.7), 1e-9);
  EXPECT_NEAR(-0.3, pf.GetRobustObservationLikelihood(0.7, 1.0, 0.5, 0.7), 1e-9);
  // Much shorter / longer than expected -> clamped
  EXPECT_DOUBLE_EQ(0.5, pf.GetRobustObservationLikelihood(0.2, 1.0, 0.5, 0.7));
  EXPECT_DOUBLE_EQ(0.7, pf.GetRobustObservationLikelihood(5.0, 1.0, 0.5, 0.7));
}

// BUG: GetPredictedPointCloud resizes scan to uninitialized Eigen::Vector2f elements
// (particle_filter.cpp:78) and returns early when vertical_lines_ or horizontal_lines_
// is empty (particle_filter.cpp:93), leaving scan unpopulated instead of max-range rays.
TEST_F(TestParticleFilter, DISABLED_testPredictedPointCloudEmptyMapIsMaxRange) {
  ParticleFilter pf(config_);
  std::vector<Vector2f> scan(10, Vector2f(0.0f, 0.0f));
  pf.GetPredictedPointCloud(Vector2f(0, 0), 0.0, 10, 0.05, 10.0, -M_PI, M_PI, &scan);
  ASSERT_EQ(10u, scan.size());
  for (size_t i = 0; i < scan.size(); i++) {
    const float a = -M_PI + (2.0 * M_PI) * i / 10.0;
    EXPECT_NEAR(10.0 * std::cos(a), scan[i].x(), 1e-3) << "ray " << i;
    EXPECT_NEAR(10.0 * std::sin(a), scan[i].y(), 1e-3) << "ray " << i;
  }
}

TEST_F(TestParticleFilter, testPredictedPointCloudSquareRoom) {
  config_.laser_offset_x = 0.1;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  const int n = 40;
  const float amin = -M_PI + 0.03;
  const float amax = M_PI + 0.03;
  struct Pose { float x; float y; float t; };
  for (const Pose & pose : {Pose{0.0, 0.0, 0.0}, Pose{0.6, -0.35, 0.3}, Pose{-1.2, 1.1, -2.0}}) {
    std::vector<Vector2f> cloud;
    pf.GetPredictedPointCloud(Vector2f(pose.x, pose.y), pose.t, n, 0.05, 10.0, amin, amax, &cloud);
    ASSERT_EQ(static_cast<size_t>(n), cloud.size());
    const Vector2f s = pf.BaseLinkToSensorFrame(Vector2f(pose.x, pose.y), pose.t);
    for (int i = 0; i < n; i++) {
      const float a = pose.t + amin + (amax - amin) * i / n;
      const float expected = rangeInBox(s.x(), s.y(), a);
      EXPECT_NEAR(expected, (cloud[i] - s).norm(), 2e-3) << "pose x=" << pose.x << " ray " << i;
      // Point lies on the ray direction
      EXPECT_NEAR(std::cos(a) * expected, cloud[i].x() - s.x(), 2e-3);
      EXPECT_NEAR(std::sin(a) * expected, cloud[i].y() - s.y(), 2e-3);
    }
  }
}

TEST_F(TestParticleFilter, testPredictedPointCloudResizeFactor) {
  config_.resize_factor = 4.0;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  std::vector<Vector2f> cloud;
  pf.GetPredictedPointCloud(Vector2f(0, 0), 0.0, 40, 0.05, 10.0, 0.0, 2 * M_PI, &cloud);
  ASSERT_EQ(10u, cloud.size());
  // i = 0 -> angle 0 -> east wall, i = 5 -> angle pi -> west wall
  EXPECT_NEAR(2.0, cloud[0].x(), 2e-3);
  EXPECT_NEAR(-2.0, cloud[5].x(), 2e-3);
}

TEST_F(TestParticleFilter, testPredictedPointCloudAngledWall) {
  std::ofstream out(map_path_);
  out << "-2,-2,2,-2\n2,-2,2,2\n2,2,-2,2\n-2,2,-2,-2\n1,-1,1.5,1\n";
  out.close();
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  std::vector<Vector2f> cloud;
  pf.GetPredictedPointCloud(Vector2f(0, 0), 0.0, 4, 0.05, 10.0, 0.0, 2 * M_PI, &cloud);
  ASSERT_EQ(4u, cloud.size());
  // Ray along +x hits the angled wall at x = 1.25 before the east wall.
  EXPECT_NEAR(1.25, cloud[0].x(), 2e-3);
  EXPECT_NEAR(0.0, cloud[0].y(), 2e-3);
  EXPECT_NEAR(2.0, cloud[1].y(), 2e-3);
  EXPECT_NEAR(-2.0, cloud[2].x(), 2e-3);
  EXPECT_NEAR(-2.0, cloud[3].y(), 2e-3);
}

TEST_F(TestParticleFilter, testUpdateWeightsTruePoseHighest) {
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  const int n = 60;
  const float amin = -M_PI;
  const float amax = M_PI;
  const std::vector<float> ranges = scanInBox(0.3, -0.2, 0.1, n, amin, amax);
  Particle truth{Vector2f(0.3, -0.2), 0.1, 0.0};
  Particle near{Vector2f(0.35, -0.2), 0.1, 0.0};
  Particle far{Vector2f(-0.5, 0.6), 0.1, 0.0};
  pf.Update(ranges, 0.05, 10.0, amin, amax, &truth);
  pf.Update(ranges, 0.05, 10.0, amin, amax, &near);
  pf.Update(ranges, 0.05, 10.0, amin, amax, &far);
  EXPECT_NEAR(0.0, truth.weight, 1e-2);
  EXPECT_LE(near.weight, 0.0);
  EXPECT_GT(truth.weight, near.weight);
  EXPECT_GT(near.weight, far.weight);
}

TEST_F(TestParticleFilter, testUpdateSkipRangeIgnoresMaskedRays) {
  config_.use_skip_range = true;
  config_.skip_index_min = 0;
  config_.skip_index_max = 1000;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  const std::vector<float> ranges(30, 0.5);  // totally inconsistent with any pose
  Particle p{Vector2f(0.0, 0.0), 0.0, 123.0};
  pf.Update(ranges, 0.05, 10.0, -M_PI, M_PI, &p);
  EXPECT_DOUBLE_EQ(0.0, p.weight);
}

TEST_F(TestParticleFilter, testPredictNoiselessMotion) {
  // All k = 0 -> deterministic odometry propagation in each particle's own frame.
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(0, 0), 0.0, 0.5},
    Particle{Vector2f(1, 1), static_cast<float>(M_PI / 2), 0.5}});
  // Turn in place to 90 deg, then drive 1m forward along odom +y (robot forward).
  pf.Predict(Vector2f(0, 0), M_PI / 2);
  pf.Predict(Vector2f(0, 1), M_PI / 2);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(2u, particles.size());
  EXPECT_NEAR(M_PI / 2, particles[0].angle, 1e-5);
  EXPECT_NEAR(0.0, particles[0].loc.x(), 1e-5);
  EXPECT_NEAR(1.0, particles[0].loc.y(), 1e-5);
  EXPECT_NEAR(M_PI, particles[1].angle, 1e-5);
  EXPECT_NEAR(0.0, particles[1].loc.x(), 1e-5);
  EXPECT_NEAR(1.0, particles[1].loc.y(), 1e-5);
  EXPECT_DOUBLE_EQ(0.5, particles[0].weight);
}

TEST_F(TestParticleFilter, testPredictZeroMotionNoChange) {
  config_.k1 = config_.k5 = config_.k9 = 0.5;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  pf.SetParticlesForTesting({Particle{Vector2f(0.2, 0.3), 0.4, 1.0}});
  pf.Predict(Vector2f(0, 0), 0.0);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  EXPECT_FLOAT_EQ(0.2, particles[0].loc.x());
  EXPECT_FLOAT_EQ(0.3, particles[0].loc.y());
  EXPECT_FLOAT_EQ(0.4, particles[0].angle);
}

TEST_F(TestParticleFilter, testPredictNoiseScalesWithMotion) {
  config_.k1 = 0.1;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  std::vector<Particle> init(3000, Particle{Vector2f(0, 0), 0.0, 1.0 / 3000});
  pf.SetParticlesForTesting(init);
  pf.Predict(Vector2f(1.0, 0.0), 0.0);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  double mx = 0, vx = 0;
  for (const Particle & p : particles) {
    mx += p.loc.x();
    EXPECT_FLOAT_EQ(0.0, p.loc.y());
    EXPECT_FLOAT_EQ(0.0, p.angle);
  }
  mx /= particles.size();
  for (const Particle & p : particles) {
    vx += std::pow(p.loc.x() - mx, 2);
  }
  EXPECT_NEAR(1.0, mx, 0.01);
  EXPECT_NEAR(0.1, std::sqrt(vx / particles.size()), 0.01);
}

TEST_F(TestParticleFilter, testResampleConcentratesOnHeavyParticle) {
  ParticleFilter pf(config_);
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(0, 0), 0.0, 0.0},
    Particle{Vector2f(1, 0), 0.0, 0.0},
    Particle{Vector2f(2, 0), 0.5, 1.0},
    Particle{Vector2f(3, 0), 0.0, 0.0}});
  pf.Resample();
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(4u, particles.size());
  for (const Particle & p : particles) {
    EXPECT_FLOAT_EQ(2.0, p.loc.x());
    EXPECT_FLOAT_EQ(0.5, p.angle);
    EXPECT_DOUBLE_EQ(0.25, p.weight);
  }
}

TEST_F(TestParticleFilter, testResampleProportionalToWeight) {
  ParticleFilter pf(config_);
  std::vector<Particle> init;
  for (int i = 0; i < 1000; i++) {
    init.push_back(Particle{Vector2f(i < 500 ? 0.0 : 1.0, 0), 0.0, i < 500 ? 3.0 : 1.0});
  }
  pf.SetParticlesForTesting(init);
  pf.Resample();
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(1000u, particles.size());
  int heavy = 0;
  for (const Particle & p : particles) {
    heavy += (p.loc.x() == 0.0);
  }
  EXPECT_NEAR(750, heavy, 50);
}

TEST_F(TestParticleFilter, testLowVarianceResampleSystematicProportions) {
  ParticleFilter pf(config_);
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(0, 0), 0.1, 1.0},
    Particle{Vector2f(1, 0), 0.2, 3.0},
    Particle{Vector2f(2, 0), 0.3, 0.0},
    Particle{Vector2f(3, 0), 0.4, 4.0}});
  pf.LowVarianceResample(80);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(80u, particles.size());
  int counts[4] = {0, 0, 0, 0};
  for (const Particle & p : particles) {
    EXPECT_DOUBLE_EQ(1.0 / 80.0, p.weight);
    const int idx = static_cast<int>(std::round(p.loc.x()));
    ASSERT_GE(idx, 0);
    ASSERT_LE(idx, 3);
    counts[idx]++;
  }
  EXPECT_EQ(10, counts[0]);
  EXPECT_EQ(30, counts[1]);
  EXPECT_EQ(0, counts[2]);
  EXPECT_EQ(40, counts[3]);
}

TEST_F(TestParticleFilter, testLowVarianceResampleShrinkAndGrow) {
  ParticleFilter pf(config_);
  // Shrink: 20 particles -> 8 particles with 3:1 weight ratio.
  std::vector<Particle> fat;
  for (int i = 0; i < 20; i++) {
    fat.push_back(Particle{Vector2f(i < 10 ? 0.0 : 1.0, 0.0), 0.0, i < 10 ? 3.0 : 1.0});
  }
  pf.SetParticlesForTesting(fat);
  pf.LowVarianceResample(8);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(8u, particles.size());
  int at_zero = 0;
  for (const Particle & p : particles) {
    EXPECT_DOUBLE_EQ(1.0 / 8.0, p.weight);
    at_zero += (p.loc.x() == 0.0);
  }
  EXPECT_EQ(6, at_zero);

  // Grow: 2 particles -> 12 particles with 1:3 weight ratio.
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(2.0, 0.0), 0.0, 1.0},
    Particle{Vector2f(3.0, 0.0), 0.0, 3.0}});
  pf.LowVarianceResample(12);
  pf.GetParticles(&particles);
  ASSERT_EQ(12u, particles.size());
  int at_two = 0;
  for (const Particle & p : particles) {
    EXPECT_DOUBLE_EQ(1.0 / 12.0, p.weight);
    at_two += (p.loc.x() == 2.0);
  }
  EXPECT_EQ(3, at_two);

  // weight_sum_ was reset to 1.0, so GetLocation returns the exact mean of the grown cloud.
  Vector2f loc(0, 0);
  float angle = 0.0;
  std::array<double, 36> cov;
  pf.GetLocation(&loc, &angle, &cov);
  EXPECT_NEAR(2.75, loc.x(), 1e-5);
}

TEST_F(TestParticleFilter, testGetLocationWeightedMean) {
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);  // sets weight_sum_ = 1
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(1, 1), 0.2, 0.25},
    Particle{Vector2f(-1, 1), 0.2, 0.25},
    Particle{Vector2f(1, -1), -0.2, 0.25},
    Particle{Vector2f(-1, -1), -0.2, 0.25}});
  Vector2f loc(0, 0);
  float angle = 1.0;
  std::array<double, 36> cov;
  pf.GetLocation(&loc, &angle, &cov);
  EXPECT_NEAR(0.0, loc.x(), 1e-6);
  EXPECT_NEAR(0.0, loc.y(), 1e-6);
  EXPECT_NEAR(0.0, angle, 1e-6);
  // Only x, y and yaw diagonal terms are populated.
  for (int i = 0; i < 36; i++) {
    if (i != 0 && i != 7 && i != 35) {
      EXPECT_DOUBLE_EQ(0.0, cov[i]) << i;
    }
  }
  EXPECT_NEAR(0.25, cov[0], 1e-6);
  EXPECT_NEAR(0.25, cov[7], 1e-6);
  EXPECT_NEAR(0.01, cov[35], 1e-6);
}

TEST_F(TestParticleFilter, testGetLocationCircularAngleMean) {
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(0, 0), static_cast<float>(M_PI - 0.1), 0.5},
    Particle{Vector2f(0, 0), static_cast<float>(-M_PI + 0.1), 0.5}});
  Vector2f loc(0, 0);
  float angle = 0.0;
  std::array<double, 36> cov;
  pf.GetLocation(&loc, &angle, &cov);
  EXPECT_NEAR(M_PI, std::fabs(angle), 1e-5);
  EXPECT_GT(cov[35], 0.0);
  EXPECT_LT(cov[35], 0.02);
}

// BUG: GetLocation divides the weighted squared deviations by particles_.size() instead of
// weight_sum_, so with normalized weights the reported variance is N times too small.
TEST_F(TestParticleFilter, DISABLED_testGetLocationCovarianceIsWeightedVariance) {
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  pf.SetParticlesForTesting(
  {
    Particle{Vector2f(1, 0), 0.1, 0.25},
    Particle{Vector2f(-1, 0), -0.1, 0.25},
    Particle{Vector2f(1, 0), 0.1, 0.25},
    Particle{Vector2f(-1, 0), -0.1, 0.25}});
  Vector2f loc(0, 0);
  float angle = 0.0;
  std::array<double, 36> cov;
  pf.GetLocation(&loc, &angle, &cov);
  EXPECT_NEAR(1.0, cov[0], 1e-6);
  EXPECT_NEAR(0.0, cov[7], 1e-6);
  EXPECT_NEAR(0.01, cov[35], 1e-6);
}

TEST_F(TestParticleFilter, testObserveLaserSkippedWithoutMotion) {
  config_.init_x_sigma = 0.3;
  config_.init_y_sigma = 0.3;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  std::vector<Particle> before, after;
  pf.GetParticles(&before);
  pf.ObserveLaser(scanInBox(0, 0, 0, 30, -M_PI, M_PI), 0.05, 10.0, -M_PI, M_PI);
  pf.GetParticles(&after);
  ASSERT_EQ(before.size(), after.size());
  for (size_t i = 0; i < before.size(); i++) {
    EXPECT_EQ(before[i].loc, after[i].loc);
    EXPECT_DOUBLE_EQ(before[i].weight, after[i].weight);
  }
}

TEST_F(TestParticleFilter, testObserveLaserSkippedWhenSpinning) {
  config_.initial_update_cycles = 5;
  config_.init_x_sigma = 0.3;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  pf.setYawAngularVelocity(2.0);  // above max_update_yaw_velocity
  std::vector<Particle> before, after;
  pf.GetParticles(&before);
  pf.ObserveLaser(scanInBox(0, 0, 0, 30, -M_PI, M_PI), 0.05, 10.0, -M_PI, M_PI);
  pf.GetParticles(&after);
  for (size_t i = 0; i < before.size(); i++) {
    EXPECT_EQ(before[i].loc, after[i].loc);
  }
  pf.setYawAngularVelocity(0.0);
  pf.setTiltAngularVelocity(2.0);  // above max_update_tilt_velocity
  pf.ObserveLaser(scanInBox(0, 0, 0, 30, -M_PI, M_PI), 0.05, 10.0, -M_PI, M_PI);
  pf.GetParticles(&after);
  for (size_t i = 0; i < before.size(); i++) {
    EXPECT_EQ(before[i].loc, after[i].loc);
  }
}

TEST_F(TestParticleFilter, testObserveLaserForcedUpdatesConverge) {
  const float tx = 0.4;
  const float ty = -0.3;
  const float tt = 0.05;
  config_.num_particles = 300;
  config_.init_x_sigma = 0.3;
  config_.init_y_sigma = 0.3;
  config_.init_r_sigma = 0.05;
  config_.initial_update_cycles = 3;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  const int n = 60;
  const std::vector<float> ranges = scanInBox(tx, ty, tt, n, -M_PI, M_PI);
  for (int i = 0; i < 3; i++) {
    pf.ObserveLaser(ranges, 0.05, 10.0, -M_PI, M_PI);
  }
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(300u, particles.size());
  Vector2f loc(0, 0);
  float angle = 0.0;
  std::array<double, 36> cov;
  pf.GetLocation(&loc, &angle, &cov);
  EXPECT_NEAR(tx, loc.x(), 0.1);
  EXPECT_NEAR(ty, loc.y(), 0.1);
  EXPECT_NEAR(tt, angle, 0.05);
}

TEST_F(TestParticleFilter, testObserveLaserCollapsesGlobalInitCloud) {
  const float tx = -0.6;
  const float ty = 0.9;
  config_.num_particles = 50;
  config_.init_mode = 1;
  config_.init_spatial_tolerance_m = 0.25;
  config_.init_particles_per_tolerance = 1;
  config_.init_angles_per_position = 2;
  config_.init_uniform_width = 3.0;
  config_.init_uniform_height = 3.0;
  config_.init_r_sigma = 0.02;
  config_.initial_update_cycles = 2;
  ParticleFilter pf(config_);
  pf.Initialize(map_path_, Vector2f(0, 0), 0.0);
  std::vector<Particle> particles;
  pf.GetParticles(&particles);
  ASSERT_EQ(12u * 12u * 2u, particles.size());
  const std::vector<float> ranges = scanInBox(tx, ty, 0.0, 60, -M_PI, M_PI);
  // First forced cycle keeps the fat cloud, the last collapses to num_particles.
  pf.ObserveLaser(ranges, 0.05, 10.0, -M_PI, M_PI);
  pf.GetParticles(&particles);
  EXPECT_EQ(12u * 12u * 2u, particles.size());
  pf.ObserveLaser(ranges, 0.05, 10.0, -M_PI, M_PI);
  pf.GetParticles(&particles);
  ASSERT_EQ(50u, particles.size());
  for (const Particle & p : particles) {
    EXPECT_DOUBLE_EQ(1.0 / 50.0, p.weight);
    EXPECT_NEAR(tx, p.loc.x(), 0.25);
    EXPECT_NEAR(ty, p.loc.y(), 0.25);
  }
}
