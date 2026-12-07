// Integration tests for the IMU filter node. Recorded IMU samples are published on the node's
// input topic; the filtered (bias-removed, base_link-rotated) IMU and the debug markers are checked.

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "eigen3/Eigen/Geometry"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <ghost_sensing/imu_filter_node.hpp>

using ghost_sensing::IMUFilterNode;
using sensor_msgs::msg::Imu;
using visualization_msgs::msg::MarkerArray;
using namespace std::chrono_literals;

namespace
{

const char * INPUT_TOPIC = "test_imu_filter/raw";
const char * OUTPUT_TOPIC = "test_imu_filter/filtered";

constexpr double TOL = 1e-9;

// Bias, covariance and mounting values from config/imu_filter_node.yaml.
const Eigen::Vector3d CFG_ACCEL_BIAS(-0.136218, -9.42483, -2.90318);
const Eigen::Vector3d CFG_GYRO_BIAS(-0.0050632, 0.00207869, -0.000868592);
const std::vector<double> CFG_ACCEL_COV{
  9.92618e-05, 1.36598e-06, 2.8624e-07,
  1.36598e-06, 0.000103017, 1.27159e-06,
  2.8624e-07, 1.27159e-06, 0.000110698};
const std::vector<double> CFG_GYRO_COV{
  4.09332e-06, 1.38296e-06, -2.18034e-07,
  1.38296e-06, 1.59246e-05, -4.90858e-07,
  -2.18034e-07, -4.90858e-07, 2.57037e-06};

Eigen::Matrix3d rotationFromEulerDegrees(double roll, double pitch, double yaw)
{
  const double d2r = M_PI / 180.0;
  Eigen::Quaterniond q = Eigen::AngleAxisd(yaw * d2r, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch * d2r, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll * d2r, Eigen::Vector3d::UnitX());
  return q.matrix();
}

std::string vecParam(const std::string & name, const std::vector<double> & v)
{
  std::string s = name + ":=[";
  for (size_t i = 0; i < v.size(); i++) {
    char buf[64];
    snprintf(buf, sizeof(buf), "%.17g", v[i]);
    s += buf;
    s += (i + 1 < v.size()) ? "," : "]";
  }
  return s;
}

std::string dblParam(const std::string & name, double v)
{
  char buf[64];
  snprintf(buf, sizeof(buf), "%.17g", v);
  return name + ":=" + buf;
}

std::vector<std::string> configParams()
{
  return {
    dblParam("accel_bias_x", CFG_ACCEL_BIAS.x()),
    dblParam("accel_bias_y", CFG_ACCEL_BIAS.y()),
    dblParam("accel_bias_z", CFG_ACCEL_BIAS.z()),
    dblParam("gyro_bias_x", CFG_GYRO_BIAS.x()),
    dblParam("gyro_bias_y", CFG_GYRO_BIAS.y()),
    dblParam("gyro_bias_z", CFG_GYRO_BIAS.z()),
    vecParam("accel_covariance", CFG_ACCEL_COV),
    vecParam("gyro_covariance", CFG_GYRO_COV),
    "sensor_roll:=-110.0",
    "sensor_pitch:=0.0",
    "sensor_yaw:=-90.0",
    "heading_covariance:=0.1",
  };
}

Imu makeImu(const Eigen::Vector3d & accel, const Eigen::Vector3d & gyro, int tag)
{
  Imu msg;
  msg.header.frame_id = "imu_link";
  msg.linear_acceleration.x = accel.x();
  msg.linear_acceleration.y = accel.y();
  msg.linear_acceleration.z = accel.z();
  msg.angular_velocity.x = gyro.x();
  msg.angular_velocity.y = gyro.y();
  msg.angular_velocity.z = gyro.z();
  // Orientation is passed through untouched; use it to tag each sample.
  msg.orientation.w = 0.5;
  msg.orientation.x = static_cast<double>(tag);
  msg.orientation.y = -0.25;
  msg.orientation.z = 0.125;
  return msg;
}

Eigen::Vector3d accelOf(const Imu & m)
{
  return {m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z};
}

Eigen::Vector3d gyroOf(const Imu & m)
{
  return {m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z};
}

void expectVectorNear(const Eigen::Vector3d & actual, const Eigen::Vector3d & expected, double tol)
{
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(actual(i), expected(i), tol) << "component " << i;
  }
}

void expectCovarianceNear(
  const std::array<double, 9> & actual, const Eigen::Matrix3d & expected,
  double tol)
{
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      EXPECT_NEAR(actual[r * 3 + c], expected(r, c), tol) << "(" << r << "," << c << ")";
    }
  }
}

Eigen::Matrix3d flatToMatrix(const std::vector<double> & v)
{
  Eigen::Matrix3d m;
  m << v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8];
  return m;
}

// Hands out storage pre-filled with a non-zero byte pattern, so members the constructor leaves
// uninitialised read back as non-zero garbage instead of whatever the heap happened to hold.
template<typename T>
struct PoisonedAllocator
{
  using value_type = T;
  PoisonedAllocator() = default;
  template<typename U>
  PoisonedAllocator(const PoisonedAllocator<U> &) {}
  T * allocate(std::size_t n)
  {
    void * p = ::operator new(n * sizeof(T));
    std::memset(p, 0x5A, n * sizeof(T));
    return static_cast<T *>(p);
  }
  void deallocate(T * p, std::size_t) {::operator delete(p);}
  template<typename U>
  bool operator==(const PoisonedAllocator<U> &) const {return true;}
  template<typename U>
  bool operator!=(const PoisonedAllocator<U> &) const {return false;}
};

}  // namespace

class IMUFilterNodeTest : public ::testing::Test
{
protected:
  void initRos(const std::vector<std::string> & params)
  {
    std::vector<std::string> args{"test_imu_filter_node", "--ros-args",
      "-p", std::string("input_imu_topic:=") + INPUT_TOPIC,
      "-p", std::string("output_imu_topic:=") + OUTPUT_TOPIC};
    for (const auto & p : params) {
      args.push_back("-p");
      args.push_back(p);
    }
    std::vector<const char *> argv;
    for (const auto & a : args) {
      argv.push_back(a.c_str());
    }
    rclcpp::init(static_cast<int>(argv.size()), argv.data());
  }

  void startNodes(const std::vector<std::string> & params, bool poison_node_memory = false)
  {
    initRos(params);
    filter_ = poison_node_memory ?
      std::allocate_shared<IMUFilterNode>(PoisonedAllocator<IMUFilterNode>()) :
      std::make_shared<IMUFilterNode>();
    helper_ = std::make_shared<rclcpp::Node>("imu_filter_test_helper");
    pub_ = helper_->create_publisher<Imu>(INPUT_TOPIC, rclcpp::SensorDataQoS());
    sub_ = helper_->create_subscription<Imu>(
      OUTPUT_TOPIC, 100, [this](const Imu::SharedPtr msg) {received_.push_back(*msg);});
    gyro_viz_sub_ = helper_->create_subscription<MarkerArray>(
      "viz/imu_gyro", 100, [this](const MarkerArray::SharedPtr msg) {gyro_viz_.push_back(*msg);});
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(filter_);
    executor_->add_node(helper_);
  }

  void TearDown() override
  {
    executor_.reset();
    gyro_viz_sub_.reset();
    sub_.reset();
    pub_.reset();
    helper_.reset();
    filter_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  // Publishes one sample and waits for its filtered output. The input QoS is best-effort, so the
  // sample is re-sent if no answer arrives (generous interval to avoid double-counting).
  Imu filter(const Eigen::Vector3d & accel, const Eigen::Vector3d & gyro)
  {
    int tag = tag_++;
    auto msg = makeImu(accel, gyro, tag);
    auto start = std::chrono::steady_clock::now();
    auto last_send = start - 10s;
    while (std::chrono::steady_clock::now() - start < 15s) {
      if (std::chrono::steady_clock::now() - last_send > 3s) {
        pub_->publish(msg);
        last_send = std::chrono::steady_clock::now();
      }
      executor_->spin_some(20ms);
      for (const auto & out : received_) {
        if (out.orientation.x == static_cast<double>(tag)) {
          return out;
        }
      }
      std::this_thread::sleep_for(2ms);
    }
    ADD_FAILURE() << "No filtered IMU received for sample " << tag;
    return Imu{};
  }

  // Waits until discovery has matched the test publisher with the filter's subscription.
  void waitForConnection()
  {
    auto start = std::chrono::steady_clock::now();
    while (pub_->get_subscription_count() == 0 && std::chrono::steady_clock::now() - start < 10s) {
      executor_->spin_some(20ms);
    }
    ASSERT_GT(pub_->get_subscription_count(), 0u);
  }

  std::shared_ptr<IMUFilterNode> filter_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<Imu>::SharedPtr pub_;
  rclcpp::Subscription<Imu>::SharedPtr sub_;
  rclcpp::Subscription<MarkerArray>::SharedPtr gyro_viz_sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::vector<Imu> received_;
  std::vector<MarkerArray> gyro_viz_;
  int tag_ = 0;
};

TEST_F(IMUFilterNodeTest, ConfiguredBiasIsRemovedAndRotatedIntoBaseLink)
{
  startNodes(configParams());
  waitForConnection();
  const Eigen::Matrix3d R = rotationFromEulerDegrees(-110.0, 0.0, -90.0);

  // Recorded at rest with the robot rotating slowly about base_link z.
  const Eigen::Vector3d raw_accel(-0.1402, -9.4196, -2.8977);
  const Eigen::Vector3d raw_gyro(-0.0049, -0.2805, 0.7751);
  auto out = filter(raw_accel, raw_gyro);

  EXPECT_EQ(out.header.frame_id, "base_link");
  expectVectorNear(accelOf(out), R * (raw_accel - CFG_ACCEL_BIAS), TOL);
  expectVectorNear(gyroOf(out), R * (raw_gyro - CFG_GYRO_BIAS), TOL);

  // Rotation preserves vector magnitude.
  EXPECT_NEAR(gyroOf(out).norm(), (raw_gyro - CFG_GYRO_BIAS).norm(), TOL);
}

TEST_F(IMUFilterNodeTest, CovarianceIsRotatedIntoBaseLink)
{
  startNodes(configParams());
  waitForConnection();
  const Eigen::Matrix3d R = rotationFromEulerDegrees(-110.0, 0.0, -90.0);
  auto out = filter(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

  const Eigen::Matrix3d accel_cov = R * flatToMatrix(CFG_ACCEL_COV) * R.transpose();
  const Eigen::Matrix3d gyro_cov = R * flatToMatrix(CFG_GYRO_COV) * R.transpose();
  expectCovarianceNear(out.linear_acceleration_covariance, accel_cov, 1e-15);
  expectCovarianceNear(out.angular_velocity_covariance, gyro_cov, 1e-15);

  // Rotation preserves the trace (total variance).
  double trace = out.angular_velocity_covariance[0] + out.angular_velocity_covariance[4] +
    out.angular_velocity_covariance[8];
  EXPECT_NEAR(trace, flatToMatrix(CFG_GYRO_COV).trace(), 1e-15);
}

TEST_F(IMUFilterNodeTest, OrientationIsPassedThroughWithHeadingCovariance)
{
  startNodes(configParams());
  waitForConnection();
  auto out = filter(Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d::Zero());
  EXPECT_DOUBLE_EQ(out.orientation.w, 0.5);
  EXPECT_DOUBLE_EQ(out.orientation.y, -0.25);
  EXPECT_DOUBLE_EQ(out.orientation.z, 0.125);
  for (int i = 0; i < 8; i++) {
    EXPECT_EQ(out.orientation_covariance[i], 0.0) << i;
  }
  EXPECT_DOUBLE_EQ(out.orientation_covariance[8], 0.1);
}

TEST_F(IMUFilterNodeTest, YawMountingMapsSensorAxesToBaseLinkAxes)
{
  // Sensor rotated +90 deg about z: sensor x is base_link y, sensor y is base_link -x.
  startNodes(
    {"sensor_yaw:=90.0", "accel_covariance:=[1.0,1.0,1.0]",
      "gyro_covariance:=[1.0,1.0,1.0]"});
  waitForConnection();
  auto out = filter(Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.0, 2.0, 3.0));
  expectVectorNear(accelOf(out), Eigen::Vector3d(0.0, 1.0, 0.0), TOL);
  expectVectorNear(gyroOf(out), Eigen::Vector3d(-2.0, 0.0, 3.0), TOL);
}

TEST_F(IMUFilterNodeTest, LengthThreeCovarianceIsTreatedAsDiagonal)
{
  startNodes({"accel_covariance:=[0.1,0.2,0.3]", "gyro_covariance:=[0.4,0.5,0.6]"});
  waitForConnection();
  auto out = filter(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  Eigen::Matrix3d accel = Eigen::Vector3d(0.1, 0.2, 0.3).asDiagonal();
  Eigen::Matrix3d gyro = Eigen::Vector3d(0.4, 0.5, 0.6).asDiagonal();
  expectCovarianceNear(out.linear_acceleration_covariance, accel, 1e-15);
  expectCovarianceNear(out.angular_velocity_covariance, gyro, 1e-15);
}

// BUG: load_covariance checks covariance.size() (always 9 for a Matrix3d) instead of
// covar_flat.size(), so any length other than 3 is accepted and mapped as 3x3, reading past the
// end of the parameter vector; the invalid_argument branch is unreachable.
TEST_F(IMUFilterNodeTest, DISABLED_InvalidCovarianceLengthThrows)
{
  initRos({"accel_covariance:=[0.1,0.2,0.3,0.4]", "gyro_covariance:=[0.4,0.5,0.6]"});
  EXPECT_THROW(std::make_shared<IMUFilterNode>(), std::invalid_argument);
}

TEST_F(IMUFilterNodeTest, MissingCovarianceParameterThrows)
{
  initRos({"gyro_covariance:=[0.4,0.5,0.6]"});
  EXPECT_ANY_THROW(std::make_shared<IMUFilterNode>());
}

TEST_F(IMUFilterNodeTest, GyroMarkersShowRawSensorAxes)
{
  startNodes(configParams());
  waitForConnection();
  const Eigen::Vector3d raw_gyro(0.3, -0.6, 0.9);
  filter(Eigen::Vector3d::Zero(), raw_gyro);
  auto start = std::chrono::steady_clock::now();
  while (gyro_viz_.empty() && std::chrono::steady_clock::now() - start < 10s) {
    executor_->spin_some(20ms);
  }
  ASSERT_FALSE(gyro_viz_.empty());
  const auto & markers = gyro_viz_.back().markers;
  ASSERT_EQ(markers.size(), 3u);
  for (int i = 0; i < 3; i++) {
    const auto & m = markers[i];
    EXPECT_EQ(m.id, 10 + i);
    EXPECT_EQ(m.header.frame_id, "base_link");
    ASSERT_EQ(m.points.size(), 2u);
    EXPECT_EQ(m.points[0].x, 0.0);
    EXPECT_EQ(m.points[0].y, 0.0);
    EXPECT_EQ(m.points[0].z, 0.0);
    Eigen::Vector3d tip(m.points[1].x, m.points[1].y, m.points[1].z);
    Eigen::Vector3d expected = Eigen::Vector3d::Zero();
    expected(i) = raw_gyro(i);
    expectVectorNear(tip, expected, TOL);
    // Arrow colour encodes the axis: x red, y green, z blue.
    EXPECT_FLOAT_EQ(m.color.r, i == 0 ? 1.0f : 0.0f);
    EXPECT_FLOAT_EQ(m.color.g, i == 1 ? 1.0f : 0.0f);
    EXPECT_FLOAT_EQ(m.color.b, i == 2 ? 1.0f : 0.0f);
    EXPECT_FLOAT_EQ(m.color.a, 1.0f);
  }
}

namespace
{

struct CalibrationData
{
  std::vector<Eigen::Vector3d> accel;
  std::vector<Eigen::Vector3d> gyro;
};

// Stationary samples: constant bias plus seeded Gaussian noise.
CalibrationData makeStationarySamples(int n)
{
  std::mt19937 gen(42);
  std::normal_distribution<double> accel_noise(0.0, 0.01);
  std::normal_distribution<double> gyro_noise(0.0, 0.002);
  CalibrationData d;
  for (int i = 0; i < n; i++) {
    d.accel.emplace_back(
      CFG_ACCEL_BIAS.x() + accel_noise(gen), CFG_ACCEL_BIAS.y() + accel_noise(gen),
      CFG_ACCEL_BIAS.z() + accel_noise(gen));
    d.gyro.emplace_back(
      CFG_GYRO_BIAS.x() + gyro_noise(gen), CFG_GYRO_BIAS.y() + gyro_noise(gen),
      CFG_GYRO_BIAS.z() + gyro_noise(gen));
  }
  return d;
}

Eigen::Vector3d mean(const std::vector<Eigen::Vector3d> & s)
{
  Eigen::Vector3d m = Eigen::Vector3d::Zero();
  for (const auto & v : s) {
    m += v;
  }
  return m / static_cast<double>(s.size());
}

Eigen::Matrix3d sampleCovariance(const std::vector<Eigen::Vector3d> & s, const Eigen::Vector3d & m)
{
  Eigen::Matrix3d c = Eigen::Matrix3d::Zero();
  for (const auto & v : s) {
    c += (v - m) * (v - m).transpose();
  }
  return c / static_cast<double>(s.size() - 1);
}

}  // namespace

TEST_F(IMUFilterNodeTest, CalibrationEstimatesBiasAndCovarianceFromInitialSamples)
{
  // 1.0 s at 10 Hz -> the first 10 samples are used for calibration.
  startNodes(
    {"calculate_bias:=true", "calculate_covariance:=true", "calibration_time:=1.0",
      "sensor_frequency:=10.0", "sensor_yaw:=-90.0", "sensor_roll:=-110.0"});
  waitForConnection();
  const Eigen::Matrix3d R = rotationFromEulerDegrees(-110.0, 0.0, -90.0);
  auto data = makeStationarySamples(10);

  // While calibrating, no bias is removed yet.
  for (int i = 0; i < 10; i++) {
    auto out = filter(data.accel[i], data.gyro[i]);
    expectVectorNear(accelOf(out), R * data.accel[i], TOL);
    expectVectorNear(gyroOf(out), R * data.gyro[i], TOL);
  }

  const Eigen::Vector3d accel_bias = mean(data.accel);
  const Eigen::Vector3d gyro_bias = mean(data.gyro);
  const Eigen::Vector3d raw_accel(0.2, -9.3, -2.7);
  const Eigen::Vector3d raw_gyro(0.01, -0.02, 0.5);
  auto out = filter(raw_accel, raw_gyro);
  expectVectorNear(accelOf(out), R * (raw_accel - accel_bias), 1e-9);
  expectVectorNear(gyroOf(out), R * (raw_gyro - gyro_bias), 1e-9);
  expectCovarianceNear(
    out.linear_acceleration_covariance,
    R * sampleCovariance(data.accel, accel_bias) * R.transpose(), 1e-12);
  expectCovarianceNear(
    out.angular_velocity_covariance,
    R * sampleCovariance(data.gyro, gyro_bias) * R.transpose(), 1e-12);

  // A stationary sample at the estimated bias filters to zero.
  auto zero = filter(accel_bias, gyro_bias);
  expectVectorNear(accelOf(zero), Eigen::Vector3d::Zero(), 1e-9);
  expectVectorNear(gyroOf(zero), Eigen::Vector3d::Zero(), 1e-9);
}

TEST_F(IMUFilterNodeTest, CalibrationWithConfiguredBiasOnlyEstimatesCovariance)
{
  std::vector<std::string> params{"calculate_bias:=false", "calculate_covariance:=true",
    "calibration_time:=1.0", "sensor_frequency:=10.0"};
  for (const auto & p : configParams()) {
    if (p.rfind("accel_bias", 0) == 0 || p.rfind("gyro_bias", 0) == 0) {
      params.push_back(p);
    }
  }
  startNodes(params);
  waitForConnection();
  auto data = makeStationarySamples(10);
  for (int i = 0; i < 10; i++) {
    auto out = filter(data.accel[i], data.gyro[i]);
    // Configured bias is applied from the first sample.
    expectVectorNear(gyroOf(out), data.gyro[i] - CFG_GYRO_BIAS, TOL);
  }
  auto out = filter(CFG_ACCEL_BIAS, CFG_GYRO_BIAS);
  expectVectorNear(gyroOf(out), Eigen::Vector3d::Zero(), TOL);
  // Spread is measured around the configured bias, not the sample mean.
  expectCovarianceNear(
    out.angular_velocity_covariance, sampleCovariance(data.gyro, CFG_GYRO_BIAS), 1e-12);
}

// BUG: m_calibration_time is an int, so a fractional calibration_time is truncated
// (0.5 s -> 0 s). With zero calibration samples the bias becomes 0/0 = NaN and every
// filtered output is NaN.
TEST_F(IMUFilterNodeTest, DISABLED_FractionalCalibrationTimeIsHonoured)
{
  // 0.5 s at 20 Hz -> should calibrate on the first 10 samples.
  startNodes(
    {"calculate_bias:=true", "calculate_covariance:=true", "calibration_time:=0.5",
      "sensor_frequency:=20.0"});
  waitForConnection();
  auto data = makeStationarySamples(10);
  for (int i = 0; i < 10; i++) {
    auto out = filter(data.accel[i], data.gyro[i]);
    expectVectorNear(gyroOf(out), data.gyro[i], TOL);
  }
  auto out = filter(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  expectVectorNear(gyroOf(out), -mean(data.gyro), 1e-9);
}

// BUG: with calculate_covariance=true the base_link covariance matrices are never initialised
// before calibration finishes (Eigen::Matrix3d is uninitialised by default), so every message
// published during calibration carries indeterminate covariance values. The node is built in
// pattern-filled storage so the result does not depend on what the heap held before.
TEST_F(IMUFilterNodeTest, DISABLED_CovarianceIsZeroWhileCalibrating)
{
  startNodes(
    {"calculate_bias:=true", "calculate_covariance:=true", "calibration_time:=1.0",
      "sensor_frequency:=10.0"},
    true);
  waitForConnection();
  auto data = makeStationarySamples(3);
  for (int i = 0; i < 3; i++) {
    auto out = filter(data.accel[i], data.gyro[i]);
    for (int k = 0; k < 9; k++) {
      EXPECT_EQ(out.angular_velocity_covariance[k], 0.0);
      EXPECT_EQ(out.linear_acceleration_covariance[k], 0.0);
    }
  }
}
