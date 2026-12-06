// Integration tests for the ball colour classifier node. Recorded colour sensor readings are
// published on the node's input topic and the classified BallColor is checked on <input>/class.

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include <ghost_msgs/msg/ball_color.hpp>
#include <ghost_msgs/msg/color_sensor_state.hpp>
#include <ghost_sensing/ball_color_classifier.hpp>

using ghost_msgs::msg::BallColor;
using ghost_msgs::msg::ColorSensorState;
using ghost_sensing::BallColorClassifier;
using namespace std::chrono_literals;

namespace
{

const char * INPUT_TOPIC = "test_ball_color/sensor";
const char * OUTPUT_TOPIC = "test_ball_color/sensor/class";

ColorSensorState makeReading(const std::string & name, uint16_t r, uint16_t g, uint16_t b)
{
  ColorSensorState msg;
  msg.name = name;
  msg.r = r;
  msg.g = g;
  msg.b = b;
  msg.lux = 0;
  msg.cct = 0;
  return msg;
}

}  // namespace

class BallColorClassifierTest : public ::testing::Test
{
protected:
  // Starts ROS with the given parameter overrides (applied to every node in the context).
  void startNodes(const std::vector<std::string> & params = {})
  {
    std::vector<std::string> args{"test_ball_color_classifier", "--ros-args",
      "-p", std::string("input_topic:=") + INPUT_TOPIC};
    for (const auto & p : params) {
      args.push_back("-p");
      args.push_back(p);
    }
    std::vector<const char *> argv;
    for (const auto & a : args) {
      argv.push_back(a.c_str());
    }
    rclcpp::init(static_cast<int>(argv.size()), argv.data());

    classifier_ = std::make_shared<BallColorClassifier>();
    helper_ = std::make_shared<rclcpp::Node>("ball_color_test_helper");
    pub_ = helper_->create_publisher<ColorSensorState>(INPUT_TOPIC, rclcpp::SensorDataQoS());
    sub_ = helper_->create_subscription<BallColor>(
      OUTPUT_TOPIC, 10, [this](const BallColor::SharedPtr msg) {received_.push_back(*msg);});
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(classifier_);
    executor_->add_node(helper_);
  }

  void TearDown() override
  {
    executor_.reset();
    sub_.reset();
    pub_.reset();
    helper_.reset();
    classifier_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  // Publishes a reading (re-sending while unanswered, the input is best-effort) and returns the
  // classification published for it, matched by sensor name.
  uint8_t classify(uint16_t r, uint16_t g, uint16_t b)
  {
    std::string name = "sample_" + std::to_string(sample_id_++);
    auto msg = makeReading(name, r, g, b);
    auto start = std::chrono::steady_clock::now();
    auto last_send = start - 1s;
    while (std::chrono::steady_clock::now() - start < 10s) {
      if (std::chrono::steady_clock::now() - last_send > 500ms) {
        pub_->publish(msg);
        last_send = std::chrono::steady_clock::now();
      }
      executor_->spin_some(20ms);
      for (const auto & out : received_) {
        if (out.name == name) {
          return out.color;
        }
      }
      std::this_thread::sleep_for(5ms);
    }
    ADD_FAILURE() << "No classification received for r=" << r << " g=" << g << " b=" << b;
    return 255;
  }

  std::shared_ptr<BallColorClassifier> classifier_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<ColorSensorState>::SharedPtr pub_;
  rclcpp::Subscription<BallColor>::SharedPtr sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::vector<BallColor> received_;
  int sample_id_ = 0;
};

TEST_F(BallColorClassifierTest, RecordedBallReadingsWithDefaultThresholds)
{
  startNodes();
  // Readings representative of a red ball, a blue ball and an empty intake.
  EXPECT_EQ(classify(4200, 1300, 1900), BallColor::RED);
  EXPECT_EQ(classify(9800, 2400, 2100), BallColor::RED);
  EXPECT_EQ(classify(900, 1800, 3100), BallColor::BLUE);
  EXPECT_EQ(classify(1200, 3000, 5200), BallColor::BLUE);
  EXPECT_EQ(classify(2000, 2100, 2000), BallColor::UNSURE);
}

TEST_F(BallColorClassifierTest, SensorNameIsForwarded)
{
  startNodes();
  auto msg = makeReading("intake_left", 4200, 1300, 1900);
  auto start = std::chrono::steady_clock::now();
  while (received_.empty() && std::chrono::steady_clock::now() - start < 10s) {
    pub_->publish(msg);
    executor_->spin_some(50ms);
  }
  ASSERT_FALSE(received_.empty());
  EXPECT_EQ(received_.front().name, "intake_left");
  EXPECT_EQ(received_.front().color, BallColor::RED);
}

TEST_F(BallColorClassifierTest, RatioThresholdsAreInclusive)
{
  startNodes();
  // R/B exactly 1.4 -> RED, exactly 0.7 -> BLUE.
  EXPECT_EQ(classify(2800, 0, 2000), BallColor::RED);
  EXPECT_EQ(classify(1050, 0, 1500), BallColor::BLUE);
  // Just inside the unsure band on both sides.
  EXPECT_EQ(classify(2798, 0, 2000), BallColor::UNSURE);
  EXPECT_EQ(classify(1052, 0, 1500), BallColor::UNSURE);
}

TEST_F(BallColorClassifierTest, DimReadingsAreGatedToNone)
{
  startNodes();
  // Red ratio but max(r,g,b) below red_min_level (1500).
  EXPECT_EQ(classify(1499, 100, 500), BallColor::NONE);
  EXPECT_EQ(classify(1500, 100, 500), BallColor::RED);
  // Blue ratio but max(r,g,b) below blue_min_level (1500).
  EXPECT_EQ(classify(300, 200, 1499), BallColor::NONE);
  EXPECT_EQ(classify(300, 200, 1500), BallColor::BLUE);
}

TEST_F(BallColorClassifierTest, GreenCountsTowardsBrightnessButNotRatio)
{
  startNodes();
  // R/B is red, R alone is too dim, but green lifts max(r,g,b) above the gate.
  EXPECT_EQ(classify(1000, 1600, 500), BallColor::RED);
  // R/B is blue, B alone is too dim, green lifts it.
  EXPECT_EQ(classify(200, 1600, 1000), BallColor::BLUE);
  // Very bright green does not change an unsure ratio.
  EXPECT_EQ(classify(2000, 65535, 2000), BallColor::UNSURE);
}

TEST_F(BallColorClassifierTest, ZeroBlueChannelDoesNotDivideByZero)
{
  startNodes();
  EXPECT_EQ(classify(2000, 0, 0), BallColor::RED);
  EXPECT_EQ(classify(1000, 0, 0), BallColor::NONE);
  // All-dark reading: R/B = 0 falls in the blue band, gated to NONE.
  EXPECT_EQ(classify(0, 0, 0), BallColor::NONE);
}

TEST_F(BallColorClassifierTest, SaturatedChannels)
{
  startNodes();
  EXPECT_EQ(classify(65535, 0, 1), BallColor::RED);
  EXPECT_EQ(classify(1, 0, 65535), BallColor::BLUE);
  EXPECT_EQ(classify(65535, 65535, 65535), BallColor::UNSURE);
}

TEST_F(BallColorClassifierTest, ThresholdParametersOverrideDefaults)
{
  startNodes({"red_rb:=2.0", "blue_rb:=0.5", "red_min_level:=100", "blue_min_level:=5000"});
  // R/B = 1.5: red with the defaults, unsure with red_rb = 2.0.
  EXPECT_EQ(classify(3000, 0, 2000), BallColor::UNSURE);
  EXPECT_EQ(classify(4000, 0, 2000), BallColor::RED);
  // Dim red is accepted with the lowered red gate.
  EXPECT_EQ(classify(200, 0, 50), BallColor::RED);
  // R/B = 0.6: blue with the defaults, unsure with blue_rb = 0.5.
  EXPECT_EQ(classify(1800, 0, 3000), BallColor::UNSURE);
  // Blue ratio that passes the default gate but not blue_min_level = 5000.
  EXPECT_EQ(classify(1000, 0, 3000), BallColor::NONE);
  EXPECT_EQ(classify(1000, 0, 5000), BallColor::BLUE);
}
