// Tests for the GPIO expander node: mapping of std_msgs/Int64 topics onto PCF8575 pins, using a
// file of recorded port bytes as the I2C bus. The node's poll() and callback() are driven directly
// so the wall timer never fires.

#include <chrono>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int64.hpp>

#include <ghost_io/gpio_expander.hpp>
#include "fake_i2c.hpp"

using fake_i2c::TempBus;
using ghost_io::GPIOExpander;
using std_msgs::msg::Int64;
using namespace std::chrono_literals;

namespace
{

const char * LEDS = "/test_gpio/leds";
const char * BUTTONS = "/test_gpio/buttons";

// Mirrors the layout of gpio_expander in base_ros_config.yaml.
std::string paramsYaml(const std::string & bus_path, const std::string & extra = "")
{
  return
    "gpio_expander:\n"
    "  ros__parameters:\n"
    "    system_i2c_bus_path: \"" + bus_path + "\"\n" + extra +
    "    gpio:\n"
    "      \"" + LEDS + "\":\n"
    "        pins: [10, 8, 9]\n"
    "        output: True\n"
    "      \"" + BUTTONS + "\":\n"
    "        pins: [2, 4, 7]\n"
    "        output: False\n"
    "      \"/test_gpio/no_pins\":\n"
    "        output: True\n";
}

Int64::SharedPtr int64(int64_t v)
{
  auto m = std::make_shared<Int64>();
  m->data = v;
  return m;
}

}  // namespace

class GPIOExpanderTest : public ::testing::Test
{
protected:
  void SetUp() override {fake_i2c::reset();}

  void initRos(const std::string & yaml)
  {
    char tmpl[] = "/tmp/gpio_params_XXXXXX";
    int fd = mkstemp(tmpl);
    ASSERT_GE(fd, 0);
    ::close(fd);
    params_path_ = tmpl;
    std::ofstream(params_path_) << yaml;
    std::vector<const char *> argv{"test_gpio_expander", "--ros-args", "--params-file",
      params_path_.c_str()};
    rclcpp::init(static_cast<int>(argv.size()), argv.data());
  }

  void TearDown() override
  {
    helper_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    if (!params_path_.empty()) {
      ::unlink(params_path_.c_str());
    }
  }

  std::shared_ptr<rclcpp::Node> helper_;
  std::string params_path_;
};

TEST_F(GPIOExpanderTest, OpensConfiguredBusAtDefaultAddress)
{
  TempBus bus(fake_i2c::recordedInputs({0x0000}));
  initRos(paramsYaml(bus.path()));
  auto node = std::make_shared<GPIOExpander>();
  EXPECT_EQ(fake_i2c::slaveCalls(), 1);
  EXPECT_EQ(fake_i2c::lastSlaveAddress(), 0x20);
  // The constructor polls once: all outputs released high.
  EXPECT_EQ(bus.writtenOutput(0), 0xFFFF);
}

TEST_F(GPIOExpanderTest, OutputValueIsWrittenActiveLowMsbFirst)
{
  TempBus bus(fake_i2c::recordedInputs(std::vector<uint16_t>(8, 0x0000)));
  initRos(paramsYaml(bus.path()));
  auto node = std::make_shared<GPIOExpander>();

  // pins [10, 8, 9]: bit 2 -> P10, bit 1 -> P8, bit 0 -> P9; a 1 bit drives the pin low.
  struct Case
  {
    int64_t value;
    uint16_t port;
  };
  const std::vector<Case> cases{
    {0b000, 0xFFFF},
    {0b001, 0xFDFF},   // P9 low
    {0b010, 0xFEFF},   // P8 low
    {0b100, 0xFBFF},   // P10 low
    {0b101, 0xF9FF},
    {0b111, 0xF8FF},
    {0b1000, 0xFFFF},  // bits beyond the device's pin count are ignored
  };
  for (size_t i = 0; i < cases.size(); i++) {
    node->callback(int64(cases[i].value), LEDS);
    node->poll();
    EXPECT_EQ(bus.writtenOutput(i + 1), cases[i].port) << "value " << cases[i].value;
  }
}

TEST_F(GPIOExpanderTest, InputPinsArePackedMsbFirstAndPublished)
{
  // pins [2, 4, 7]: P2 -> bit 2, P4 -> bit 1, P7 -> bit 0 (raw levels, not inverted).
  const uint16_t recorded = (1 << 2) | (1 << 7) | (1 << 9);   // P9 is not a button
  TempBus bus(fake_i2c::recordedInputs(std::vector<uint16_t>(200, recorded)));
  initRos(paramsYaml(bus.path()));
  auto node = std::make_shared<GPIOExpander>();

  helper_ = std::make_shared<rclcpp::Node>("gpio_test_helper");
  std::vector<int64_t> received;
  auto sub = helper_->create_subscription<Int64>(
    BUTTONS, 10, [&](const Int64::SharedPtr m) {received.push_back(m->data);});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(helper_);

  auto start = std::chrono::steady_clock::now();
  while (received.empty() && std::chrono::steady_clock::now() - start < 10s) {
    node->poll();
    exec.spin_some(20ms);
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_FALSE(received.empty());
  EXPECT_EQ(received.front(), 0b101);
}

TEST_F(GPIOExpanderTest, DevicesCreateTopicsByDirection)
{
  TempBus bus(fake_i2c::recordedInputs({0x0000}));
  initRos(paramsYaml(bus.path()));
  auto node = std::make_shared<GPIOExpander>();
  // Outputs subscribe, inputs publish; a device without pins is skipped.
  EXPECT_EQ(node->count_subscribers(LEDS), 1u);
  EXPECT_EQ(node->count_publishers(LEDS), 0u);
  EXPECT_EQ(node->count_publishers(BUTTONS), 1u);
  EXPECT_EQ(node->count_subscribers(BUTTONS), 0u);
  EXPECT_EQ(node->count_subscribers("/test_gpio/no_pins"), 0u);
  EXPECT_EQ(node->count_publishers("/test_gpio/no_pins"), 0u);
}

TEST_F(GPIOExpanderTest, MissingBusPathParameterThrows)
{
  initRos(
    "gpio_expander:\n"
    "  ros__parameters:\n"
    "    poll_rate_unused: 1\n");
  EXPECT_ANY_THROW(std::make_shared<GPIOExpander>());
  EXPECT_EQ(fake_i2c::slaveCalls(), 0);
}

// BUG: the node uses automatically_declare_parameters_from_overrides(true) and then calls
// declare_parameter("address") / declare_parameter("poll_frequency"), so supplying either in a
// params file throws ParameterAlreadyDeclaredException instead of configuring the node.
TEST_F(GPIOExpanderTest, DISABLED_AddressCanBeConfigured)
{
  TempBus bus(fake_i2c::recordedInputs({0x0000}));
  initRos(paramsYaml(bus.path(), "    address: 39\n    poll_frequency: 10.0\n"));
  std::shared_ptr<GPIOExpander> node;
  ASSERT_NO_THROW(node = std::make_shared<GPIOExpander>());
  EXPECT_EQ(fake_i2c::lastSlaveAddress(), 39);
}
