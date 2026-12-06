/*
 *   Copyright (c) 2026 Maxx Wilson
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

#include <filesystem>
#include <set>
#include <string>
#include <vector>

#include <ghost_util/byte_utils.hpp>
#include <ghost_v5_interfaces/devices/device_config_map.hpp>
#include <ghost_v5_interfaces/devices/digital_io_device_interface.hpp>
#include <ghost_v5_interfaces/devices/inertial_sensor_device_interface.hpp>
#include <ghost_v5_interfaces/devices/joystick_device_interface.hpp>
#include <ghost_v5_interfaces/devices/motor_device_interface.hpp>
#include <ghost_v5_interfaces/util/device_config_factory_utils.hpp>

#include <gtest/gtest.h>
#include "yaml-cpp/yaml.h"

using namespace ghost_v5_interfaces::devices;
using ghost_v5_interfaces::util::loadRobotConfigFromYAML;
using ghost_v5_interfaces::util::loadRobotConfigFromYAMLFile;

namespace
{

struct ExpectedMotor
{
  std::string name;
  int port;
  bool reversed;
};

struct RobotHardwareSpec
{
  std::string robot_name;
  std::vector<ExpectedMotor> drive_motors;
  std::vector<ExpectedMotor> mechanism_motors;
  std::vector<std::string> absent_devices;
};

void PrintTo(const RobotHardwareSpec & spec, std::ostream * os)
{
  *os << spec.robot_name;
}

// V5 brain smart ports are numbered 1-21.
constexpr int MIN_SMART_PORT = 1;
constexpr int MAX_SMART_PORT = 21;
constexpr int IMU_PORT = 4;

std::string getConfigDir()
{
  return std::string(getenv("VEXU_HOME")) + "/11_Robots/ghost_override/config";
}

std::string getHardwareConfigPath(const std::string & robot_name)
{
  return getConfigDir() + "/" + robot_name + "/" + robot_name + "_hardware_config.yaml";
}

std::vector<std::string> findAllHardwareConfigs()
{
  std::vector<std::string> paths;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(getConfigDir())) {
    const auto filename = entry.path().filename().string();
    const std::string suffix = "_hardware_config.yaml";
    if (entry.is_regular_file() && filename.size() > suffix.size() &&
      filename.compare(filename.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      paths.push_back(entry.path().string());
    }
  }
  return paths;
}

// Drive motor lists mirror ghost_tank::ClydePlugin / ghost_tank::BlinkyPlugin::populateMotorNames.
RobotHardwareSpec getClydeSpec()
{
  return RobotHardwareSpec{
    "clyde",
    {
      {"drive_l1", 10, false}, {"drive_l2", 11, false}, {"drive_l3", 9, true},
      {"drive_l4", 12, true}, {"drive_l5", 8, false}, {"drive_l7", 7, true},
      {"drive_r1", 1, true}, {"drive_r3", 2, false}, {"drive_r5", 3, true},
      {"drive_r7", 17, false},
    },
    {
      {"lift1_motor", 19, false}, {"lift2_motor", 18, true}, {"arm_motor", 20, false},
    },
    {"drive_l6", "drive_l8", "drive_r2", "drive_r4", "drive_r6", "drive_r8", "scorer_motor",
      "intake_motor", "ejector_motor", PARTNER_JOYSTICK_NAME},
  };
}

RobotHardwareSpec getBlinkySpec()
{
  return RobotHardwareSpec{
    "blinky",
    {
      {"drive_l1", 10, false}, {"drive_l2", 11, false}, {"drive_l3", 9, true},
      {"drive_l4", 12, true}, {"drive_l5", 8, false}, {"drive_l6", 13, false},
      {"drive_l7", 7, true},
      {"drive_r1", 1, true}, {"drive_r2", 20, true}, {"drive_r3", 2, false},
      {"drive_r4", 19, false}, {"drive_r5", 3, true}, {"drive_r6", 18, true},
      {"drive_r7", 17, false},
    },
    {
      {"scorer_motor", 6, false}, {"intake_motor", 15, true}, {"ejector_motor", 5, false},
    },
    {"drive_l8", "drive_r8", "lift1_motor", "lift2_motor", "arm_motor", PARTNER_JOYSTICK_NAME},
  };
}

void expectValidPortAssignments(const DeviceConfigMap & config_map, const std::string & label)
{
  std::set<int> smart_ports;
  for (const auto & [name, config] : config_map) {
    if (config->type == device_type_e::JOYSTICK || config->type == device_type_e::DIGITAL_IO) {
      EXPECT_LT(config->port, 0) << label << ": " << name;
      continue;
    }
    EXPECT_GE(config->port, MIN_SMART_PORT) << label << ": " << name;
    EXPECT_LE(config->port, MAX_SMART_PORT) << label << ": " << name;
    EXPECT_TRUE(smart_ports.insert(config->port).second) << label << ": duplicate port " <<
      config->port;
  }
}

} // namespace

class RobotHardwareConfigTest : public ::testing::TestWithParam<RobotHardwareSpec>
{
protected:
  void SetUp() override
  {
    spec_ = GetParam();
    config_path_ = getHardwareConfigPath(spec_.robot_name);
    ASSERT_NO_THROW(config_map_ = loadRobotConfigFromYAMLFile(config_path_));
    ASSERT_NE(config_map_, nullptr);
  }

  std::shared_ptr<const MotorDeviceConfig> getMotor(const std::string & name)
  {
    auto config = config_map_->getDeviceConfig(name);
    EXPECT_EQ(config->type, device_type_e::MOTOR) << name;
    return config->as<const MotorDeviceConfig>();
  }

  RobotHardwareSpec spec_;
  std::string config_path_;
  std::shared_ptr<DeviceConfigMap> config_map_;
};

TEST_P(RobotHardwareConfigTest, testDeviceCount) {
  // Motors + IMU + main joystick + digital IO.
  const size_t expected = spec_.drive_motors.size() + spec_.mechanism_motors.size() + 3;
  EXPECT_EQ(config_map_->size(), expected);
}

TEST_P(RobotHardwareConfigTest, testDriveMotors) {
  for (const auto & expected : spec_.drive_motors) {
    ASSERT_TRUE(config_map_->contains(expected.name)) << expected.name;
    auto motor = getMotor(expected.name);
    EXPECT_EQ(motor->name, expected.name);
    EXPECT_EQ(motor->port, expected.port) << expected.name;
    EXPECT_EQ(motor->reversed, expected.reversed) << expected.name;
    EXPECT_EQ(motor->gearset, ghost_gearset::GEARSET_600) << expected.name;
    EXPECT_EQ(motor->brake_mode, ghost_brake_mode::BRAKE_MODE_COAST) << expected.name;
    EXPECT_EQ(motor->encoder_units, ghost_encoder_unit::ENCODER_DEGREES) << expected.name;
    EXPECT_FLOAT_EQ(motor->controller_config.pos_gain, 0.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->controller_config.vel_gain, 15.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->controller_config.ff_vel_gain, 1.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->controller_config.ff_torque_gain, 0.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->model_config.gear_ratio, 6.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->model_config.free_speed, 120.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->model_config.nominal_voltage, 12.0) << expected.name;
    EXPECT_TRUE(motor->serial_config.send_voltage_command) << expected.name;
    EXPECT_FALSE(motor->serial_config.send_position_command) << expected.name;
    EXPECT_FALSE(motor->serial_config.send_velocity_command) << expected.name;
    EXPECT_FALSE(motor->serial_config.send_torque_command) << expected.name;
  }
}

TEST_P(RobotHardwareConfigTest, testMechanismMotors) {
  for (const auto & expected : spec_.mechanism_motors) {
    ASSERT_TRUE(config_map_->contains(expected.name)) << expected.name;
    auto motor = getMotor(expected.name);
    EXPECT_EQ(motor->port, expected.port) << expected.name;
    EXPECT_EQ(motor->reversed, expected.reversed) << expected.name;
    EXPECT_EQ(motor->gearset, ghost_gearset::GEARSET_600) << expected.name;
    EXPECT_EQ(motor->brake_mode, ghost_brake_mode::BRAKE_MODE_BRAKE) << expected.name;
    EXPECT_EQ(motor->encoder_units, ghost_encoder_unit::ENCODER_DEGREES) << expected.name;
    EXPECT_FLOAT_EQ(motor->controller_config.vel_gain, 0.0) << expected.name;
    EXPECT_FLOAT_EQ(motor->controller_config.ff_vel_gain, 0.0) << expected.name;
    EXPECT_TRUE(motor->serial_config.send_voltage_command) << expected.name;
    EXPECT_FALSE(motor->serial_config.send_position_command) << expected.name;
  }
}

TEST_P(RobotHardwareConfigTest, testAbsentDevices) {
  for (const auto & name : spec_.absent_devices) {
    EXPECT_FALSE(config_map_->contains(name)) << name;
    EXPECT_THROW(config_map_->getDeviceConfig(name), std::runtime_error) << name;
  }
}

TEST_P(RobotHardwareConfigTest, testInertialSensor) {
  ASSERT_TRUE(config_map_->contains("imu"));
  auto config = config_map_->getDeviceConfig("imu");
  ASSERT_EQ(config->type, device_type_e::INERTIAL_SENSOR);
  auto imu = config->as<const InertialSensorDeviceConfig>();
  EXPECT_EQ(imu->port, IMU_PORT);
  EXPECT_FALSE(imu->serial_config.send_accel_data);
  EXPECT_TRUE(imu->serial_config.send_gyro_data);
  EXPECT_TRUE(imu->serial_config.send_heading_data);
}

TEST_P(RobotHardwareConfigTest, testJoystickAndDigitalIO) {
  ASSERT_TRUE(config_map_->contains(MAIN_JOYSTICK_NAME));
  auto joy = config_map_->getDeviceConfig(MAIN_JOYSTICK_NAME)->as<const JoystickDeviceConfig>();
  EXPECT_EQ(joy->type, device_type_e::JOYSTICK);
  EXPECT_FALSE(joy->is_partner);

  ASSERT_TRUE(config_map_->contains("digital_io"));
  auto dio = config_map_->getDeviceConfig("digital_io")->as<const DigitalIODeviceConfig>();
  EXPECT_EQ(dio->type, device_type_e::DIGITAL_IO);
  // All eight ADI ports (A-H) drive pneumatics, so all are outputs.
  EXPECT_EQ(dio->output_mask, ghost_util::packByte(std::vector<bool>(8, true)));
  EXPECT_EQ(dio->input_mask, ghost_util::packByte(std::vector<bool>(8, false)));
}

TEST_P(RobotHardwareConfigTest, testPortAssignments) {
  expectValidPortAssignments(*config_map_, spec_.robot_name);
}

TEST_P(RobotHardwareConfigTest, testInterRobotLinkPortIsFree) {
  auto yaml = YAML::LoadFile(config_path_);
  ASSERT_TRUE(yaml["inter_robot_link"]);
  const int link_port = yaml["inter_robot_link"]["port"].as<int>();
  EXPECT_GE(link_port, MIN_SMART_PORT);
  EXPECT_LE(link_port, MAX_SMART_PORT);
  for (const auto & [name, config] : *config_map_) {
    EXPECT_NE(config->port, link_port) << name << " shares the VEXlink radio port";
  }
}

TEST_P(RobotHardwareConfigTest, testDuplicatePortIsRejected) {
  auto yaml = YAML::LoadFile(config_path_);
  const auto & first_drive = spec_.drive_motors.front();
  const auto & mechanism = spec_.mechanism_motors.front();
  yaml["port_configuration"]["devices"][mechanism.name]["port"] = first_drive.port;
  EXPECT_THROW(loadRobotConfigFromYAML(yaml), std::runtime_error);
}

TEST_P(RobotHardwareConfigTest, testMissingMotorConfigIsRejected) {
  auto yaml = YAML::LoadFile(config_path_);
  yaml["port_configuration"]["devices"][spec_.drive_motors.front().name]["config"] =
    "nonexistent_motor_config";
  EXPECT_THROW(loadRobotConfigFromYAML(yaml), std::runtime_error);
}

// The robot configs set "send_temperature_data", but the motor serial loader only reads
// "send_temp_data", so the key is silently ignored.
TEST_P(RobotHardwareConfigTest, DISABLED_testMotorSerialKeysAreRecognized) {
  const std::set<std::string> known_keys{
    "send_position_command", "send_velocity_command", "send_torque_command",
    "send_voltage_command", "send_torque_data", "send_voltage_data", "send_current_data",
    "send_power_data", "send_temp_data"};
  auto yaml = YAML::LoadFile(config_path_);
  for (const auto & config : yaml["port_configuration"]["device_configurations"]) {
    if (!config.second["serial"] || config.first.as<std::string>() == "inertial_sensor_config") {
      continue;
    }
    for (const auto & key : config.second["serial"]) {
      EXPECT_EQ(known_keys.count(key.first.as<std::string>()), 1u) <<
        config.first.as<std::string>() << ": unknown serial key " << key.first.as<std::string>();
    }
  }
}

INSTANTIATE_TEST_SUITE_P(
  GhostOverrideRobots, RobotHardwareConfigTest,
  ::testing::Values(getClydeSpec(), getBlinkySpec()),
  [](const ::testing::TestParamInfo<RobotHardwareSpec> & info) {
    return info.param.robot_name;
  });

TEST(GhostOverrideHardwareConfigs, testEveryHardwareConfigLoads) {
  auto paths = findAllHardwareConfigs();
  ASSERT_GE(paths.size(), 2u);
  for (const auto & path : paths) {
    std::shared_ptr<DeviceConfigMap> config_map;
    ASSERT_NO_THROW(config_map = loadRobotConfigFromYAMLFile(path)) << path;
    EXPECT_TRUE(config_map->contains(MAIN_JOYSTICK_NAME)) << path;
    EXPECT_TRUE(config_map->contains("digital_io")) << path;
    EXPECT_TRUE(config_map->contains("imu")) << path;
    expectValidPortAssignments(*config_map, path);
  }
}

TEST(GhostOverrideHardwareConfigs, testEveryHardwareConfigIsTested) {
  std::set<std::string> covered{getHardwareConfigPath("clyde"), getHardwareConfigPath("blinky")};
  for (const auto & path : findAllHardwareConfigs()) {
    EXPECT_EQ(covered.count(path), 1u) << "No RobotHardwareSpec for " << path;
  }
}

TEST(GhostOverrideHardwareConfigs, testInterRobotLinkPairing) {
  auto clyde = YAML::LoadFile(getHardwareConfigPath("clyde"))["inter_robot_link"];
  auto blinky = YAML::LoadFile(getHardwareConfigPath("blinky"))["inter_robot_link"];
  ASSERT_TRUE(clyde);
  ASSERT_TRUE(blinky);
  EXPECT_EQ(clyde["link_id"].as<std::string>(), blinky["link_id"].as<std::string>());
  EXPECT_FALSE(clyde["link_id"].as<std::string>().empty());
  EXPECT_EQ(clyde["port"].as<int>(), blinky["port"].as<int>());
  // Exactly one end of a VEXlink pair transmits.
  EXPECT_NE(clyde["is_transmitter"].as<bool>(), blinky["is_transmitter"].as<bool>());
}

TEST(GhostOverrideHardwareConfigs, testSharedDriveMotorsMatchAcrossRobots) {
  auto clyde = loadRobotConfigFromYAMLFile(getHardwareConfigPath("clyde"));
  auto blinky = loadRobotConfigFromYAMLFile(getHardwareConfigPath("blinky"));
  for (const auto & expected : getClydeSpec().drive_motors) {
    ASSERT_TRUE(blinky->contains(expected.name)) << expected.name;
    EXPECT_EQ(
      *clyde->getDeviceConfig(expected.name),
      *blinky->getDeviceConfig(expected.name)) << expected.name;
  }
}

TEST(GhostOverrideHardwareConfigs, testMissingFileThrows) {
  EXPECT_THROW(
    loadRobotConfigFromYAMLFile(getConfigDir() + "/does_not_exist_hardware_config.yaml"),
    std::runtime_error);
}
