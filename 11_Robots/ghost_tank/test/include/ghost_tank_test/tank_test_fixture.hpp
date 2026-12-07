#pragma once

#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "ghost_control/pid_controller.hpp"
#include "ghost_tank/control/trajectory.hpp"
#include "ghost_tank/tank_model.hpp"
#include "ghost_v5_interfaces/devices/device_config_map.hpp"
#include "ghost_v5_interfaces/devices/motor_device_interface.hpp"
#include "ghost_v5_interfaces/robot_hardware_interface.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"

namespace ghost_tank_test
{

inline std::shared_ptr<ghost_v5_interfaces::devices::DeviceConfigMap> makeMotorConfigMap(
  const std::vector<std::string> & motor_names)
{
  using namespace ghost_v5_interfaces::devices;
  auto config_map = std::make_shared<DeviceConfigMap>();
  int port = 1;
  for (const auto & name : motor_names) {
    auto motor_config = std::make_shared<MotorDeviceConfig>();
    motor_config->name = name;
    motor_config->port = port++;
    motor_config->type = device_type_e::MOTOR;
    config_map->addDeviceConfig(motor_config);
  }
  return config_map;
}

// Test child whose returned status is scripted by the test, for exercising decorators.
class ScriptedChild : public BT::ActionNodeBase
{
public:
  ScriptedChild(const std::string & name, const BT::NodeConfig & config)
  : BT::ActionNodeBase(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override
  {
    ticks++;
    return next_status;
  }

  void halt() override
  {
    halts++;
    resetStatus();
  }

  static inline BT::NodeStatus next_status = BT::NodeStatus::SUCCESS;
  static inline int ticks = 0;
  static inline int halts = 0;
};

// Builds a TankModel on top of a real (coprocessor-side) RobotHardwareInterface with in-memory
// motor devices, and a blackboard populated the same way TankRobotPlugin populates it.
class TankTestFixture : public ::testing::Test
{
public:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    node_ptr_ = std::make_shared<rclcpp::Node>("ghost_tank_test_node");
    rhi_ptr_ = std::make_shared<ghost_v5_interfaces::RobotHardwareInterface>(
      makeMotorConfigMap({"left_1", "left_2", "right_1", "right_2", "scissor_motor"}),
      ghost_v5_interfaces::devices::hardware_type_e::COPROCESSOR);

    tank_config_.motor_list_left = {"left_1", "left_2"};
    tank_config_.motor_list_right = {"right_1", "right_2"};
    tank_config_.wheel_radius_in = 2.0;
    tank_config_.wheel_gear_ratio = 0.5;
    tank_config_.wheel_dist_in = 6.0;
    tank_model_ptr_ = std::make_shared<ghost_tank::TankModel>(node_ptr_, rhi_ptr_, tank_config_);

    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node_ptr", node_ptr_);
    blackboard_->set("rhi_ptr", rhi_ptr_);
    blackboard_->set("tank_model_ptr", tank_model_ptr_);
    blackboard_->set<double>("auton_time_elapsed", 0.0);
    blackboard_->set<bool>("mirrored", false);

    tank_trajectory_ptr_ = std::make_shared<ghost_tank::motion_planning::Trajectory>();
    blackboard_->set("tank_trajectory_ptr", tank_trajectory_ptr_);

    ghost_control::PIDConfig arc_turn_config;
    arc_turn_config.kp = kArcTurnKp;
    arc_turn_controller_ptr_ = std::make_shared<ghost_control::PIDController>(arc_turn_config);
    blackboard_->set("arc_turn_controller_ptr", arc_turn_controller_ptr_);

    ScriptedChild::next_status = BT::NodeStatus::SUCCESS;
    ScriptedChild::ticks = 0;
    ScriptedChild::halts = 0;
    factory_.registerNodeType<ScriptedChild>("ScriptedChild");
  }

  BT::Tree createTree(const std::string & body)
  {
    return factory_.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\">" + body + "</BehaviorTree></root>",
      blackboard_);
  }

  // Returns the first node of type NodeT in the tree, so tests can drive its public callbacks.
  template<typename NodeT>
  NodeT * findNode(BT::Tree & tree)
  {
    for (const auto & subtree : tree.subtrees) {
      for (const auto & node : subtree->nodes) {
        if (auto * typed = dynamic_cast<NodeT *>(node.get())) {
          return typed;
        }
      }
    }
    return nullptr;
  }

  template<typename T>
  T bb(const std::string & key)
  {
    return blackboard_->get<T>(key);
  }

  float voltage(const std::string & motor)
  {
    return rhi_ptr_->getDeviceData<ghost_v5_interfaces::devices::MotorDeviceData>(motor)->
           voltage_command;
  }

  float currentLimit(const std::string & motor)
  {
    return rhi_ptr_->getDeviceData<ghost_v5_interfaces::devices::MotorDeviceData>(motor)->
           current_limit;
  }

  void setMotorPosition(const std::string & motor, float position)
  {
    auto data = rhi_ptr_->getDeviceData<ghost_v5_interfaces::devices::MotorDeviceData>(motor);
    data->curr_position = position;
    rhi_ptr_->setDeviceData(data);
  }

  void expectDriveVoltages(float left, float right)
  {
    for (const auto & m : tank_config_.motor_list_left) {
      EXPECT_NEAR(voltage(m), left, 1e-5) << m;
    }
    for (const auto & m : tank_config_.motor_list_right) {
      EXPECT_NEAR(voltage(m), right, 1e-5) << m;
    }
  }

  // Proportional-only gain of the arc_turn_controller_ptr shared by the turning BT nodes.
  static constexpr double kArcTurnKp = 0.5;

protected:
  std::shared_ptr<rclcpp::Node> node_ptr_;
  std::shared_ptr<ghost_v5_interfaces::RobotHardwareInterface> rhi_ptr_;
  ghost_tank::TankConfig tank_config_;
  std::shared_ptr<ghost_tank::TankModel> tank_model_ptr_;
  std::shared_ptr<ghost_tank::motion_planning::Trajectory> tank_trajectory_ptr_;
  std::shared_ptr<ghost_control::PIDController> arc_turn_controller_ptr_;
  BT::Blackboard::Ptr blackboard_;
  BT::BehaviorTreeFactory factory_;
};

}  // namespace ghost_tank_test
