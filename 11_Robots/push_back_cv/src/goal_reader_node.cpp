#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "push_back_cv/goal_reader.hpp"
#include "push_back_cv/msg/field_block_array.hpp"
#include "push_back_cv/msg/goal_state_array.hpp"
#include "rclcpp/rclcpp.hpp"

class GoalReaderNode : public rclcpp::Node
{
public:
  GoalReaderNode()
  : Node("goal_reader")
  {
    declare_parameter<std::string>("goal_regions_file", "");
    std::string path = get_parameter("goal_regions_file").as_string();
    if (path.empty()) {
      path = ament_index_cpp::get_package_share_directory("push_back_cv") +
        "/config/goal_regions.yaml";
    }
    goals_ = push_back_cv::goal_reader::loadGoals(path);

    pub_ = create_publisher<push_back_cv::msg::GoalStateArray>("/field/goals", 10);
    RCLCPP_INFO(get_logger(), "Loaded %zu goal region(s) from %s", goals_.size(), path.c_str());
    sub_ = create_subscription<push_back_cv::msg::FieldBlockArray>(
      "/field/blocks", 10,
      std::bind(&GoalReaderNode::onBlocks, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Starting goal_reader");
  }

private:
  void onBlocks(const push_back_cv::msg::FieldBlockArray::SharedPtr msg)
  {
    push_back_cv::msg::GoalStateArray out;
    out.header.stamp = now();
    out.header.frame_id = "map";
    out.goals = push_back_cv::goal_reader::computeGoalStates(msg->blocks, goals_);

    pub_->publish(out);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500,
      "%zu blocks -> %zu goal states", msg->blocks.size(), out.goals.size());
  }

  std::vector<push_back_cv::goal_reader::GoalRegion> goals_;
  rclcpp::Publisher<push_back_cv::msg::GoalStateArray>::SharedPtr pub_;
  rclcpp::Subscription<push_back_cv::msg::FieldBlockArray>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoalReaderNode>());
  rclcpp::shutdown();
  return 0;
}
