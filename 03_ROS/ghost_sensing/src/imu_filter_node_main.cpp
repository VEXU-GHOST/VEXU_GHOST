#include <ghost_sensing/imu_filter_node.hpp>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ghost_sensing::IMUFilterNode>());
  rclcpp::shutdown();
  return 0;
}
