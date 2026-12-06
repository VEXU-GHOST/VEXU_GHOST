#include <ghost_io/gpio_expander.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ghost_io::GPIOExpander>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
