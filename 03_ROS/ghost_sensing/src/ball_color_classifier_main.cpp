#include <ghost_sensing/ball_color_classifier.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ghost_sensing::BallColorClassifier>());
  rclcpp::shutdown();
  return 0;
}
