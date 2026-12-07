/*
 * Copyright (C) 2024 Melissa Cruz
 *
 * This file was based on work developed by Joydeep Biswas and the Autonomous
 * Mobile Robotics Lab (AMRL) for CS393R Autonomous Robots at UT Austin.
 *
 * This software is free: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License Version 3,
 * as published by the Free Software Foundation.
 *
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * Version 3 in the file COPYING that came with this distribution.
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "ghost_localization/ekf_pf_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ghost_localization::EkfPfNode>());
  rclcpp::shutdown();
  return 0;
}
