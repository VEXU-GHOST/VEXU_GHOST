/*
 *   Copyright (c) 2024 Maxx Wilson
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

#pragma once

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace ghost_localization_test
{

constexpr std::size_t kFirstTestDomainId = 101;
constexpr std::size_t kNumTestDomainIds = 100;

// Picks a DDS domain that no other process on this host holds, starting at $ROS_DOMAIN_ID (set
// per test target in CMakeLists.txt). The flock'd file is held until the process exits, so
// concurrent copies of any test using this helper never share a domain.
inline std::size_t reserveTestDomainId()
{
  static std::size_t reserved = 0;
  static int lock_fd = -1;
  if (lock_fd >= 0) {
    return reserved;
  }
  std::size_t start = kFirstTestDomainId;
  if (const char * env = std::getenv("ROS_DOMAIN_ID")) {
    start = std::strtoul(env, nullptr, 10);
  }
  for (std::size_t i = 0; i < kNumTestDomainIds; i++) {
    const std::size_t domain = kFirstTestDomainId +
      (start + i - kFirstTestDomainId + kNumTestDomainIds) % kNumTestDomainIds;
    const std::string path = "/tmp/ghost_ros_test_domain_" + std::to_string(domain) + ".lock";
    const int fd = open(path.c_str(), O_CREAT | O_RDWR, 0666);
    if (fd < 0) {
      continue;
    }
    if (flock(fd, LOCK_EX | LOCK_NB) == 0) {
      lock_fd = fd;
      reserved = domain;
      return reserved;
    }
    close(fd);
  }
  throw std::runtime_error("No free ROS domain id for the test");
}

// rclcpp::init on a domain reserved for this process, with discovery restricted to localhost so
// other tests and live ROS graphs on the host or LAN cannot exchange messages with the test.
inline void initIsolatedRos(const std::vector<std::string> & args)
{
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  std::vector<const char *> argv;
  for (const auto & a : args) {
    argv.push_back(a.c_str());
  }
  rclcpp::InitOptions options;
  options.set_domain_id(reserveTestDomainId());
  rclcpp::init(static_cast<int>(argv.size()), argv.data(), options);
}

}  // namespace ghost_localization_test
