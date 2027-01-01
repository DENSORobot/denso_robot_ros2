/**
 * Software License Agreement (MIT License)
 *
 * @copyright Copyright (c) 2015 DENSO WAVE INCORPORATED
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include <unistd.h>

#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "bcap_service/bcap_service.h"
#include "rclcpp/rclcpp.hpp"

namespace
{
// How many services named "bcap_service" the node offers.
size_t CountServices(const rclcpp::Node::SharedPtr & node)
{
  size_t count = 0;
  const auto services =
    node->get_service_names_and_types_by_node(node->get_name(), node->get_namespace());
  for (const auto & service : services) {
    const std::string & name = service.first;
    const std::string suffix = "/bcap_service";
    if (name.size() >= suffix.size() &&
      name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      count++;
    }
  }
  return count;
}
}  // namespace

// Each test starts ROS for itself, so one that ends ROS does not fail the next one.
class BCAPServiceLifetime : public testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

// A driver that fails to start throws its b-CAP services away. ROS has to go on running.
TEST_F(BCAPServiceLifetime, DestroyingAServiceLeavesRosRunning)
{
  auto node = rclcpp::Node::make_shared("bcap_service_lifetime_test");
  {
    bcap_service::BCAPService service(node, "127.0.0.1");
  }
  EXPECT_TRUE(rclcpp::ok());
}

TEST_F(BCAPServiceLifetime, StopServiceRemovesTheServiceAndLeavesRosRunning)
{
  // The process id in the name gives a second copy of this test a node of its own.
  auto node = rclcpp::Node::make_shared("bcap_service_stop_test_" + std::to_string(getpid()));
  bcap_service::BCAPService service(node, "127.0.0.1");
  service.StartService();
  EXPECT_EQ(CountServices(node), 1u);
  service.StopService();
  EXPECT_TRUE(rclcpp::ok());
  if (rclcpp::ok()) {
    EXPECT_EQ(CountServices(node), 0u);
  }
}
