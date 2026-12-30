// Copyright 2020 DENSO WAVE INCORPORATED
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "denso_robot_control/denso_robot_hw.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

using CallbackReturn = hardware_interface::CallbackReturn;

// on_activate() has to be refused while a controller has a position command. When it is not refused
// it goes on to read the robot's parameters. There are none here, so it throws before it connects.
class ControllerSwitch : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hardware_interface::HardwareInfo info;
    info.name = "robot";
    info.type = "system";
    for (const std::string name : {"joint_1", "joint_2"}) {
      hardware_interface::ComponentInfo joint;
      joint.name = name;
      joint.type = "joint";
      joint.command_interfaces = {Interface("position"), Interface("velocity")};
      joint.state_interfaces = {Interface("position"), Interface("velocity"), Interface("effort")};
      info.joints.push_back(joint);
    }
    ASSERT_EQ(robot_.on_init(info), CallbackReturn::SUCCESS);
  }

  static hardware_interface::InterfaceInfo Interface(const std::string & name)
  {
    hardware_interface::InterfaceInfo interface;
    interface.name = name;
    return interface;
  }

  void Switch(const std::vector<std::string> & start, const std::vector<std::string> & stop)
  {
    ASSERT_EQ(
      robot_.perform_command_mode_switch(start, stop), hardware_interface::return_type::OK);
  }

  bool Refused()
  {
    try {
      return robot_.on_activate(rclcpp_lifecycle::State()) == CallbackReturn::FAILURE;
    } catch (const std::invalid_argument &) {
      return false;
    }
  }

  denso_robot_control::DensoRobotHW robot_;
};

TEST_F(ControllerSwitch, RefusedWhileAControllerIsActive)
{
  Switch({"joint_1/position", "joint_2/position"}, {});
  EXPECT_TRUE(Refused());
  Switch({}, {"joint_1/position", "joint_2/position"});
  EXPECT_FALSE(Refused());
}

TEST_F(ControllerSwitch, OneOfTwoControllersIsStillActive)
{
  Switch({"joint_1/position"}, {});
  Switch({"joint_2/position"}, {});
  Switch({}, {"joint_2/position"});
  EXPECT_TRUE(Refused());
}

TEST_F(ControllerSwitch, ExchangedInOneCall)
{
  Switch({"joint_1/position"}, {});
  Switch({"joint_1/position"}, {"joint_1/position"});
  EXPECT_TRUE(Refused());
}

TEST_F(ControllerSwitch, OtherInterfacesDoNotCount)
{
  Switch({"joint_1/velocity", "other_joint/position"}, {});
  EXPECT_FALSE(Refused());
  Switch({"joint_1/position"}, {"joint_1/velocity"});
  Switch({}, {"other_joint/position"});
  EXPECT_TRUE(Refused());
}
