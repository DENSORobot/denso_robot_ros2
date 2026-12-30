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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cwchar>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "bcap_core/bcap_funcid.h"
#include "bcap_core/bCAPServer/bcap_server.h"
#include "denso_robot_control/denso_robot_hw.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

using CallbackReturn = hardware_interface::CallbackReturn;
using ChangeMode = denso_robot_core_interfaces::srv::ChangeMode;

// A robot controller on 127.0.0.1, port 5007, that says yes to everything.
bool tells_position = true;
double position = 0.0;  // of the arm's one joint, in degrees
double sent = 0.0;      // the last position the driver sent

void Joints(VARIANT * ret, int first, double joint)
{
  double * joints;
  ret->vt = VT_ARRAY | VT_R8;
  ret->parray = SafeArrayCreateVector(VT_R8, 0, first + 8);
  SafeArrayAccessData(ret->parray, reinterpret_cast<void **>(&joints));
  std::fill(joints, joints + first + 8, 0.0);
  joints[first] = joint;
  SafeArrayUnaccessData(ret->parray);
}

HRESULT Yes(VARIANT * /* args */, int16_t /* argc */, VARIANT * ret)
{
  ret->vt = VT_UI4;
  ret->ulVal = 1;
  return S_OK;
}

HRESULT RobotNames(VARIANT * /* args */, int16_t /* argc */, VARIANT * ret)
{
  BSTR * names;
  ret->vt = VT_ARRAY | VT_BSTR;
  ret->parray = SafeArrayCreateVector(VT_BSTR, 0, 1);
  SafeArrayAccessData(ret->parray, reinterpret_cast<void **>(&names));
  names[0] = SysAllocString(L"Arm");
  SafeArrayUnaccessData(ret->parray);
  return S_OK;
}

HRESULT GetValue(VARIANT * /* args */, int16_t /* argc */, VARIANT * ret)
{
  ret->vt = VT_BSTR;
  ret->bstrVal = SysAllocString(L"VS060");
  return S_OK;
}

HRESULT RobotExecute(VARIANT * args, int16_t argc, VARIANT * ret)
{
  if (argc > 1 && wcscmp(args[1].bstrVal, L"HighCurJntEx") == 0) {
    if (!tells_position) {
      return E_FAIL;
    }
    Joints(ret, 1, position);
  } else if (argc > 2 && wcscmp(args[1].bstrVal, L"slvMove") == 0) {
    double * joints;
    SafeArrayAccessData(args[2].parray, reinterpret_cast<void **>(&joints));
    sent = joints[0];
    SafeArrayUnaccessData(args[2].parray);
    Joints(ret, 0, sent);
  }
  return S_OK;
}

// read() and write() are called here by hand, so ChangeMode comes at a known point of the cycle.
class ChangeModeInTheCycle : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const std::string config = "denso_config_file:=" +
      ament_index_cpp::get_package_share_directory("denso_robot_core") + "/config/config.xml";
    const char * argv[] = {"test", "--ros-args", "-p", config.c_str()};
    rclcpp::init(4, argv);

    for (int id = 1; id < ID_MESSAGE_RELEASE + 1; id++) {
      bCap_SetCallFunc(id, Yes);
    }
    bCap_SetCallFunc(ID_CONTROLLER_GETROBOTNAMES, RobotNames);
    bCap_SetCallFunc(ID_VARIABLE_GETVALUE, GetValue);
    bCap_SetCallFunc(ID_ROBOT_EXECUTE, RobotExecute);
    ASSERT_EQ(bCap_Open_Server("tcp:127.0.0.1:5007", 1000, &tcp_), S_OK);
    ASSERT_EQ(bCap_Open_Server("udp:127.0.0.1:5007", 1000, &udp_), S_OK);

    hardware_interface::HardwareInfo info;
    info.name = "robot";
    info.type = "system";
    info.hardware_parameters = {
      {"node_name", "robot"}, {"node_namespace", ""}, {"ip_address", "127.0.0.1"},
      {"robot_name", "VS060"}, {"robot_joints", "1"}, {"controller_type", "8"}, {"joint_1", "1"},
      {"arm_group", "0"}, {"send_format", "0"}, {"recv_format", "2"}, {"verbose", "False"}};
    hardware_interface::ComponentInfo joint;
    joint.name = "joint_1";
    joint.type = "joint";
    joint.command_interfaces = {Interface("position"), Interface("velocity")};
    joint.state_interfaces = {Interface("position"), Interface("velocity"), Interface("effort")};
    info.joints.push_back(joint);
    robot_ = std::make_unique<denso_robot_control::DensoRobotHW>();
    ASSERT_EQ(robot_->on_init(info), CallbackReturn::SUCCESS);
    ASSERT_EQ(robot_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    node_ = rclcpp::Node::make_shared("client");
    client_ = node_->create_client<ChangeMode>("ChangeMode");
    ASSERT_TRUE(client_->wait_for_service(std::chrono::seconds(5)));
  }

  static void TearDownTestSuite()
  {
    client_.reset();
    node_.reset();
    robot_.reset();
    rclcpp::shutdown();
    // The driver's own thread ends now and disconnects.
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    bCap_Close_Server(&udp_);
    bCap_Close_Server(&tcp_);
  }

  // One whole cycle in normal mode, the arm at 0 degrees.
  void SetUp() override
  {
    tells_position = true;
    position = 0.0;
    ASSERT_TRUE(Change(0));
    Read();
    Write();
    sent = -1.0;
  }

  static hardware_interface::InterfaceInfo Interface(const std::string & name)
  {
    hardware_interface::InterfaceInfo interface;
    interface.name = name;
    return interface;
  }

  static void Read() {robot_->read(rclcpp::Time(), rclcpp::Duration(0, 0));}
  static void Write() {robot_->write(rclcpp::Time(), rclcpp::Duration(0, 0));}

  static bool Change(int mode)
  {
    auto request = std::make_shared<ChangeMode::Request>();
    request->mode = mode;
    auto answer = client_->async_send_request(request);
    EXPECT_EQ(
      rclcpp::spin_until_future_complete(node_, answer, std::chrono::seconds(5)),
      rclcpp::FutureReturnCode::SUCCESS);
    return SUCCEEDED(answer.get()->hresult);
  }

  static int tcp_, udp_;
  static std::unique_ptr<denso_robot_control::DensoRobotHW> robot_;
  static rclcpp::Node::SharedPtr node_;
  static rclcpp::Client<ChangeMode>::SharedPtr client_;
};

int ChangeModeInTheCycle::tcp_, ChangeModeInTheCycle::udp_;
std::unique_ptr<denso_robot_control::DensoRobotHW> ChangeModeInTheCycle::robot_;
rclcpp::Node::SharedPtr ChangeModeInTheCycle::node_;
rclcpp::Client<ChangeMode>::SharedPtr ChangeModeInTheCycle::client_;

TEST_F(ChangeModeInTheCycle, StartsWhereTheArmIs)
{
  ASSERT_TRUE(Change(0x202));
  Write();
  EXPECT_NEAR(sent, 0.0, 1e-9);
}

TEST_F(ChangeModeInTheCycle, ArmMovedBeforeTheRead)
{
  position = 10.0;
  Read();
  ASSERT_TRUE(Change(0x202));
  Write();
  EXPECT_NEAR(sent, 10.0, 1e-9);
}

TEST_F(ChangeModeInTheCycle, ArmMovedAfterTheRead)
{
  Read();
  position = 10.0;
  ASSERT_TRUE(Change(0x202));
  Write();
  EXPECT_NEAR(sent, 10.0, 1e-9);
}

TEST_F(ChangeModeInTheCycle, RefusedWhenThePositionIsNotKnown)
{
  tells_position = false;
  Read();
  EXPECT_FALSE(Change(0x202));
  Write();
  EXPECT_FALSE(Change(0x202));
}

TEST_F(ChangeModeInTheCycle, ArmMovedInAQuickTripToNormalMode)
{
  ASSERT_TRUE(Change(0x202));
  ASSERT_TRUE(Change(0));
  position = 10.0;
  ASSERT_TRUE(Change(0x202));
  Write();
  EXPECT_NEAR(sent, 10.0, 1e-9);
}

TEST_F(ChangeModeInTheCycle, NewControllerFindsThePositionToo)
{
  position = 10.0;
  ASSERT_TRUE(Change(0x202));
  robot_->perform_command_mode_switch({"joint_1/position"}, {});
  EXPECT_NEAR(robot_->export_command_interfaces()[0].get_value(), 10.0 * M_PI / 180.0, 1e-9);
  robot_->perform_command_mode_switch({}, {"joint_1/position"});
}

TEST_F(ChangeModeInTheCycle, RefusedWhileAControllerIsActive)
{
  robot_->perform_command_mode_switch({"joint_1/position"}, {});
  EXPECT_FALSE(Change(0x202));
  robot_->perform_command_mode_switch({}, {"joint_1/position"});
  EXPECT_TRUE(Change(0x202));
}
