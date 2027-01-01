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
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cwchar>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "bcap_core/bcap_funcid.h"
#include "bcap_core/bCAPServer/bcap_server.h"
#include "denso_robot_control/denso_robot_hw.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

using CallbackReturn = hardware_interface::CallbackReturn;
using ChangeMode = denso_robot_core_interfaces::srv::ChangeMode;

// A robot controller on 127.0.0.1, port 5007, that says yes to everything. It counts the mode
// changes it is asked for, and takes this long over the next one.
std::atomic<int> mode_changes{0};
std::atomic<int> slow_mode_change_ms{0};

void Joints(VARIANT * ret, int first)
{
  double * joints;
  ret->vt = VT_ARRAY | VT_R8;
  ret->parray = SafeArrayCreateVector(VT_R8, 0, first + 8);
  SafeArrayAccessData(ret->parray, reinterpret_cast<void **>(&joints));
  std::fill(joints, joints + first + 8, 0.0);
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
    Joints(ret, 1);
  } else if (argc > 1 && wcscmp(args[1].bstrVal, L"slvMove") == 0) {
    Joints(ret, 0);
  } else if (argc > 1 && wcscmp(args[1].bstrVal, L"slvChangeMode") == 0) {
    mode_changes++;
    std::this_thread::sleep_for(std::chrono::milliseconds(slow_mode_change_ms.exchange(0)));
  }
  return S_OK;
}

// Each test has a driver of its own, in a namespace of its own: a driver's thread and its
// ChangeMode service stay until ROS shuts down, and must not answer in the next test.
class Deactivate : public ::testing::Test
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
  }

  // An activated driver in the namespace, and a client for its ChangeMode service.
  void Start(const std::string & name_space)
  {
    hardware_interface::HardwareInfo info;
    info.name = "robot";
    info.type = "system";
    info.hardware_parameters = {
      {"node_name", "robot"}, {"node_namespace", name_space}, {"ip_address", "127.0.0.1"},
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
    node_ = rclcpp::Node::make_shared("client", name_space);
    client_ = node_->create_client<ChangeMode>("ChangeMode");
    ASSERT_TRUE(client_->wait_for_service(std::chrono::seconds(5)));
    mode_changes = 0;
  }

  void TearDown() override
  {
    client_.reset();
    node_.reset();
    robot_.reset();
  }

  static hardware_interface::InterfaceInfo Interface(const std::string & name)
  {
    hardware_interface::InterfaceInfo interface;
    interface.name = name;
    return interface;
  }

  static int tcp_, udp_;
  std::unique_ptr<denso_robot_control::DensoRobotHW> robot_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<ChangeMode>::SharedPtr client_;
};

int Deactivate::tcp_, Deactivate::udp_;

// Set inactive with no call in flight: the driver asks the robot to leave slave mode, once.
TEST_F(Deactivate, LeavesSlaveModeOnce)
{
  Start("/plain");
  ASSERT_EQ(robot_->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(mode_changes, 1);
}

// Set inactive while the robot is still answering a ChangeMode call: the switch-off waits for
// the call. It then finds the robot in normal mode and asks it nothing more.
TEST_F(Deactivate, WaitsForAChangeModeCallInFlight)
{
  Start("/in_flight");
  slow_mode_change_ms = 500;
  auto request = std::make_shared<ChangeMode::Request>();
  request->mode = 0;
  auto answer = client_->async_send_request(request);
  // Until the robot has the call's request and is taking its time over it.
  for (int i = 0; i < 500 && mode_changes == 0; i++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(mode_changes, 1);
  ASSERT_EQ(robot_->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(mode_changes, 1);
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node_, answer, std::chrono::seconds(5)),
    rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(SUCCEEDED(answer.get()->hresult));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  // The drivers' threads spin until ROS shuts down. End without waiting for them.
  std::_Exit(result);
}
