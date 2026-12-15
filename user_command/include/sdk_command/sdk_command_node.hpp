// Copyright (c) 2023 Direct Drive Technology Co., Ltd. All rights reserved.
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

#ifndef SDK_COMMAND__SDK_COMMAND_NODE_HPP_
#define SDK_COMMAND__SDK_COMMAND_NODE_HPP_

#include <atomic>
#include <mutex>
#include <string>
#include <thread>

#include "d1_utils/topic_names.hpp"
#include "ddt_msgs/msg/user_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

class SDKCmdNode : public rclcpp::Node
{
public:
  explicit SDKCmdNode(const rclcpp::NodeOptions & options);
  ~SDKCmdNode() override;

private:
  void controlTimerCallback();
  void fsmFeedbackCallback(const std_msgs::msg::String::SharedPtr msg);
  void sdkModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void requestSdkMode(bool enable);
  void keyboardListener();
  void handleKeyPress(char key);
  void updatePose(double pitch_deg, double roll_deg, double yaw_deg = 0.0);
  void resetMotion();

  rclcpp::Publisher<ddt_msgs::msg::UserCommand>::SharedPtr user_command_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fsm_feedback_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sdk_mode_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_sdk_mode_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  ddt_msgs::msg::UserCommand current_command_;
  std::string pending_fsm_state_;
  std::string observed_fsm_state_;
  bool sdk_mode_enabled_{false};
  bool sdk_mode_known_{false};

  std::thread keyboard_thread_;
  std::atomic<bool> running_{true};
  std::mutex control_mutex_;

  double pub_freq_{20.0};
  double linear_vel_{0.5};
  double angular_vel_{0.5};
  double vertical_vel_{0.15};
  double max_linear_vel_{1.0};
  double max_angular_vel_{1.0};
  double pose_angle_deg_{8.0};
};

#endif  // SDK_COMMAND__SDK_COMMAND_NODE_HPP_
