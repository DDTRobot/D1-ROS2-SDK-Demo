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

#ifndef D1_UTILS__TOPIC_NAMES_HPP_
#define D1_UTILS__TOPIC_NAMES_HPP_

#include <string>

namespace ros_topic
{
// command
inline const std::string joy = "joy";
inline const std::string manager_twist_command = "command/cmd_twist";
inline const std::string manager_pose_command = "command/cmd_pose";
inline const std::string manager_key_command = "command/cmd_key";
inline const std::string user_command = "command/user_command";
inline const std::string sdk_mode = "command_gateway/sdk_mode";
inline const std::string controller_switcher_status = "switcher/controller_status";

// system
inline const std::string battery_states = "system_status_broadcaster/battery";
inline const std::string motor_statuses = "system_status_broadcaster/motors";
inline const std::string system_status = "system_status_broadcaster/diagnostic";
inline const std::string dock_status = "system_status_broadcaster/dock";
inline const std::string dock_ex_status = "system_status_broadcaster/dock_ex";
inline const std::string dock_nfc_status = "system_status_broadcaster/dock_nfc";
inline const std::string box_states = "system_status_broadcaster/box";

// locomotion
inline const std::string body_imu = "imu_sensor_broadcaster/imu";
inline const std::string joint_states = "joint_states";
inline const std::string fsm_mode = "rl_controller/fsm";
inline const std::string joint_command = "rl_controller/joint_command";
inline const std::string odom = "/odom";

}  // namespace ros_topic

namespace ros_service
{
inline const std::string get_controller_status = "command/get_controller_status";
inline const std::string set_controller_status = "command/set_controller_status";
inline const std::string set_sdk_mode = "command/set_sdk_mode";
}  // namespace ros_service

#endif  // D1_UTILS__TOPIC_NAMES_HPP_
