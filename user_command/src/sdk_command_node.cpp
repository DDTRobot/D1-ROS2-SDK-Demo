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

#include "sdk_command/sdk_command_node.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>

#include "d1_utils/d1_utils.hpp"

SDKCmdNode::SDKCmdNode(const rclcpp::NodeOptions & options)
: Node("user_command_node", options), running_(true)
{
  pub_freq_ = this->declare_parameter("pub_freq", 20.0);
  linear_vel_ = this->declare_parameter("linear_velocity", 0.5);
  angular_vel_ = this->declare_parameter("angular_velocity", 0.5);
  vertical_vel_ = this->declare_parameter("vertical_velocity", 0.15);
  max_linear_vel_ = this->declare_parameter("max_linear_velocity", 1.0);
  max_angular_vel_ = this->declare_parameter("max_angular_velocity", 1.0);
  pose_angle_deg_ = this->declare_parameter("pose_angle_deg", 8.0);

  pub_freq_ = std::max(pub_freq_, 1.0);
  linear_vel_ = std::clamp(linear_vel_, 0.0, max_linear_vel_);
  angular_vel_ = std::clamp(angular_vel_, 0.0, max_angular_vel_);

  RCLCPP_INFO(
    this->get_logger(),
    "D1 ROS 2 SDK Keyboard Demo started (namespace: %s, pub_freq: %.1f Hz)\n"
    "Control Keys:\n"
    "  m     : toggle SDK mode via %s\n"
    "  w / s : forward / backward (+/-%.2f m/s)\n"
    "  a / d : strafe left / right (+/-%.2f m/s)\n"
    "  q / e : rotate left / right (+/-%.2f rad/s)\n"
    "  z / c : raise / lower base height (+/-%.2f m/s)\n"
    "  space : stop (zero all velocities)\n"
    "  1     : transform_up (stand)\n"
    "  2     : transform_down (lie down -> idle)\n"
    "  3     : loco (default locomotion)\n"
    "  4     : car (crawl / wheel mode)\n"
    "  5 / 6 / 7 / 8 : rl_1 / rl_2 / rl_3 / rl_4\n"
    "  u / i : pitch +%.1f / -%.1f deg\n"
    "  j / l : roll  +%.1f / -%.1f deg\n"
    "  r     : reset pose to horizontal\n"
    "  x     : stop and exit",
    this->get_namespace(), pub_freq_, ros_service::set_sdk_mode.c_str(), linear_vel_, linear_vel_,
    angular_vel_, vertical_vel_, pose_angle_deg_, pose_angle_deg_, pose_angle_deg_,
    pose_angle_deg_);

  // Match command_gateway's sensor_qos (BEST_EFFORT + VOLATILE + KeepLast(1))
  const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  // Match rl_controller/fsm and command_gateway/sdk_mode (RELIABLE + TRANSIENT_LOCAL)
  const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

  user_command_publisher_ =
    this->create_publisher<ddt_msgs::msg::UserCommand>(ros_topic::user_command, sensor_qos);

  fsm_feedback_sub_ = this->create_subscription<std_msgs::msg::String>(
    ros_topic::fsm_mode, state_qos,
    std::bind(&SDKCmdNode::fsmFeedbackCallback, this, std::placeholders::_1));

  sdk_mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    ros_topic::sdk_mode, state_qos,
    std::bind(&SDKCmdNode::sdkModeCallback, this, std::placeholders::_1));

  set_sdk_mode_client_ = this->create_client<std_srvs::srv::SetBool>(ros_service::set_sdk_mode);

  resetMotion();
  updatePose(0.0, 0.0, 0.0);

  keyboard_thread_ = std::thread(&SDKCmdNode::keyboardListener, this);

  const auto period = std::chrono::duration<double>(1.0 / pub_freq_);
  timer_ = this->create_wall_timer(period, std::bind(&SDKCmdNode::controlTimerCallback, this));
}

SDKCmdNode::~SDKCmdNode()
{
  running_ = false;
  if (keyboard_thread_.joinable()) {
    keyboard_thread_.join();
  }
  RCLCPP_INFO(this->get_logger(), "SDK Command Node shutting down.");
}

void SDKCmdNode::controlTimerCallback()
{
  auto cmd_msg = std::make_unique<ddt_msgs::msg::UserCommand>();
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    cmd_msg->twist = current_command_.twist;
    cmd_msg->pose = current_command_.pose;
    cmd_msg->fsm_mode = pending_fsm_state_;
    // Only send fsm_mode once per key press so finished transitions are not re-triggered.
    pending_fsm_state_.clear();
  }
  cmd_msg->header.stamp = this->get_clock()->now();
  cmd_msg->header.frame_id = "sdk";

  user_command_publisher_->publish(std::move(cmd_msg));
}

void SDKCmdNode::fsmFeedbackCallback(const std_msgs::msg::String::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (msg->data != observed_fsm_state_) {
    observed_fsm_state_ = msg->data;
    RCLCPP_INFO(this->get_logger(), "[FSM] current state: %s", observed_fsm_state_.c_str());
  }
}

void SDKCmdNode::sdkModeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (!sdk_mode_known_ || msg->data != sdk_mode_enabled_) {
    sdk_mode_known_ = true;
    sdk_mode_enabled_ = msg->data;
    RCLCPP_INFO(
      this->get_logger(), "[SDK] sdk_mode is now: %s", sdk_mode_enabled_ ? "ENABLED" : "DISABLED");
  }
}

void SDKCmdNode::requestSdkMode(bool enable)
{
  if (!set_sdk_mode_client_->service_is_ready()) {
    RCLCPP_WARN(
      this->get_logger(), "Service %s is not available yet (check robot_ns and DDS connection).",
      set_sdk_mode_client_->get_service_name());
    return;
  }

  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = enable;
  RCLCPP_INFO(this->get_logger(), "Requesting SDK mode -> %s ...", enable ? "ENABLE" : "DISABLE");

  set_sdk_mode_client_->async_send_request(
    request, [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
      const auto response = future.get();
      if (response->success) {
        RCLCPP_INFO(this->get_logger(), "set_sdk_mode succeeded: %s", response->message.c_str());
      } else {
        RCLCPP_WARN(this->get_logger(), "set_sdk_mode rejected: %s", response->message.c_str());
      }
    });
}

void SDKCmdNode::keyboardListener()
{
  int tty_fd = open("/dev/tty", O_RDWR | O_NOCTTY);
  if (tty_fd < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open /dev/tty: %s", strerror(errno));
    return;
  }

  struct termios oldt;
  struct termios newt;
  tcgetattr(tty_fd, &oldt);
  newt = oldt;
  newt.c_lflag &= ~(ICANON | ECHO);
  tcsetattr(tty_fd, TCSANOW, &newt);

  int flags = fcntl(tty_fd, F_GETFL, 0);
  fcntl(tty_fd, F_SETFL, flags | O_NONBLOCK);

  RCLCPP_INFO(this->get_logger(), "Keyboard listener started.");

  while (running_ && rclcpp::ok()) {
    char key = 0;
    ssize_t nread = read(tty_fd, &key, 1);
    if (nread > 0) {
      handleKeyPress(key);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  tcsetattr(tty_fd, TCSANOW, &oldt);
  close(tty_fd);
}

void SDKCmdNode::handleKeyPress(char key)
{
  bool toggle_sdk = false;
  bool target_sdk_enable = false;

  {
    std::lock_guard<std::mutex> lock(control_mutex_);

    switch (key) {
      case 'm':
        toggle_sdk = true;
        target_sdk_enable = !sdk_mode_enabled_;
        break;

      case 'w':
        current_command_.twist.linear.x =
          std::clamp(linear_vel_, -max_linear_vel_, max_linear_vel_);
        current_command_.twist.linear.y = 0.0;
        RCLCPP_INFO(this->get_logger(), "Forward (vx=%.2f)", current_command_.twist.linear.x);
        break;

      case 's':
        current_command_.twist.linear.x =
          std::clamp(-linear_vel_, -max_linear_vel_, max_linear_vel_);
        current_command_.twist.linear.y = 0.0;
        RCLCPP_INFO(this->get_logger(), "Backward (vx=%.2f)", current_command_.twist.linear.x);
        break;

      case 'a':
        current_command_.twist.linear.y =
          std::clamp(linear_vel_, -max_linear_vel_, max_linear_vel_);
        current_command_.twist.linear.x = 0.0;
        RCLCPP_INFO(this->get_logger(), "Strafe Left (vy=%.2f)", current_command_.twist.linear.y);
        break;

      case 'd':
        current_command_.twist.linear.y =
          std::clamp(-linear_vel_, -max_linear_vel_, max_linear_vel_);
        current_command_.twist.linear.x = 0.0;
        RCLCPP_INFO(this->get_logger(), "Strafe Right (vy=%.2f)", current_command_.twist.linear.y);
        break;

      case 'q':
        current_command_.twist.angular.z =
          std::clamp(angular_vel_, -max_angular_vel_, max_angular_vel_);
        RCLCPP_INFO(this->get_logger(), "Rotate Left (wz=%.2f)", current_command_.twist.angular.z);
        break;

      case 'e':
        current_command_.twist.angular.z =
          std::clamp(-angular_vel_, -max_angular_vel_, max_angular_vel_);
        RCLCPP_INFO(this->get_logger(), "Rotate Right (wz=%.2f)", current_command_.twist.angular.z);
        break;

      case 'z':
        current_command_.twist.linear.z = vertical_vel_;
        RCLCPP_INFO(this->get_logger(), "Raise Height (vz=%.2f)", current_command_.twist.linear.z);
        break;

      case 'c':
        current_command_.twist.linear.z = -vertical_vel_;
        RCLCPP_INFO(this->get_logger(), "Lower Height (vz=%.2f)", current_command_.twist.linear.z);
        break;

      case ' ':
        resetMotion();
        RCLCPP_INFO(this->get_logger(), "Stop (zero velocities)");
        break;

      case '1':
        pending_fsm_state_ = "transform_up";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> transform_up");
        break;

      case '2':
        pending_fsm_state_ = "transform_down";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> transform_down");
        break;

      case '3':
        pending_fsm_state_ = "loco";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> loco");
        break;

      case '4':
        pending_fsm_state_ = "car";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> car");
        break;

      case '5':
        pending_fsm_state_ = "rl_1";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> rl_1");
        break;

      case '6':
        pending_fsm_state_ = "rl_2";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> rl_2");
        break;

      case '7':
        pending_fsm_state_ = "rl_3";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> rl_3");
        break;

      case '8':
        pending_fsm_state_ = "rl_4";
        RCLCPP_INFO(this->get_logger(), "Request FSM -> rl_4");
        break;

      case 'u':
        updatePose(pose_angle_deg_, 0.0, 0.0);
        RCLCPP_INFO(this->get_logger(), "Pose pitch -> +%.1f deg", pose_angle_deg_);
        break;

      case 'i':
        updatePose(-pose_angle_deg_, 0.0, 0.0);
        RCLCPP_INFO(this->get_logger(), "Pose pitch -> -%.1f deg", pose_angle_deg_);
        break;

      case 'j':
        updatePose(0.0, pose_angle_deg_, 0.0);
        RCLCPP_INFO(this->get_logger(), "Pose roll -> +%.1f deg", pose_angle_deg_);
        break;

      case 'l':
        updatePose(0.0, -pose_angle_deg_, 0.0);
        RCLCPP_INFO(this->get_logger(), "Pose roll -> -%.1f deg", pose_angle_deg_);
        break;

      case 'r':
        updatePose(0.0, 0.0, 0.0);
        RCLCPP_INFO(this->get_logger(), "Reset pose to horizontal (0, 0, 0)");
        break;

      case 'x':
        resetMotion();
        RCLCPP_INFO(this->get_logger(), "Stopping and exiting...");
        running_ = false;
        rclcpp::shutdown();
        break;

      default:
        break;
    }
  }

  if (toggle_sdk) {
    requestSdkMode(target_sdk_enable);
  }
}

void SDKCmdNode::updatePose(double pitch_deg, double roll_deg, double yaw_deg)
{
  const auto yaw_q = d1_utils::yawToQuaternion(d1_utils::degToRad(yaw_deg));
  const auto pitch_q = d1_utils::pitchToQuaternion(d1_utils::degToRad(pitch_deg));
  const auto roll_q = d1_utils::rollToQuaternion(d1_utils::degToRad(roll_deg));
  const auto body_pose =
    d1_utils::multiplyQuaternions(d1_utils::multiplyQuaternions(yaw_q, pitch_q), roll_q);

  current_command_.pose.position.x = 0.0;
  current_command_.pose.position.y = 0.0;
  current_command_.pose.position.z = 0.0;
  current_command_.pose.orientation.x = body_pose.x;
  current_command_.pose.orientation.y = body_pose.y;
  current_command_.pose.orientation.z = body_pose.z;
  current_command_.pose.orientation.w = body_pose.w;
}

void SDKCmdNode::resetMotion()
{
  current_command_.twist.linear.x = 0.0;
  current_command_.twist.linear.y = 0.0;
  current_command_.twist.linear.z = 0.0;
  current_command_.twist.angular.x = 0.0;
  current_command_.twist.angular.y = 0.0;
  current_command_.twist.angular.z = 0.0;
}
