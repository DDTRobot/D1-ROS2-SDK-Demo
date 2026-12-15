# D1-ROS2-SDK-Demo

基于 ROS 2 Humble 的 D1 上层控制 SDK 键盘例程，演示如何：

- 通过 `/$ROBOT_NS/command/set_sdk_mode` 开启/关闭 SDK 模式，并监听 `/$ROBOT_NS/command_gateway/sdk_mode` 与 `/$ROBOT_NS/rl_controller/fsm` 状态反馈；
- 以 `BEST_EFFORT / VOLATILE` QoS 持续向 `/$ROBOT_NS/command/user_command`（`ddt_msgs/msg/UserCommand`）发布状态机、速度和姿态指令。

详细接口文档请参阅 [D1 开发手册 — ROS 2 接口参考](https://d1-development-manual-cn.readthedocs.io/zh-cn/latest/pages/ROS2_Reference.html)。

---

## 目录结构

| 包名 | 说明 |
| --- | --- |
| `ddt_msgs` | D1 自定义 ROS 2 消息与服务定义（与现行 `d1-ros2` 同步） |
| `d1_bringup` | 话题/服务常量、欧拉角-四元数工具库与启动入口 `sdk_launch.py` |
| `user_command` | 键盘控制示例节点 `user_command_node` 与参数配置 `config/param.yaml` |

---

## 快速开始

### 1. 编译工程

```bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions

mkdir -p ~/d1_ws/src
cd ~/d1_ws/src
git clone https://github.com/DDTRobot/D1-ROS2-SDK-Demo.git

cd ~/d1_ws
# 机器人本机编译前先加载系统环境：
#   source /opt/d1_ros2/env.sh
# 开发主机编译前先加载 ROS 2 环境：
#   source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

### 2. 启动节点

#### 方式 A：在机器人本机运行

```bash
source /opt/d1_ros2/env.sh
source ~/d1_ws/install/setup.bash
ros2 launch d1_bringup sdk_launch.py
```

`sdk_launch.py` 会按优先级自动识别目标命名空间：`robot_ns` 启动参数 > `$ROBOT_NS` 环境变量 > `/proc/device-tree/serial-number` > 默认 `d1`。

#### 方式 B：在开发主机跨主机运行

先确保机器人与开发主机在同一网段、使用相同的 `ROS_DOMAIN_ID`（默认 `42`）与 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`，并通过 `ros2 topic list` 确认机器人命名空间（例如 `d13007137`）：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

source ~/d1_ws/install/setup.bash
ros2 launch d1_bringup sdk_launch.py robot_ns:=d13007137
```

---

## 开启 SDK 模式

机器人默认接收遥控器控制，只有启用 SDK 模式后 `command_gateway` 才会接收 `/$ROBOT_NS/command/user_command`（注意：Dock 已连接且本机为从机时不允许开启 SDK 模式）：

- **方式一（推荐）**：启动本例程后直接按 **`m`** 键，通过 `/$ROBOT_NS/command/set_sdk_mode` 服务切换 SDK 模式；
- **方式二**：在终端手动调用服务：
  ```bash
  ros2 service call /$ROBOT_NS/command/set_sdk_mode std_srvs/srv/SetBool "{data: true}"
  ```
- **方式三**：使用遥控器菜单页面一 **`03`（SDK Mode）** 开启（带 `*` 即表示已启用）。

---

## 键盘按键说明

| 按键 | 功能 | 说明 |
| --- | --- | --- |
| `m` | 切换 SDK 模式 | 调用 `/$ROBOT_NS/command/set_sdk_mode` |
| `w` / `s` | 前进 / 后退 | `twist.linear.x`（默认 `±0.5 m/s`） |
| `a` / `d` | 左移 / 右移 | `twist.linear.y`（默认 `±0.5 m/s`） |
| `q` / `e` | 左转 / 右转 | `twist.angular.z`（默认 `±0.5 rad/s`） |
| `z` / `c` | 升高 / 降低机身 | `twist.linear.z`（适用于含 `base_height` 通道的策略） |
| `Space` | 停止运动 | 将所有线速度、角速度清零 |
| `1` | 站立 | 请求切换至 `transform_up` |
| `2` | 趴下 | 请求切换至 `transform_down`（完成后自动进入 `idle`） |
| `3` | 主运动模式 | 请求切换至 `loco` |
| `4` | 车 / 匍匐模式 | 请求切换至 `car` |
| `5` / `6` / `7` / `8` | 扩展技能 | 请求切换至 `rl_1` / `rl_2` / `rl_3` / `rl_4`（以实机 `controllers.yaml` 为准） |
| `u` / `i` | 抬头 / 低头 | 设置机身俯仰角 `pitch`（默认 `±8°`，写入 `pose.orientation`） |
| `j` / `l` | 左滚 / 右滚 | 设置机身横滚角 `roll`（默认 `±8°`，写入 `pose.orientation`） |
| `r` | 重置姿态 | 恢复水平姿态 `(0°, 0°, 0°)` |
| `x` | 退出 | 清零速度并退出节点 |

可在 `user_command/config/param.yaml` 中调整发布频率（`pub_freq`）、默认速度步长、速度上限及姿态角幅值。

---

## 注意事项

1. **持续心跳与超时保护**：`command_gateway` 会检测 `/$ROBOT_NS/command/user_command` 心跳，若超过 `teleop_timeout`（默认 `2.0 s`）未收到消息会自动触发断连保护并将速度清零。本例程以 `20 Hz` 持续发布全量消息，并在按键后单次发送 `fsm_mode`。
2. **速度保持语义**：按下 `w/s/a/d/q/e/z/c` 后，节点会持续保持当前设定速度直到按下 `Space` 清零或退出，请务必在空旷安全环境下测试。
3. **QoS 一致性**：`command/user_command` 订阅端使用 `BEST_EFFORT / VOLATILE`，自定义 SDK 客户端请保持一致。
