# ROS2 发送接收链路迁移记录

日期：2026-12-09

本次迁移只修改 `verison_better/version2`，不修改
`/home/amov/workspace/ros2` 中的 ROS2 通信包。

## 1. 迁移目标

让 ROS2 的 `senddata` 包成为唯一的串口通信节点：

- 自瞄发送端不再直接打开串口。
- `version_better` 将目标角和开火命令发布到 ROS2 的 `/fire_command`。
- 下位机反馈由 ROS2 的 `/gimbal_feedback` 接收。
- `version_better` 内部原有的 `/gimbal/global_angle` 接口保持不变，
  避免修改火控和跟踪模块。

## 2. 改动前链路

```text
shtech_tracker / aim_command
        |
        v
sendmsg
  Datainterface
  /ultimate
        |
        v
本地 senddata
  CtrlCmdPacket
  直接打开串口
        |
        v
下位机

本地 IMU / euler_angles_stamped
        |
        v
imu_angle_bridge
  /gimbal/raw_angle
        |
        v
get_globalAngle
  /gimbal/global_angle
```

## 3. 改动后链路

```text
shtech_tracker / aim_command
        |
        v
sendmsg
  interface/msg/FireCommand
  /fire_command
        |
        v
ROS2 communication_node
  senddata 包
        |
        v
下位机

下位机
        |
        v
ROS2 communication_node
  /gimbal_feedback
  interface/msg/GimbalFeedback
        |
        v
get_globalAngle
  /gimbal/global_angle
        |
        +--> fire_control
        +--> publish_tf / 坐标链
        +--> 调试节点
```

ROS2 的 `communication_node` 负责串口帧、CRC、请求响应和缓存。
`version_better` 只负责 ROS2 话题的生产和消费。

## 4. 发送侧字段映射

`sendmsg` 原来发布 `auto_aim_interfaces/msg/Datainterface` 到 `/ultimate`，
现在发布 `interface/msg/FireCommand` 到 `/fire_command`。

| ROS2 字段 | 来源 |
| --- | --- |
| `tar_yaw` | 瞄准目标 `yaw`，弧度 |
| `tar_pitch` | 瞄准目标 `pitch`，弧度 |
| `fire_allowed` | 火控 `fire_allowed`，`bool -> uint8` |
| `fire` | 火控 `fire_trigger`，单周期脉冲，`bool -> uint8` |

默认符号参数：

- `target_yaw_sign = 1.0`
- `target_pitch_sign = -1.0`

`target_pitch_sign=-1.0` 用于保持旧本地 `senddata` 的发送约定：
内部 `pitch` 是抬头为正，旧协议发送时取负。若 ROS2 下位机实际约定相反，
运行时只需调整该参数，不需要改代码。

发送端仍保留：

- 100 Hz 默认发布频率。
- 目标超时判断。
- 开火超时判断。
- 单周期开火脉冲。
- 无有效瞄准时禁止开火，并保持最后一次目标角。

ROS2 的 `/fire_command` 没有 `valid` 字段。无效状态通过
`fire_allowed=0`、`fire=0` 表达。

## 5. 反馈侧字段映射

`get_globalAngle` 原来订阅：

```text
/gimbal/raw_angle
auto_aim_interfaces/msg/Globalangle
```

现在订阅：

```text
/gimbal_feedback
interface/msg/GimbalFeedback
```

当前按 ROS 常用九轴姿态顺序解释：

| `GimbalFeedback` 字段 | 含义 |
| --- | --- |
| `x` | roll，当前不使用 |
| `y` | pitch |
| `z` | yaw |

映射关系：

```text
yaw   = yaw_sign   * feedback.z
pitch = pitch_sign * feedback.y
```

默认符号参数：

- `yaw_sign = 1.0`
- `pitch_sign = -1.0`

`get_globalAngle` 对外仍然发布原来的：

```text
/gimbal/global_angle
auto_aim_interfaces/msg/Globalangle
```

因此 `fire_control`、`publish_tf` 和调试显示的输入格式没有变化。

注意：`GimbalFeedback` 没有 `header`，所以
`/gimbal/global_angle.header.stamp` 使用收到消息时的本机时间，
不是下位机采样时间。

## 6. 本地 senddata 处理

已从以下启动文件移除本地 `senddata` 节点：

- `src/shtech_core/launch/shtech_core.launch.py`
- `src/bringup_legacy/launch/full_system.launch.py`

同时从 `bringup` 和 `bringup_legacy` 的依赖中移除 `senddata`。

旧本地通信链路已经彻底清理：

- 删除 `src/senddata` 源码包。
- 删除 `build/senddata` 和 `install/senddata` 生成产物。
- 删除 `msg/Datainterface.msg` 及接口生成项。
- 删除 `/ultimate` 发送链路。
- 删除 `start_serial`、`robot_mode`、`chassis_mode`、`spin_dir`、
  `gimbal_mode`、`shoot_mode`、`fric_mode`、`supply_mode` 等已失效参数。
- 从 `bringup` 和 `bringup_legacy` 的依赖中删除本地 `senddata`。

当前 `ros2 pkg prefix senddata` 只指向：

```text
/home/amov/workspace/ros2/install/senddata
```

`version2/install` 中不存在本地 `senddata` 或 `Datainterface`。

## 7. 修改文件

主要修改：

```text
src/sendmsg/src/sendmsg.cpp
src/sendmsg/CMakeLists.txt
src/sendmsg/package.xml

src/transform/src/get_globalAngle.cpp
src/transform/CMakeLists.txt
src/transform/package.xml

src/shtech_core/launch/shtech_core.launch.py
src/shtech_core/package.xml

src/bringup_legacy/launch/full_system.launch.py
src/bringup/package.xml
src/bringup_legacy/package.xml

删除：

src/senddata/
src/rm_auto_aim/auto_aim_interfaces/msg/Datainterface.msg
```

## 8. 构建

### ROS2 通信包

ROS2 包本身没有修改。若已经构建完成，直接 source：

```bash
source /opt/ros/jazzy/setup.bash
source /home/amov/workspace/ros2/install/setup.bash
```

### version_better

`sendmsg` 和 `transform` 现在依赖 ROS2 的 `interface` 包。
构建前必须同时 source ROS2 的 `install/setup.bash`。

```bash
source /opt/ros/jazzy/setup.bash
source /home/amov/workspace/ros2/install/setup.bash

cd /home/amov/workspace/verison_better/version2
colcon build \
  --packages-select auto_aim_interfaces transform sendmsg \
  --cmake-clean-cache
```

本次已经编译通过：

```text
auto_aim_interfaces
transform
sendmsg
```

## 9. 运行顺序

终端 1：启动 ROS2 串口通信节点。

```bash
source /opt/ros/jazzy/setup.bash
source /home/amov/workspace/ros2/install/setup.bash

ros2 launch senddata communication.launch.py
```

终端 2：启动当前自瞄项目主链。

```bash
cd /home/amov/workspace/verison_better/version2
./start_aim.sh
```

`start_aim.sh` 会依次 source ROS Jazzy、ROS 通信工作区和当前项目，
然后启动 `bringup/full_system.launch.py`。需要覆盖 IMU 串口时：

```bash
./start_aim.sh \
  imu_serial_port:=/dev/serial/by-id/your-imu-port
```

串口只由 ROS2 的 `communication_node` 打开；`version_better` 已无本地串口节点。

## 10. 联调检查

检查发送端：

```bash
ros2 topic info /fire_command -v
ros2 topic echo /fire_command
```

预期：

- `/fire_command` 类型为 `interface/msg/FireCommand`。
- `/communication_node` 是订阅者。
- `/sendmsg` 是发布者。

检查反馈端：

```bash
ros2 topic echo /gimbal_feedback
ros2 topic echo /gimbal/global_angle
```

检查节点连接：

```bash
ros2 node info /communication_node
ros2 node info /sendmsg
ros2 node info /get_global_angle
```

## 11. 现场确认项

必须现场确认以下两项：

1. 抬头时 `/gimbal_feedback.y` 的符号，以及
   `/gimbal/global_angle.pitch` 是否抬头变正。
2. `/fire_command.tar_pitch` 的正负方向是否与下位机一致。

若反馈方向不对，运行时可覆盖参数：

```bash
ros2 run transform get_globalAngle \
  --ros-args \
  -p input_topic:=/gimbal_feedback \
  -p yaw_sign:=1.0 \
  -p pitch_sign:=1.0
```

若发送方向不对，运行 `sendmsg` 时可覆盖：

```bash
ros2 run sendmsg sendmsg \
  --ros-args \
  -p target_yaw_sign:=1.0 \
  -p target_pitch_sign:=1.0
```

## 12. 已知限制

- ROS2 的 `FireCommand` 只有目标角和开火字段，不能继续携带
  `robot_mode`、`chassis_mode`、`spin_dir`、`gimbal_mode`、
  `shoot_mode`、`fric_mode`、`supply_mode`。
- `/gimbal_feedback` 没有采样时间戳，当前延迟补偿只能使用接收时间。
- `/gimbal_feedback.x/y/z` 的轴顺序目前按 roll/pitch/yaw 约定解释；
  如果下位机实际定义不同，只修改 `get_globalAngle` 的字段映射。
- 本地 `senddata` 源码包和生成产物均已删除。
