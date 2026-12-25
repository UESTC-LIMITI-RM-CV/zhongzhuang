# ROS2 发送接收链路坐标系验证记录

## 1. 验证信息

- 验证时间：2026-12-09 17:42 UTC
- 主机：`tegra-ubuntu`
- 工作区：`/home/amov/workspace/verison_better/version2`
- 主网口地址：`192.168.5.239/24`
- ROS2 通信包：`/home/amov/workspace/ros2`
- 本次不修改 ROS2 通信包

验证方法：

1. 检查发送、反馈、跟踪、PnP 和 TF 源码中的坐标定义。
2. 读取真实 `/gimbal_feedback` 数据并观察 `get_globalAngle` 输出。
3. 向独立的 `/test/gimbal_feedback` 注入已知角度，验证完整 TF 数值。
4. 使用独立的 `/test/*` 话题验证 `sendmsg` 目标角和开火映射，
   不向实车 `/fire_command` 发送测试目标。
5. 检查最终 `install` 中不存在旧本地 `senddata` 或 `Datainterface`。

## 2. 当前链路

```text
相机图像 / PnP
    |
    v
C: camera_optical_frame
    |  R_c2i, T_c2i（camera.yml）
    v
G: 枪口 FLU（x 前 / y 左 / z 上）
    |  IMU 姿态 R_world2imu
    v
参考算法内部坐标
    |  转回 odom FLU
    v
AimCommand
    |
    v
sendmsg
    |
    v
/fire_command: tar_yaw / tar_pitch
    |
    v
ROS2 communication_node -> 下位机

下位机 -> /gimbal_feedback
    |
    v
get_globalAngle
    |
    v
/gimbal/global_angle
    |
    +--> fire_control
    +--> publish_tf
    +--> 调试与旧兼容节点
```

## 3. 坐标系定义

| 坐标/接口 | 轴向或字段定义 | 单位/符号 |
| --- | --- | --- |
| 相机光学系 `camera_optical_frame` | x 右、y 下、z 前 | m，ROS 光学系 |
| 枪口/云台系 `G` | x 前、y 左、z 上 | m，右手系，原点为枪口中心 |
| `odom` / 车体系 | x 前、y 左、z 上 | m；yaw 左转为正，elevation 抬头为正 |
| 参考算法内部系 | X 左、Y 前、Z 下 | yaw 右转为正，pitch 抬头为正 |
| `GimbalFeedback.x` | roll | rad，当前不使用 |
| `GimbalFeedback.y` | pitch 原始轴 | rad，映射后取负为 elevation |
| `GimbalFeedback.z` | yaw 原始轴 | rad，左转为正 |
| `Globalangle.yaw` | odom yaw | rad，左转为正 |
| `Globalangle.pitch` | elevation | rad，抬头为正 |
| `AimCommand.yaw` | odom 目标 yaw | rad，左转为正 |
| `AimCommand.pitch` | 目标 elevation | rad，抬头为正 |
| ROS2 `FireCommand.tar_yaw` | 下位机目标 yaw | rad，左转为正 |
| ROS2 `FireCommand.tar_pitch` | 下位机 wire pitch | rad，保持旧下位机的低头为正约定 |

## 4. 相机到枪口/云台

`src/shtech_core/config/camera.yml` 中：

```text
coordinate_convention: gun_flu
```

当前旋转：

```text
R_c2i =
[ 0   0   1
 -1   0   0
  0  -1   0 ]
```

该矩阵完成：

```text
camera x（右）   -> G -y（左的负方向）
camera y（下）   -> G -z（上的负方向）
camera z（前）   -> G +x（前）
```

因此相机系和 `G` 系的轴映射正确。

当前平移：

```text
T_c2i = [-0.048, -0.075, 0.0033] m
```

含义是相机参考点在枪口后方 48 mm、右侧 75 mm、上方 3.3 mm。

状态：相机光轴平行枪管的理想安装假设成立；实际安装角
`camera_roll/pitch/yaw_offset` 仍未标定，当前都为 0。

## 5. IMU 与参考算法

实际编译的节点是：

```text
src/shtech_core/src/shtech_tracker_v2_node.cpp
```

陀螺仪输入保持 MCU 原始约定：

```text
raw yaw   ：左转为正
raw pitch ：低头为正
```

进入参考算法前转换为：

```text
internal yaw   = -raw yaw
internal pitch = -raw pitch
internal roll  =  raw roll
```

参考算法内部再通过 `Attitude::R_world2imu()` 完成世界系到 IMU 系的旋转。

跟踪结果转回 `odom` 时使用：

```text
odom x = internal Y
odom y = internal X
odom z = -internal Z
odom yaw = -internal yaw
```

`AimCommand.predicted_position` 和 `AimCommand.yaw` 已按上述关系转换，
因此 `AimCommand` 的对外坐标为：

```text
x 前 / y 左 / z 上；yaw 左转为正；pitch 抬头为正
```

## 6. ROS2 反馈映射

`get_globalAngle` 当前映射：

```text
yaw   = yaw_sign   * feedback.z
pitch = pitch_sign * feedback.y
```

默认参数：

```text
yaw_sign   = +1.0
pitch_sign = -1.0
```

所以：

```text
feedback.z = +0.3 rad  -> Globalangle.yaw   = +0.3 rad
feedback.y = -0.2 rad  -> Globalangle.pitch = +0.2 rad
```

这与旧 IMU 路径的方向约定一致：

```text
yaw：左转为正
pitch：Globalangle/elevation 抬头为正
```

## 7. TF 链

默认单 Yaw 链：

```text
odom -> gimbal_yaw -> gimbal_pitch -> camera_optical_frame
```

角度转换：

```text
gimbal_yaw   = Globalangle.yaw
elevation    = Globalangle.pitch
pitch_rpy    = -elevation
```

这里取负是因为 ROS TF 的 RPY 中，绕 +y 旋转表示低头；
内部 elevation 表示抬头为正。

单 Yaw 链的轴间平移：

```text
大 Yaw -> 小 Yaw: (0.1129, 0.00317, 0)
小 Yaw -> pitch : (0, 0, 0.176)
```

`pitch -> camera_optical_frame` 静态 TF：

```text
translation = (0.143176, -0.075, 0.0033) m
rotation    = RPY(-pi/2, 0, -pi/2)
```

旋转矩阵为：

```text
[ 0   0   1
 -1   0   0
  0  -1   0 ]
```

它把相机 x 右 / y 下 / z 前映射为云台 -y / -z / +x，
即云台 y 左 / z 上 / x 前。映射正确。

## 8. 发送侧坐标映射

`AimCommand` 到 ROS2 `FireCommand`：

```text
tar_yaw   = target_yaw_sign   * AimCommand.yaw
tar_pitch = target_pitch_sign * AimCommand.pitch
```

默认：

```text
target_yaw_sign   = +1.0
target_pitch_sign = -1.0
```

取负的原因：

- `AimCommand.pitch` 是抬头为正。
- 旧本地 `senddata` 发给下位机时使用 `aim_pitch = -pitch`。
- ROS2 新接口 `tar_pitch` 保持同一下位机物理符号约定。

开火映射：

```text
fire_allowed = 火控允许开火 ? 1 : 0
fire         = 当前周期存在触发沿 ? 1 : 0
```

## 9. 验证结果

### 9.1 反馈与 Globalangle

真实反馈测试中：

```text
GimbalFeedback.y ≈ -0.0028 rad
GimbalFeedback.z ≈ +0.004 rad
```

输出：

```text
Globalangle.yaw   ≈ +0.004 rad
Globalangle.pitch ≈ +0.0028 rad
valid = true
```

结果：通过。

### 9.2 已知角度注入

向 `/test/gimbal_feedback` 注入：

```text
y = -0.2 rad
z = +0.3 rad
```

得到：

```text
Globalangle.yaw   = +0.3 rad
Globalangle.pitch = +0.2 rad
```

结果：通过。

### 9.3 动态 TF

输入：

```text
yaw       = +0.3 rad
elevation = +0.2 rad
pitch_rpy = -0.2 rad
```

`tf2_echo odom gimbal_pitch` 实测：

```text
Translation: [0.107, 0.036, 0.176]
RPY:         [0.000, -0.200, 0.300] rad
```

理论平移：

```text
x = 0.1129*cos(0.3) - 0.00317*sin(0.3) ≈ 0.1069 m
y = 0.1129*sin(0.3) + 0.00317*cos(0.3) ≈ 0.0364 m
z = 0.176 m
```

结果：通过。

### 9.4 静态相机 TF

`tf2_echo gimbal_pitch camera_optical_frame` 实测：

```text
Translation: [0.143, -0.075, 0.003]
RPY:         [-1.571, 0.000, -1.571] rad
RPY degree:  [-90.000, 0.000, -90.000]
```

结果：通过。

### 9.5 sendmsg 隔离验证

输入：

```text
AimCommand.yaw   = +0.4 rad
AimCommand.pitch = +0.1 rad
```

输出：

```text
tar_yaw   = +0.4 rad
tar_pitch = -0.1 rad
fire_allowed = 1
```

结果：通过。

开火脉冲测试：

```text
输出总数        = 56
fire=1 的数量   = 1
fire=1 所在序号 = 19
其余 fire       = 0
```

结果：通过。单次触发只下发一个发布周期。

### 9.6 旧链路残留

检查结果：

- `ros2 pkg prefix senddata` 只指向 ROS2 的
  `/home/amov/workspace/ros2/install/senddata`。
- `version2/install` 中不存在本地 `senddata`。
- `auto_aim_interfaces/msg/Datainterface` 查询不到。
- `shtech_core` 和 `bringup` launch 中不存在本地 `senddata` 启动项。
- 失效串口模式参数已从 launch 参数表移除。

结果：通过。

## 10. 本次清理与改动

- `sendmsg` 从 `/ultimate`、`Datainterface` 改为 ROS2
  `/fire_command`、`interface/msg/FireCommand`。
- `get_globalAngle` 从旧 `/gimbal/raw_angle` 改为
  `interface/msg/GimbalFeedback`。
- 保留内部 `/gimbal/global_angle` 接口，使火控和 TF 下游不变。
- 删除本地 `senddata` 源码、build 和 install 产物。
- 删除 `Datainterface.msg` 和 `/ultimate` 残留。
- 删除 `start_serial` 及不再生效的底盘/云台/发射模式 launch 参数。
- 重新生成 `shtech_core`、`transform`、`sendmsg`、`aim_solver` 和
  `auto_aim_interfaces`。
- 重新安装 `bringup`、`bringup_legacy` launch。
- ROS2 通信包未修改。

## 11. 仍需现场确认

以下项目无法只靠静态代码或合成消息确认：

1. 实车左右转动时 `GimbalFeedback.z` 是否左转变大。
2. 实车抬头时 `GimbalFeedback.y` 是否变小，从而使
   `Globalangle.pitch` 变大。
3. ROS2 下位机接收 `tar_pitch` 后的实际运动方向是否与旧链路一致。
4. 相机安装角 `roll/pitch/yaw_offset` 仍未标定，当前按 0 处理。
5. 小 Yaw 编码器仍无数据源，`dual_yaw_enabled=false`，
   单 Yaw 链存在约厘米级轴间近似误差。
6. `GimbalFeedback` 没有采样时间戳，只能使用接收时间做时间对齐。

数值链、消息映射和 TF 已通过；剩余项目属于真实机械方向验收和外参标定。
