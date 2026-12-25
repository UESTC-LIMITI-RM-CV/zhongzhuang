# 新旧链路整合与 Pred 乱跳修正记录

> 2026-12-09 链路迁移后说明：本文保留历史整合过程。当前版本已删除本地
> `senddata`、`Datainterface` 和 `/ultimate`，串口由 ROS2 `senddata` 包独占。

记录日期：2026-12-08  
工程目录：`/home/latte/ws/verison_better/version2`

## 1. 本次目标

1. 默认 `bringup/full_system.launch.py` 切换为参考工程核心链路。
2. 旧 `armor_tracker + choose_Armor + aim_command` 链路移入独立备用包。
3. 新链路 PnP 直接输出世界系 `odom`，避免二次坐标变换。
4. PnP 的装甲板尺寸和 TF 回退行为向参考工程对齐。
5. 调试窗口只保留一个。
6. 修正低速目标 `pred` 随镜头晃动乱跳的问题。

## 2. 当前启动方式

### 2.1 默认新链路

```bash
cd ~/ws/verison_better/version2
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 launch bringup full_system.launch.py
```

默认链路现在为：

```text
armor_detector
  -> pnp_solver
  -> shtech_tracker
  -> fire_control
  -> sendmsg
  -> senddata（start_serial:=true 时）
```

不再启动：

```text
armor_tracker_node
choose_Armor
aim_command
```

### 2.2 旧链路备用入口

旧链路已移动到 `bringup_legacy` 备用包：

```bash
ros2 launch bringup_legacy full_system.launch.py
```

两个 launch 入口必须二选一，不能同时启动。否则新旧节点会同时发布
`/tracker/target` 和 `/aim_solver/aim_command`。

## 3. Launch 文件调整

### 3.1 默认入口

文件：

```text
Armor_Detect-Track-main/src/bringup/launch/full_system.launch.py
```

现在作为新链路默认入口，内部包含：

```text
shtech_core/launch/shtech_core.launch.py
```

原有 launch 参数仍可通过 `bringup/full_system.launch.py` 传入，例如：

```bash
ros2 launch bringup full_system.launch.py \
  debug:=true \
  start_serial:=true
```

### 3.2 旧链路备用包

新增包：

```text
Armor_Detect-Track-main/src/bringup_legacy
```

旧链路 launch：

```text
bringup_legacy/launch/full_system.launch.py
```

`bringup` 默认包已移除对旧跟踪包 `armor_tracker` 和不存在包
`yolo_node` 的依赖，旧依赖转移到 `bringup_legacy`。

## 4. PnP 调整

文件：

```text
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/src/pnp_solver_node.cpp
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/include/armor_detector/pnp_solver_node.hpp
Armor_Detect-Track-main/src/bringup/config/calib.yaml
```

### 4.1 新链路直接输出 `odom`

在 `shtech_core.launch.py` 中，PnP 节点参数增加：

```yaml
output_frame: odom
```

PnP 内部完成：

```text
camera optical
  -> gimbal_pitch
  -> odom
```

`/detector/armors.header.frame_id` 因此为 `odom`。
`shtech_tracker` 收到后不再重复应用动态 TF。

### 4.2 装甲板尺寸向参考工程对齐

参考 `CoordTransformer` 默认尺寸：

```text
小装甲板宽度：135 mm
大装甲板宽度：228 mm
装甲板高度：56 mm
```

当前 PnP 默认值和 `calib.yaml` 已改为：

```yaml
armor:
  small_width: 0.135
  large_width: 0.228
  height: 0.056
```

### 4.3 图像时刻 TF 回退

参考工程在图像和最新姿态之间没有严格要求图像时刻 TF 已就绪。
当前 PnP 增加相同容错：

1. 优先查询图像时间戳对应的 TF。
2. 若出现外推异常，则回退到最新 TF。
3. 仍然失败时丢弃该装甲板结果。

日志：

```text
TF camera_optical_frame -> odom unavailable at image time; using latest TF
```

## 5. TF 对比结论

本次没有直接复制参考工程另一台车的相机外参。

核对结果：

1. 参考工程 `R_c2i`：

   ```text
   [ 0,  0, 1
    -1,  0, 0
     0, -1, 0 ]
   ```

2. 当前 `publish_tf` 的相机轴映射：

   ```text
   RPY = (-pi/2, 0, -pi/2)
   ```

   对应旋转矩阵与参考工程一致。

3. 参考工程相机平移：

   ```text
   T_c2i = (-0.048, -0.075, 0.0033)
   ```

4. 当前枪口相对 pitch 轴：

   ```text
   muzzle_x = 0.191176
   ```

   因此当前相机相对 pitch：

   ```text
   (0.191176 - 0.048, -0.075, 0.0033)
   = (0.143176, -0.075, 0.0033)
   ```

   与当前 `calib.yaml` 一致。

结论：相机轴旋转和相机平移没有发现抄错。当前 TF 数值继续使用本车已标定参数，
不照搬参考车数据。

## 6. Pred 乱跳的原因与修正

### 6.1 参考工程低速策略

参考 `Planner` 在低速时直接使用当前装甲板一维 KF：

```text
target.armor_x_state
target.armor_y_state
target.armor_z_state
```

对应参考文件：

```text
src/auto_aim_ros2/shtech_auto_aim/src/planner/Planner.cpp
```

### 6.2 修改前的问题

修改前，`shtech_core` 虽然内部同时运行装甲板 KF 和整车 IESEKF，
但瞄准输出始终使用整车 `tracked_state` 和四板最近点预测：

```text
predictClosestArmor(...)
```

镜头轻微晃动时：

```text
目标车中心基本不变
估计 yaw 轻微变化
armor_index 在 0/1/2/3 之间跳变
pred 突然换到另一块装甲板
```

表现就是目标没有移动，但预测点跟着镜头晃动。

### 6.3 修改后的策略

文件：

```text
Armor_Detect-Track-main/src/shtech_core/src/shtech_tracker_node.cpp
```

新增：

```cpp
preferArmorModel()
predictAimArmor()
```

规则：

1. `updating_model_type == ARMOR_MODEL` 时使用单板 KF。
2. `vehicle_model_trust == false` 时也回退单板 KF。
3. 只有整车模型已经获得足够换板证据并建立信任后，才使用四板最近点预测。

低速输出语义：

```text
armor_index = 0
armors_num = 1
position/velocity 来自当前装甲板一维 KF
```

`/tracker/target` 也同步为单板输出，避免调试界面继续读取抖动的四板整车状态。

### 6.4 新增诊断日志

瞄准日志增加模型和板号：

```text
aim: target=<id> model=ARMOR plate=0 ...
aim: target=<id> model=VEHICLE plate=<n> ...
```

目标静止或低速横移时，应主要看到：

```text
model=ARMOR plate=0
```

如果目标固定、镜头轻微晃动但日志仍在 `ARMOR plate=0`，`pred` 仍明显变化，
则下一步应检查 `/detector/armors` 的世界系位置是否本身在变化，重点查相机与 IMU/TF
的时间对齐。

## 7. 调试窗口精简

新链路只保留：

```text
armor_debug_view
```

已移除：

```text
aim_debug_view
choose_Armor_marker
```

启动：

```bash
ros2 launch bringup full_system.launch.py debug:=true
```

## 8. 编译与启动验证

完整构建通过：

```text
Summary: 14 packages finished
```

默认入口启动验证通过，实际节点包括：

```text
ahrs_driver_node
imu_angle_bridge
armor_detector_node
pnp_solver_node
get_globalAngle
publish_tf
shtech_tracker
fire_control
sendmsg
armor_debug_view（debug:=true）
```

验证结果：

```text
pnp_solver_node: Output frame: odom
shtech_tracker: reference Tracker + ballistic aim
armor_debug_view: only one debug GUI
```

启动日志中不再出现：

```text
armor_tracker_node
choose_Armor
aim_command
```

## 9. 上机检查步骤

### 9.1 检查启动链路

```bash
ros2 node list
```

应包含：

```text
/shtech_tracker
```

不应包含：

```text
/armor_tracker
/choose_Armor
/aim_command
```

### 9.2 检查 PnP 坐标系

```bash
ros2 topic echo /detector/armors --once
```

应看到：

```yaml
header:
  frame_id: odom
```

### 9.3 检查低速模型

目标静止或低速横移，轻微晃动镜头，观察节点日志：

```text
model=ARMOR plate=0
```

正常现象：

```text
armor_index 不切换
armors_num = 1
pred 只做小范围 KF 平滑变化
```

异常现象：

```text
model=ARMOR，但 /detector/armors 的世界坐标明显随镜头运动
```

此时问题在 PnP/TF 测量链，不在跟踪器选板。

### 9.4 检查旋转模型

目标高速旋转时，日志应切换到：

```text
model=VEHICLE
```

此时 `armor_index` 随目标旋转变化是正常的。

## 10. 2026-12-09 角度语义修正

> 后续实车纠正：相对角方案已撤销。当前最终 `senddata` 已恢复为
> 协议规定的绝对角 `aim_yaw / aim_pitch`。本节保留为问题排查历史。

### 10.1 实际现象

检测、PnP、目标跟踪和瞄准指令都正常：

```text
/detector/armors_raw   约 79 Hz
/detector/armors       约 78 Hz
/tracker/target        tracking=true
/aim_solver/aim_command valid=true
```

但云台仍然不动，或运动与目标角不一致。

### 10.2 原因

新链路输出的 `/aim_solver/aim_command.yaw/pitch` 是世界系绝对角，
而参考工程送入串口的目标角是相对当前云台姿态的目标偏差。

原 `senddata` 直接把世界绝对角写入：

```text
aim_yaw   = world_target_yaw
aim_pitch = -world_target_pitch
```

下位机收到后按相对目标处理，导致云台运动错误。

### 10.3 修复

修改文件：

```text
Armor_Detect-Track-main/src/senddata/src/senddata.cpp
```

`senddata` 现在直接订阅 `/gimbal/global_angle`，并计算：

```cpp
relative_yaw = remainder(
  target_yaw - gimbal_yaw, 2 * pi);
relative_pitch = target_pitch - gimbal_pitch;
```

串口写入：

```cpp
packet.aim_yaw =
  relative_yaw * 180 / pi;
packet.aim_pitch =
  -relative_pitch * 180 / pi;
```

pitch 取负是因为内部使用抬头为正的 elevation，
下位机串口协议使用低头为正的 pitch。

### 10.4 反馈保护

`senddata` 不再依赖 `/ultimate` 中可能过期的反馈字段，而是直接订阅：

```text
/gimbal/global_angle
```

当反馈超过 `100 ms` 未更新时：

```text
Skip relative-angle command: gimbal feedback is stale
```

此时不发送相对角，避免串口或 IMU 短暂断开时把绝对角误当相对角，
造成大幅甩头。

### 10.5 新增发送日志

```text
Control command:
  target_yaw=... fb_yaw=... relative_yaw=...
  target_pitch=... fb_pitch=... relative_pitch=...
```

正常跟踪时，`relative_yaw` 和 `relative_pitch` 应在云台追上目标后逐渐减小。

### 10.6 生效条件

修改已重新编译，但已经运行的 `senddata` 进程不会自动加载新二进制。
必须停止旧 launch，重新 source 并启动：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 launch bringup full_system.launch.py \
  debug:=true \
  start_serial:=true
```

检查新逻辑是否运行：

```bash
ros2 node list | grep senddata
```

启动日志中应出现：

```text
Control packet modes: robot=2 ... gimbal=3 ...
Serial /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 opened: 2000000 8N1
```

如果检测有效、`relative_yaw` 明显非零但云台仍然不动，
下一步应检查 MCU 对 `robot_mode=2`、`gimbal_mode=3` 的实际使能状态。

## 11. 三 Tracker 与参考 Planner/MPC 移植

### 11.1 三 Tracker 并行

新的 `shtech_tracker` 从单个 Tracker 改为 3 个独立 Tracker：

```text
Tracker Slot 0
Tracker Slot 1
Tracker Slot 2
```

每个槽位维护自己的：

```text
目标编号
最近量测
最近世界坐标
装甲板 KF
整车 IESEKF
跟踪状态
```

目标选择规则：

1. 已经锁定的槽位仍然有效时保持锁定。
2. 当前槽位 IDLE 后，重新从有效槽位中选择。
3. 候选评分同时考虑画面中心距离和世界系水平距离：

   ```text
   score = 0.7 * 画面中心距离归一化
         + 0.3 * 目标水平距离归一化
   ```

实现文件：

```text
Armor_Detect-Track-main/src/shtech_core/src/shtech_tracker_v2_node.cpp
```

### 11.2 参考 Planner 移植

从参考工程复制的文件：

```text
Planner.cpp
Planner.hpp
tinympc/admm.cpp
tinympc/tiny_api.cpp
tinympc/codegen.cpp
tinympc/rho_benchmark.cpp
tinympc/*.hpp
```

当前对应位置：

```text
Armor_Detect-Track-main/src/shtech_core/src/Planner.cpp
Armor_Detect-Track-main/src/shtech_core/include/shtech_core/Planner.hpp
Armor_Detect-Track-main/src/shtech_core/src/tinympc/
Armor_Detect-Track-main/src/shtech_core/include/shtech_core/tinympc/
```

保留了参考工程的四种瞄准策略：

```text
ARMOR_WITH_NO_MODEL
ARMOR_WITH_ARMOR_MODEL
ARMOR_WITH_VEHICLE_MODEL
VEHICLE_CENTER_WITH_VEHICLE_MODEL
```

以及：

```text
装甲板切换检测
整车旋转模型预测
目标角速度计算
tinyMPC 角度轨迹优化
```

去掉了参考 Planner 原始实现中实际没有使用的 OpenCV、
CoordTransformer 和图像调试依赖。

### 11.3 坐标适配

参考 Planner 原始 `cal_gimbal_target()` 使用旧的：

```text
X 左 / Y 前 / Z 下
```

当前工程使用：

```text
x 前 / y 左 / z 上
```

因此把 `cal_gimbal_target()` 改成 odom 公式：

```text
target_yaw = atan2(y, x)
target_pitch = atan2(z + 0.5*g*t^2, hypot(x, y))
```

MPC 本身仍使用参考工程的：

```text
状态 [angle, angular_velocity]
输入 angular_acceleration
水平 HORIZON=100
DT=0.01
```

默认约束：

```text
max_yaw_acc = 50 rad/s^2
max_pitch_acc = 100 rad/s^2
```

### 11.4 固定频率输出

相机回调现在只负责：

```text
更新 3 个 Tracker
更新固定目标
发布 Target / TrackerInfo / SelectedArmor
```

不再在相机回调里直接发布云台角。

新增独立定时器：

```text
100 Hz
```

定时器每次执行：

```text
固定目标快照
  -> 参考 Planner.make_plan()
  -> tinyMPC 求解
  -> 发布平滑 AimCommand
```

launch 参数 `aim_rate` 现在真正传入节点。

### 11.5 编译与虚拟目标验证

构建通过：

```text
shtech_tinympc
shtech_tracker
```

使用虚拟 `odom` 装甲板以 50 Hz 注入 `/detector/armors`，
节点成功进入跟踪并持续输出 MPC 瞄准：

```text
MPC aim: target=3 yaw=0.1974 pitch=0.1230 distance=1.02
```

验证期间 tinyMPC 连续运行，没有崩溃或求解异常。

### 11.6 当前限制

本次验证时 HIK 相机不在线，因此使用虚拟目标验证了：

```text
三 Tracker 启动
目标锁定
参考 Planner
tinyMPC
100 Hz AimCommand
```

真实相机下的跟靶稳定性、反陀螺切换和串口响应仍需实车复测。

## 12. 默认新链路与单调试窗口验收

### 12.1 默认入口

默认完整入口：

```bash
ros2 launch bringup full_system.launch.py
```

该文件直接包含：

```text
shtech_core/launch/shtech_core.launch.py
```

新链路不会启动：

```text
armor_tracker_node
choose_Armor
aim_command
```

旧链路仍只保留在：

```bash
ros2 launch bringup_legacy full_system.launch.py
```

### 12.2 单调试窗口

`debug:=true` 时只启动：

```text
armor_debug_view
```

已确认没有同时启动：

```text
aim_debug_view
choose_Armor_marker
```

单窗口现在同时显示：

```text
检测装甲板
TRACK 状态
TARGET id / tracking / ARMOR 或 VEHICLE 模型 /
       armors_num / 世界位置
TRACK_INFO
SELECTED
AIM yaw / pitch / distance / flight_time / pred
FIRE
GIMBAL
```

### 12.3 软件链路验收

使用虚拟 `odom` 装甲板注入 `/detector/armors`，验收结果：

```text
target=3
MPC aim 连续输出
aim.valid=true
/ultimate 连续发布
```

日志示例：

```text
shtech_tracker v2 started: 3 trackers, reference Planner + tinyMPC, 100.0 Hz
MPC aim: target=3 yaw=0.2054 pitch=0.1280 distance=1.23
```

本次验收中：

```text
有效 AimCommand 数量：92
/ultimate 数量：82
调试节点：仅 armor_debug_view
```

因此以下软件链路已确认连通：

```text
/detector/armors
  -> 3 Tracker
  -> 固定目标
  -> Planner / tinyMPC
  -> /aim_solver/aim_command
  -> fire_control
  -> sendmsg
  -> /ultimate
```

### 12.4 当前硬件状态

本次验收时 HIK 相机不在线：

```text
armor_detector: Camera open failed: no HIKROBOT camera found
```

因此真实识别源没有接入。软件链路使用虚拟装甲板完成验证；
相机接回后还需要做一次真实图像、PnP、TF、MPC 和串口的整车复测。

## 13. 中间层全部切换为参考工程

### 13.1 保留边界

本次按以下边界重新划分：

保留用户工程：

```text
armor_detector：只负责模型识别、角点精修、输出 2D 角点
sendmsg / senddata：最后一级瞄准汇总与串口发送
fire_control：开火判据
armor_debug_view：单调试窗口
```

其余中间层全部改为参考工程：

```text
CoordTransformer：PnP + 相机/IMU/世界坐标变换
3 个 Tracker：装甲板 KF、整车 IESEKF、模型切换
固定目标选择
四策略 Planner
tinyMPC
```

### 13.2 识别消息

为匹配参考 PnP，`Armor.msg` 增加：

```text
uint8 color
```

识别节点现在直接提供：

```text
kpts[4]
number
type
color
distance_to_image_center
```

PnP 所需的信息全部在 `/detector/armors_raw` 中，不再依赖旧
`pnp_solver_node` 先输出三维位姿。

### 13.3 参考 CoordTransformer

新增：

```text
shtech_core/src/CoordTransformer.cpp
shtech_core/include/shtech_core/CoordTransformer.hpp
shtech_core/config/camera.yml
```

`camera.yml` 使用参考工程当前启用的：

```text
cam_param_shu_20261201.yml
```

中间节点现在直接调用：

```text
CoordTransformer::pnp_get_measurement()
```

输出参考 Tracker 使用的：

```text
measurement = [y, x, z, absolute_yaw]
```

### 13.4 参考姿态和坐标

`shtech_tracker` 直接订阅：

```text
/euler_angles_stamped
```

按照参考 `RosTopicDriver::on_receive_mcu()` 的边界转换：

```text
internal_yaw = -mcu_yaw
internal_pitch = -mcu_pitch
internal_roll = mcu_roll
```

然后通过参考 `Attitude` 构造 `R_world2imu`。

PLANNER 使用参考原始坐标公式：

```text
X 左 / Y 前 / Z 下
internal yaw 右转为正
internal pitch 抬头为正
```

最终发布 AimCommand 时再转回用户 ROS 约定：

```text
odom x 前 / y 左 / z 上
yaw 左转为正
pitch elevation 抬头为正
```

### 13.5 Launch 中间层

新链路不再启动：

```text
pnp_solver_node
publish_tf
```

默认中间节点只有一个：

```text
shtech_tracker
```

其内部完成：

```text
参考 CoordTransformer PnP
参考姿态矩阵
3 Tracker
固定目标选择
四策略 Planner
tinyMPC
100 Hz AimCommand
```

仍保留：

```text
imu_angle_bridge
get_globalAngle
```

用于开火判据和最终发送反馈。

### 13.6 实靶验证

真实 HIK 相机和实靶在线，启动结果：

```text
Camera opened 1440x1080
/detector/armors_raw 约 80.28 Hz
MPC aim 连续输出
AimCommand.valid=true
target_id='3'
```

MPC 输出示例：

```text
MPC aim: target=3 yaw=-2.0176 pitch=-0.1549 distance=0.87
```

AimCommand：

```yaml
valid: true
target_id: '3'
armor_index: 0
yaw: -2.0174827710207635
pitch: -0.15472614938607238
distance: 0.8704504714224347
```

调试进程确认只有一个：

```text
armor_debug_view
```

### 13.7 当前完整链路

```text
用户识别 armor_detector
  -> /detector/armors_raw（2D 角点）
  -> 参考 CoordTransformer PnP + 坐标变换
  -> 3 Tracker
  -> 固定目标选择
  -> 四策略 Planner
  -> tinyMPC 100 Hz
  -> /aim_solver/aim_command
  -> 用户 fire_control
  -> 用户 sendmsg
  -> 用户 senddata
```

自本次修改起，中间层不再保留自定义 PnP、TF、单 Tracker 适配或简化选板逻辑。

### 13.8 最终发送恢复绝对角

在新、旧链路对同一实车分别测试后，均观察到：

```text
AimCommand 持续 valid
/ultimate 持续发布
senddata 成功打开串口并持续写帧
云台反馈不变化
```

相对角实验未能驱动下位机，因此最终发送已恢复为用户原协议：

```text
packet.aim_yaw = AimCommand.yaw * 180 / pi
packet.aim_pitch = -AimCommand.pitch * 180 / pi
```

发送日志恢复为：

```text
Control command: aim_yaw=... aim_pitch=... fire=... robot_mode=... gimbal_mode=...
```

### 13.9 新链路与旧链路的实车对照

新链路实测：

```text
MPC aim yaw 约 -109.33 deg
云台反馈 yaw 约 -105.88 deg
senddata 持续写入
反馈不变化
```

旧链路实测：

```text
aim_command 约 -109.36 deg
云台反馈 yaw 约 -105.88 deg
senddata 持续写入
反馈不变化
```

新、旧链路的下位机反馈均不变化，因此可以排除：

```text
MPC 没有输出
AimCommand 没有发布
/ultimate 没有发布
senddata 没有打开串口
senddata 没有写帧
```

剩余问题位于下位机：

```text
robot_mode / gimbal_mode 实际使能状态
MCU 是否接受当前绝对角字段
控制串口 RX 是否收到有效帧
云台电机/急停/模式切换状态
```

### 13.10 VOFA+ 发送帧核对

本机 VOFA+ 配置中保存的实测发送帧：

```text
A5 1C 00 00 32 00 02 03 CD CC CC 3D 00 00 00 00
00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
00 02 DD EB
```

解析结果：

```text
cmd_id=0x0200
chassis_mode=3
vx=0.1
vy=0
wz=0
spin_dir=0
gimbal_mode=0
aim_yaw=0
aim_pitch=0
robot_mode=2
```

该帧证明：

```text
串口物理链路正常
0x0200 帧格式正确
MCU 能进入 robot_mode=2
底盘控制可用
```

但该帧的：

```text
gimbal_mode=0
```

表示云台失能，因此它没有验证云台跟踪。

只启用云台跟踪、保持底盘失能的测试帧：

```text
A5 1C 00 00 32 00 02 00 00 00 00 00 00 00 00 00
00 00 00 00 00 00 03 00 00 00 00 00 00 00 00 00
00 00 00 00 02 AB 91
```

字段：

```text
chassis_mode=0
gimbal_mode=3
aim_yaw=0 deg
aim_pitch=0 deg
robot_mode=2
```

使用 VOFA+ 发这一帧时，云台才应进入跟踪并尝试移动到 `0° / 0°`。

## 14. 回滚

回到旧链路：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 launch bringup_legacy full_system.launch.py
```

不要同时启动默认新链路和旧链路。
