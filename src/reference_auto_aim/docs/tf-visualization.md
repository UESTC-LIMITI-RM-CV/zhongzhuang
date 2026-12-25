# 旧坐标链的 RViz / TF 调试

本分支从复制后的源码基线 `6539f32` 重建；算法与 ROS 输入输出使用该基线，而非 FLU 迁移版本。仅按要求恢复以下两处公式，再加入 TF 调试输出：

```cpp
Eigen::AngleAxisd(static_cast<double>(pitch) * deg2rad, Eigen::Vector3d::UnitX())
attitude_pitch + relative_pitch_down + pitch_comp
```

这两处是排查起点，不代表已经通过实物确认符号。原先的固定换轴矩阵、Tracker、Planner、TimedSerial 和 IMU 的旧轴适配均保留。

## 显示内容

```text
aim_reference
└── gimbal_link
    └── camera_optical_frame
```

- `aim_reference -> gimbal_link`：来自传给算法的同一个 Attitude，旋转为 `R_world2imu().transpose()`。未另写一套欧拉角公式。两个坐标系原点重合，平移为零，不表示底盘地图位置。
- `gimbal_link -> camera_optical_frame`：直接取 CoordTransformer 本次加载的 `R_c2i/T_c2i`，表达 `p_I = R_c2i * p_C + T_c2i`，单位米。TF 使用父 I、子 C，不求逆，不改外参。
- 相机轴按光学坐标显示：X 右、Y 下、Z 前。局部系与参考系的轴方向按旧代码矩阵显示，不假定它们已是 FLU，也不虚构机械关节链。
- 动态 TF 随有效反馈发布；MCU 或本机 IMU 二选一，与 `use_local_imu` 保持一致。无效输入不广播，不重复刷新过期姿态。时间戳使用主机 ROS 接收时刻，未实现图像采样时间对齐。

## 标定保留情况

重建时保留当前 `asset/camParam` 全部文件的原始字节，也保留 `vision.cfg`、`launch.cfg` 的 `camera_para` 选择。没有重写 K/D/R/T，也没有把候选标定替换成单位外参。

当前 vision.cfg 仍选 `cam_param_shu_20261201.yml`。该文件的候选外参说明采用枪口 FLU，而恢复的算法使用旧局部系；这是后续要排查的坐标含义差异。保留它是遵循“不动标定参数”，不代表二者已经匹配。RViz 显示的是代码实际组合的矩阵。

## 本机只看坐标系：无 IMU、不发送控制数据

使用相机但没有姿态反馈时：

```bash
source /opt/ros/jazzy/setup.bash
source /home/xiamiao/shaobing_ws/install/setup.bash
export LD_LIBRARY_PATH="/opt/ros/jazzy/opt/onnxruntime_vendor/lib:/opt/MVS/lib/64:${LD_LIBRARY_PATH:-}"
ros2 launch shtech_auto_aim auto_aim.launch.py source:=0 rviz:=true tf_only:=true
```

该模式保留相机输入，固定算法姿态 yaw/pitch/roll 为零，将两段关系全部发布到 `/tf_static`。相机安装外参从本次实际标定加载，不做修改。旧算法零姿态含固定换轴矩阵，因此参考轴与局部轴不一定重合。

模式不创建目标角、开火许可、检测状态发布器，也不订阅 IMU/MCU/机器人状态；即使上层调用发送接口也直接返回，不发布撤销包。仅发布 TF 和 ROS 节点常规日志等信息。无需运行通信桥、IMU 驱动或模拟反馈。

在 RViz 使用 Fixed Frame `aim_reference`，展开 TF → Tree。红 X、绿 Y、蓝 Z。三系显示为固定关系：实物相机转动时，画面可以变化，TF 不会随实物更新；需要姿态反馈才能核对真实 yaw/pitch 动态方向。当前不显示装甲板位置、图像或机器人模型。

要恢复正常姿态反馈与控制通路，退出程序后去掉 `tf_only:=true` 重新启动。

## 构建与打开

环境是 ROS 2 Jazzy：

```bash
cd /home/xiamiao/shaobing_ws
source /opt/ros/jazzy/setup.bash
export MVS_PATH=/opt/MVS/lib/64
export ONNXRUNTIME_ROOT=/opt/ros/jazzy/opt/onnxruntime_vendor
export LD_LIBRARY_PATH="$ONNXRUNTIME_ROOT/lib:$MVS_PATH:${LD_LIBRARY_PATH:-}"
colcon build --packages-up-to shtech_auto_aim --cmake-args   -DINFERENCE_BACKEND=ONNX -DONNXRUNTIME_ROOT="$ONNXRUNTIME_ROOT"   -DUSE_HIKCAM=ON -DBUILD_TESTING=ON
source install/setup.bash
# source:=0 为海康相机；也可替换为视频绝对路径。
ros2 launch shtech_auto_aim auto_aim.launch.py source:=0 rviz:=true
```

`rviz:=true` 会读取随包安装的 `config/tf.rviz`，自动选 `Fixed Frame: aim_reference`，开启 TF 的轴、名称、连线。默认 `rviz:=false`。只显示三套坐标轴，不含机器人模型和目标点。

默认 ROS 参数沿用 aim_ros_ws：`use_local_imu: true`，订阅 `/shtech_test/imu`，并保留 MCU `/shtech_test/pc_mcu_data`、机器人状态 `/shtech_test/robot_data`。单独启动视觉不会启动这些反馈源。没有 IMU 时，若要看 MCU 姿态，可另存一份 ROS 参数设 `use_local_imu: false`，以 `params_file:=绝对路径` 传给 launch；勿同时混用两套姿态。

单独打开 RViz：

```bash
source /opt/ros/jazzy/setup.bash
source /home/xiamiao/shaobing_ws/install/setup.bash
ros2 run rviz2 rviz2 -d /home/xiamiao/shaobing_ws/src/auto_aim_ros2/shtech_auto_aim/config/tf.rviz
ros2 run tf2_ros tf2_echo aim_reference camera_optical_frame
ros2 run tf2_tools view_frames
```

在 RViz 中展开 TF → Tree 查看层级。`aim_reference` 不存在时，先确认视觉进程正常启动且收到所选来源的有效姿态。近距离坐标轴重叠时，可调小 Marker Scale 或逐个关闭 Frames 中的显示。

ROS 参数 `publish_tf` 可关闭发布；`tf_reference_frame`、`tf_local_frame`、`tf_camera_frame` 可改名字，多实例避免重复子坐标系。非 ROS 的 MockDriver 不发布 TF。
