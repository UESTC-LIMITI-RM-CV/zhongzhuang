# OpenVINO GPU 640x480 检测延迟优化记录

## 时间与设备

- 时间：2026-12-06，Asia/Shanghai。
- 工作区：`/home/latte/ws/version_12060028_laptop (副本)/version2`。
- CPU：Intel Core i5-1340P。
- 核显：Intel Iris Xe Graphics，OpenVINO 可识别为 `GPU`。
- 内存：32 GiB。
- 相机：Hikrobot MV-CS016-10UC，1440x1080，本记录中的实车采集测试为 80 Hz。

## 目标

降低 `armor_detector` 的模型推理和检测耗时，目标为 5-10 ms，同时保持：

- 原模型权重、22 列输出格式、类别顺序和检测阈值不变。
- 无法使用 GPU 时仍能启动并回退到 ONNX Runtime CPU。
- 不回退相机直取、跟踪、PnP、瞄准和串口链路。

## 结果摘要

### 检测核心

测试图：`camera_raw.png`，1440x1080 原始相机图；每项预热 20 次，统计 200 次。

| 方案 | 平均 | P50 | P95 | 最小 | 最大 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原 ONNX Runtime CPU，`detect()` 含精修 | 24.97 ms | 24.54 ms | 28.58 ms | 21.77 ms | 31.22 ms |
| 原 ONNX Runtime CPU，仅模型推理 | 22.14 ms | 21.82 ms | 24.87 ms | 18.77 ms | 26.05 ms |
| OpenVINO Iris Xe 640x480，`detect()` 含精修 | **8.91 ms** | **8.74 ms** | **10.96 ms** | **7.26 ms** | **12.35 ms** |
| OpenVINO Iris Xe 640x480，关闭精修 | 8.04 ms | 8.15 ms | 9.45 ms | 6.71 ms | 10.39 ms |

`detect()` 包含缩放、颜色转换、模型推理、输出解码、NMS 和可选角点精修。
从上表可见，平均延迟降低到原来的约 36%，约快 2.8 倍。

### 真实相机链路

使用实际 Hikrobot 相机运行 5 秒，统计 `/detector/armors_raw` 的
`header.stamp` 到订阅端收到消息的时间：

| 指标 | 结果 |
| --- | ---: |
| 消息数 | 401 |
| 输出频率 | 80.0 Hz |
| 平均 | 9.76 ms |
| P50 | 9.49 ms |
| P95 | 11.89 ms |
| 最小 | 7.96 ms |
| 最大 | 13.79 ms |

这次测试时相机视野内没有装甲板，因此 401 条消息的目标数均为 0；该表验证的是
完整采集到发布链路的时间和吞吐。与之前记录的约 38.73 ms 相比，平均延迟下降
约 74.8%。

结论：

- 检测核心平均值已进入 5-10 ms，P50 为 8.74 ms。
- 真实相机从图像时间戳到 ROS 发布平均约 9.8 ms，主要是相机提交、线程调度和
  ROS 发布开销。
- 若要求每一帧都严格低于 10 ms，当前 P95 还没有完全做到；更不能把核心的
  8.91 ms 当作包含曝光、相机传输和机械响应的全系统延迟。

## 为什么能降低

原流程先把 1440x1080 图像 letterbox 到 640x480，再放到 640x640 画布中，底部
多出约 80 像素灰边。相机本身是 4:3，因此原流程约 25% 的模型计算用于灰边。

本次方案：

1. 将模型输入从 640x640 改为原生 640x480，去掉灰边。
2. 原始模型中的 80x80、40x40、20x20 reshape 和网格常量是写死的，按 4:3
   改写为 60x80、30x40、15x20。
3. 保持全部卷积权重、类别输出和 22 列布局不变。
4. 将 BGR→RGB、U8→FP16、归一化和缩放放进 OpenVINO GPU 预处理图。
5. C++ 直接把相机连续内存包装成 OpenVINO 输入张量，省去 CPU letterbox、
   `blobFromImage` 和逐元素 FP16 转换。
6. 输出解码前先比较 logit 阈值，避免为 25200 个低分候选执行 `exp`。

## 精度验证

### 单帧真实相机图

640x640 CPU 路径和 640x480 GPU 路径都检出同一块装甲板：

- NMS 后目标数：1。
- 目标框：`[118, 467, 317, 134]`，两条路径一致。
- GPU 路径目标置信度：约 0.7918。

### 138 帧 4:3 视频

视频：`/home/latte/ws/sp_vision_25/assets/demo/demo.avi`，1440x1080。

- 124/138 帧两边都有目标。
- 其中 96 帧两边均为 1 个目标。
- 同一最高置信度目标框平均 IoU：0.956。
- 目标框 IoU 的 P05：0.953。
- 目标类别一致率：约 99.3%。
- 有少量帧目标数相差 1，主要集中在重叠目标或低分候选附近。

另测试了 512x384 输入。虽然更快，但 2 帧漏检、平均 IoU 降至约 0.885，
因此没有采用，默认仍保持 640x480。

## 修改文件

### 1. 检测核心

`Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/include/armor_detector/armor_core.hpp`

- 增加低延迟模型路径、OpenVINO 开关和输入源尺寸参数。
- 增加当前后端、回退原因查询接口。

`Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/src/armor_core.cpp`

- 增加 OpenVINO GPU 后端。
- OpenVINO 预处理直接接收 1440x1080 BGR U8，GPU 内完成缩放、BGR→RGB、
  FP16 转换和归一化。
- 保留原 ONNX Runtime CPU 路径作为回退。
- 提取共用输出解码、NMS 和角点精修逻辑。
- 增加低置信度 logit 预过滤。

### 2. ROS 节点参数

`Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/src/detector_node.cpp`

- 读取 `inference_backend`、`fast_model_path`、`source_width`、
  `source_height`。
- 启动日志打印实际使用的后端。
- GPU 初始化失败时打印回退原因。

`Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/config/detector.yaml`

- 默认后端改为 `openvino_gpu`。
- 默认 GPU 模型为 `model/0526_640x480.onnx`。
- 默认输入源尺寸为 1440x1080。

### 3. 构建

`Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/CMakeLists.txt`

- 查找系统 OpenVINO，找不到时使用本地
  `_deps/openvino/cmake`。
- 链接 `openvino::runtime` 和 `openvino::frontend::onnx`。
- 将 OpenVINO 运行库目录加入 BUILD/INSTALL RPATH。

新增本地依赖：

```text
version2/_deps/openvino/
```

该目录来自 OpenVINO 2026.5.0 Python 包中的 C++ Runtime、ONNX Frontend 和
GPU/CPU 插件，约 182 MiB。无需修改系统 `/usr`。

### 4. 模型

新增：

```text
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/model/0526_640x480.onnx
```

这个模型不是重新训练或从外部下载的模型，而是由工程原有的
`model/0526.onnx` 在本地派生：

- 所有卷积层和权重保持不变。
- 输入由 640x640 改为 640x480。
- 导出图里写死的 reshape 常量由 80x80、40x40、20x20 改为
  60x80、30x40、15x20。
- 与 reshape 配套的固定网格张量同步裁成 60x80、30x40、15x20。

因此它本质上是原 `0526.onnx` 的 4:3 输入版本，不是另一个训练模型。

模型 SHA256：

```text
119c17242a4aa4826b1458205d591f80caaa59bd36378cddd7679ccce7f76278
```

生成脚本：

```text
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/tools/make_640x480_model.py
```

脚本只修改写死的 reshape/网格常量，不改权重。依赖 Python `onnx` 和
`numpy`；运行时不依赖 Python。

## 回退方式

临时回到 CPU：

```yaml
inference_backend: onnxruntime_cpu
```

以下情况会自动回退到原 640x640 ONNX Runtime CPU 模型：

- OpenVINO Runtime 未编译或模型加载失败。
- GPU 插件初始化失败。
- OpenVINO 推理抛异常。
- 输入帧尺寸与配置的 1440x1080 不一致。

回退时仍使用原来的 `model/0526.onnx`，不会用 640x480 模型喂给 CPU 路径。

## 构建与运行验证

已执行：

```bash
colcon build --packages-select armor_detector --cmake-clean-cache
colcon build --packages-select armor_detector
```

结果：

- Release 构建通过，无新增编译警告。
- `/detector/armors_raw` 在真实相机下稳定 80 Hz。
- 节点启动日志：

```text
Inference backend: OpenVINO GPU 640x480
```

- 临时设置不存在的 GPU 模型可正常回退，`detect()` 回到约 25.6 ms，
  不会导致节点启动失败。

## 注意事项

- 该优化依赖 Intel 核显的正常计算驱动；当前机器需要 `i915`、`/dev/dri/renderD*`
  和 OpenCL 可用。
- OpenVINO 首次启动需要编译 GPU 图，实测节点启动增加约 0.5 秒。
- 真实相机验证时视野内没有目标，因此 80 Hz 吞吐和 10.49 ms 延迟来自空场画面；
  有目标时还会执行 NMS 和角点精修，核心基准已将这两项计入。
- 后续若提高相机分辨率或改成非 4:3，必须同步更新 `source_width`、
  `source_height` 和专用模型，否则会自动回退到 CPU。

## 当前有效发送频率

名义定时器频率和真实新预测频率不是同一个指标：

| 环节 | 频率 | 含义 |
| --- | ---: | --- |
| 相机检测 / PnP | 约 80 Hz | 每次产生新的 2D 角点和位姿观测 |
| Tracker 状态更新 | 约 80 Hz | 每个有效检测帧更新一次 EKF 状态 |
| 选板结果 | 约 80 Hz | 每个新 Tracker 目标计算一次 |
| AimCommand 有效命令 | 最高 100 Hz | 10 ms 定时器用最新状态重算朝向，跟踪期间有效 |
| `/ultimate` 有效发送 | 实测 100.0 Hz | 有效 Aim 和云台反馈都存在时，约 10.0 ms 一帧 |
| 串口控制帧 | 约 100 Hz | `/ultimate` 到达后立即发送；串口写成功后不再由 10 ms 定时器重复补发 |

实测发送条件：

- AimCommand 输入 80 Hz。
- 云台反馈输入 80 Hz。
- `/ultimate` 连续 4 秒收到 400 条，平均间隔 9.9999 ms，P95 10.26 ms，
  实测 100.0 Hz。

所以：

- 真正的新观测/新预测状态更新频率约 **80 Hz**。
- 有效瞄准控制值向 `/ultimate` 和串口的发送频率约 **100 Hz**。
- 目标丢失超过 `target_timeout_s=0.15 s` 后，只补发一次云台保持包，然后停止
  发送有效控制值；不会继续把旧目标当作有效值发送。

## 时间戳修正（2026-12-06 15:48）

原因：

- `/euler_angles` 使用无 header 的 `geometry_msgs/Vector3`，MCU 采样时间丢失。
- `imu_angle_bridge` 和 `get_globalAngle` 又分别用 `now()` 覆盖时间戳。
- 按 MCU 上电计数映射 ROS 时间时出现过渡期跳变，TF 曾进入未来数百秒。
- Tracker 的 TF `MessageFilter` 会等待精确时间变换，导致画面帧被扣住或丢弃。

修改：

1. `HikGrabber` 优先使用相机 SDK `nHostTimeStamp`。本机实测该字段是 Unix
   epoch 毫秒，换算为纳秒后比取图返回时间早约 0.5–1.0 ms。
2. MCU 驱动新增 `/euler_angles_stamped`
   (`geometry_msgs/msg/Vector3Stamped`)；旧 `/euler_angles` 保留兼容。
3. IMU 和云台角使用同一主机时钟的接收时刻，不再把不可靠的 MCU 上电计数
   映射成可能跑到未来的绝对时间。
4. `imu_angle_bridge` 和 `get_globalAngle` 保留时间戳，不再覆盖为转发时刻。
5. Tracker 改为直接订阅 `/detector/armors`；图像时刻 TF 不可用时回退到最新 TF。
6. 选板 TF 查询也增加最新 TF 回退，避免单次 future extrapolation 使整帧无效。

修改文件：

```text
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/include/armor_detector/hik_grabber.hpp
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/src/hik_grabber.cpp
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/include/armor_detector/detector_node.hpp
Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/src/detector_node.cpp
Armor_Detect-Track-main/src/rm_auto_aim/armor_tracker/include/armor_tracker/tracker_node.hpp
Armor_Detect-Track-main/src/rm_auto_aim/armor_tracker/src/tracker_node.cpp
Armor_Detect-Track-main/src/aim_solver/src/choose_Armor.cpp
Armor_Detect-Track-main/src/transform/src/imu_angle_bridge.cpp
Armor_Detect-Track-main/src/transform/src/get_globalAngle.cpp
Armor_Detect-Track-main/src/bringup/config/calib.yaml
imu/fdilink_ahrs_ROS2/src/mcu_imu_driver.cpp
imu/fdilink_ahrs_ROS2/launch/ahrs_driver.launch.py
```

实测：

- 相机图像从 SDK 时间戳到 `/detector/armors_raw` 接收：平均约 11.1 ms，
  P95 约 13.6 ms。
- IMU、云台角消息在同一主机时钟下延迟约 4–7 ms。
- 真实相机 `/detector/armors_raw` 在 15:48 复测为 **23.5–24.1 Hz**，
  帧间隔约 41.5 ms。
- 之前记录的 80 Hz 在当前同样相机配置下没有复现。相机有效采集频率需要
  单独检查 MVS 实际帧率、像素格式转换和 USB 带宽，不能继续把 80 Hz 当作
  已验证事实。

进一步实测相机内部耗时：

| 阶段 | 耗时 |
| --- | ---: |
| 等待 `MV_CC_GetImageBuffer()` 返回新帧 | 约 40.8 ms |
| Bayer→BGR `MV_CC_ConvertPixelTypeEx()` | 约 0.6 ms |
| 相机设置的曝光 | 2000 us |
| 相机设置的 AcquisitionFrameRate | 80 fps |

因此色彩转换不是瓶颈。第一次复测时，系统曾被误判为相机接在 USB2：

```text
相机：Bus 003，480 Mbps（USB 2.10）
可用 USB3 root hub：Bus 004，10000 Mbps
```

1440x1080 Bayer8 每帧约 1.49 MiB；80 fps 需要约 119 MiB/s（约 1.0 Gbit/s），
不可能通过当前枚举成 480 Mbps 的 USB2 链路传输。当前约 24 fps 与 USB2 带宽
上限一致。

但重新插紧/重新连接后复查，相机实际已经枚举为：

```text
Bus 004 Device 003: ID 2bdf:0001 Hikrobot MV-CS016-10UC
bcdUSB 3.20
/sys/bus/usb/devices/4-3/speed = 5000
```

USB3 连接下重新实测：

| 指标 | USB2 旧状态 | USB3 当前状态 |
| --- | ---: | ---: |
| 链接速度 | 480 Mbps | **5000 Mbps** |
| 等待新帧 | 40.2 ms | **11.0 ms** |
| Bayer→BGR | 0.8 ms | **0.8 ms** |
| 有效采集频率 | 24.1 fps | **80.0 fps** |

所以“USB2 带宽不足”只适用于当时的 `3-7/480M` 枚举状态；当前 `4-3/5000M`
连接是正常的，不需要为了帧率降低分辨率。

### 2026-12-06 16:00 当前完整链路复测

相机当前无装甲板目标，连续采集 6 秒：

| 话题/阶段 | 实测频率 | 有效值数 | 时间戳年龄 P95 |
| --- | ---: | ---: | ---: |
| `/detector/armors_raw` | 77.1 Hz | 0 | 13.9 ms |
| `/detector/armors` | 77.0 Hz | 0 | 14.4 ms |
| `/tracker/target` | 76.9 Hz | 0 | 14.6 ms |
| `/choose_Armor/selected_armor` | 80.0 Hz | 0 | 14.7 ms |
| `/aim_solver/aim_command` | 95.7 Hz | 0 | 无效值 |
| `/ultimate` | 0 | 0 | 无有效瞄准输入 |

这说明当前检测/跟踪消息链路已经能稳定运行在约 77–80 Hz。由于相机视野内没有
装甲板，`tracking=false`、`selected.valid=false`、`aim_command.valid=false`，
所以 `/ultimate` 不发送。真实有效目标年龄必须在有目标时重新测量。

### 2026-12-06 16:26 有目标有效链路复测

连续测试 6 秒，所有目标/选板/瞄准消息均为有效值：

| 环节 | 消息数 | 有效比例 | 平均年龄 | 年龄 P95 |
| --- | ---: | ---: | ---: | ---: |
| `/detector/armors_raw` | 481 | 100% | 13.20 ms | 17.29 ms |
| `/detector/armors` | 481 | 100% | 13.82 ms | 17.91 ms |
| `/tracker/target` | 408 | 100% | 14.02 ms | 18.07 ms |
| `/selected_armor` | 481 | 100% | 14.60 ms | 18.84 ms |
| `/aim_solver/aim_command` | 588 | 100% | — | — |
| `/ultimate` | 600 | 100% | — | — |

这表明相机、检测、PnP、Tracker、选板、瞄准和 `/ultimate` 在软件链路中都已恢复，
真实有效目标年龄约 14 ms。

当前云台仍不动的直接原因是旧 `senddata` 进程拿着 MCU 重新枚举前的串口
文件描述符，持续出现：

```text
Serial send failed: Input/output error
```

MCU 串口从 `ttyACM0` 重新枚举为 `ttyACM2` 后，`ahrs_driver` 已恢复读取，但
旧 `senddata` 仍在写失效的旧设备。本次已给 `senddata` 增加自动关闭旧句柄、
重新打开稳定 by-id 路径并重发当前控制帧的逻辑。需要重启一次 full_system
才能加载新二进制。

首选修复：

1. 将相机换到真正的 USB3 端口，并使用 USB3 数据线。
2. 确认相机出现在 `/sys/bus/usb/devices/.../speed` 为 `5000` 或 `10000`，
   而不是 `480`。
3. USB2 无法改变时，只能使用相机 binning/decimation 或较小分辨率来降低
   带宽；普通 Width/Height ROI 会缩小视场，不能直接替代。

历史 24 Hz 状态下，`aim_command` 平均 43–47 ms 的目标年龄可以用约 41.5 ms
的相机帧间隔解释。当前相机已恢复 USB3/80 fps，因此这个解释不再适用于当前
状态，必须在相机能看到目标且 IMU/TF 正常时重新统计 `aim_command.age`。
