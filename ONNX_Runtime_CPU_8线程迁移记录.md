# ONNX Runtime CPU 8 线程迁移记录

## 时间与地点

- 时间：2026-12-06 02:54，Asia/Shanghai。
- 设备：LattePanda Sigma。
- 工作区：`/home/latte/ws/version_12060028_laptop/version2`。
- 目标模型：`Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/model/0526.onnx`。

## 实施决定

采用 ONNX Runtime CPU 后端，固定 8 个 intra-op 线程和 1 个 inter-op 线程。
保持模型结构、权重、输入尺寸、NMS、角点精修、PnP、跟踪、瞄准、串口和调试
代码不变。

## 本次修改的文件

只修改与 `armor_detector` 推理直接相关的文件：

1. `Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/include/armor_detector/armor_core.hpp`
   - 从公开依赖中移除 OpenCV DNN 头文件。
   - 用不透明 `OrtState` 保存 ONNX Runtime 会话。
2. `Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/src/armor_core.cpp`
   - 将 `cv::dnn::Net` 替换为 ONNX Runtime C++ Session。
   - 设置 8 个 intra-op 线程、1 个 inter-op 线程和全部图优化。
   - 关闭 ONNX Runtime 线程忙等，避免其他线程被长期抢占 CPU。
   - 输入转为 FP16，输出继续按原有 22 列格式解析。
3. `Armor_Detect-Track-main/src/rm_auto_aim/armor_detector/CMakeLists.txt`
   - 查找并链接 `onnxruntime_vendor`。
   - 本地依赖回退路径：`version2/_deps/onnxruntime_vendor`。
4. 本记录文件。

没有修改 launch、YAML 参数、调试、跟踪、瞄准、串口或其他包。

## 依赖说明

使用 ROS Jazzy 官方 `ros-jazzy-onnxruntime-vendor` 的 ONNX Runtime 1.24.3。
为避免修改系统安装，本次只把该 Debian 包解压到独立目录：

```text
version2/_deps/onnxruntime_vendor/
```

构建时会优先使用系统已安装的 vendor 包；如果没有安装，则使用上述本地目录。

## 迁移前基准

同一台机器、同一份 `0526.onnx`、同一帧 1440x1080 原始相机图像：

| 后端 | 线程 | 平均推理耗时 | P95 |
| --- | ---: | ---: | ---: |
| OpenCV DNN | 16 | 33.19 ms | 34.40 ms |
| ONNX Runtime C++ 1.24.3 | 8 | 20.99 ms | 23.73 ms |

理论单帧吞吐从约 30.1 FPS 提升到约 47.6 FPS。最终整链频率需要在相机、
预处理、NMS 和角点精修全部运行后再次实测。

## 迁移后实测

- 纯推理 8 线程：约 21–23 ms。
- `ArmorCore::detect()`：约 29.1 ms，P95 约 31.2 ms。
- 直接启动最终 8 线程二进制后，`/detector/armors_raw` 实测约 23.5 Hz。
- 关闭 ORT 忙等前完整检测约 18 Hz；关闭后恢复到约 23.6 Hz。
- 4 线程与 8 线程的完整链路都在约 22–24 Hz，8 线程关闭忙等略好。

进一步检查发现，项目的 `CMAKE_BUILD_TYPE` 原本为空，`armor_detector`
实际上是无优化构建；单独基准程序使用了 `-O2`，而 ROS 节点没有。相同 ORT
代码改为 Release 构建后，`/detector/armors_raw` 实测提升到约 36 Hz。

现在 `armor_detector/CMakeLists.txt` 会在未指定构建类型时默认使用 Release。

结论：完整链路此前慢的主要原因是无优化构建，而不是 ONNX Runtime 模型推理。
Release 后检测链从约 23.5 Hz 提升到约 36 Hz。

## 后续优化空间测试

以下测试使用独立副本，没有把实验优化写入正式源码。输入为同一帧
1440x1080 相机原图，均使用 `-O3 -DNDEBUG`：

| 方案 | `ArmorCore::detect()` | P95 | 相对当前 |
| --- | ---: | ---: | ---: |
| 当前 ONNX Runtime 1.24 Release | 28.85 ms | 34.37 ms | 基准 |
| FP16 快速转换 + 低置信度预过滤 | 26.39 ms | 29.89 ms | 快约 8.5% |
| 上述优化 + ONNX Runtime 1.32 | 19.16 ms | 21.58 ms | 快约 33.6% |

低风险优化包括：

1. 使用 OpenCV `CV_16F` 批量转换，替代逐元素 FP16 构造。
2. 在计算 Sigmoid 前先比较 logit 阈值，避免对 25200 个低置信度候选全部
   执行 `exp`。
3. 预分配 canvas、blob、灰度图和输入缓冲，减少每帧内存分配。
4. 固定 OpenCV 预处理线程数为 4；实测比默认 16 线程略有改善，但收益较小。

高收益但依赖升级项：

- ONNX Runtime 1.32 的 C++ 实测明显快于当前官方 vendor 1.24.3。
- 当前 ROS vendor 仓库尚未提供可直接构建的 1.32 C++ 包，暂时不能作为稳定
  依赖接入正式工程。

延迟优化项：

- 相机采集和推理拆成两个线程，只保留最新帧，可降低端到端等待，但不会提高
  单帧推理吞吐。
- 全图检测频率不变，增加 ROI 光流/模板跟踪，可提高快速运动时的目标更新率；
  该方案改变跟踪行为，风险高于上述 CPU 优化。

## 其他 ROS 包 Release 构建验证

检查发现除 `armor_detector` 外，以下包原先也没有启用优化：

```text
armor_tracker
aim_solver
transform
sendmsg
senddata
vision
fdilink_ahrs
```

仅使用 colcon 构建参数 `-DCMAKE_BUILD_TYPE=Release` 重新构建上述包，没有修改
这些包的源码。完整链路实测：

| 话题 | 结果 |
| --- | ---: |
| `/detector/armors_raw` | 约 33.6 Hz |
| `/tracker/target` | 约 33.9 Hz |
| `/aim_solver/aim_command` | 约 99.3 Hz |
| `/ultimate` | 约 96.6 Hz |

其他节点在 Release 下 CPU 占用大多为 2%–6%，说明它们不是当前吞吐瓶颈。
但 Release 可以降低消息处理、EKF、TF 和瞄准计算的延迟，并减少与检测节点的
CPU 竞争。

已把这些包的 `CMakeLists.txt` 设置为“未指定构建类型时默认 Release”，因此
清理构建目录后正常执行 `colcon build` 仍会使用 Release。未修改 `bringup`、
`auto_aim_interfaces` 和 `rm_auto_aim`：它们不包含运行时计算节点。

设置默认 Release 的文件：

```text
Armor_Detect-Track-main/src/aim_solver/CMakeLists.txt
Armor_Detect-Track-main/src/rm_auto_aim/armor_tracker/CMakeLists.txt
Armor_Detect-Track-main/src/transform/CMakeLists.txt
Armor_Detect-Track-main/src/sendmsg/CMakeLists.txt
Armor_Detect-Track-main/src/senddata/CMakeLists.txt
Armor_Detect-Track-main/src/vision/CMakeLists.txt
imu/fdilink_ahrs_ROS2/CMakeLists.txt
imu/fdilink_serial_ros2/CMakeLists.txt
```

`armor_detector` 在之前已经设置。随后使用 `--cmake-clean-cache` 从零配置，
且没有传入 `-DCMAKE_BUILD_TYPE`，9 个包的 CMake 缓存均为 `Release`，编译
参数均为 `-O3 -DNDEBUG`。

## 回滚

恢复 OpenCV DNN 需要回滚上述三个源代码/构建文件。模型和所有运行参数无需
修改。
