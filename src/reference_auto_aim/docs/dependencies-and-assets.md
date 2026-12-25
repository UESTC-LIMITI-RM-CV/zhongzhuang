# 依赖与资源

完整构建和启动命令、话题表及控制数组顺序见[仓库 README](../../README.md)。

## 构建依赖

| 用途 | 依赖与配置 |
| --- | --- |
| 基础构建 | ROS 2 Jazzy、colcon、ament_cmake、CMake、支持 C++20 的编译器、OpenCV、Eigen3 和线程库。 |
| ROS 通信 | `rclcpp` 负责节点与话题，`std_msgs` 提供控制数组和开火许可类型，`shtech_ros_interfaces` 提供电控反馈与预留状态类型。`sensor_msgs` 提供可选本机 IMU 的消息类型。 |
| 消息生成 | 接口包通过 `rosidl_default_generators` 生成自定义消息，运行时使用 `rosidl_default_runtime`。当前生成三种消息 `PcMcuData`、`RobotData`、`DetectionSts`。 |
| ROS 启动 | `launch`、`launch_ros` 和 `ament_index_python` 用于启动节点及查找包的安装目录。 |
| ONNX 推理 | 已验证组合使用 ONNX Runtime CPU。构建时显式指定 `-DINFERENCE_BACKEND=ONNX`，并用 `-DONNXRUNTIME_ROOT=...` 指向含 `include/` 和 `lib/` 的开发包。CMake 默认后端为 AXCL，TensorRT 对应选项为 `TRT`。 |
| 海康相机 | `-DUSE_HIKCAM=ON` 时需 MVS SDK，构建前通过环境变量 `MVS_PATH` 指定 SDK 的库目录。只使用录像时可选择 `-DUSE_HIKCAM=OFF` 构建。 |
| 测试 | `-DBUILD_TESTING=ON` 会加入视觉包的 C++ 集成测试和 Python 字段测试，依赖 `ament_cmake_test` 和 Python 3。手动执行 ROS 录像回放还需 `rclpy`。仅部署视觉时可设为 `OFF`。详见[测试说明](../../tests/README.md)。 |

ONNX Runtime 和 MVS 的库路径以目标机器上的安装位置为准。启用 ONNX 或海康相机支持时，CMake 将对应库目录写入可执行文件的安装 RPATH。当前双话题版本已在本机完成构建和接口测试，Panda 后续已验证双话题收发和上位机串口写帧。复验范围见[测试记录](../../tests/README.md#已验证与边界)。

## 通信依赖

ROS 话题驱动位于 `src/communication/ros2/`。当前发布 `std_msgs/msg/Float32MultiArray` 控制数组和 `std_msgs/msg/Bool` 开火许可。`PcMcuData` 提供电控姿态、弹速和自瞄模式，`RobotData` 提供己方编号和血量。启用本机 IMU 后，姿态改由 `sensor_msgs/msg/Imu` 提供。`DetectionSts` 保留显式发布入口。驱动代码见 [ros_topic_driver.cpp](../src/communication/ros2/ros_topic_driver.cpp)。

当前 ROS 构建将 `USE_RMCVSERIAL` 设为 `OFF`。物理串口由同一工作区的 `communication/senddata` 负责，`RMCVSerial` 属于旧 UART 驱动的依赖。Panda 总启动还需要在当前 ROS 环境里加载 `fdilink_ahrs` 和 `senddata`。串口模式和接线参数见[工作区启动说明](../../../README.md#panda-启动)。

## 配置与资源

| 配置项 | 随包默认文件 | 使用时核对 |
| --- | --- | --- |
| `model` | `asset/models/SZU0526_fp32input_512x640_nopre_fixoutput.onnx` | 推理后端、模型输入和输出格式。 |
| `camera_para` | `asset/camParam/cam_param_shu.yml` | 实际相机、镜头和图像尺寸对应的标定。 |
| `planner_para` | `asset/plannerParam/planner_param_sentry.yml` | 本车机构和控制参数。 |

CMake 将 `asset/`、`config/` 和 `launch/` 安装到 `share/shtech_auto_aim/`。启动时，`vision.cfg` 中上述资源的相对路径以这个安装目录为基准。即使通过 `config_file:=/绝对路径/vision.cfg` 指定源码目录的配置，相对资源路径仍按安装目录解析。改用自备模型或标定时，可以在配置中写资源的绝对路径。[视觉配置](../config/vision.cfg) · [启动文件](../launch/auto_aim.launch.py)

`config_file` 选择视觉配置，`params_file` 选择话题和超时参数。两个参数默认读取安装目录里的配置副本。调试窗口时，可直接指定修改后的视觉配置，并用 `headless:=false` 保留其中的 `detect_show_image` 或 `planner_show_image` 开关。包根目录的 `launch.cfg` 用于直接运行可执行文件时的兼容路径。[ROS 参数](../config/ros_params.yaml)

录像由使用者自行准备，启动时将文件路径传给 `source`。打开海康相机时使用 `source:=0`，并使用带 MVS 支持的构建。`tools/` 中的原工程辅助脚本可能需要额外数据及 Python 依赖。

## 版权与第三方说明

原代码许可见 [LICENSE](../LICENSE)。第三方组件、模型及 SDK 的许可范围以 [NOTICE](../NOTICE) 和对应声明为准。
