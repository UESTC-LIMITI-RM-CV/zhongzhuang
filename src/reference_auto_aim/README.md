# shtech_auto_aim

视觉功能包，保留原工程的采集、检测、预测、规划和线程组织，通过 `src/communication/ros2/` 接入 ROS 2 话题。

构建、启动、话题及测试方法统一见 [仓库 README](../README.md)。

- `src/main.cpp`：程序入口、配置读取及通信驱动选择。
- `src/communication/`：ROS 话题收发及数组和 Bool 打包。
- `src/timedserial/`：定时指令缓存和插值任务、UART、Mock 及共用的驱动接口。
- `config/vision.cfg`：视觉算法与设备配置。
- `config/ros_params.yaml`：ROS 话题和断流超时参数。
- `launch/auto_aim.launch.py`：生成配置并启动视觉。
- `launch/panda.launch.py`：在 Panda 上同时启动 IMU、视觉和 senddata。
- `asset/`：模型、标定与规划参数，使用前按实际设备核对。

原版权与第三方声明见 [LICENSE](LICENSE) 和 [NOTICE](NOTICE)。

## 可选 yaw/pitch 调试曲线

重新构建并加载当前工作区后，开启独立窗口 `yaw_pitch_curves`：

```bash
ros2 launch shtech_auto_aim all_debug.launch.py angle_plot:=true
# 单独启动视觉时需保留图形显示：
ros2 launch shtech_auto_aim auto_aim.launch.py source:=0 headless:=false angle_plot:=true
```

`angle_plot:=false` 关闭曲线。也可在 `config/vision.cfg`（ROS 启动）或
`launch.cfg`（直接运行）中配置，默认关闭：

```ini
angle_plot_show_image=false
angle_plot_history_seconds=300
angle_plot_save_dir=debug_curves
```

默认缓存最近 5 分钟，初始视图显示最近 30 秒，方便观察细节。
缓存时长支持 1～600 秒；修改后重启生效。启动参数覆盖配置中的
显示开关；`headless:=true` 强制关闭窗口。旧配置缺少新键时使用默认值。
此开关独立于 `planner_show_image`，主线程最多约 10 Hz 刷新。

上半部为 yaw，下半部为 pitch，纵轴自动缩放，右端 `00:00` 为现在：

| 曲线 | 数据来源 |
| --- | --- |
| 绿色 IMU | `PcMcuData.curr_yaw/curr_pitch` 原始 MCU 姿态回传 |
| 黄色 Image | 本帧选中装甲板的 PnP 位置换算的视线角，使用相机外参和取图姿态转换至固定参考；未加滤波预测、弹道补偿和瞄准偏置 |
| 紫色 Sent | 实际发布到控制话题的 yaw/pitch，包含 TimedSerial 外推、插值及发送边界的正方向转换 |

三路均以度表示，按 MCU 约定：yaw 左转正、pitch 低头正。Image 的 yaw 表示目标位置方向，
不使用装甲板法向的朝向角。Sent 表示 ROS 已发布，不表示 MCU 已接收或执行。
yaw 映射到 ±180°；跨界、数据无效、目标编号变化或间隔超过 250 ms 时断线。
没有新图像观测时不会把旧 PnP 值当作新数据；无效或无目标指令不连接 Sent 曲线。
最新有效样本超过 250 ms 后，图例数值显示 `--`。

纵轴使用等间隔的整洁刻度，保留两位小数和正负号；零度参考线加亮。
横轴显示“分:秒”，随缩放自动细分。默认 30 秒视窗每 5 秒标注一次、每 1 秒画小网格；
全览五分钟时每 30 秒标注一次。实时模式下 `00:00` 表示现在；
历史模式下 `00:00` 表示冻结快照时刻，数值和差值对应所查看窗口的右端时刻。

### 缩放与回看

窗口上方有放大、缩小、暂停/继续、回到实时、全览缓存和保存按钮：

| 操作 | 功能 |
| --- | --- |
| 滚轮，或 `+` / `-` | 缩放横轴，最小视窗为 1 秒，最大为缓存时长 |
| 鼠标左键拖动曲线 | 左右平移，查看较早或较新的数据 |
| 点击/拖动底部历史导航条 | 在缓存范围内定位；左侧更早、右侧最新 |
| `Shift`+滚轮，或 `A` / `D` | 按视窗宽度的 20% 平移 |
| 空格 | 暂停回看 / 恢复实时 |
| `L` | 回到实时跟随，保留当前缩放比例 |
| `O` | 全览缓存范围 |
| `S` | 保存当前曲线图和保留的数据 |

缩放、拖动或使用导航条会进入历史模式。历史模式保留一份冻结快照，
不会随时间推进而消失；后台继续采集最近的实时数据。恢复实时时释放冻结快照，
再显示实时缓存。界面标题会标明当前处于实时还是历史模式。

### 启动记录、退出保存 CSV

启用曲线功能后，程序在初始化阶段自动开始记录本次运行的 CSV，
正常退出或收到 `Ctrl+C`（SIGINT）/SIGTERM 时，停止采集并排空写入队列后完成保存，
不需要手动按 `S`。界面正常实时滚动；缩放、暂停画面、历史回看或关闭曲线窗口都不影响记录。

完整 CSV 与五分钟界面缓存分开：运行超过五分钟，CSV 仍保留从本次启动到结束的所有已记录采样。
采集线程只将数据放入队列，后台写入线程负责文件操作，内存不随整个运行时长持续增长。

文件位于 `angle_plot_save_dir/session_年月日_时分秒_序号/`：

- 运行中写入 `data.csv.part`，正常退出完成后改名为 `data.csv`。
- CSV 完成后，同目录自动生成 `plot.html`，用浏览器双击打开即可查看整次运行的交互曲线。
  页面已包含数据，无需网络、服务器或额外 Python 绘图库。
- `session.txt` 说明时间基准，并记录最终写入行数、丢弃行数和完整性状态。
- CSV 列为 `source,time_seconds,yaw_deg,pitch_deg,valid,target_id`。
  `time_seconds` 从本次记录启动开始计时，单位为秒；包含 IMU、Image、Sent 及无效采样标记。

启动时和退出完成时，终端打印完整路径。写入失败会提示，曲线继续运行。
后台队列最多保留 65,536 行；若磁盘长时间跟不上导致丢行，终端和 `session.txt` 会报告丢行数。
强制结束进程或断电不能完成正常退出流程，此时可能留下已刷入磁盘的 `.part` 文件。

### 退出后查看曲线 / 为旧 CSV 补图

`plot.html` 上下分别显示 yaw 和 pitch，三路颜色与实时窗口一致，支持：

- 输入起止时间，精确查看某一小段，包括小于 1 秒的区间。
- 滚轮缩放横轴，左键拖动平移，双击查看全程；两张图的时间轴同步。
- 悬停读取各路原始采样及 `Sent - IMU` 差值；点击图例勾选框隐藏/显示曲线。
- 底部时间导航条定位，点击“原始 CSV”取得源数据。

以前保存的本工程 CSV 也可以补生成图表。构建并加载工作区后运行：

```bash
ros2 run shtech_auto_aim angle-report /完整路径/data.csv
```

该命令在 CSV 同目录生成或更新 `plot.html`，保留原始 CSV。
HTML 生成失败会单独报告，已经保存的 CSV 仍保留；`session.txt` 记录图表路径或失败原因。

### 可选：另存曲线快照

点击“另存快照”或按 `S`，每次创建一个独立的带时间戳目录，包含：

- `plot.png`：与当前视图一致的图像，包含缩放、回看位置和差值。
- `data.csv`：此次实时缓存或冻结快照中的全部采样，包含当前屏幕范围之外的数据及无效标记。
  列为 `source,time_seconds,yaw_deg,pitch_deg,valid,target_id`；时间以此次实时/冻结参考点为零，
  单位为秒，过去的样本为负值。
- `view.txt`：参考点含义、当前视窗范围、缓存时长和实时/历史模式。

输出目录由 `angle_plot_save_dir` 指定，可使用绝对路径。默认相对路径 `debug_curves`
以本次进程工作目录为基准；ROS launch 启动时通常位于
`~/.ros/shtech_auto_aim/run_*/debug_curves/`。打开窗口时及保存完成后，终端会打印完整路径。
快照保存失败会在界面和终端提示，采集继续运行。手动快照不影响自动记录的完整会话 CSV。

每幅图额外显示紫线减绿线的角度差，即 `Sent - IMU`，同时显示绝对差和两路样本的时间差。
yaw 差值使用 ±180° 范围内的最短角度差，pitch 直接相减。正差值表示目标角大于实测角，
其方向遵循上述 MCU 约定。两路最新样本均须有效且位于最近 250 ms 内，
采样时间差须不超过 50 ms；否则显示 `--`，不将过期或相差过大的数据当作当前差值。
该差值用于观察目标与反馈的偏差，不代表命中误差。

每路实时缓存最多保留 600,000 个样本；历史模式另外保留一份同样有界的冻结快照。
绘图按屏幕像素保留极值，降低长时间范围下的重绘开销。
关闭功能后不采样、不绘图。系统支持 OpenCV FreeType 且安装 Noto CJK 或 Droid 中文字体时，
界面显示中文；否则使用英文说明。

`BUILD_TESTING=ON` 时新增 `debug_angle_plot`、`angle_plot_launch` 和 `angle_plot_ros_taps` 测试，
分别验证角度与历史数据、启动开关、ROS 回传与发布字段。测试不连接相机或串口。

### 测量装甲板世界坐标曲线

在 `config/vision.cfg` 设置 `world_xyz_plot_show_image=true`，编译此分支并
`source install/setup.bash` 后使用
`ros2 launch shtech_auto_aim auto_aim.launch.py source:=0 headless:=false`。
根目录原有 `start.sh` 的安装路径固定为另一台机器的目录，本分支测试请使用上述命令。
若指定自定义配置，添加 `config_file:=/绝对路径/vision.cfg`；默认使用安装后的配置。

窗口名 `测量装甲板世界坐标曲线`，X/Y/Z 分为三幅时间曲线，显示当前数值和目标 ID，
纵轴单位米，横轴为相对当前的秒数，各轴自动缩放。
标题、状态和坐标说明使用中文，沿用角度窗口的 OpenCV FreeType 与 Noto CJK 字体支持；
部署环境缺少该支持时回退英文。方向以姿态参考系为准，不随当前相机画面转动。
`world_xyz_plot_history_seconds=300` 控制缓存范围（1～600 秒），默认视窗 30 秒。
窗口沿用角度调试窗口的配色、字体、网格和工具栏，三幅曲线分别显示 X/Y/Z。
滚轮或 +/- 缩放，拖动曲线或 A/D 平移；空格暂停，L 返回实时，O 全览缓存。
底部历史滑条可点击和拖动回看；暂停时后台继续采样，冻结快照保留到恢复实时。
S 或“另存快照”保存当前视窗 PNG、全部缓存 CSV（含无效标记）和时间说明，
目录由 `world_xyz_plot_save_dir=debug_world_curves` 指定，相对路径基于运行目录。
此窗口只在主动保存快照时导出，不自动记录整次会话。
该开关独立于 `planner_show_image` 和 `angle_plot_show_image`，旧配置缺少新键时默认关闭，
`headless:=true` 强制关闭。主线程约 10 Hz 绘制，采样保留预测器每次更新的新鲜测量。

数据来自当前选中目标的 PnP 世界坐标测量：
X=`tracked_measurements[id](1)`（向左）、Y=`(0)`（向前）、Z=`(2)`（向下），
与 Planner 中 `measurement:` 的 XYZ 顺序一致，不使用车体中心或预测瞄准点。
无新测量、目标 ID 切换或采样间隔超过 250 ms 时断线；同 ID 的不同装甲板切换可能有位置跳变。
缓存同时受时间范围和 60000 点上限约束。手动关闭后本次运行不再弹出。
