# rm_auto_aim

## Overview

RoboMaster 装甲板自瞄算法模块

<img src="docs/rm_vision.svg" alt="rm_vision" width="200" height="200">

该项目为 [rm_vision](https://github.com/FaterYU/rm_vision) 的子模块

若有帮助请Star这个项目，感谢~

### License

The source code is released under a [MIT license](rm_auto_aim/LICENSE).

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)

Origin Author: Chen Jun

Develop Author: Zheng Yu

运行环境：Ubuntu 22.04 / ROS2 Humble (未在其他环境下测试)

![Build Status](https://github.com/FaterYU/rm_auto_aim/actions/workflows/ros_ci.yml/badge.svg)

## 新增特性及可能的后续优化方向

- [x] 识别器灯条识别由旋转外接矩形更换为最小二乘法
- [x] 识别器调试话题加入角点信息，供后续数据录制使用
- [x] 识别器灯条增加外接矩形中二值化占比过滤条件，减少将大块白光识别为灯条所占用资源
- [x] 识别器增加任务触发条件，适配能量机关等多任务切换
- [x] 跟踪器增加视野内多目标间切换功能
- [x] 跟踪器扩展卡尔曼滤波过程噪声矩阵中增加平移与旋转参数负相关关系
- [x] 可视化适配 Foxglove 新版本
- [x] 控制端选板及开火控制逻辑
- [ ] 跟踪器扩展卡尔曼滤波运动模型由匀速模型改为匀加速模型
- [ ] 识别器角点PNP结合激光测距传感器自动调参
- [ ] 处理装甲板的灯条边缘受装甲板物理结构遮挡问题
- [ ] 预测效果评价器

## 选板逻辑

控制端代码示例 (C)： [Choose armor for rm_vision (github.com)](https://gist.github.com/FaterYU/7b5d65d3fb08545b815e6d70d1dbb562)

## Building from Source

### Building

在 Ubuntu 22.04 环境下安装 [ROS2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

创建 ROS 工作空间后 clone 项目，使用 rosdep 安装依赖后编译代码

	cd ros_ws/src
	git clone https://github.com/FaterYU/rm_auto_aim.git
	cd ..
	rosdep install --from-paths src --ignore-src -r -y
	colcon build --symlink-install --packages-up-to auto_aim_bringup

### Testing

Run the tests with

	colcon test --packages-up-to auto_aim_bringup

## Packages

- [armor_detector](armor_detector)

	订阅相机参数及图像流进行装甲板的识别并解算三维位置，输出识别到的装甲板在输入frame下的三维位置 (一般是以相机光心为原点的相机坐标系)

- [armor_tracker](armor_tracker)

	订阅识别节点发布的装甲板三维位置及机器人的坐标转换信息，将装甲板三维位置变换到指定惯性系（一般是以云台中心为原点，IMU 上电时的 Yaw 朝向为 X 轴的惯性系）下，然后将装甲板目标送入跟踪器中，输出跟踪机器人在指定惯性系下的状态

- auto_aim_interfaces

	定义了识别节点和处理节点的接口以及定义了用于 Debug 的信息

- auto_aim_bringup

	包含启动识别节点和处理节点的默认参数文件及 launch 文件

## 标定记录

### 2026-12-03 相机内参重标定

| 项目 | 内容 |
| --- | --- |
| 时间 | 2026-12-03 07:16（UTC+08:00） |
| 操作机器 | Windows 主机 `JUN`，用户 `PC`，工作区 `E:\ws\version_new` |
| 标定数据来源 | `D:\UBUNTU\新增参数\calibrationdata\ost.yaml`、`ost.txt`（ROS `camera_calibration` 输出，`oST version 5.0`） |
| 标定图 | 79 张，`left-0000.png` ~ `left-0078.png`，1440×1080 棋盘标定板 |
| 改动文件 | `src/bringup/config/calib.yaml`（生效值）、`calibration/camera_ost.yaml`（存档） |

**改了什么**：`pnp_solver.camera_info` 的内参 K 与畸变 D 整体替换为本次标定值，旧值作废。

| 参数 | 旧值 | 新值 | 差值 |
| --- | --- | --- | --- |
| fx | 1833.55586 | 1793.83053 | −39.73 |
| fy | 1825.92593 | 1781.51303 | −44.41 |
| cx | 702.89747 | 694.82363 | −8.07 |
| cy | 581.98490 | 526.81387 | −55.17 |
| k1 | −0.065096 | −0.087236 | — |
| k2 | 0.150210 | 0.122546 | — |
| p1 | −0.000620 | −0.002607 | — |
| p2 | −0.000310 | −0.000544 | — |
| k3 | 0.000000 | 0.000000 | — |

**校验（改完后核对过）**

- 标定图分辨率 1440×1080，与 `detector.yaml` 的 `camera.width/height` 一致，不需要按比例重算内参。
- fx/fy = 1.0069，接近 1，像素非方形畸变在合理范围。
- 主点 (694.8, 526.8) 相对画面中心 (720, 540) 偏 (−25.2, −13.2) 像素，属正常安装偏差。
- 抽查 `left-0000`、`left-0050`：棋盘姿态有变化（居中远景 / 近距倾斜），`left-0050` 有部分棋盘出画，这类帧标定工具通常会自行剔除。
- 全工程仅 `calib.yaml` 与 `camera_ost.yaml` 两处保存内参，已同步替换，无其它副本。

**注意**

- `ost.yaml` 的投影矩阵 P（fx=1772.93）是双目校正后的值；单目 PnP 使用 K，不使用 P，P 仅随档保存。
- `camera_name` 仍是 `narrow_stereo`，只是标定模板的遗留字段，不影响使用。
- 生效方式：`colcon build --symlink-install --packages-select bringup` 后重启 `full_system.launch.py`。
- 回滚：把上表旧值填回 `calib.yaml` 的 `pnp_solver.camera_info.k/d`。

### 2026-12-03 换车：双 yaw 结构外参重标（进行中，未生效）

| 项目 | 内容 |
| --- | --- |
| 时间 | 2026-12-03 07:38（UTC+08:00） |
| 操作机器 | Windows 主机 `JUN`，用户 `PC`，工作区 `E:\ws\version_new` |
| 新结构 | 大yaw（腰部）→ 小yaw → pitch → 相机；IMU 装在小yaw 上；下位机只报「小yaw + pitch」 |
| 已量 | 大yaw轴 → 小yaw轴：dx=+112.9 mm、dy=+3.17 mm（精确）；小yaw轴 → pitch轴：dz≈+179 mm、dx≈0（估算）；相机相对枪口：后 48 mm、右 75 mm、上 3.3 mm（精确） |
| 已确认（无需量） | 枪管轴线穿过 pitch 轴心、朝正前方无仰角 ⇒ `muzzle_y = muzzle_z = 0`；反推得 `camera_y = −75 mm`、`camera_z = +3.3 mm` |
| 待量 | pitch 轴 dy；pitch 轴心→枪口距离 L（`camera_x = L − 48 mm`）；小yaw 零位；相机安装角偏差 |
| 当前状态 | 新车估计外参和枪口值已生效：`camera_x/y/z = 0.152/-0.075/0.0033 m`，`muzzle_x/y/z = 0.200/0/0 m`；TF 仍是单 yaw 结构，双 yaw、pitch 轴 dy、枪口距离 L 精值和相机安装角仍待完成，**不能视为完整的最终标定** |
| 标记位置 | `src/bringup/config/calib.yaml` 顶部「⚠ 待办」注释块 |


