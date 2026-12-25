# PnP 相位连续与换板确认修正记录

日期：2026-12-24

## 1. 修改目标

解决旋转靶预测点在部分角度突然跳到相邻板或对面板的问题。

固定车心只约束了车辆中心平移，Tracker 的 yaw、yaw_rate 仍来自
每帧独立 PnP。平面装甲板的 IPPE 解可能发生镜像切换，使外法向量
相位突然翻转；板号匹配又没有时间连续性。这两种异常都会通过 EKF
影响最终红色预测点。

本次只处理观测连续性，不改变以下算法约定：

- 装甲板半径仍为 `0.27 m`；
- 固定车心逻辑不变；
- 弹速仍为 `13.5 m/s`；
- 第三策略总延迟仍为处理时间、通信延迟、发弹延迟和飞行时间；
- 不通过缩小半径或修改 comp 参数掩盖异常。

## 2. 修改内容

### 2.1 PnP 镜像解使用预测相位选择

文件：

```text
src/reference_auto_aim/src/mathutils/CoordTransformer.hpp
src/reference_auto_aim/src/mathutils/CoordTransformer.cpp
```

`pnp_get_measurement()` 增加可选的 `expected_phase`。

目标建立跟踪后，`SOLVEPNP_IPPE` 改为 `solvePnPGeneric()`，取得全部
候选解，将每个候选装甲板法向量和位置变换到世界坐标系。优先用车心
指向候选装甲板位置的几何相位选择外法向连续解；没有可用车心时，退而
使用上一帧预测相位。

车心几何相位在换板时不会失效：当前相位编码与经过符号归一化的正确
外法向一致，镜像内向候选会相差 180 度。因此不会在正常换板的 90 度
节点上出现两个候选同分。

没有历史状态的初始化和候选目标仍使用原来的 `solvePnP()`，避免首帧
没有可靠相位基准。

### 2.2 Tracker 保存已确认板号

文件：

```text
src/reference_auto_aim/src/predict/Tracker.hpp
src/reference_auto_aim/src/predict/Tracker.cpp
```

新增：

```text
confirmed_armor_id
pending_armor_id
pending_armor_id_count
```

板号匹配以装甲板预测位置为主，角度只做同一位置附近的辅助评分。
已确认板号在接近临界位置有少量优先权，防止在 45 度附近反复跳号。

### 2.3 真实换板连续三帧确认

新板号第一次出现只进入 pending 状态，不立即写入 EKF。新板号连续
三帧都一致后才提交。

确认期间不更新观测状态，Tracker 使用上一状态继续预测。这样正常旋转
换板最多延迟两个观测周期，但不会让单帧错误板号直接改变预测。

### 2.3.1 左右画幅边缘换板

旋转靶的一块板从画面左边消失，同时下一块板从右边出现时，继续要求
普通三帧确认会产生不必要的延迟。当前实现使用固定车心预测旧板位置，
通过当前相机姿态和内参投影到图像，并与当前检测到的新板中心比较。

以下事件成立时标记为边缘换板：

```text
旧板投影位于左边 3% 边缘 + 新板检测中心位于右边 3% 边缘
或
旧板投影位于右边 3% 边缘 + 新板检测中心位于左边 3% 边缘
```

新板还需要通过位置残差与 PnP 相位检查。边缘换板将确认次数缩短为
两帧，普通重叠换板仍保持三帧。判断使用图像宽高比例，不使用固定的
分辨率像素值。

### 2.4 PnP 相位异常门控

已确认板号后，将当前 PnP 相位与该板在当前预测时刻的相位比较。相位
圆周误差超过 `30°` 时，本帧不更新 yaw、yaw_rate、装甲板位置滤波器
或整车 EKF。

该门限只用于已经确认板号的同一板。真实换板先经过板号连续确认，不会
把正常的 90 度板间变化误判成单帧 PnP 翻转。

### 2.5 yaw_rate 单帧修正限制

整车 EKF 更新后，如果 yaw_rate 相对预测值单帧变化超过
`1.5 rad/s`，把该次变化限制到边界，并用限制后的状态同步 EKF。

这是相位门控后的第二层保护，用于防止协方差较大时一次仍通过相位门限
的观测把角速度拉出连续轨迹。

### 2.6 测量等待不再等同于目标丢失

普通换板的 pending 帧和单帧 PnP 拒绝只表示本帧测量暂不可用，不应立即
把状态机切到 `TEMP_LOST`。状态机现在分开处理“是否检测到目标”和
“测量是否通过门控”：已检测但测量无效时继续预测，连续无效达到 5 帧
才进入暂时丢失；真实未检测到目标时仍立即进入暂时丢失。

详见 `追踪状态机误报暂时丢失修正记录.md`。

## 3. 当前门限

```text
板号匹配最大位置残差：0.18 m
已确认板号评分优先范围：最佳评分的 1.15 倍以内
新板号连续确认：3 帧
单帧相位最大创新：30 deg
单帧 yaw_rate 最大修正：1.5 rad/s
```

这些数值是保守的连续性保护值，不是标定补偿值。后续若现场日志证明
正常旋转也会被误拒，应使用 raw_phase、innovation 和板号序列统计后再
调整，不应直接放大补偿角。

## 4. 运行日志

`debug` 开启时新增两类诊断：

```text
[predict] armor switch pending old -> new (n/3)
[predict] reject PnP phase, innovation=...
[predict] clamp yaw rate update: old_step -> 1.5
```

现场验证时应同时观察：

```text
TRACKING
BOTH | CENTER FIXED
ARMOR_WITH_VEHICLE_MODEL(3)
```

并确认旋转靶稳定转动时不会持续打印 `armor switch pending`，预测点不应
在单个旋转周期内突然跳 90 度或 180 度。

## 5. 编译与验证

编译命令：

```bash
cd /home/amov/workspace/version_better/version2
source /opt/ros/jazzy/setup.bash
source /home/amov/workspace/ros2/install/setup.bash
MVS_PATH=/opt/MVS/lib/aarch64 colcon build --packages-select reference_auto_aim
```

编译结果：

```text
Summary: 1 package finished [1min 16s]
```

构建产物一致：

```text
build/reference_auto_aim/reference-aim                         2,513,376 bytes
install/reference_auto_aim/lib/reference_auto_aim/reference-aim 2,513,376 bytes
```

已完成 `git diff --check`，没有空白或补丁格式错误。项目原有的
pipeline、成员初始化顺序和日志 warning 仍存在，本次没有新增编译错误。

本次完成了编译和静态路径检查，尚未替代现场旋转靶验证。现场验证前，
编译产物虽然已经安装，仍需使用正常启动脚本重新启动算法进程。

## 6. 回退范围

本次只涉及：

```text
CoordTransformer.hpp
CoordTransformer.cpp
Tracker.hpp
Tracker.cpp
MultiPolicyPredictor_submodule.cpp
```

### 6.1 仅关闭某一项，不删除代码

以下操作用于现场快速判断是哪一项造成影响：

```text
关闭 PnP 相位拒绝：
Tracker.hpp 中 max_phase_innovation = M_PI

关闭 yaw_rate 单帧修正限制：
Tracker.hpp 中 max_yaw_rate_update_step 设为极大值

关闭边缘二帧加速：
Tracker.hpp 中 edge_armor_switch_confirm_count 设为 3

关闭换板连续确认：
Tracker.hpp 中 armor_switch_confirm_count 设为 1
```

这些操作只建议用于故障定位，不能作为长期运行配置。修改后必须重新编译，
恢复原值后也要重新编译。

### 6.2 恢复到本次修改前

完整恢复需要同时：

1. 删除 Tracker 中 confirmed/pending 板号状态、相位验证和 yaw_rate 限制；
2. 删除边缘投影二帧逻辑及 `edge_transition_hint` 参数；
3. 将 PnP 恢复为每帧直接调用 `solvePnP(..., SOLVEPNP_IPPE)`；
4. 删除 MultiPolicy 传入 PnP 的预测相位、车心和 quaternion 新参数。

不要用 `git checkout` 直接恢复上述文件，因为同一文件里还包含本次之前
已经完成的固定车心、模式简化和坐标修正。完整回溯应以本目录的修改记录
和下一份“自瞄算法改动回溯索引”为准。
