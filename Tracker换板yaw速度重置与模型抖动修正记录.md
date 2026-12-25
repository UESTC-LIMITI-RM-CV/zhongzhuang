# Tracker 换板 yaw 速度重置与模型抖动修正记录

日期：2026-12-24

## 1. 问题

旋转靶以约 2.5 rad/s 旋转时，调试窗口中的 Tracker 模型在：

```text
BOTH ↔ ARMOR_MODEL
```

之间反复跳变。理论上 `2.5 rad/s` 同时满足：

```text
0.7 < 2.5 < 2.7
```

应该稳定处于 `BOTH`。

原因有两处：

1. 换板时装甲板位置变化超过 `same_position_threshold`，代码直接重置 yaw
   卡尔曼滤波器，速度被设为零。
2. 模型选择没有下行滞回、最短保持时间和连续确认时间，单帧速度降到阈值
   以下就立刻切换。

换板重置后速度从零恢复，导致：

```text
BOTH → ARMOR_MODEL → BOTH
```

每切换一块板都可能重复一次。

## 2. 改动一：换板时不重置 yaw 速度

文件：
`src/reference_auto_aim/src/predict/Tracker.cpp`

### 修改前

```cpp
if (min_position_diff < same_position_threshold) {
    target.yaw_measurement << target.tracked_measurement(3, 0);
    target.yaw_state = yaw_kf.update(target.yaw_measurement);
}
else {
    // 装甲板跳变，重置滤波器
    reset_yaw_kf();
}
```

`reset_yaw_kf()` 会执行：

```cpp
target.yaw_state(0, 0) = current_yaw;
yaw_kf.reset(target.yaw_state);
```

其速度分量被重新设为零。

### 修改后

```cpp
if (min_position_diff < same_position_threshold) {
    target.yaw_measurement << target.tracked_measurement(3, 0);
    target.yaw_state = yaw_kf.update(target.yaw_measurement);
}
else {
    // 换板只跳过本帧 yaw 观测更新，保留已有 yaw 速度。
}
```

效果：

- 换板产生的 0.15～0.4 m 位置跳变不会把旋转速度清零；
- 下一帧继续使用已有速度进行模型选择和预测；
- yaw 位置暂时保持上一估计，不再人为变成零速；
- 没有修改装甲板位置 KF 的换板处理。

## 3. 改动二：模型选择滞回与最短保持时间

文件：
`src/reference_auto_aim/src/predict/Tracker.hpp`
`src/reference_auto_aim/src/predict/Tracker.cpp`

### 修改前

```cpp
if (ARMOR_MODEL && speed > 0.7)
    desired = BOTH;

if (BOTH && speed > 2.7)
    desired = VEHICLE_MODEL;
else if (BOTH && speed < 0.7)
    desired = ARMOR_MODEL;

if (VEHICLE_MODEL && speed < 2.7)
    desired = BOTH;

target.updating_model_type = desired;
```

同一个 `0.7` 同时作为进入和退出阈值，单帧低于 `0.7` 就立即退回
`ARMOR_MODEL`。

### 修改后的切换阈值

```text
ARMOR_MODEL → BOTH：
    speed > 0.7 rad/s

BOTH → ARMOR_MODEL：
    speed < 0.55 rad/s

BOTH → VEHICLE_MODEL：
    speed > 2.7 rad/s

VEHICLE_MODEL → BOTH：
    speed < 2.4 rad/s
```

因此阈值附近存在滞回区：

```text
ARMOR ↔ BOTH 滞回区：0.55 ～ 0.70 rad/s
BOTH ↔ VEHICLE 滞回区：2.40 ～ 2.70 rad/s
```

### 新增时间保护

```cpp
model_mode_min_hold_time = 0.5;     // 当前模型至少保持 0.5 s
model_switch_confirm_time = 0.15;   // 新状态连续出现至少 0.15 s
```

只有同时满足：

1. 当前模型已经保持至少 `0.5 s`；
2. 目标模型连续满足切换条件至少 `0.15 s`；

才真正切换 `target.updating_model_type`。

候选状态中途消失或改变时，确认时间清零，单帧尖峰不会触发切换。

### 修改后的核心代码

```cpp
if (desired == target.updating_model_type) {
    pending_model_type = target.updating_model_type;
    pending_model_time = 0.0;
    return;
}

if (desired != pending_model_type) {
    pending_model_type = desired;
    pending_model_time = 0.0;
}
pending_model_time += step_time;

if (model_mode_hold_time >= model_mode_min_hold_time &&
    pending_model_time >= model_switch_confirm_time)
{
    target.updating_model_type = desired;
    pending_model_type = desired;
    model_mode_hold_time = 0.0;
    pending_model_time = 0.0;
}
```

## 4. 新增状态变量

```cpp
UpdatingModelType pending_model_type = ARMOR_MODEL;
double model_mode_hold_time = 0.0;
double pending_model_time = 0.0;
```

在 `reset_target()` 新目标初始化时全部复位。

## 5. 2.5 rad/s 目标的新行为

初始从 `ARMOR_MODEL` 开始：

1. 速度持续超过 `0.7 rad/s`；
2. 连续确认超过 `0.15 s`；
3. 当前模型保持满足后进入 `BOTH`；
4. `2.5 rad/s` 没有超过 `2.7`，不会进入 `VEHICLE_MODEL`；
5. 换板时 yaw 速度不再清零；
6. 速度没有低于 `0.55`，不会回到 `ARMOR_MODEL`。

因此预期稳定为：

```text
BOTH
```

## 6. 没有修改的部分

- PnP 公式和四元数输出；
- PnP 外法向量符号；
- `match_armor_id()` 的熵权法；
- 整车 EKF 的观测函数和协方差；
- 装甲板位置 KF 的换板重置；
- Planner 模式阈值；
- 统一时间轴选板与开火逻辑；
- yaw/pitch 补偿和弹道参数。

## 7. 验证状态

- `reference_auto_aim` 已重新编译安装。
- 尚未实车验证。
- 旋转靶测试时应观察：
  - `2.5 rad/s` 下模型是否长期保持 `BOTH`；
  - 换板时 `v_yaw` 是否不再掉到 0；
  - 是否仍有 PnP 双解造成的极端速度尖峰。

如果 `v_yaw` 仍出现持续错误，应该继续处理 PnP 多解连续性，而不是关闭模型
滞回保护。

## 8. 回退

回退需要：

1. 将位置跳变分支恢复为 `reset_yaw_kf()`；
2. 将模型选择恢复为单帧阈值判断；
3. 删除新增的滞回阈值和模型切换时间状态。
