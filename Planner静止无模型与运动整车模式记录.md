# Planner 静止无模型与运动整车模式记录

日期：2026-12-24

## 目标

Planner 只根据目标是否运动选择模式：

```text
静止 → ARMOR_WITH_NO_MODEL
旋转或平移运动 → ARMOR_WITH_VEHICLE_MODEL
```

不再使用原来的 `1.5 rad/s` 旋转阈值在两种模式间判断。

## 运动判定

旋转速度：

```cpp
rotation_speed = abs(target.yaw_state(1, 0));
```

线性速度：

```cpp
linear_speed = hypot(
    vx,
    hypot(vy, vz));
```

进入运动状态：

```text
rotation_speed > 0.10 rad/s
或
linear_speed > 0.15 m/s
```

认为已经停止：

```text
rotation_speed < 0.05 rad/s
且
linear_speed < 0.05 m/s
```

停止状态必须连续保持 `0.2 s` 才切回静止模式，避免速度估计在零附近
抖动。

## 模式选择

```cpp
plan.aimed_target_type = vehicle_motion_active
    ? ARMOR_WITH_VEHICLE_MODEL
    : ARMOR_WITH_NO_MODEL;
```

具体状态：

```text
IDLE       → NONE
DETECTING  → ARMOR_WITH_NO_MODEL
运动目标   → ARMOR_WITH_VEHICLE_MODEL
静止目标   → ARMOR_WITH_NO_MODEL
```

只要检测到旋转或平移速度超过启动阈值，就立即进入模式三。

## 状态复位

`Planner::planner_reset()` 会复位：

```cpp
vehicle_motion_active = false;
motion_stop_timer_active = false;
motion_stop_since = {};
```

目标丢失重建后不会沿用上一目标的运动模式。

## 没有修改

- 模式三的整车 EKF 状态；
- 固定半径 `0.27 m`、半径差 `0`、高度差 `0`；
- 车心默认静止预测；
- 弹道、开火正面判定和云台到位；
- Tracker 内部 `ARMOR_MODEL / BOTH / VEHICLE_MODEL` 更新模式。
