# Planner 车心默认静止修正记录

日期：2026-12-24

## 修改目标

旋转靶模式三中，不再根据车辆中心速度外推车心；Planner 默认车辆中心
静止，只预测装甲板绕固定车心旋转。

## 修改前

模式三初始飞行时间估算：

```cpp
center_x = state(2) + state(3) * base_delay;
center_y = state(0) + state(1) * base_delay;
center_z = state(4) + state(5) * base_delay;
```

`predict_armor_position()` 在每个预测时刻继续外推：

```cpp
center_x = state(2) + state(3) * delay;
center_y = state(0) + state(1) * delay;
center_z = state(4) + state(5) * delay;
```

这会让车心随着 `vx/vy/vz` 和预测时间移动。

## 修改后

模式三初始化：

```cpp
center_x = state(2);
center_y = state(0);
center_z = state(4);
```

通用预测函数：

```cpp
const double center_x = x(2, 0);
const double center_y = x(0, 0);
const double center_z = x(4, 0);
```

装甲板仍然随目标旋转：

```cpp
phase = yaw + yaw_rate * delay + armor_index * 90°;
armor_x = center_x - radius * sin(phase);
armor_y = center_y - radius * cos(phase);
```

## 当前行为

```text
车辆中心：固定，不随预测时间平移
yaw：仍按 predicted yaw = yaw + yaw_rate * delay 旋转
装甲板：绕固定车心旋转
```

Tracker 仍保留速度状态供调试和其他未来功能使用，但 Planner 当前不拿
`vx/vy/vz` 移动车心。

## 未修改

- 整车 yaw/yaw_rate 预测；
- 固定几何 `r=0.27、l=0、h=0`；
- 弹道飞行时间；
- 开火判定；
- PnP、板号匹配和 Tracker 滤波器。
