# Tracker 固定半径与高度差不参与 EKF 更新记录

日期：2026-12-24

## 固定几何

目标四块装甲板几何固定为：

```text
对角装甲板中心距 = 0.54 m
基准半径 r = 0.27 m
另一对半径差 l = 0
两对板高度差 h = 0
```

Tracker 定义：

```cpp
const double fixed_armor_radius = 0.27;
const double fixed_armor_height_difference = 0.0;
```

## 不再由 EKF 修正

整车状态仍然保留 `r/l/h` 三个位置，用于保持 11 维状态结构和观测公式兼容，
但它们现在视为固定几何：

```text
state(8)  = 0.27
state(9)  = 0
state(10) = 0
```

### 观测雅可比

修改前，`cal_H_()` 包含：

```text
∂armor_position / ∂r
∂armor_position / ∂l
∂armor_position / ∂h
```

修改后，整车 EKF 观测矩阵第 8、9、10 列全部为 0：

```cpp
H << 1,0,0,0,0,0, r*sin(angle),0, 0,0,0,
     0,0,1,0,0,0,-r*cos(angle),0, 0,0,0,
     0,0,0,0,1,0, 0,          0, 0,0,0,
     0,0,0,0,0,0, 1,          0, 0,0,0;
```

因此 Kalman 增益不能通过观测直接修正半径、半径差或高度差。

### 过程噪声

修改前，状态 8、9、10 使用 `p_r` 过程噪声。

修改后，这三项的过程噪声都为 0：

```text
Q(8,8)   = 0
Q(9,9)   = 0
Q(10,10) = 0
```

这避免固定几何在预测阶段产生随机变化。

### 更新后保护

`radium_limit()` 现在每次都直接恢复：

```cpp
target.tracked_state(8, 0) = fixed_armor_radius;
target.tracked_state(9, 0) = 0.0;
target.tracked_state(10, 0) = fixed_armor_height_difference;
whole_state_ekf.reset(target.tracked_state);
```

即使其他数值误差传入滤波器，也不会累计到固定几何状态。

## EKF 仍然修正什么

现在整车 EKF 只继续修正：

- 车辆中心 y/x/z；
- 车辆中心速度；
- 整车 yaw；
- 整车 yaw_rate。

Planner 使用固定 `r=0.27`、`l=0`、`h=0` 生成四块装甲板位置。

## 没有修改

- PnP；
- 装甲板相位；
- 板号匹配；
- Tracker 模型切换滞回；
- 弹道和开火条件。
