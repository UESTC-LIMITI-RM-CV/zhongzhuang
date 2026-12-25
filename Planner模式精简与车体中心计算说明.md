# Planner 模式精简与车体中心计算说明

日期：2026-12-24

## 1. 精简后的 Planner 模式

Planner 当前只允许使用：

```text
ARMOR_WITH_NO_MODEL
ARMOR_WITH_VEHICLE_MODEL
```

IDLE 仍使用 NONE。

选择规则：

```text
IDLE       → NONE
DETECTING  → ARMOR_WITH_NO_MODEL
TRACKING/TEMP_LOST：
    静止              → ARMOR_WITH_NO_MODEL
    旋转或平移运动    → ARMOR_WITH_VEHICLE_MODEL
```

### 已移除的模式

Planner 无法再选择：

```text
ARMOR_WITH_ARMOR_MODEL
VEHICLE_CENTER_WITH_VEHICLE_MODEL
```

为了降低删除数百行参考代码的风险，旧枚举和旧分支仍保留为不可达的 legacy
代码；Planner 状态机在进入这些分支前已经返回，因此它们不参与任何运行。

哨兵配置中旧的模式开关已删除：

```yaml
disable_vehicle_center_shoot_mode
disable_armor_with_vehicle_shoot_mode
```

Tracker 内部的：

```text
ARMOR_MODEL / BOTH / VEHICLE_MODEL
```

是滤波器更新模式，不是 Planner 的瞄准策略。本次没有删除这些滤波器模式。

## 2. 静止目标当前怎么处理

目标静止或转速不高于 `1.5 rad/s` 时，直接使用：

```text
ARMOR_WITH_NO_MODEL
```

瞄准位置直接取当前装甲板观测：

```cpp
plan.aimed_armor_pos <<
    target.armor_x_measurement(0, 0),
    target.armor_y_measurement(0, 0),
    target.armor_z_measurement(0, 0);
```

再用该位置计算云台 yaw/pitch、目标距离和弹道补偿。

因此静止目标不再先经过模式 2 对装甲板位置、速度和 yaw 做运动预测。

即使 Tracker 后台仍保留整车状态，静止时 Planner 也不会使用车心预测。

## 3. 旋转目标使用模式三

转速超过 `1.5 rad/s` 后使用：

```text
ARMOR_WITH_VEHICLE_MODEL
```

这个模式仍然只瞄准一块装甲板，但先用整车模型同时估计车心和旋转几何，
再由车心生成四块板的位置。

## 4. 模式三的车体中心如何得到

### 4.1 整车状态

Tracker 的整车状态为：

```text
state = [
    y_center, v_y,
    x_center, v_x,
    z_center, v_z,
    yaw, yaw_rate,
    r, radius_difference, height_difference
]
```

其中：

```text
state(0/2/4)  = 车辆中心 y/x/z
state(1/3/5)  = 车辆中心速度 y/x/z 方向
state(6/7)    = 整车 yaw 与 yaw_rate
state(8/9/10) = 基准半径、另一对板半径差、两对板高度差
```

### 4.2 初始车心

刚建立整车模型时，只有当前装甲板 PnP 位置和相位。代码用初始半径
固定 `0.27 m` 反推车心：

```cpp
center_y = measurement_y + 0.27 * cos(phase);
center_x = measurement_x + 0.27 * sin(phase);
center_z = measurement_z;
```

同时初始化：

```text
车心速度 = 0
yaw_rate = 0
r = 0.27 m
半径差 = 0
高度差 = 0
```

### 4.3 每帧预测车心

两帧之间按匀速模型预测：

```text
center_y(t+dt) = center_y + v_y * dt
center_x(t+dt) = center_x + v_x * dt
center_z(t+dt) = center_z + v_z * dt
yaw(t+dt)      = yaw + yaw_rate * dt
```

车心和 yaw 的协方差一起传播，得到 EKF 预测状态。

### 4.4 用观测装甲板修正车心

对某个虚拟板号 `id`，整车模型预测该板位置：

```text
angle = yaw + id * 90°
radius = r                          // id = 0 或 2
radius = r + radius_difference      // id = 1 或 3

armor_y = center_y - radius * cos(angle)
armor_x = center_x - radius * sin(angle)
armor_z = center_z                  // id = 0 或 2
armor_z = center_z + height_difference // id = 1 或 3
```

PnP 得到真实装甲板的：

```text
观测 y/x/z
观测 phase
```

`match_armor_id()` 选择最匹配的板号，然后整车 IEKF 只更新：

- 车心 y/x/z；
- 车心速度；
- 整车 yaw 和 yaw_rate；
- 对应协方差。

基准半径 `r`、半径差和高度差是固定几何，不参与 EKF 修正。

这里车心不是简单用当前观测直接赋值，而是由 EKF 在“板号、半径、yaw、
观测位置”之间联合修正。

### 4.5 Planner 默认按静止车心预测

Tracker 状态估计完成后，Planner 为当前发弹预测命中时刻：

```text
命中时间 =
    图像处理时间
    + 通信延迟
    + 单发机械发弹延迟
    + 弹丸飞行时间
```

当前默认把车辆中心视为静止点，不再外推车心速度：

```cpp
center_x = state(2);
center_y = state(0);
center_z = state(4);
```

`vx/vy/vz` 仍可由 Tracker 估计，但 Planner 当前不使用它们移动车心。

再由预测车心生成装甲板位置：

```cpp
phase =
    state(6) + state(7) * total_delay + armor_index * 90°;
radius =
    state(8) + (奇数板 ? state(9) : 0);

armor_x = center_x - radius * sin(phase);
armor_y = center_y - radius * cos(phase);
armor_z = center_z + (奇数板 ? state(10) : 0);
```

Planner 在四块预测板中选择命中时刻最靠近枪口的一块，并用当前旋转模型
和 `4°`板号滞回保持选择。

之后用预测装甲板位置计算 yaw/pitch、MPC 轨迹和正面开火条件。

## 5. 模式三没有使用固定 0.27 m

之前为模式四设置的：

```text
r = 0.27 m
height_difference = 0
```

只属于已经不可达的车辆中心模式。

模式三的半径和半径差现在也固定；其余几何状态仍由 Tracker 提供：

```text
state(8) = 基准半径，固定 0.27 m
state(9) = 第二对板半径差，固定 0
state(10) = 高度差，固定 0
```

## 6. 本次没有修改的部分

- Tracker 整车 EKF 的公式和协方差；
- PnP 和四元数；
- Tracker 的 `ARMOR_MODEL / BOTH / VEHICLE_MODEL` 更新策略；
- 弹道飞行时间；
- 模式三的统一时间轴、正面开火和云台到位判断；
- yaw/pitch 补偿。

## 7. 验证状态

- `reference_auto_aim` 已重新编译安装。
- 重启后应看到：
  - 静止目标：`ARMOR_WITH_NO_MODEL(1)`
  - 转速超过 `1.5 rad/s`：`ARMOR_WITH_VEHICLE_MODEL(3)`
- 不应再出现模式 2 或模式 4。
