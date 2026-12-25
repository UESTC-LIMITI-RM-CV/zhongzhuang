# Planner 第三策略固定车心修改记录

修改日期：2026-12-24

## 修改结论

第三策略 `ARMOR_WITH_VEHICLE_MODEL` 现在采用固定车心模型：

```text
稳定观测锁定一次车心
→ 固定车心 x/y/z
→ 固定车心三个速度为零
→ EKF 只保留 yaw 和 yaw_rate 更新
→ 用固定车心和 0.27 m 半径正向推算装甲板位置
```

不再使用每帧 PnP 装甲板位置反复修正车心。因此 PnP 相位波动、
平面 PnP 双解切换或个别错误观测都不能再把白色车体中心拉走。

本次按用户要求不处理车辆平移：第三策略锁定车心后一直固定，
不设置“检测到平移后重新解锁”的分支。

## 修改前的问题

修改前虽然 Planner 第三策略预测未来位置时没有乘以车心速度，
但 Tracker 的整车 EKF 仍然同时估计并更新：

```text
车心位置 x/y/z
车心速度 vx/vy/vz
yaw/yaw_rate
半径等几何状态
```

EKF 的装甲板观测方程包含车心列和 yaw 列。因此当 PnP 相位突然
翻转或 `match_armor_id()` 临时选错时，卡尔曼增益会认为“不是
yaw 错了，而是车心估计错了”，从而直接修改车心。

平面 PnP 相位翻转约 180° 时，反推车心可能跳动：

```text
2 × 半径 = 2 × 0.27 = 0.54 m
```

强制 `BOTH` 只保证装甲板模型和整车模型都参与更新，
并没有冻结车心，所以白色点仍然会跳。

## 修改后的状态约束

### 1. 连续稳定观测后锁定车心

第三策略生效、目标处于 `TRACKING` 且存在当前装甲板观测时，
每帧根据当前观测反推一个车心候选：

```cpp
candidate_yc = armor_y + 0.27 * cos(phase);
candidate_xc = armor_x + 0.27 * sin(phase);
candidate_zc = armor_z;
```

参数：

```text
连续候选数量：5
候选最大偏差：0.12 m
锁定位置：5 个候选各轴中位数
```

取中位数可以降低单帧 PnP 噪声影响。只有 5 个候选都接近中位数时
才真正锁定；PnP 相位翻转造成约 0.54 m 的分裂候选不会通过检查。

### 2. 锁定车心位置

锁定后保存：

```text
fixed_vehicle_center = [yc, xc, zc]
```

每帧在 EKF 预测、PnP 更新之后都会重新强制：

```cpp
tracked_state(0) = fixed_vehicle_center.y;
tracked_state(2) = fixed_vehicle_center.x;
tracked_state(4) = fixed_vehicle_center.z;
```

白色车体中心就是这三个状态，因此锁定后白色点保持不动。

### 3. 车心速度固定为零

以下三个状态每帧固定为零：

```cpp
tracked_state(1) = 0.0;  // vy
tracked_state(3) = 0.0;  // vx
tracked_state(5) = 0.0;  // vz
```

Planner 第三策略也不会使用车心速度外推未来位置。

### 4. EKF 协方差只保留 yaw/yaw_rate

只把状态值恢复为固定车心还不够，因为原 EKF 协方差中仍可能存在
车心与 yaw 的交叉项，下一帧仍可能通过卡尔曼增益修改车心。

因此在 `IESEKF_Double_Armor` 中新增：

```cpp
void constrain_to_yaw_state(
    const Matrix_x1d &X_constrained);
```

该方法执行：

```text
保留状态 6：yaw
保留状态 7：yaw_rate
除 6/7 外，其余状态协方差对应的行、列全部清零
```

这样卡尔曼增益对车心、车心速度和半径等固定状态的修正量为零，
PnP 观测只能更新：

```text
yaw
yaw_rate
当前板号匹配
```

### 5. 固定装甲板几何

锁定状态下同时保持：

```text
radius r    = 0.27 m
radius diff = 0 m
height diff = 0 m
```

并且第三策略固定车心期间不执行前哨站特殊的 `0.33 m` 覆盖，
保证几何与本项目已确定的固定参数一致。

## 装甲板正向推算

Planner 第三策略原本已经按固定车心预测装甲板：

```cpp
center_x = tracked_state(2);
center_y = tracked_state(0);
center_z = tracked_state(4);

phase = yaw + yaw_rate * delay + armor_index * pi / 2;

armor_x = center_x - 0.27 * sin(phase);
armor_y = center_y - 0.27 * cos(phase);
armor_z = center_z;
```

本次修改后，括号中的车心现在是真正锁定的 Tracker 状态，不再
由每帧 PnP 来回修改。因此第三策略完整形成：

```text
固定车心 + 旋转 yaw/yaw_rate → 预测装甲板位置
```

## 锁定与解除条件

锁定条件：

```text
Planner 持续使用 ARMOR_WITH_VEHICLE_MODEL
并且 Tracker 处于 TRACKING
并且连续 5 个稳定车心候选通过 0.12 m 一致性检查
```

解除条件：

```text
Planner 退出第三策略
或目标进入 IDLE 后重新建立
或整车 EKF 被完整重置
```

解除后回到原有模型逻辑。重新进入第三策略时，必须重新取得
5 个稳定候选才会再次锁定。

## 改动文件

### `src/reference_auto_aim/src/mathutils/IESEKF_Double_Armor.hpp`

修改前：EKF 没有冻结指定状态协方差的方法。

修改后：增加 `constrain_to_yaw_state()`，把除 yaw/yaw_rate 外
所有状态协方差行、列清零。

### `src/reference_auto_aim/src/predict/Tracker.hpp`

增加：

```cpp
const size_t fixed_center_lock_sample_count = 5;
const double fixed_center_lock_max_residual = 0.12;

bool vehicle_center_fixed = false;
Eigen::Vector3d fixed_vehicle_center =
    Eigen::Vector3d::Zero();
std::vector<Eigen::Vector3d> fixed_center_candidates;
```

增加私有函数：

```cpp
bool try_lock_fixed_vehicle_center(...);
void enforce_fixed_vehicle_center();
```

### `src/reference_auto_aim/src/predict/Tracker.cpp`

修改前：

```text
每帧 PnP → EKF 联合修正车心、速度、yaw
```

修改后：

```text
每个第三策略帧：
1. EKF 预测
2. 固定车心和速度
3. yaw/yaw_rate 预测
4. PnP 更新 yaw/yaw_rate
5. 再投影回固定车心
```

同时增加：

```text
5 帧稳定候选采集
中位数车心锁定
最大候选偏差 0.12 m 检查
新目标/退出第三策略时清理锁定状态
```

### `src/reference_auto_aim/src/common/datatype.hpp`

`Target` 增加：

```cpp
bool vehicle_center_fixed;
```

用于把 Tracker 的锁定状态传给 Planner 调试窗口。

### `src/reference_auto_aim/src/planner/planner_submodule.cpp`

右上角模型行增加锁定提示：

```text
未锁定：BOTH
已锁定：BOTH | CENTER FIXED
```

没有增加新的调试窗口。

## 没有修改的内容

本次没有修改：

- 相机内参和畸变；
- PnP 内参、外参和坐标变换；
- 弹速 `13.5 m/s`；
- 空气阻力模型；
- `pitch_comp`、`yaw_comp`；
- 第三策略选板、命中时间、弹道和开火条件；
- 0.27 m 半径和高度差 0；
- 静态目标无模型策略。

## 编译验证

执行：

```bash
cd /home/amov/workspace/version_better/version2
source /opt/ros/jazzy/setup.bash
source /home/amov/workspace/ros2/install/setup.bash
MVS_PATH=/opt/MVS/lib/aarch64 colcon build --packages-select reference_auto_aim
```

结果：

```text
Summary: 1 package finished [2min 39s]
1 package had stderr output: reference_auto_aim
```

构建成功。`stderr` 是项目原有的 pipeline、成员初始化顺序和
OpenCV/日志相关 warning，没有编译错误。

构建产物：

```text
build/reference_auto_aim/reference-aim
  2,512,304 bytes

install/reference_auto_aim/lib/reference_auto_aim/reference-aim
  2,512,304 bytes
```

两个文件均非空。

## 现场验证

启动单预测窗口：

```bash
cd /home/amov/workspace/version_better
./version2/start_aim.sh debug:=true
```

观察右上角：

```text
TRACKING
BOTH | CENTER FIXED
ARMOR_WITH_VEHICLE_MODEL(3)
```

预期现象：

1. 旋转靶进入第三策略并稳定约 5 帧后出现 `CENTER FIXED`；
2. 白色车体中心锁定后不再随装甲板切换或旋转来回跳动；
3. 蓝色估计装甲板和红色预测装甲板继续围绕固定车心旋转；
4. 车心锁定前的 5 个候选采集阶段允许尚未锁定；
5. 若第三策略或目标跟踪重新建立，需要重新经过 5 帧锁定。

