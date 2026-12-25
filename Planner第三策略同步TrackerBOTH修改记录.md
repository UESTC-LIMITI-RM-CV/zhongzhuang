# Planner 第三策略同步 Tracker 使用 BOTH

修改日期：2026-12-24

## 修改目标

当 Planner 选择第三策略
`ARMOR_WITH_VEHICLE_MODEL` 时，Tracker 内部模型稳定使用 `BOTH`，
不再因为目标短暂丢失、重新捕获或 yaw 速度重新建立而显示
`ARMOR_MODEL ↔ BOTH` 的反复跳变。

`BOTH` 不只是界面文字：

- 装甲板位置滤波器继续更新；
- 整车状态 EKF 同时更新；
- 两者使用同一份当前装甲板观测。

## 原有逻辑

修改前，Tracker 的模型完全按 yaw 速度阈值和保持时间选择：

```cpp
if (target.updating_model_type == UpdatingModelType::ARMOR_MODEL) {
    if (yaw_speed > armor_model_threshold) {
        desired = UpdatingModelType::BOTH;
    }
}
```

主要参数为：

```text
ARMOR_MODEL -> BOTH: yaw_speed > 0.70 rad/s
BOTH -> ARMOR_MODEL: yaw_speed < 0.55 rad/s
当前模型最短保持时间：0.5 s
候选模型确认时间：0.15 s
```

`Tracker::reset_target()` 会把新目标固定重置为
`ARMOR_MODEL`，并把 yaw 速度重新初始化。目标进入 `IDLE` 后再次识别时，
就会重复以下过程：

```text
重新建轨
→ ARMOR_MODEL
→ yaw 速度重新积累
→ BOTH
→ 再次短暂丢失并重建
→ 又回到 ARMOR_MODEL
```

Planner 第三策略本身按目标和运动状态选择，并不直接控制
Tracker 的模型枚举。因此原来会出现：

```text
Planner: ARMOR_WITH_VEHICLE_MODEL
Tracker: ARMOR_MODEL / BOTH 反复切换
```

## 修改后逻辑

新增一份 Planner 与预测子模块共享的原子状态：

```cpp
std::shared_ptr<std::atomic<bool>> planner_vehicle_strategy_state
```

Planner 每帧在生成 `Plan` 后写入当前是否采用第三策略：

```cpp
planner_vehicle_strategy_state_->store(
    plan.aimed_target_type == AimedTargetType::ARMOR_WITH_VEHICLE_MODEL,
    std::memory_order_release);
```

预测子模块在下一帧开始、调用 Tracker 更新之前读取该状态：

```cpp
const bool force_both_model =
    planner_vehicle_strategy_state_ &&
    planner_vehicle_strategy_state_->load(std::memory_order_acquire);
for (auto &tracker : trackers) {
    tracker.set_force_both_model(force_both_model);
}
```

Tracker 在模型选择入口优先检查强制状态：

```cpp
if (force_both_model) {
    target.updating_model_type = UpdatingModelType::BOTH;
    pending_model_type = UpdatingModelType::BOTH;
    model_mode_hold_time = 0.0;
    pending_model_time = 0.0;
    return;
}
```

因此只要 Planner 持续采用第三策略，Tracker 就持续使用 `BOTH`。
Planner 退出第三策略后，强制状态自动解除，Tracker 恢复原有速度滞回逻辑。

## 生效时序

当前流水线执行顺序固定为：

```text
Predictor/Tracker 更新当前帧
→ Planner 计算当前帧策略
```

因此 Planner 第一次进入第三策略的当前帧，Tracker 已经完成该帧更新；
共享状态从下一帧开始生效。转换过程最多有 1 帧流水线延迟，
之后保持严格对应：

```text
Planner = ARMOR_WITH_VEHICLE_MODEL
Tracker = BOTH
```

这个延迟来自两个模块的先后顺序；没有通过直接修改显示值伪装同步。

## 改动文件与前后对比

### 1. `src/reference_auto_aim/src/predict/Tracker.hpp`

修改前：没有外部强制模型接口。

修改后增加：

```cpp
void set_force_both_model(bool force);

bool force_both_model = false;
```

### 2. `src/reference_auto_aim/src/predict/Tracker.cpp`

修改前：`tracker_model_select()` 只按 yaw 速度与阈值选择模型。

修改后增加接口：

```cpp
void Tracker::set_force_both_model(bool force)
{
    force_both_model = force;
}
```

并在 `tracker_model_select()` 最前面增加强制 `BOTH` 分支。
该分支位于装甲板滤波器和整车 EKF 更新之前，所以当前函数后续两套
更新条件都能看到 `BOTH`。

### 3. `src/reference_auto_aim/src/predict/MultiPolicyPredictor_submodule.hpp/.cpp`

修改前：构造函数只接收预测配置。

修改后：接收共享原子状态，并在每帧遍历三个 Tracker，将 Planner
上一帧的第三策略状态传入。

### 4. `src/reference_auto_aim/src/planner/planner_submodule.hpp/.cpp`

修改前：Planner 只把选择结果保存在自己的 `Plan` 中。

修改后：Planner 获得同一份共享状态，在每帧得到 `Plan` 后，
根据 `plan.aimed_target_type` 写入 `true/false`。

### 5. `src/reference_auto_aim/src/main.cpp`

修改前：

```cpp
predict_submodule_registered =
    pipeline_stage2->register_submodule_with_params<
        predict::MultiPolicyPredictorSubModule>(predictor_config);

planner_submodule_registered =
    pipeline_stage2->register_submodule_with_params<
        plan::PlannerSubModule>(
        planner_config,
        *planner_to_serial_bridge,
        parser.get_string("planner_para"));
```

修改后：在注册两个子模块前创建一份共享状态，并分别传给
Predictor 和 Planner，保证两者操作的是同一份状态。

## 没有修改的内容

本次没有修改：

- `pitch_comp`、`yaw_comp`；
- 弹速和空气阻力模型参数；
- 固定半径 `0.27 m`；
- 固定高度差 `0`；
- Planner 静止/运动判定阈值；
- 选板策略、开火相位和开火冷却；
- 相机内参、曝光和坐标变换。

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
Summary: 1 package finished [1min 17s]
```

构建成功，只有项目原有的编译 warning。

构建产物：

```text
build/reference_auto_aim/reference-aim      2,511,520 bytes
install/reference_auto_aim/lib/reference_auto_aim/reference-aim
                                            2,511,520 bytes
```

不是 0 字节文件。

## 现场验证方法

使用单窗口调试模式启动：

```bash
cd /home/amov/workspace/version_better
./version2/start_aim.sh debug:=true
```

观察预测窗口右上角：

```text
第二行：Tracker 内部模型
第三行：Planner 预测策略
```

让旋转靶以约 `2.5 rad/s` 旋转后，稳定阶段应显示：

```text
BOTH
ARMOR_WITH_VEHICLE_MODEL(3)
```

不再出现：

```text
ARMOR_WITH_VEHICLE_MODEL(3)
伴随 ARMOR_MODEL ↔ BOTH 反复切换
```

