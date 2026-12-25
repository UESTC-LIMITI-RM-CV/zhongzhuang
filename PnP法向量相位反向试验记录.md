# PnP 外法向量相位反向试验记录

> 2026-12-24 回退：实车测试出现预测点乱跳，全局相位反向不能解决
> 逐帧双解切换问题。`kPnpOutwardNormalSign` 已恢复为 `+1.0`。

日期：2026-12-24

## 试验目的

旋转靶开始旋转后，预测装甲板和估计车辆中心都向左侧偏移；静止或正对时
基本重合。先通过最小改动验证 PnP 相位是否整体反了 180°。

## 本次唯一改动

文件：
`src/reference_auto_aim/src/mathutils/CoordTransformer.cpp`

新增试验常量：

```cpp
constexpr double kPnpOutwardNormalSign = -1.0;
```

修改前：

```cpp
const double phase =
    std::atan2(-outward_normal.x(), -outward_normal.y());
measurement << pw[1], pw[0], pw[2],
    mathutils::limit_rad(phase);
```

修改后：

```cpp
const Pos3D phase_normal =
    kPnpOutwardNormalSign * outward_normal;
const double phase =
    std::atan2(-phase_normal.x(), -phase_normal.y());
measurement << pw[1], pw[0], pw[2],
    mathutils::limit_rad(phase);
```

## 影响范围

改变了：

- PnP 测量值 `measurement(3)` 的装甲板相位；
- 由此喂给 Tracker 的装甲板相位符号。

没有改变：

- PnP `tvec`、三维位置；
- PnP 四元数；
- 相机坐标系转换；
- Tracker 整车模型公式；
- Planner 选板、轨迹和开火条件；
- 弹速、空气阻力、yaw/pitch 补偿。

## 预期现象

如果原先的问题确实是 PnP 外法向量整体反了 180°，试验后：

- 旋转时车辆中心应回到目标真实位置；
- 红色预测点应不再固定偏左；
- 左右旋转方向应保持一致。

## 判定风险

这是全局相位反向，不是完整的时间连续 PnP 双解选择。

如果改动后：

- 静止、正对目标的车辆中心反而明显偏移；
- 旋转和静止不能同时正确；

说明 PnP 并不是整体反号，而是 `SOLVEPNP_IPPE` 在旋转时发生了双解
切换。此时必须恢复 `kPnpOutwardNormalSign = +1.0`，再改成为每一帧
选择与上一帧连续的 IPPE 解。

## 回退

将：

```cpp
constexpr double kPnpOutwardNormalSign = -1.0;
```

恢复为：

```cpp
constexpr double kPnpOutwardNormalSign = 1.0;
```

然后重新编译 `reference_auto_aim` 并重启自瞄。
