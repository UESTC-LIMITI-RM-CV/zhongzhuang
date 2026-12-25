# 2026-12-09 单 Yaw 云台机械外参记录

## 结构与坐标定义

机械链：

```text
固定底座 -> Yaw 轴 -> Pitch 轴 -> 相机和枪管所在的同一 Pitch 刚体
```

统一坐标方向：

```text
x：枪管指向为前，向前为正
y：面朝枪管前方，向左为正
z：向上为正
原点 M：枪口中心
单位：m
```

相机光学系仍为 ROS/OpenCV 约定：

```text
相机 x：图像向右
相机 y：图像向下
相机 z：光轴向前
```

本次外参由现场机械测量得到。相机安装角按完全对齐处理，尚待远目标多姿态复核。

## 现场输入值

| 测量项 | x 前后 | y 左右 | z 上下 |
| --- | ---: | ---: | ---: |
| 相机光心相对枪口 | -0.14538 m | 0.0 m | +0.09650 m |
| Pitch 轴心相对枪口 | -0.25083 m | 0.0 m | 0.0 m |
| Yaw 轴心相对 Pitch 轴心 | 0.0 m | 0.0 m | -0.15004 m |

安装旋转偏差：

```text
camera_roll_offset  = 0.0
camera_pitch_offset = 0.0
camera_yaw_offset   = 0.0
```

## 实际写入值

当前主链路 `bringup -> shtech_tracker` 使用相机到枪口外参：

```text
T_c2i = [-0.14538, 0.0, +0.09650] m
```

定义：

```text
p_G = R_c2i * p_C + T_c2i
```

`R_c2i` 保持相机光轴平行枪管、无滚转的理想安装映射。

旧 `bringup_legacy` 链路需要以下换算值：

| 变换 | x | y | z |
| --- | ---: | ---: | ---: |
| Pitch 轴心 -> 枪口 | +0.25083 m | 0.0 m | 0.0 m |
| Pitch 轴心 -> 相机 | +0.10545 m | 0.0 m | +0.09650 m |
| Yaw 轴心 -> Pitch 轴心 | 0.0 m | 0.0 m | +0.15004 m |

注意：现场测量给出的是“Yaw 轴心相对 Pitch 轴心”，即 Yaw 比 Pitch 低
0.15004 m。`publish_tf` 字段表示 Parent(Yaw) -> Child(Pitch)，所以写入值取反为
`+0.15004 m`。

## 已更新文件

| 文件 | 内容 |
| --- | --- |
| `src/shtech_core/config/camera.yml` | 当前主链路相机到枪口 `T_c2i` |
| `src/bringup/config/calib.yaml` | 旧链路相机、轴间平移和枪口偏移 |
| `install/bringup/share/bringup/config/calib.yaml` | 当前安装副本同步 |

## 尚未完成的验证

- 用静止目标固定不动，手动分别缓慢旋转 Yaw 和 Pitch，观察目标世界坐标是否保持稳定。
- 用远目标检查相机光轴是否存在实际的小角度 pitch/yaw/roll 偏差。
- 用实弹或测距结果验证枪口初速和弹道延迟。
