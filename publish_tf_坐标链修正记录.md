# publish_tf 坐标链修正记录

- 记录日期：2026-12-04
- 改动对象：`version2/Armor_Detect-Track-main/src/transform/src/publish_tf.cpp`（本次**唯一**被修改的源文件）
- 新增文件：本文档
- 明确未改动：`bringup/config/calib.yaml`、`坐标系与跟踪问题总结.md`、`参数统一配置迁移记录.md`、`imu_angle_bridge.cpp`、`get_globalAngle.cpp`、`sendmsg`/`senddata`、消息定义，以及其它所有文件

---

## 0. 一句话结论

`publish_tf.cpp` 里有两个**确定的坐标错误**：Pitch 符号反了、轴间平移写死为 0。本次两个都修了；
双 Yaw 链按「预埋 + 默认关闭」实现，等小 Yaw 角度有数据源，改一个参数就能切到精确链。
新增的参数都能一键回滚，回滚方法见 §6.5，回滚原文见附录 A。

---

## 1. 对应《坐标系与跟踪问题总结》里的哪几条

| 总结里的问题 | 本文处理方式 |
| --- | --- |
| P0-1 双 Yaw TF 尚未实现 | 预埋双 Yaw 链（默认关闭）；单 Yaw 下把两段轴间平移补进 TF |
| P0-1 Yaw/Pitch 轴间平移被省略 | 新增 6 个平移参数，默认值取新车量测值，**立即生效** |
| §10.2 「pitch」和「elevation」语义混淆 | 新增 `pitch_is_elevation`，默认按「抬头为正的 elevation」修正 TF |
| P1-1 TF 时间戳不是采样时刻 | 只做 publish_tf 侧的 0 时间戳兜底；**时间戳源头在上游**，本文件管不了，见 §7 |
| P0-2 IMU 符号冲突 | 不在本文件职责内；启动日志里加了「多层符号叠加」告警，见 §7 |
| P1-2 目标丢失后发旧角 | 不在本文件职责内，见 §7 |

---

## 2. 改前的三个具体错误

### 2.1 轴间平移全是 0（位置系统偏差）

改动前：

```text
odom -> gimbal_yaw   平移 = (0, 0, 0)
gimbal_yaw -> gimbal_pitch 平移 = (0, 0, 0)
gimbal_pitch -> camera 平移 = (0.152, -0.075, 0.0033)
```

但新车真实几何是：

```text
大 Yaw 轴心 -> 小 Yaw 轴心 = (0.1129, 0.00317, 0)   m   [精确]
小 Yaw 轴心 -> pitch 轴心  = (0, dy, 0.179)         m   [dy 待量，z 估算]
```

也就是说相机的世界位置漏掉了约 |(0.113, 0.003, 0.179)| ≈ **0.21 m** 的刚性偏移，
而且这个偏移在 odom 里是**跟着 Yaw 一起转**的，不是固定偏置：
目标静止、只转云台时，odom 里的目标位置会画圆。

### 2.2 Pitch 符号反了（最硬的一个错误，与总结 §10.2 一致）

ROS TF 里 `setRPY(0, pitch, 0)` 是绕 +y 的右手旋转，正角度让 +x 朝 **-z** 转，即「低头为正」；
而 `msg.pitch` 是 IMU 的 elevation，「抬头为正」。旧代码直接 `setRPY(0, pitch, 0)`，
等于把「抬头 10°」写成了「低头 10°」，等效 **2 倍角误差**。

离线数值验证（elevation = +17.2°，即抬头）：

```text
旧代码：相机光轴在云台系 = (0.955, 0, -0.296)  -> 朝下，反了
正确：  相机光轴在云台系 = (0.955, 0, +0.296)  -> 朝上
```

后果：目标上下镜像、Pitch 反复跳、「云台躲着目标」的一部分表面现象，根子就在这里。

> ⚠ **这一条有前提**：它成立的前提是 `msg.pitch` 是「抬头为正的 elevation」。
> 这个前提目前**还没有现场验收记录**（总结 P0-2 明确说 IMU 符号没闭环）。
> 如果 `msg.pitch` 实际是「低头为正」，那旧代码本来是对的、本次默认值反而会把它翻反。
> 现场用 §6.4 的测试 D 判一下，不对就按 §6.5 把 `pitch_is_elevation` 设 `false`
> （一个参数，不用改代码）。判定表见 §7 第 4 条。

### 2.3 双 Yaw 没有进 TF（受数据源限制，不是代码懒）

已全工程检索确认：ROS 侧**没有任何**小 Yaw 角度话题（`small_yaw` / 小Yaw 只出现在文档和注释里），
`Globalangle.msg` 只有 `yaw` / `pitch`，`/gimbal/global_angle` 里的 `yaw` 是「大 Yaw + 小 Yaw」的合成角。
所以本次不可能凭空做出精确双 Yaw，只能：

1. 单 Yaw 下把「大 Yaw→小 Yaw」和「小 Yaw→pitch」两段平移**合并**进 TF，把 0.21 m 的固定系统偏差消掉；
2. 预埋双 Yaw 链，等下游能给出小 Yaw 角时，改一个参数 + 一个话题就切成精确链，不用再动这个文件。

---

## 3. 改后的坐标链

统一约定（与总结 §10 完全一致）：

```text
x 向前 / y 向左 / z 向上，右手系
Yaw：左转为正
Elevation：抬头为正
ROS TF 的 pitch_rpy = -elevation
相机光学系：x 右 / y 下 / z 前（不变）
```

### 3.1 单 Yaw 链（默认，`dual_yaw_enabled=false`）

```text
odom
  --(Rz(yaw),                 odom_to_yaw)-->  gimbal_yaw
  --(Ry(-elevation),   big_yaw_to_small + small_yaw_to_pitch)-->  gimbal_pitch
  --(安装偏差 * 轴映射,        camera_xyz)-->  camera_optical_frame
```

两根 Yaw 轴平行、轴心相距 11.3 cm，合并是**近似**；误差量级见 §5。

### 3.2 双 Yaw 链（预埋，`dual_yaw_enabled=true`）

```text
odom
  --(Rz(big_yaw),    odom_to_yaw)-->        gimbal_big_yaw
  --(Rz(small_yaw),  big_yaw_to_small)-->   gimbal_small_yaw
  --(Ry(-elevation), small_yaw_to_pitch)--> gimbal_pitch
  --(安装偏差 * 轴映射, camera_xyz)-->      camera_optical_frame

big_yaw = yaw_sign * msg.yaw - yaw_sign * small_yaw
        （合成角 = 大 Yaw + 小 Yaw，所以大 Yaw 用减法反推）
```

### 3.3 每条变换的公式

```text
odom -> 大Yaw:    translation = odom_to_yaw_xyz
                  rotation    = Rz(yaw_sign * msg.yaw)         （单 Yaw 模式下即合成角）
大Yaw -> 小Yaw:   translation = big_yaw_to_small_xyz
                  rotation    = Rz(yaw_sign * small_yaw)
小Yaw -> pitch:   translation = small_yaw_to_pitch_xyz
                  rotation    = Ry(-(pitch_sign * msg.pitch))  （pitch_is_elevation=true 时）
pitch -> camera:  translation = (camera_x, camera_y, camera_z)
                  rotation    = Rz(mount_yaw)*Ry(mount_pitch)*Rx(mount_roll) * Rz(-pi/2)*Ry(0)*Rx(-pi/2)
```

轴映射 `setRPY(-M_PI_2, 0, -M_PI_2)` 保持不变（总结 §10.4 已证明它 det=+1，是正确右手变换），
本次只验证、未改动：

```text
camera +x (右)   -> gimbal ( 0, -1,  0)
camera +y (下)   -> gimbal ( 0,  0, -1)
camera +z (前)   -> gimbal ( 1,  0,  0)
det = +1
```

---

## 4. 新增参数（全部可回滚）

因为本次约定**不动 `calib.yaml`**，新参数的默认值直接写在代码里；
以后把这些同名键补进 `calib.yaml` 的 `publish_tf:` 段，YAML 会覆盖代码默认值（附录 B 给了一份现成块，未应用）。

| 参数 | 默认值 | 单位 | 含义 | 回滚成旧行为 |
| --- | --- | --- | --- | --- |
| `pitch_is_elevation` | `true` | bool | `msg.pitch` 是「抬头为正的 elevation」，TF 里写 `Ry(-pitch)`；`false` = 旧行为 `Ry(+pitch)` | 设 `false` |
| `odom_to_yaw_x/y/z` | `0 / 0 / 0` | m | odom 原点 -> 大 Yaw 轴心（未量，0 表示重合） | 已是 0 |
| `big_yaw_to_small_x/y/z` | `0.1129 / 0.00317 / 0.0` | m | 大 Yaw 轴心 -> 小 Yaw 轴心（新车精确量测） | 设 0 |
| `small_yaw_to_pitch_x/y/z` | `0.0 / 0.0 / 0.179` | m | 小 Yaw 轴心 -> pitch 轴心（`y` 待量，`z` 估算 179 mm） | 设 0 |
| `dual_yaw_enabled` | `false` | bool | 打开后走 `odom->big_yaw->small_yaw->pitch` | 已是 `false` |
| `small_yaw_topic` | `/gimbal/small_yaw` | string | 小 Yaw 角度话题，`std_msgs/msg/Float64`，弧度、左转为正 | 保持 `false` 时不订阅 |
| `small_yaw_timeout` | `0.5` | s | 小 Yaw 数据超时后按 0 处理并告警 | — |
| `big_yaw_frame` | `gimbal_big_yaw` | string | 双 Yaw 链的中间 frame 名 | — |
| `small_yaw_frame` | `gimbal_small_yaw` | string | 双 Yaw 链的中间 frame 名 | — |

原有参数（`camera_x/y/z`、`camera_*_offset`、`yaw_sign`、`pitch_sign`、各 frame 名、`input_topic`）
**名字和语义都没变，默认值也没改**（`calib.yaml` 总会有值，改默认值只会造成"到底以哪个为准"的歧义）。

关于符号：
- `yaw_sign` / `pitch_sign` 保留原语义（电机方向），默认 +1；
- 符号只应在全链**唯一一层**修正，`publish_tf` 启动时会检查这两个值，不是 +1 就 WARN 提醒，
  避免和 `imu_angle_bridge`（-1/-1）、`senddata`（取反）叠成多套符号（总结 §10.6）。

---

## 5. 数值验证（离线复刻同一套 TF 公式，非真机）

用 NumPy 按代码里**同一套矩阵公式**复刻三条链，与「真实双 Yaw 几何」对比（相机外参取 0.152/-0.075/0.0033，
安装角偏差取 0，`t_bs = (0.1129, 0.00317, 0)`，`t_sp = (0, 0, 0.179)`）：

| 场景 | 旧代码（改前） | 新单 Yaw 近似 | 新双 Yaw 精确 |
| --- | --- | --- | --- |
| 大Yaw +30°, 小Yaw 0°, Elev +10° | 位置误差 **25.73 cm**，光轴误差 **20.00°** | 0.00 cm，0.00° | 0.00 cm，0.00° |
| 大Yaw +30°, 小Yaw +20°, Elev +10° | 25.74 cm，20.00° | **3.92 cm**，0.00° | 0.00 cm，0.00° |
| 大Yaw -45°, 小Yaw -20°, Elev -10° | 17.01 cm，20.00° | 3.92 cm，0.00° | 0.00 cm，0.00° |

读法：

- 旧代码的 **20.00° 光轴误差**就是 §2.2 的 Pitch 反号（elevation ±10° → 2×10°）；
  位置误差 17~26 cm 来自 §2.1 漏掉的轴间平移，且随 Yaw 角变化（这正是总结里
  「静止目标被算成在移动、EKF 得到假速度」的物理来源）。
- 新单 Yaw 近似：**光轴方向误差归零**；位置误差只剩「合并平移按合成角旋转」这一项，
  大小 ≈ |t_bs| × 小Yaw角 = 0.113 m × sin(小Yaw)，小 Yaw ±20° 时 **3.9 cm**，小 Yaw=0 时完全精确。
- 新双 Yaw 链：结构上与真值相同，误差 0（前提是小 Yaw 角真实可用）。

以上是**数学验证**，不是硬件验证；上车的判定标准见 §6。

---

## 6. 编译与现场验收

### 6.1 编译

```bash
cd ~/ws/version_new/version2
colcon build --symlink-install --packages-select transform
source install/setup.bash
```

本次改动只用了 `transform` 包已有依赖（`rclcpp`、`std_msgs`、`geometry_msgs`、`tf2*`、
`auto_aim_interfaces`），**没有改 `CMakeLists.txt`**。

### 6.2 启动后先核对这几行日志

`publish_tf` 启动时会一次性打印（值应是新车默认值）：

```text
---------- publish_tf 坐标链 ----------
轴系: x 前 / y 左 / z 上; Yaw 左转为正; 相机 x 右 / y 下 / z 前
odom -> 大 Yaw 轴心: t = (0.00000, 0.00000, 0.00000) m
大 Yaw -> 小 Yaw: t = (0.11290, 0.00317, 0.00000) m
小 Yaw -> pitch: t = (0.00000, 0.00000, 0.17900) m  [y 分量待量，0 = 未知]
pitch -> camera: t = (0.15200, -0.07500, 0.00330) m, rpy_offset = (0.0000, 0.0000, 0.0000) rad
Pitch 语义: msg.pitch 按 elevation(抬头为正) 处理 => TF 里 pitch_rpy = -1 * (pitch_sign * msg.pitch)
[WARN] 单 Yaw 近似：... 小 Yaw ±20° 时约 4 cm
```

如果 `pitch -> camera` 打印的和 `calib.yaml` 不一致，说明参数没喂进来（launch 里 `parameters=[calib_config]` 掉了）。

### 6.3 TF 自检（不动整车，先看数值）

```bash
# 1) 云台静止、yaw≈0、elev≈0 时，pitch 轴应该离 odom 原点 ~0.21 m，而不是 0
ros2 run tf2_ros tf2_echo odom gimbal_pitch
#    期望平移 ≈ (0.113, 0.003, 0.179)   <-- 改前是 (0, 0, 0)

# 2) 相机外参不变
ros2 run tf2_ros tf2_echo gimbal_pitch camera_optical_frame
#    期望平移 ≈ (0.152, -0.075, 0.0033)

# 3) 手动抬头，看 Pitch 方向
ros2 topic echo /gimbal/global_angle     # 看 pitch 数值与符号
ros2 run tf2_ros tf2_echo gimbal_yaw gimbal_pitch
#    抬头时 RPY 的 pitch 应为负（≈ -仰角）；如果是正的，说明上游符号和
#    pitch_is_elevation 的假设不一致，见 §6.5 参数回滚
```

### 6.4 真机验收（沿用总结 §8）

- **测试 B（只转云台）**：目标静止、手动慢转 Yaw/Pitch，`/tracker/target` 的 odom 位置应基本不变。
  若还画圆 → 剩下的误差就是 §5 的 3.9 cm/20° 项或上游符号，考虑开双 Yaw。
- **测试 D（目标上下移动）**：目标上移时云台应抬头、Pitch 指令增大，不得出现"目标向下、云台抬头"的镜像。
- 若测试 D 失败：先把 `pitch_is_elevation` 设 `false` 试一次（一秒排除 TF 语义），
  再查 `imu_angle_bridge` 的 `pitch_sign`（总结 P0-2）。

### 6.5 回滚

**参数级回滚（不改代码）：**

| 想回滚什么 | 做法 |
| --- | --- |
| Pitch 符号 | 在 `calib.yaml` 的 `publish_tf:` 段加 `pitch_is_elevation: false`（或启动时 `--ros-args -p pitch_is_elevation:=false`） |
| 轴间平移 | `big_yaw_to_small_x/y/z: 0.0`、`small_yaw_to_pitch_x/y/z: 0.0` |
| 双 Yaw | `dual_yaw_enabled: false`（本来就是默认） |

**文件级回滚：** 用附录 A 的原文整体覆盖回 `publish_tf.cpp` 即可。

注意：`ros2 param set` 改不了静态 TF 和已发布的数据链，必须重启节点/launch。

---

## 7. 本次没改、但需要别的文件才能解决的

1. **`calib.yaml` 还没有新参数的键** —— 现在生效值来自代码默认值。附录 B 是建议块，**未应用**；
   你把这段加到 `publish_tf:` 段下面，改值就不用再动代码。
2. **小 Yaw 角度数据源** —— 打开双 Yaw 链的前置条件。需要下位机上报或驱动侧算出，
   并以 `std_msgs/Float64`（弧度、左转为正、和 `msg.yaw` 同一个 `yaw_sign`）发到 `small_yaw_topic`。
   在没有数据源之前请保持 `dual_yaw_enabled: false`。
3. **P1-1 时间戳链** —— `imu_angle_bridge` / `get_globalAngle` 用 `this->now()` 覆盖采样时刻，
   这不是 `publish_tf` 能修的；本次只加了「上游给 0 时间戳时退回当前时间」的兜底。
4. **P0-2 IMU 符号** —— 要现场确认 `imu_angle_bridge` 的 `yaw_sign/pitch_sign=-1` 是否该保留，
   以及和 `senddata` 的取反是否重复。`publish_tf` 只加告警（`yaw_sign/pitch_sign` 不是 +1 时 WARN），不擅自改符号。

   `publish_tf` 的 `pitch_is_elevation` 该设哪个值，**完全取决于上游往 `msg.pitch` 里塞的是什么**：

   | `/euler_angles` 的 pitch 约定 | `imu_angle_bridge.pitch_sign` | `msg.pitch` 实际含义 | `publish_tf` 正确设置 |
   | --- | --- | --- | --- |
   | 抬头为正（REP-103 标准） | +1 | elevation（抬头为正） | `pitch_is_elevation: true`（本次默认） |
   | 抬头为正（REP-103 标准） | **-1（当前 calib.yaml 的值）** | 低头为正 = -elevation | **`false`** |
   | 低头为正（与标准反） | -1（当前值） | elevation（抬头为正） | `true`（本次默认） |
   | 低头为正（与标准反） | +1 | 低头为正 = -elevation | **`false`** |

   判定方法（3 分钟，不用改代码）：手动把云台抬头到 10°~20°，同时看：

   ```bash
   ros2 topic echo /gimbal/global_angle
   ```

   - 抬头时 `pitch` **增大（变正）** → `msg.pitch` 是 elevation → 保持 `pitch_is_elevation: true`
   - 抬头时 `pitch` **减小（变负）** → `msg.pitch` 是 RPY 的 pitch → 设 `pitch_is_elevation: false`

   再用总结 §8 测试 D 复核：目标上移时云台应抬头，且 `aim_pitch` 指令与云台反馈角**同号增大**。
5. **P1-2 目标丢失后的旧角** —— 在 `sendmsg`，不在本文件。
6. **Tracker 调参** —— 坐标链稳定之后再动（总结 §7 第六步）。

### 双 Yaw 模式打开后要注意的

`gimbal_yaw` 这个 frame 在双 Yaw 模式下**不再发布**（改发 `gimbal_big_yaw`/`gimbal_small_yaw`）。
现有下游节点用的是 `gimbal_pitch` 和 `odom`（`aim_command`、`fire_control`、`armor_tracker`），
所以切换不影响它们；但 rviz 配置或脚本里如果写死了 `gimbal_yaw` 需要同步改。

---

## 8. 变更记录

| 项 | 内容 |
| --- | --- |
| 修改文件 | `Armor_Detect-Track-main/src/transform/src/publish_tf.cpp` |
| 行数 | 174 行 → 446 行 |
| 修改前 SHA256 | `3AAAF1096C517179A6CCC02D0673E82298B308B632808792F55ECBD6A49D97D3` |
| 修改后 SHA256 | `1764014FD733804B7CB52021610F3560F1A486D40F9F28FBC36629141A6620B7` |
| 编码/换行 | UTF-8 无 BOM，LF（与原文件一致） |
| 新增文件 | 本文档 |
| 其它文件 | **未改动**（含 `calib.yaml`、你的问题总结文档） |

改动点位置（新文件行号）：

| 行 | 内容 |
| --- | --- |
| 11–(文件头) | 坐标约定与本次改动说明 |
| ~101 | `pitch_is_elevation` 参数（Pitch 语义） |
| ~105–119 | 6 个轴间平移参数（默认新车量测值） |
| ~124–136 | 双 Yaw 参数 + 小 Yaw 订阅 |
| ~239 | `logStartupSummary()`：启动即打印整条链，便于现场核对 |
| ~343 | `publishSingleYawChain()`：单 Yaw 近似链（合并两段平移） |
| ~366 | `publishDualYawChain()`：双 Yaw 精确链 |
| ~402 | `deal()`：elevation -> `pitch_rpy = -elevation`、0 时间戳兜底 |

验证手段与局限：

- 用 MinGW g++ `-std=c++17 -fsyntax-only -Wall -Wextra -Wpedantic` + 自建最小桩头文件做过
  **语法/类型检查，0 warning 0 error**；但这**不是** ROS 环境编译。
- TF 公式用 NumPy 离线复刻并对比了真值（§5）；这**不是**真机验证。
- 真正的编译与验收请在 Linux 上按 §6 执行。

---

## 附录 A：修改前的 `publish_tf.cpp` 原文（回滚用）

```cpp
#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/globalangle.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

using rclcpp::Node;

class publish_tf : public Node
{
    public:
    publish_tf() : Node("publish_tf")
    {
        RCLCPP_INFO(this->get_logger(), "云台 TF 发布节点已经创建!!!");

        input_topic_ = this->declare_parameter<std::string>(
            "input_topic", "/gimbal/global_angle");
        odom_frame_ = this->declare_parameter<std::string>(
            "odom_frame", "odom");
        yaw_frame_ = this->declare_parameter<std::string>(
            "yaw_frame", "gimbal_yaw");
        pitch_frame_ = this->declare_parameter<std::string>(
            "pitch_frame", "gimbal_pitch");
        camera_frame_ = this->declare_parameter<std::string>(
            "camera_frame", "camera_optical_frame");

        // 相机相对云台的安装位置，单位：米
        camera_x_ = this->declare_parameter<double>("camera_x", 0.07123);
        camera_y_ = this->declare_parameter<double>("camera_y", 0.0);
        camera_z_ = this->declare_parameter<double>("camera_z", 0.18188);

        // 相机相对"理想安装"的姿态偏差，单位：弧度。
        // 理想安装 = 光轴平行云台 x 轴、无滚转，即本文件下面的轴系映射本身就够用；
        // 相机实际装歪了再在这里补，0 表示完全不偏。绕云台 x(前)/y(左)/z(上)。
        camera_roll_offset_ = this->declare_parameter<double>("camera_roll_offset", 0.0);
        camera_pitch_offset_ = this->declare_parameter<double>("camera_pitch_offset", 0.0);
        camera_yaw_offset_ = this->declare_parameter<double>("camera_yaw_offset", 0.0);

        // 如果实际电机方向与定义相反，把对应参数设为 -1.0
        yaw_sign_ = this->declare_parameter<double>("yaw_sign", 1.0);
        pitch_sign_ = this->declare_parameter<double>("pitch_sign", 1.0);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        static_tf_broadcaster_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

        publishStaticCameraTransform();

        subscription_ = this->create_subscription<auto_aim_interfaces::msg::Globalangle>(
            input_topic_, 10,
            std::bind(&publish_tf::deal, this, std::placeholders::_1));
    }

    private:
    std::string input_topic_;
    std::string odom_frame_;
    std::string yaw_frame_;
    std::string pitch_frame_;
    std::string camera_frame_;
    double camera_x_;
    double camera_y_;
    double camera_z_;
    double camera_roll_offset_;
    double camera_pitch_offset_;
    double camera_yaw_offset_;
    double yaw_sign_;
    double pitch_sign_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::Subscription<auto_aim_interfaces::msg::Globalangle>::SharedPtr subscription_;

    void publishStaticCameraTransform()
    {
        geometry_msgs::msg::TransformStamped camera_tf;

        camera_tf.header.stamp = this->now();
        camera_tf.header.frame_id = pitch_frame_;
        camera_tf.child_frame_id = camera_frame_;

        // 相机光心相对云台 pitch 轴的安装位置
        camera_tf.transform.translation.x = camera_x_;
        camera_tf.transform.translation.y = camera_y_;
        camera_tf.transform.translation.z = camera_z_;

        // 相机光学系(x右,y下,z前) -> 云台系(x前,y左,z上) 的轴系映射
        tf2::Quaternion axis_mapping;
        axis_mapping.setRPY(-M_PI_2, 0.0, -M_PI_2);

        // 叠加实际安装偏差：左乘 = 先把相机按偏差绕云台轴摆到真实姿态
        tf2::Quaternion mount_offset;
        mount_offset.setRPY(camera_roll_offset_, camera_pitch_offset_, camera_yaw_offset_);

        tf2::Quaternion camera_rotation = mount_offset * axis_mapping;
        camera_rotation.normalize();
        camera_tf.transform.rotation = tf2::toMsg(camera_rotation);

        static_tf_broadcaster_->sendTransform(camera_tf);

        RCLCPP_INFO(
            this->get_logger(),
            "发布静态 TF: %s -> %s, xyz=(%.5f, %.5f, %.5f), rpy_offset=(%.4f, %.4f, %.4f)",
            pitch_frame_.c_str(), camera_frame_.c_str(),
            camera_x_, camera_y_, camera_z_,
            camera_roll_offset_, camera_pitch_offset_, camera_yaw_offset_);
    }

    void deal(const auto_aim_interfaces::msg::Globalangle::SharedPtr msg)
    {
        if (!msg->valid) {
            return;
        }

        if (!std::isfinite(msg->yaw) || !std::isfinite(msg->pitch)) {
            return;
        }

        const double yaw = yaw_sign_ * msg->yaw;
        const double pitch = pitch_sign_ * msg->pitch;

        // odom -> gimbal_yaw
        geometry_msgs::msg::TransformStamped yaw_tf;
        yaw_tf.header.stamp = msg->header.stamp;
        yaw_tf.header.frame_id = odom_frame_;
        yaw_tf.child_frame_id = yaw_frame_;
        yaw_tf.transform.translation.x = 0.0;
        yaw_tf.transform.translation.y = 0.0;
        yaw_tf.transform.translation.z = 0.0;

        tf2::Quaternion yaw_rotation;
        yaw_rotation.setRPY(0.0, 0.0, yaw);
        yaw_tf.transform.rotation = tf2::toMsg(yaw_rotation);

        // gimbal_yaw -> gimbal_pitch
        geometry_msgs::msg::TransformStamped pitch_tf;
        pitch_tf.header.stamp = msg->header.stamp;
        pitch_tf.header.frame_id = yaw_frame_;
        pitch_tf.child_frame_id = pitch_frame_;
        pitch_tf.transform.translation.x = 0.0;
        pitch_tf.transform.translation.y = 0.0;
        pitch_tf.transform.translation.z = 0.0;

        tf2::Quaternion pitch_rotation;
        pitch_rotation.setRPY(0.0, pitch, 0.0);
        pitch_tf.transform.rotation = tf2::toMsg(pitch_rotation);

        tf_broadcaster_->sendTransform(yaw_tf);
        tf_broadcaster_->sendTransform(pitch_tf);

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "发布动态 TF: yaw = %.6f rad, pitch = %.6f rad",
            yaw, pitch);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<publish_tf>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
```

---

## 附录 B：建议补进 `calib.yaml` 的 `publish_tf:` 段（**未应用**）

> 下面这段**我没有写进 `calib.yaml`**（本次约定不改那个文件）。
> 你确认后把那几行键值加进 `calib.yaml` 的 `publish_tf:` 段即可；值一样，只是把「代码默认值」变成「配置值」，
> 以后改标定不用动代码。`camera_*`、`yaw_sign`、`pitch_sign` 已经在 calib.yaml 里，不用重复。

```yaml
publish_tf:
  ros__parameters:
    # ... 原有内容保持不变 ...

    # ---- 2026-12-04 新增：Pitch 语义 ----
    # true  = msg.pitch 是「抬头为正的 elevation」（与 aim_command/fire_control 一致）
    #         TF 里写成 Ry(-elevation)
    # false = msg.pitch 是 ROS RPY 的 pitch（低头为正），旧行为
    pitch_is_elevation: true

    # ---- 2026-12-04 新增：轴间平移（m，x 前 / y 左 / z 上）----
    # odom 原点 -> 大 Yaw 轴心；未量，0 表示重合
    odom_to_yaw_x: 0.0
    odom_to_yaw_y: 0.0
    odom_to_yaw_z: 0.0

    # 大 Yaw 轴心 -> 小 Yaw 轴心（calib.yaml 注释里的新车精确量测）
    big_yaw_to_small_x: 0.1129
    big_yaw_to_small_y: 0.00317
    big_yaw_to_small_z: 0.0

    # 小 Yaw 轴心 -> pitch 轴心；y 待量，z 为估算 179 mm
    small_yaw_to_pitch_x: 0.0
    small_yaw_to_pitch_y: 0.0
    small_yaw_to_pitch_z: 0.179

    # ---- 2026-12-04 新增：双 Yaw（默认关闭，等小 Yaw 角度有数据源再开）----
    dual_yaw_enabled: false
    small_yaw_topic: /gimbal/small_yaw
    small_yaw_timeout: 0.5
    big_yaw_frame: gimbal_big_yaw
    small_yaw_frame: gimbal_small_yaw
```

---

## 附录 C：改动前后对照（关键代码）

改动前：

```cpp
// 轴间平移全 0
yaw_tf.transform.translation.x = 0.0;
// ... y/z 同样是 0

// Pitch 直接当 RPY 用
pitch_rotation.setRPY(0.0, pitch, 0.0);
```

改动后：

```cpp
// 1) 单 Yaw 模式：两段轴间平移合并进 yaw -> pitch
auto pitch_tf = makeTransform(
    stamp, yaw_frame_, pitch_frame_,
    big_yaw_to_small_x_ + small_yaw_to_pitch_x_,
    big_yaw_to_small_y_ + small_yaw_to_pitch_y_,
    big_yaw_to_small_z_ + small_yaw_to_pitch_z_,
    makeRotation(0.0, pitch_rpy, 0.0));

// 2) msg.pitch 按 elevation 解释 -> TF 里取负
const double elevation = pitch_sign_ * msg->pitch;
const double pitch_rpy = pitch_is_elevation_ ? -elevation : elevation;

// 3) 启用了双 Yaw 时走精确链
const double small_yaw = yaw_sign_ * small_yaw_;   // 来自 small_yaw_topic，超时则按 0
const double big_yaw   = composite_yaw - small_yaw;
```
