"""离线数值对比：现有 11 维整车 EKF / 单板模式 / 新的装甲板模型 + 双模型。

不需要 ROS、不需要相机、不需要 Eigen，只用 numpy。

对比的原则是「下游真正拿到什么」：
  真实链路是  tracker -> choose_Armor(锁定 armor_index) -> aim_command，
  aim_command 用 Target 的 center/velocity/yaw/v_yaw/radius + 锁定的板号
  重新算瞄准点。所以：
    * 整车模型：瞄准点 = h_armor_xyz(state, 锁定板号)，真值取那块板的真实位置；
    * 装甲板模型：瞄准点 = 当前观测到的那块板，真值取当帧可见板的真实位置。
  这样两边比的都是「云台真正被指到哪」，而不是内部 PnP 差异。

指标：
  yaw_err / pitch_err : 瞄准方向（从世界原点看目标）的 RMS 误差，单位 mrad
  jerk               : 瞄准方向的二阶差分 RMS，代表云台指令抖动，单位 mrad

用法：
    python tracker_model_sim.py

想试参数就改下面用例里的常量，或者改 ArmorModel / VehicleEKF 的噪声。
"""

import math

import numpy as np

DEG = math.pi / 180.0
G2R = DEG


def limit_rad(a):
    return math.atan2(math.sin(a), math.cos(a))


def xyz2ypd(xyz):
    x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
    d = math.sqrt(x * x + y * y + z * z)
    if d < 1e-6:
        return np.zeros(3)
    return np.array([math.atan2(y, x), math.asin(max(-1.0, min(1.0, z / d))), d])


def num_jacobian(f, x, eps=1e-6):
    x = np.asarray(x, dtype=float)
    f0 = np.asarray(f(x), dtype=float)
    J = np.zeros((f0.size, x.size))
    for i in range(x.size):
        xp = x.copy()
        xp[i] += eps
        J[:, i] = (np.asarray(f(xp), dtype=float) - f0) / eps
    return J


# ---------------------------------------------------------------- 目标几何
class TargetGeometry:
    def __init__(self, armors_num=4, radius=0.25, second_radius=None, dz=0.0):
        self.armors_num = armors_num
        self.radius = radius
        self.radius2 = radius if second_radius is None else second_radius
        self.dz = dz

    def armor_xyza(self, center, yaw, plate_id):
        n = self.armors_num
        angle = limit_rad(yaw + plate_id * 2.0 * math.pi / n)
        use_lh = (n == 4) and (plate_id in (1, 3))
        r = self.radius2 if use_lh else self.radius
        z = center[2] + (self.dz if use_lh else 0.0)
        return np.array([
            center[0] - r * math.cos(angle),
            center[1] - r * math.sin(angle),
            z,
        ]), angle


# ---------------------------------------------------------------- 旧：11 维整车 EKF
class VehicleEKF:
    """对应工程里的 armor_tracker/src/target.cpp（11 维，ypd + yaw 观测）。"""

    # 物理量测噪声（可现场改这 4 个数试参）
    azi_std_deg = 3.6
    ele_std_deg = 3.6
    dist_std_ratio = 0.20
    yaw_std_deg = 20.0

    def __init__(self, geometry, init_armor_xyz, init_armor_yaw, use_physical_r=False):
        self.g = geometry
        n = geometry.armors_num
        self.single = (n == 1)
        r = 0.20
        cx = init_armor_xyz[0] if self.single else init_armor_xyz[0] + r * math.cos(init_armor_yaw)
        cy = init_armor_xyz[1] if self.single else init_armor_xyz[1] + r * math.sin(init_armor_yaw)
        self.x = np.array([cx, 0.0, cy, 0.0, init_armor_xyz[2], 0.0,
                           init_armor_yaw, 0.0, r, 0.0, 0.0])
        self.P = np.diag([0.08 ** 2, 1.0, 0.08 ** 2, 1.0, 0.08 ** 2, 1.0,
                          0.25 ** 2, 9.0, 0.15 ** 2, 0.10 ** 2, 0.10 ** 2])
        self.last_id = 0
        self.use_physical_r = use_physical_r

    def h_armor_xyz(self, x, plate_id):
        if self.single:
            return np.array([x[0], x[2], x[4]])
        n = self.g.armors_num
        angle = limit_rad(x[6] + plate_id * 2.0 * math.pi / n)
        use_lh = (n == 4) and (plate_id in (1, 3))
        r = (x[8] + x[9]) if use_lh else x[8]
        z = (x[4] + x[10]) if use_lh else x[4]
        return np.array([
            x[0] - r * math.cos(angle),
            x[2] - r * math.sin(angle),
            z,
        ])

    def predict(self, dt):
        F = np.eye(11)
        F[0, 1] = dt
        F[2, 3] = dt
        F[4, 5] = dt
        F[6, 7] = dt
        v1, v2 = 100.0, 64.0
        a, b, c = dt ** 4 / 4.0, dt ** 3 / 2.0, dt ** 2
        Q = np.zeros((11, 11))
        for i in (0, 2, 4):
            Q[i, i] = a * v1
            Q[i, i + 1] = b * v1
            Q[i + 1, i] = b * v1
            Q[i + 1, i + 1] = c * v1
        Q[6, 6] = a * v2
        Q[6, 7] = b * v2
        Q[7, 6] = b * v2
        Q[7, 7] = c * v2
        Q[8, 8] = Q[9, 9] = Q[10, 10] = 1e-6
        self.x = F @ self.x
        self.x[6] = limit_rad(self.x[6])
        self.P = F @ self.P @ F.T + Q

    def measurement_noise(self, meas_xyz, meas_yaw):
        if self.use_physical_r:
            p = meas_xyz
            d_xy = max(math.hypot(p[0], p[1]), 0.1)
            d3 = max(np.linalg.norm(p), 0.1)
            u_r = np.array([p[0], p[1]]) / d_xy
            u_t = np.array([-p[1], p[0]]) / d_xy
            s_tan = d3 * self.azi_std_deg * G2R
            s_ver = d3 * self.ele_std_deg * G2R
            s_rad = d3 * self.dist_std_ratio
            Rxyz2 = s_rad ** 2 * np.outer(u_r, u_r) + s_tan ** 2 * np.outer(u_t, u_t)
            Rxyz3 = np.zeros((3, 3))
            Rxyz3[:2, :2] = Rxyz2
            Rxyz3[2, 2] = s_ver ** 2
            J = num_jacobian(lambda q: xyz2ypd(q), p)
            R = np.zeros((4, 4))
            R[:3, :3] = J @ Rxyz3 @ J.T
            R[3, 3] = (self.yaw_std_deg * G2R) ** 2
        else:
            delta = limit_rad(meas_yaw - math.atan2(meas_xyz[1], meas_xyz[0]))
            d = float(np.linalg.norm(meas_xyz))
            R = np.diag([0.4, 0.4,
                         math.log(abs(delta) + 1.0) + 1.0,
                         math.log(abs(d) + 1.0) / 200.0 + 0.09])
        return R

    def update(self, meas_xyz, meas_yaw):
        ypd = xyz2ypd(meas_xyz)
        n = self.g.armors_num
        plates = []
        for i in range(n):
            xyz = self.h_armor_xyz(self.x, i)
            angle = limit_rad(self.x[6] + i * 2.0 * math.pi / n) if n > 1 else limit_rad(self.x[6])
            plates.append((i, xyz, angle))
        plates.sort(key=lambda t: float(np.linalg.norm(t[1])))

        best_id, best_err = plates[0][0], 1e10
        for i, xyz, angle in plates[:3]:
            ypd_pred = xyz2ypd(xyz)
            err = abs(limit_rad(meas_yaw - angle)) + abs(limit_rad(ypd[0] - ypd_pred[0]))
            if err < best_err:
                best_err, best_id = err, i
        self.last_id = best_id

        def h(x):
            p = xyz2ypd(self.h_armor_xyz(x, best_id))
            angle = limit_rad(x[6] + best_id * 2.0 * math.pi / n) if n > 1 else limit_rad(x[6])
            return np.array([p[0], p[1], p[2], angle])

        z = np.array([ypd[0], ypd[1], ypd[2], meas_yaw])
        H = num_jacobian(h, self.x)
        R = self.measurement_noise(meas_xyz, meas_yaw)
        nu = z - h(self.x)
        nu[0] = limit_rad(nu[0])
        nu[1] = limit_rad(nu[1])
        nu[3] = limit_rad(nu[3])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ nu
        self.x[6] = limit_rad(self.x[6])
        self.P = (np.eye(11) - K @ H) @ self.P
        self._clamp()

    def _clamp(self):
        if not np.all(np.isfinite(self.x)):
            return
        v = np.array([self.x[1], self.x[3]])
        sp = np.linalg.norm(v)
        if sp > 8.0:
            v *= 8.0 / sp
            self.x[1], self.x[3] = v
        self.x[5] = np.clip(self.x[5], -8.0, 8.0)
        self.x[7] = np.clip(self.x[7], -37.7, 37.7)
        self.x[8] = np.clip(self.x[8], 0.12, 0.40)
        self.x[9] = np.clip(self.x[9], -0.2, 0.2)
        self.x[10] = np.clip(self.x[10], -0.2, 0.2)

    def output(self, plate_id=None):
        pid = self.last_id if plate_id is None else plate_id
        return self.h_armor_xyz(self.x, pid)


# ---------------------------------------------------------------- 新：装甲板模型
class CvKalman1D:
    def __init__(self, position, velocity, pos_var, q, r):
        self.x = np.array([position, velocity], dtype=float)
        self.P = np.diag([max(pos_var, 1e-9), 0.25])
        self.q = q
        self.r = r

    def predict(self, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = np.array([[dt ** 4 / 4 * self.q, dt ** 3 / 2 * self.q],
                      [dt ** 3 / 2 * self.q, dt ** 2 * self.q]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def correct(self, z, angle=False):
        nu = limit_rad(z - self.x[0]) if angle else (z - self.x[0])
        S = self.P[0, 0] + self.r
        K = self.P[:, 0] / S
        self.x = self.x + K * nu
        H = np.array([[1.0, 0.0]])
        self.P = (np.eye(2) - np.outer(K, H)) @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        if angle:
            self.x[0] = limit_rad(self.x[0])


class ArmorModel:
    def __init__(self, armor_xyz, armor_yaw):
        self.q_pos, self.q_yaw = 5.0, 1.5
        self.r_pos, self.r_yaw = 3e-4, 3e-3
        self.jump_th = 0.25
        self.reset(armor_xyz, armor_yaw)

    def reset(self, armor_xyz, armor_yaw):
        self.k = [CvKalman1D(armor_xyz[i], 0.0, self.r_pos, self.q_pos, self.r_pos)
                  for i in range(3)]
        self.kyaw = CvKalman1D(limit_rad(armor_yaw), 0.0, self.r_yaw, self.q_yaw, self.r_yaw)

    def predict(self, dt):
        for k in self.k:
            k.predict(dt)
        self.kyaw.predict(dt)

    def position(self):
        return np.array([k.x[0] for k in self.k])

    def velocity(self):
        return np.array([k.x[1] for k in self.k])

    def yaw(self):
        return float(self.kyaw.x[0])

    def update(self, armor_xyz, armor_yaw):
        pos_residual = np.linalg.norm(armor_xyz - self.position())
        jumped = False
        if pos_residual > self.jump_th:
            # 加 yaw 条件：换板必然差一整块板的角度，纯 PnP 位置误差不会
            jumped = abs(limit_rad(armor_yaw - self.kyaw.x[0])) > 0.6
        if jumped:
            for i, k in enumerate(self.k):
                k.x[0] = armor_xyz[i]
                k.P[0, :] = 0.0
                k.P[:, 0] = 0.0
                k.P[0, 0] = self.r_pos
                k.P[1, 1] = 0.25
            self.kyaw.x[:] = [limit_rad(armor_yaw), 0.0]
            self.kyaw.P = np.diag([self.r_yaw, 0.25])
        else:
            for i, k in enumerate(self.k):
                k.correct(armor_xyz[i])
            self.kyaw.correct(armor_yaw, angle=True)
        for k in self.k:
            k.x[1] = np.clip(k.x[1], -8.0, 8.0)
        self.kyaw.x[1] = np.clip(self.kyaw.x[1], -37.7, 37.7)
        return jumped


# ---------------------------------------------------------------- 场景生成
def simulate(kind, duration=6.0, fps=26.0, seed=1):
    rng = np.random.default_rng(seed)
    dt = 1.0 / fps
    geometry = TargetGeometry(armors_num=4, radius=0.25)
    frames = []
    for step in range(int(duration * fps)):
        t = step * dt
        if kind == "static":
            center = np.array([5.0, 0.3, 1.0])
            vel = np.zeros(3)
            yaw = 0.3
            w = 0.0
        elif kind == "translate":
            center = np.array([5.0, -2.0 + 2.0 * t, 1.0])
            vel = np.array([0.0, 2.0, 0.0])
            yaw = 0.0
            w = 0.0
        elif kind == "slowspin":
            center = np.array([4.0, 0.2, 1.0])
            vel = np.zeros(3)
            yaw = 1.2 * t
            w = 1.2
        elif kind == "spin":
            center = np.array([4.0, 0.2, 1.0])
            vel = np.zeros(3)
            yaw = 3.5 * t
            w = 3.5
        else:
            raise ValueError(kind)

        plates = [geometry.armor_xyza(center, yaw, i) for i in range(geometry.armors_num)]
        best = None
        for i, (xyz, angle) in enumerate(plates):
            outward = np.array([math.cos(angle), math.sin(angle), 0.0])
            to_cam = -xyz / np.linalg.norm(xyz)
            c = float(outward.dot(to_cam))
            if best is None or c > best[0]:
                best = (c, i, xyz, angle)
        _, plate_id, true_xyz, true_angle = best

        radial = np.linalg.norm(true_xyz)
        u = true_xyz / radial
        t_axis = np.cross(u, np.array([0.0, 0.0, 1.0]))
        if np.linalg.norm(t_axis) < 1e-6:
            t_axis = np.array([1.0, 0.0, 0.0])
        t_axis /= np.linalg.norm(t_axis)
        z_axis = np.cross(t_axis, u)
        noise = (rng.normal(0.0, 0.02 * radial) * u +
                 rng.normal(0.0, 0.010) * t_axis +
                 rng.normal(0.0, 0.02) * z_axis)
        meas_xyz = true_xyz + noise
        meas_yaw = limit_rad(true_angle + rng.normal(0.0, 3.0 * G2R))

        frames.append({
            "t": t, "dt": dt, "meas_xyz": meas_xyz, "meas_yaw": meas_yaw,
            "true_xyz": true_xyz, "true_angle": true_angle, "plate_id": plate_id,
            "center": center, "yaw": yaw, "vel": vel, "w": w,
        })
    return geometry, frames


# ---------------------------------------------------------------- 指标
def bearing(xyz):
    d = np.linalg.norm(xyz)
    return math.atan2(xyz[1], xyz[0]), math.asin(np.clip(xyz[2] / d, -1.0, 1.0))


def evaluate(track_fn, fps=80.0):
    for kind in ("static", "translate", "slowspin", "spin"):
        geometry, frames = simulate(kind, seed=7, fps=fps)
        pairs = track_fn(geometry, frames)
        yaw_err, pitch_err, jitter = [], [], []
        prev_b, prev_db = None, None
        for pred, truth in pairs:
            if pred is None or truth is None:
                continue
            tb = bearing(truth)
            pb = bearing(pred)
            yaw_err.append(limit_rad(pb[0] - tb[0]))
            pitch_err.append(pb[1] - tb[1])
            if prev_b is not None:
                db = (limit_rad(pb[0] - prev_b[0]), pb[1] - prev_b[1])
                if prev_db is not None:
                    jitter.append(math.hypot(db[0] - prev_db[0], db[1] - prev_db[1]))
                prev_db = db
            prev_b = pb
        jitter_rms = np.sqrt(np.mean(np.square(jitter))) if jitter else 0.0
        print(
            f"    {kind:10s} yaw_err={np.sqrt(np.mean(np.square(yaw_err)))*1e3:7.2f} mrad  "
            f"pitch_err={np.sqrt(np.mean(np.square(pitch_err)))*1e3:6.2f} mrad  "
            f"jerk={jitter_rms*1e3:6.2f} mrad"
        )


def run_old(geometry, frames, physical_r=False, single=False, locked_plate_offset=0):
    """现有实现：纯 11 维整车 EKF。single=True 即 tracker_armors_num:=1。

    locked_plate_offset：choose_Armor 锁定的板号（相对 EKF 内部 0 号板）。
    真实链路里 lock_selected_armor=true，下游一直按锁定板号算瞄准点。
    """
    geom = TargetGeometry(armors_num=1 if single else 4, radius=geometry.radius)
    f0 = frames[0]
    ekf = VehicleEKF(geom, f0["meas_xyz"], f0["meas_yaw"], use_physical_r=physical_r)
    ekf.last_id = 0
    pairs = []
    for f in frames:
        ekf.predict(f["dt"])
        ekf.update(f["meas_xyz"], f["meas_yaw"])
        pred = ekf.output(plate_id=locked_plate_offset)
        # 真值：EKF 的 0 号板对应「初始可见的那块板」
        truth, _ = geometry.armor_xyza(f["center"], f["yaw"], frames[0]["plate_id"] + locked_plate_offset)
        pairs.append((pred, truth))
    return pairs


def run_new_dual(geometry, frames):
    """新实现：装甲板模型 + 整车 EKF + 三态滞回切换。"""
    f0 = frames[0]
    ekf = VehicleEKF(geometry, f0["meas_xyz"], f0["meas_yaw"], use_physical_r=True)
    ekf._prev_id = 0
    armor = ArmorModel(f0["meas_xyz"], f0["meas_yaw"])
    locked_true_id = f0["plate_id"]
    mode = "ARMOR"
    pending, pending_n = None, 0
    jump_times, t_acc = [], 0.0
    last_switch = -1.0
    unmatched = 0
    pairs = []
    for f in frames:
        dt = f["dt"]
        t_acc += dt
        ekf.predict(dt)
        armor.predict(dt)

        if mode == "ARMOR":
            # 装甲板模式：同号板一律接受，但位置跳很多时必须同时是"整块板的 yaw 跳"
            pred = armor.position()
            pos_diff = float(np.linalg.norm(pred - f["meas_xyz"]))
            matched = pos_diff < 2.0
            if matched and pos_diff > 0.25:
                yaw_diff = abs(limit_rad(f["meas_yaw"] - armor.yaw()))
                step = 2 * math.pi / 4
                matched = (abs(yaw_diff - step) < 0.6) or (abs(yaw_diff - 2 * step) < 0.6)
        else:
            matched = np.linalg.norm(ekf.output() - f["meas_xyz"]) < 0.25

        jumped = False
        if matched:
            unmatched = 0
            # 只用装甲板模型的观测位置跳变判换板；整车模型的板号翻转不算
            jumped = armor.update(f["meas_xyz"], f["meas_yaw"])
            ekf.update(f["meas_xyz"], f["meas_yaw"])
            ekf._prev_id = ekf.last_id
        else:
            unmatched += 1
            if unmatched > 8:
                armor.reset(f["meas_xyz"], f["meas_yaw"])
                ekf = VehicleEKF(geometry, f["meas_xyz"], f["meas_yaw"], use_physical_r=True)
                ekf._prev_id = 0
                mode = "ARMOR"
                pending, pending_n = None, 0
                jump_times, t_acc, unmatched = [], 0.0, 0

        if jumped:
            jump_times.append(t_acc)
            jump_times = [tt for tt in jump_times if t_acc - tt <= 2.0]

        rot_est = 0.0
        if len(jump_times) >= 3:
            ivs = np.diff(jump_times)
            mean = float(np.mean(ivs)) if len(ivs) else 0.0
            if mean > 0.05:
                cv = float(np.std(ivs)) / mean
                if cv <= 0.35:  # 真实旋转换板间隔规律，误检间隔杂乱
                    rot_est = (2 * math.pi / 4) / mean
        armor_rate = max(abs(armor.kyaw.x[1]), rot_est)
        vehicle_rate = abs(ekf.x[7])

        desired = mode
        if mode == "ARMOR":
            if armor_rate > 0.7:
                desired = "BOTH"
        elif mode == "BOTH":
            if vehicle_rate > 2.7:
                desired = "VEHICLE"
            elif armor_rate < 0.35:
                desired = "ARMOR"
        else:
            if vehicle_rate < 1.89:
                desired = "BOTH"

        can_switch = (t_acc - last_switch) > 1.0
        if desired == mode:
            pending, pending_n = None, 0
        else:
            if desired != pending:
                pending, pending_n = desired, 1
            else:
                pending_n += 1
            need = 8 if desired == "ARMOR" else 5
            if pending_n >= need and can_switch:
                mode = desired
                last_switch = t_acc
                pending, pending_n = None, 0

        if mode == "ARMOR":
            pairs.append((armor.position().copy(), f["true_xyz"]))
        else:
            truth, _ = geometry.armor_xyza(f["center"], f["yaw"], locked_true_id)
            pairs.append((ekf.output(), truth))
    return pairs


def main():
    cases = [
        ("现有：纯整车 EKF + 物理量测噪声", lambda g, f: run_old(g, f, physical_r=True)),
        ("现有：纯整车 EKF + 原经验噪声", lambda g, f: run_old(g, f, physical_r=False)),
        ("旧路径：单板模式 tracker_armors_num:=1", lambda g, f: run_old(g, f, single=True)),
        ("新：装甲板模型 + 双模型切换", run_new_dual),
    ]
    # 当前工程实测约 77~80 Hz（OpenVINO GPU + USB3），26 Hz 是历史上的 USB2 状态。
    for fps in (80.0, 26.0):
        print(f"\n########## 检测频率 {fps:.0f} Hz ##########")
        for name, fn in cases:
            print(f"\n== {name}")
            evaluate(fn, fps=fps)


if __name__ == "__main__":
    main()
