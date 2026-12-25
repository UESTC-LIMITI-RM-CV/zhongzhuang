#!/usr/bin/env python3
"""全链路软件耗时探针（只统计程序耗时，不含相机曝光/云台机械响应）。

测的是"从图像时间戳到各环节收到消息"的年龄，以及几个节点之间的转发间隔。

用法（机器人上，链路已启动）：
    python3 latency_probe.py            # 默认测 10 秒
    python3 latency_probe.py -d 20      # 测 20 秒
    python3 latency_probe.py --topic-tag armors     # 只看 /detector/armors

指标说明：
  1. camera -> armors      图像时间戳到 /detector/armors 收到（相机采集 + 推理 + PnP + DDS）
  2. camera -> target      图像时间戳到 /tracker/target 收到（再加跟踪）
  3. camera -> aim         图像时间戳到 /aim_solver/aim_command 收到（再加选板 + 弹道）
  4. aim publish -> recv   AimCommand 的 header 是发布时刻，减去它 = DDS 转发开销
  5. fire publish -> recv  FireCommand 同上
  6. fire -> ultimate      fire_control 出结果到 sendmsg 发 /ultimate 的间隔（10ms 定时器量化）
  7. aim -> ultimate       AimCommand 到 /ultimate 的间隔（fire_control + sendmsg 两级定时器）
  8. 频率                  各话题实际频率

注意：/ultimate (Datainterface) 没有 header，所以只能测到达时间差。
"""

import argparse
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from auto_aim_interfaces.msg import (
    AimCommand,
    Armors,
    Datainterface,
    FireCommand,
    Target,
)


def sensor_qos():
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )


class LatencyProbe(Node):
    def __init__(self):
        super().__init__("latency_probe")
        self.armors_stamp_ns = None
        self.armors_recv_ns = None
        self.last_fire_recv_ns = None
        self.last_aim_recv_ns = None

        self.samples = {
            "camera->armors": [],
            "camera->target": [],
            "camera->aim": [],
            "aim_publish->recv": [],
            "fire_publish->recv": [],
            "fire->ultimate": [],
            "aim->ultimate": [],
        }
        self.counts = {
            "armors": 0, "target": 0, "aim": 0, "fire": 0, "ultimate": 0,
        }

        self.create_subscription(Armors, "/detector/armors", self.on_armors, sensor_qos())
        self.create_subscription(Target, "/tracker/target", self.on_target, sensor_qos())
        self.create_subscription(AimCommand, "/aim_solver/aim_command", self.on_aim, 10)
        self.create_subscription(FireCommand, "/fire_control/fire_command", self.on_fire, 10)
        self.create_subscription(Datainterface, "/ultimate", self.on_ultimate, 10)

        self.get_logger().info("latency_probe started")

    # ---- 工具 ----
    def now_ns(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def stamp_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def add(self, key, ns):
        # 过滤明显异常值（时钟跳变 / 无效时间戳）
        if ns is None or ns <= 0 or ns > 1_000_000_000:
            return
        self.samples[key].append(ns / 1e6)  # ms

    # ---- 回调 ----
    def on_armors(self, msg):
        self.counts["armors"] += 1
        now = self.now_ns()
        self.armors_stamp_ns = self.stamp_ns(msg.header.stamp)
        self.armors_recv_ns = now
        self.add("camera->armors", now - self.armors_stamp_ns)

    def on_target(self, msg):
        self.counts["target"] += 1
        self.add("camera->target", self.now_ns() - self.stamp_ns(msg.header.stamp))

    def on_aim(self, msg):
        self.counts["aim"] += 1
        now = self.now_ns()
        self.last_aim_recv_ns = now
        self.add("aim_publish->recv", now - self.stamp_ns(msg.header.stamp))
        if self.armors_stamp_ns is not None:
            self.add("camera->aim", now - self.armors_stamp_ns)

    def on_fire(self, msg):
        self.counts["fire"] += 1
        now = self.now_ns()
        self.last_fire_recv_ns = now
        self.add("fire_publish->recv", now - self.stamp_ns(msg.header.stamp))

    def on_ultimate(self, msg):
        self.counts["ultimate"] += 1
        now = self.now_ns()
        if self.last_fire_recv_ns is not None:
            self.add("fire->ultimate", now - self.last_fire_recv_ns)
        if self.last_aim_recv_ns is not None:
            self.add("aim->ultimate", now - self.last_aim_recv_ns)

    # ---- 报告 ----
    def report(self, duration_s):
        print("\n================ 全链路软件耗时（仅程序） ================")
        print(f"采样时长 {duration_s:.1f} s\n")

        print("----- 频率 -----")
        for k, v in self.counts.items():
            print(f"  {k:<10s} {v / duration_s:7.1f} Hz   ({v} 条)")

        print("\n----- 延迟（ms） -----")
        print(f"  {'指标':<20s} {'n':>6s} {'avg':>8s} {'P50':>8s} {'P95':>8s} {'max':>8s}")
        order = [
            ("camera->armors", "图像→检测消息"),
            ("camera->target", "图像→跟踪目标"),
            ("camera->aim", "图像→瞄准指令"),
            ("aim_publish->recv", "Aim发布→收到"),
            ("fire_publish->recv", "Fire发布→收到"),
            ("fire->ultimate", "Fire→/ultimate"),
            ("aim->ultimate", "Aim→/ultimate"),
        ]
        for key, label in order:
            xs = sorted(self.samples[key])
            if not xs:
                print(f"  {label:<20s} {'-':>6s} {'(无数据)':>8s}")
                continue
            p50 = statistics.median(xs)
            p95 = xs[min(len(xs) - 1, int(len(xs) * 0.95))]
            print(
                f"  {label:<20s} {len(xs):6d} {statistics.fmean(xs):8.2f} "
                f"{p50:8.2f} {p95:8.2f} {xs[-1]:8.2f}"
            )

        print("\n说明：")
        print("  * camera->armors 含相机采集 + 推理 + NMS + 角点精修 + PnP + DDS，是链路大头")
        print("  * camera->aim  ≈ 上面 + 跟踪 + 选板 + 弹道（本节点内，亚毫秒级）")
        print("  * fire->ultimate / aim->ultimate 主要是 fire_control、sendmsg 的 10ms 定时器量化")
        print("  * 串口 write() 本身在 2 Mbit/s 下约 0.15 ms，未包含在内")
        print("=========================================================\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("-d", "--duration", type=float, default=10.0, help="采样时长（秒）")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = LatencyProbe()
    try:
        end = time.time() + args.duration
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.report(args.duration)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
