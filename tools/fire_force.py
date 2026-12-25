#!/usr/bin/env python3
"""Force the communication package fire field to stay at 1.

This is an external test utility; it does not modify the ROS 2 packages.
Stop the original sendmsg node before starting this node, otherwise both
nodes publish /fire_command and the value received by communication_node is
not deterministic.

Run after sourcing the ROS and project workspaces:

    source /opt/ros/jazzy/setup.bash
    source /home/amov/workspace/ros2/install/setup.bash
    source /home/amov/workspace/verison_better/version2/install/setup.bash
    ros2 node kill /sendmsg
    python3 /home/amov/workspace/verison_better/version2/tools/fire_force.py
"""

import math

from auto_aim_interfaces.msg import AimCommand
from interface.msg import FireCommand
import rclpy
from rclpy.node import Node


class FireForce(Node):
    def __init__(self) -> None:
        super().__init__("fire_force")

        self.declare_parameter("aim_topic", "/aim_solver/aim_command")
        self.declare_parameter("output_topic", "/fire_command")
        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("target_timeout_s", 0.15)
        self.declare_parameter("target_yaw_sign", 1.0)
        self.declare_parameter("target_pitch_sign", -1.0)
        self.declare_parameter("idle_yaw", 0.0)
        self.declare_parameter("idle_pitch", 0.0)

        self._aim_topic = str(self.get_parameter("aim_topic").value)
        self._output_topic = str(self.get_parameter("output_topic").value)
        self._publish_rate_hz = float(
            self.get_parameter("publish_rate_hz").value
        )
        self._target_timeout_s = float(
            self.get_parameter("target_timeout_s").value
        )
        self._target_yaw_sign = float(
            self.get_parameter("target_yaw_sign").value
        )
        self._target_pitch_sign = float(
            self.get_parameter("target_pitch_sign").value
        )
        self._idle_yaw = float(self.get_parameter("idle_yaw").value)
        self._idle_pitch = float(self.get_parameter("idle_pitch").value)

        if (
            not math.isfinite(self._publish_rate_hz)
            or self._publish_rate_hz <= 0.0
        ):
            raise ValueError("publish_rate_hz must be a positive finite number")
        if (
            not math.isfinite(self._target_timeout_s)
            or self._target_timeout_s <= 0.0
        ):
            raise ValueError("target_timeout_s must be a positive finite number")

        self._yaw = self._idle_yaw
        self._pitch = self._idle_pitch
        self._has_aim = False
        self._last_aim_time = None
        self._warned_duplicate = False
        self._logged_first_publish = False

        self._publisher = self.create_publisher(
            FireCommand, self._output_topic, 10
        )
        self._subscription = self.create_subscription(
            AimCommand, self._aim_topic, self._on_aim, 10
        )
        period = 1.0 / self._publish_rate_hz
        self._timer = self.create_timer(period, self._publish_forced_fire)

        self.get_logger().info(
            f"Forcing {self._output_topic}.fire=1 and "
            f"{self._output_topic}.fire_allowed=1 at "
            f"{self._publish_rate_hz:.1f} Hz"
        )

    def _on_aim(self, message: AimCommand) -> None:
        if (
            not message.valid
            or not math.isfinite(message.yaw)
            or not math.isfinite(message.pitch)
        ):
            return
        self._yaw = message.yaw
        self._pitch = message.pitch
        self._last_aim_time = self.get_clock().now()
        self._has_aim = True

    def _publish_forced_fire(self) -> None:
        now = self.get_clock().now()
        aim_is_recent = (
            self._has_aim
            and self._last_aim_time is not None
            and (now - self._last_aim_time).nanoseconds * 1e-9
            <= self._target_timeout_s
        )

        output = FireCommand()
        output.tar_yaw = float(self._target_yaw_sign * self._yaw)
        output.tar_pitch = float(self._target_pitch_sign * self._pitch)
        output.fire_allowed = 1
        output.fire = 1
        self._publisher.publish(output)

        if not self._logged_first_publish:
            self._logged_first_publish = True
            self.get_logger().info(
                "Publishing forced fire; "
                f"aim_is_recent={aim_is_recent}, "
                f"tar_yaw={output.tar_yaw:.3f}, "
                f"tar_pitch={output.tar_pitch:.3f}"
            )

        if not self._warned_duplicate:
            publishers = self.get_publishers_info_by_topic(
                self._output_topic
            )
            if len(publishers) > 1:
                self._warned_duplicate = True
                self.get_logger().warning(
                    f"Another publisher is also writing {self._output_topic}. "
                    "Stop sendmsg to guarantee fire stays at 1."
                )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FireForce()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
