#!/usr/bin/env python3
"""Glove -> ORCA: turns the glove's joint angles into ORCA joint targets.

Subscribes /umi/glove/joint_states (rad). Publishes, only while glove data keeps arriving:
  /umi/orca/joint_command   sensor_msgs/JointState, all 17 ORCA joints (rad, orca_core names)
and always
  /umi/teleop/status        diagnostic_msgs/DiagnosticStatus (also on /diagnostics) (OK = tracking a live glove)
The digital ORCA in the viewer and the physical ORCA (rwrumi_orca) both follow joint_command.
"""
import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from rwrumi_teleop.mapping import ORCA_JOINTS, Retargeter, orca_roms


class TeleopNode(Node):
    def __init__(self):
        super().__init__("glove_to_orca")
        default_cfg = os.path.join(get_package_share_directory("rwrumi_teleop"), "config", "glove_to_orca.yaml")
        cfg = str(self.declare_parameter("mapping", default_cfg).value)
        model = str(self.declare_parameter("orca_model", "orcahand-right").value)
        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        self.timeout_s = float(self.declare_parameter("glove_timeout_s", 0.3).value)
        roms, source = orca_roms(model)
        self.retarget = Retargeter.from_file(
            cfg, roms,
            wrist_deg=float(self.declare_parameter("wrist_deg", 0.0).value),
            smoothing_s=float(self.declare_parameter("smoothing_s", 0.05).value),
            max_speed_deg_s=float(self.declare_parameter("max_speed_deg_s", 360.0).value),
        )
        self.get_logger().info(f"ORCA ranges from {source}; mapping {cfg}")
        self.glove = {}
        self.glove_t = None
        self.last_step = None
        self.cmd_pub = self.create_publisher(JointState, "/umi/orca/joint_command", 10)
        self.status_pub = self.create_publisher(DiagnosticStatus, "/umi/teleop/status", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_subscription(JointState, "/umi/glove/joint_states", self.on_glove, 10)
        self.create_timer(1.0 / self.rate_hz, self.tick)
        self.create_timer(0.1, self.publish_status)

    def on_glove(self, msg: JointState):
        self.glove = {n: math.degrees(p) for n, p in zip(msg.name, msg.position)}
        self.glove_t = time.monotonic()

    def live(self) -> bool:
        return self.glove_t is not None and time.monotonic() - self.glove_t < self.timeout_s

    def tick(self):
        now = time.monotonic()
        if not self.live():
            self.last_step = None   # restart smoothing from the glove when it comes back
            return
        dt = 1.0 / self.rate_hz if self.last_step is None else now - self.last_step
        self.last_step = now
        q = self.retarget.step(self.glove, dt)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ORCA_JOINTS)
        msg.position = [math.radians(q[j]) for j in ORCA_JOINTS]
        self.cmd_pub.publish(msg)

    def publish_status(self):
        s = DiagnosticStatus(name="glove_to_orca")
        if self.live():
            s.level, s.message = DiagnosticStatus.OK, "tracking the glove"
        elif self.glove_t is None:
            s.level, s.message = DiagnosticStatus.WARN, "waiting for glove angles"
        else:
            s.level, s.message = DiagnosticStatus.WARN, "glove data stopped: ORCA command paused"
        s.values = [KeyValue(key="wrist_deg", value=f"{self.retarget.wrist:g}")]
        self.status_pub.publish(s)
        diag = DiagnosticArray(status=[s])
        diag.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(diag)


def main():
    rclpy.init()
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
