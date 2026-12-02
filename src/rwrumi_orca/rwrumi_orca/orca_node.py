#!/usr/bin/env python3
"""Physical ORCA hand driver.

Follows /umi/orca/joint_command (sensor_msgs/JointState, rad, orca_core names), but only after
it is enabled, and never faster than `max_speed_deg_s`. Starts DISABLED (torque untouched).
  /umi/orca/enable       std_srvs/SetBool   true: torque on, starting from where the hand is;
                                            false: torque off (fingers go limp)
  /umi/orca/joint_states sensor_msgs/JointState  measured joint angles (rad)
  /umi/orca/status       diagnostic_msgs/DiagnosticStatus

Uses the provided orca_core's model files (see rwrumi_orca.hand). Refuses to connect without the
calibration.yaml that orca_core's scripts/calibrate.py writes, and refuses to enable a hand that
orca_core does not report as calibrated: it never calibrates by itself.
"""
import math
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from rwrumi_orca.hand import (DEFAULT_MODEL, CalibrationMissing, calibrate_command, calibration_path, joint_dict,
                              mock_calibration_path, open_hand)

RECONNECT_S = 3.0


class OrcaNode(Node):
    def __init__(self):
        super().__init__("orca")
        self.mock = bool(self.declare_parameter("mock", False).value)
        self.port = str(self.declare_parameter("port", "").value)
        self.model_name = str(self.declare_parameter("model_name", DEFAULT_MODEL).value)
        self.calibration_path = mock_calibration_path() if self.mock else calibration_path(self.model_name)
        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        self.timeout_s = float(self.declare_parameter("command_timeout_s", 0.5).value)
        self.max_speed = float(self.declare_parameter("max_speed_deg_s", 150.0).value)
        enable_on_start = bool(self.declare_parameter("enable_on_start", False).value)

        self.state_pub = self.create_publisher(JointState, "/umi/orca/joint_states", 10)
        self.status_pub = self.create_publisher(DiagnosticStatus, "/umi/orca/status", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_subscription(JointState, "/umi/orca/joint_command", self.on_command, 10)
        self.create_service(SetBool, "/umi/orca/enable", self.on_enable)
        self.create_timer(0.5, self.publish_status)

        self.lock = threading.Lock()
        self.hand = None
        self.error = ""
        self.enabled = False
        self.command = {}
        self.command_t = None
        self.sent = None
        self.measured = {}
        self.loop_hz = 0.0
        self.running = True
        self.want_enable = enable_on_start
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    # ---------------------------------------------------------------- connection

    def connect(self) -> bool:
        try:
            hand = open_hand(self.model_name, self.port, self.mock)
        except CalibrationMissing as e:
            self.set_error(str(e))
            return False
        except Exception as e:
            self.set_error(f"cannot load the ORCA model: {e}")
            return False
        ok, msg = hand.connect(interactive=False)
        if not ok:
            self.set_error(f"ORCA not connected: {msg}")
            return False
        self.hand = hand
        self.error = ""
        what = "mock ORCA" if self.mock else f"ORCA on {hand.config.port}"
        self.get_logger().info(
            f"Connected to {what} (calibration {hand.config.calibration_path}). Torque untouched; "
            f"call /umi/orca/enable to follow the glove.")
        if not hand.calibrated:
            self.set_error(f"{hand.config.calibration_path} is not a complete calibration; calibrate "
                           f"again with orca_core: {calibrate_command(self.model_name)}. Enabling is refused.")
        return True

    def set_error(self, text: str):
        if text != self.error:
            self.get_logger().error(text)
        self.error = text

    # ---------------------------------------------------------------- control loop

    def on_command(self, msg: JointState):
        cmd = {n: math.degrees(p) for n, p in zip(msg.name, msg.position) if math.isfinite(p)}
        with self.lock:
            self.command = cmd
            self.command_t = time.monotonic()

    def loop(self):
        period = 1.0 / self.rate_hz
        last = time.monotonic()
        while self.running and rclpy.ok():
            if self.hand is None:
                if not self.connect():
                    time.sleep(RECONNECT_S)
                    continue
                if self.want_enable:
                    self.want_enable = False
                    self.enable(True)
            start = time.monotonic()
            dt, last = start - last, start
            self.loop_hz = 0.9 * self.loop_hz + 0.1 / max(dt, 1e-6)
            try:
                self.step(dt)
            except Exception as e:
                if not (self.running and rclpy.ok()):
                    break   # shutting down: ROS is gone, destroy_node turns the torque off
                self.set_error(f"ORCA bus error: {e}")
            time.sleep(max(0.0, period - (time.monotonic() - start)))

    def step(self, dt: float):
        with self.lock:
            if not self.hand.calibrated:
                return
            measured = joint_dict(self.hand)
            self.measured = measured
            fresh = self.command_t is not None and time.monotonic() - self.command_t < self.timeout_s
            if self.enabled and fresh and self.sent is not None:
                max_step = self.max_speed * dt
                for joint, goal in self.command.items():
                    if joint in self.sent:
                        cur = self.sent[joint]
                        self.sent[joint] = cur + max(-max_step, min(max_step, goal - cur))
                self.hand.set_joint_positions(dict(self.sent))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        names = [n for n in self.hand.config.joint_ids if measured.get(n) is not None]   # orca_core order
        msg.name = names
        msg.position = [math.radians(measured[n]) for n in names]
        self.state_pub.publish(msg)

    # ---------------------------------------------------------------- enable / disable

    def enable(self, on: bool) -> tuple:
        with self.lock:
            hand = self.hand
            if hand is None:
                return False, f"ORCA not connected ({self.error})"
            if not on:
                self.enabled = False
                failed = hand.disable_torque()
                return (not failed), ("torque off" if not failed else f"torque off failed on motors {failed}")
            if not hand.calibrated:
                return False, "refused: no complete calibration (run orca_core's scripts/calibrate.py)"
            if self.enabled:
                return True, "already enabled"
            here = {j: v for j, v in joint_dict(hand).items() if v is not None}
            if len(here) < len(hand.config.joint_ids):
                return False, "refused: some joints cannot be read"
            hand.set_joint_positions(here)                   # goal = where the hand is now
            hand.init_joints(force_calibrate=False, move_to_neutral=False)   # calibrated: never calibrates
            hand.set_joint_positions(here)
            self.sent = dict(here)
            self.enabled = True
        self.get_logger().info(f"ORCA enabled: following /umi/orca/joint_command at <= {self.max_speed:g} deg/s")
        return True, "enabled: the hand now follows the glove"

    def on_enable(self, request, response):
        try:
            response.success, response.message = self.enable(bool(request.data))
        except Exception as e:
            response.success, response.message = False, f"failed: {e}"
        (self.get_logger().info if response.success else self.get_logger().warn)(response.message)
        return response

    # ---------------------------------------------------------------- status

    def publish_status(self):
        s = DiagnosticStatus(name="orca", hardware_id="mock" if self.mock else self.port or "auto")
        fresh = self.command_t is not None and time.monotonic() - self.command_t < self.timeout_s
        if self.hand is None or self.error:
            s.level, s.message = DiagnosticStatus.ERROR, self.error or "connecting"
        elif not self.enabled:
            s.level, s.message = DiagnosticStatus.WARN, "connected, disabled (torque untouched)"
        elif not fresh:
            s.level, s.message = DiagnosticStatus.WARN, "enabled, holding: no glove command"
        else:
            s.level, s.message = DiagnosticStatus.OK, "enabled, following the glove"
        s.values = [KeyValue(key="enabled", value=str(self.enabled)),
                    KeyValue(key="mock", value=str(self.mock)),
                    KeyValue(key="calibration", value=self.calibration_path),
                    KeyValue(key="loop_hz", value=f"{self.loop_hz:.0f}")]
        self.status_pub.publish(s)
        diag = DiagnosticArray(status=[s])
        diag.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(diag)

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=2.0)
        if self.hand is not None:
            with self.lock:
                ok, msg = self.hand.disconnect()   # torque off, port closed
            self.get_logger().info(f"ORCA: {msg}")
        super().destroy_node()


def main():
    rclpy.init()
    node = OrcaNode()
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
