#!/usr/bin/env python3
"""Glove sensor hub driver: raw readings and joint angles of the glove.

Publishes
  /umi/glove/raw           rwrumi_interfaces/GloveRaw   every sweep (~200 Hz), raw ADC values
  /umi/glove/joint_states  sensor_msgs/JointState       glove angles (rad, orca_core names), once zeroed
  /umi/glove/status        diagnostic_msgs/DiagnosticStatus (also on /diagnostics), 2 Hz
Services
  /umi/glove/zero          std_srvs/Trigger: hold the glove in the zero pose, then call: the next
                           `zero_seconds` of readings become the zero (blocks)
The angles are the glove's own joint angles (sensor scale, see conversion.py), not mapped onto the
ORCA's ranges.
"""
import os
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from rwrumi_interfaces.msg import GloveRaw
from rwrumi_joint_sensors.conversion import GloveModel
from rwrumi_joint_sensors.hub import DemoHub, HubError, SerialHub
from rwrumi_joint_sensors.protocol import NUM_CHANNELS, DataLine, InfoLine, ReplyLine

RECONNECT_S = 2.0


class GloveNode(Node):
    def __init__(self):
        super().__init__("glove")
        default_cfg = os.path.join(get_package_share_directory("rwrumi_joint_sensors"), "config", "glove_v9e.yaml")
        self.port = str(self.declare_parameter("port", "").value) or None
        self.demo = bool(self.declare_parameter("demo", False).value)
        config_path = str(self.declare_parameter("joint_config", default_cfg).value)
        self.model = GloveModel.from_file(config_path)
        self.publish_hz = float(self.declare_parameter("publish_hz", 100.0).value)
        self.zero_seconds = float(self.declare_parameter("zero_seconds", 1.0).value)
        zero_on_start = bool(self.declare_parameter("zero_on_start", True).value)

        self.raw_pub = self.create_publisher(GloveRaw, "/umi/glove/raw", qos_profile_sensor_data)
        self.joint_pub = self.create_publisher(JointState, "/umi/glove/joint_states", 10)
        self.status_pub = self.create_publisher(DiagnosticStatus, "/umi/glove/status", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_service(Trigger, "/umi/glove/zero", self.on_zero)
        self.create_timer(0.5, self.publish_status)

        self.rotary_names = [""] * NUM_CHANNELS
        for j in self.model.joints:
            self.rotary_names[j.channel] = j.name

        self.lock = threading.Lock()
        self.zero = {}
        self.zero_samples = None if not zero_on_start else []
        self.zero_until = None
        self.zero_done = threading.Event()
        self.hub = None
        self.error = ""
        self.firmware = None
        self.last_seq = None
        self.dropped = 0
        self.count = 0
        self.rate = 0.0
        self.rate_t0 = time.monotonic()
        self.last_joint_pub = 0.0
        self.saturated = []
        self.running = True
        self.thread = threading.Thread(target=self.reader, daemon=True)
        self.thread.start()
        src = "demo motion" if self.demo else (self.port or "auto-detected XIAO")
        self.get_logger().info(f"Glove on {src}. Hold the glove in the zero pose: it zeroes on the first "
                               f"{self.zero_seconds:g} s of data" if zero_on_start else f"Glove on {src}.")

    # ---------------------------------------------------------------- reading

    def connect(self):
        if self.demo:
            return DemoHub(self.model, rest_s=self.zero_seconds + 2.0)
        return SerialHub(self.port)

    def reader(self):
        while self.running and rclpy.ok():
            if self.hub is None:
                try:
                    self.hub = self.connect()
                    self.error = ""
                    self.get_logger().info(f"Connected to the glove hub on {self.hub.port}")
                except HubError as e:
                    if str(e) != self.error:
                        self.get_logger().warn(f"{e}; retrying every {RECONNECT_S:g} s")
                    self.error = str(e)
                    time.sleep(RECONNECT_S)
                    continue
            try:
                for msg in self.hub.read():
                    if isinstance(msg, DataLine):
                        self.on_line(msg)
                    elif isinstance(msg, InfoLine):
                        self.firmware = msg.firmware
                    elif isinstance(msg, ReplyLine) and not msg.ok:
                        self.get_logger().warn(f"hub replied: {msg.text}")
            except Exception as e:   # unplugged, port taken, ...
                self.error = f"lost the hub on {self.hub.port}: {e}"
                self.get_logger().warn(self.error)
                self.hub.close()
                self.hub = None
                time.sleep(RECONNECT_S)

    def on_line(self, line: DataLine):
        stamp = self.get_clock().now().to_msg()
        if self.last_seq is not None and line.seq > self.last_seq + 1:
            self.dropped += line.seq - self.last_seq - 1
        self.last_seq = line.seq
        self.count += 1

        raw = GloveRaw()
        raw.header.stamp = stamp
        raw.header.frame_id = "umi_base"
        raw.seq = line.seq & 0xFFFFFFFF
        raw.mcu_time_us = line.t_us & 0xFFFFFFFF
        raw.rotary_names = [self.rotary_names[c] or f"C{c}" for c in sorted(line.rotary)]
        raw.rotary = [int(line.rotary[c]) for c in sorted(line.rotary)]
        raw.force_names = self.model.forces[:len(line.force)]
        raw.force = [int(v) for v in line.force]
        self.raw_pub.publish(raw)

        with self.lock:
            if self.zero_samples is not None:
                if self.zero_until is None:
                    self.zero_until = time.monotonic() + self.zero_seconds
                self.zero_samples.append(dict(line.rotary))
                if time.monotonic() >= self.zero_until:
                    self.zero = self.model.zero_from(self.zero_samples)
                    self.zero_samples = None
                    self.zero_until = None
                    self.zero_done.set()
                    self.get_logger().info("Glove zeroed: this pose is now ORCA's zero pose")
                return
            zero = self.zero
        if not zero:
            return
        self.saturated = self.model.saturated(line.rotary)
        now = time.monotonic()
        if now - self.last_joint_pub < 0.8 / self.publish_hz:   # 0.8: tolerate jitter at equal rates
            return
        self.last_joint_pub = now
        angles = self.model.angles(line.rotary, zero)
        js = JointState()
        js.header.stamp = stamp
        js.name = [n for n in self.model.names if n in angles]
        js.position = [float(angles[n]) * 3.141592653589793 / 180.0 for n in js.name]
        self.joint_pub.publish(js)

    # ---------------------------------------------------------------- zero service

    def on_zero(self, _request, response):
        if self.hub is None:
            response.success = False
            response.message = f"glove not connected ({self.error})"
            return response
        with self.lock:
            self.zero_done.clear()
            self.zero_samples = []
            self.zero_until = None
        if self.zero_done.wait(self.zero_seconds + 2.0):
            response.success = True
            response.message = "zeroed: the pose you held is now ORCA's zero pose"
        else:
            with self.lock:
                self.zero_samples = None
            response.success = False
            response.message = "no glove data while zeroing; the old zero is kept"
        return response

    # ---------------------------------------------------------------- status

    def publish_status(self):
        now = time.monotonic()
        self.rate = self.count / max(now - self.rate_t0, 1e-6)
        self.count, self.rate_t0 = 0, now
        s = DiagnosticStatus(name="glove", hardware_id=self.hub.port if self.hub else "")
        if self.hub is None:
            s.level, s.message = DiagnosticStatus.ERROR, self.error or "connecting"
        elif self.rate < 1.0:
            s.level, s.message = DiagnosticStatus.WARN, "connected, no data"
        elif self.zero_samples is not None:
            s.level, s.message = DiagnosticStatus.WARN, "zeroing: hold the glove still in the zero pose"
        elif self.saturated:
            s.level, s.message = DiagnosticStatus.WARN, "sensor at end of range: " + ", ".join(self.saturated)
        else:
            s.level, s.message = DiagnosticStatus.OK, f"streaming {self.rate:.0f} Hz"
        s.values = [KeyValue(key="rate_hz", value=f"{self.rate:.1f}"),
                    KeyValue(key="dropped_lines", value=str(self.dropped)),
                    KeyValue(key="firmware", value=str(self.firmware)),
                    KeyValue(key="zeroed", value=str(bool(self.zero)))]
        self.status_pub.publish(s)
        diag = DiagnosticArray(status=[s])
        diag.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(diag)

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        if self.hub is not None:
            self.hub.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = GloveNode()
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
