#!/usr/bin/env python3
"""Starts and stops the parts of the teleop setup, for the RViz control panel (rwrumi_rviz).

teleop.launch.py hands it the parts as YAML (parameter `parts`), a list of:
  key: camera                  unique id, used in the service names
  label: Camera (OAK-D)
  package: rwrumi_camera       runs <package prefix>/lib/<package>/<executable>, like launch_ros
  executable: oakd_node
  name: oakd                   ROS node name
  args: []                     arguments before --ros-args
  params: {fps: 15.0}          ROS parameters (empty strings are left out)
  autostart: true              start together with the supervisor
  quiet: false                 true: output into a log file instead of the launch terminal
  diagnostics: ""              DiagnosticStatus name on /diagnostics whose message the part's row shows
  rate_topic: ""               and/or a topic whose rate is shown (rate_type: its message type)
  hint: ""                     tooltip

  /umi/control/parts           diagnostic_msgs/DiagnosticArray, 5 Hz, one status per part in order:
                               name = key, hardware_id = label, level (OK running, WARN running with a
                               warning or stopping, ERROR failed or error status, STALE stopped),
                               message = what to show; values: state (running|stopping|stopped|failed), hint
  /umi/control/<key>/start     std_srvs/Trigger
  /umi/control/<key>/stop      std_srvs/Trigger: like Ctrl+C for that node (the ORCA driver turns its
                               torque off and closes the port); SIGTERM after 4 s, SIGKILL after 6 s
  /umi/control/stop_all        std_srvs/Trigger: every part, the ORCA driver first
Ctrl+C or SIGTERM stop every part first, then the supervisor ends (and with it the launch).
"""
import collections
import os
import signal
import subprocess
import tempfile
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.utilities import get_message
from std_srvs.srv import Trigger

SIGTERM_AFTER_S = 4.0
SIGKILL_AFTER_S = 6.0
FRESH_S = 2.0            # diagnostics older than this count as missing
RANK = {DiagnosticStatus.STALE: 0, DiagnosticStatus.OK: 1, DiagnosticStatus.WARN: 2, DiagnosticStatus.ERROR: 3}


def worse(a: bytes, b: bytes) -> bytes:
    return a if RANK.get(a, 2) >= RANK.get(b, 2) else b


def command(spec: dict, workdir: str) -> list:
    """Command line of a part. Parameters go through a params file, so their types survive."""
    package, executable = spec["package"], spec["executable"]
    cmd = [os.path.join(get_package_prefix(package), "lib", package, executable)]
    cmd += [str(a) for a in spec.get("args") or []]
    cmd += ["--ros-args", "-r", f"__node:={spec['name']}"]
    params = {k: v for k, v in (spec.get("params") or {}).items() if v not in ("", None)}
    if params:
        path = os.path.join(workdir, f"{spec['key']}.params.yaml")
        with open(path, "w") as f:
            yaml.safe_dump({"/**": {"ros__parameters": params}}, f)
        cmd += ["--params-file", path]
    return cmd


class Part:
    """One process the window starts and stops."""

    def __init__(self, key, label, cmd, autostart=False, log_path=None, diagnostics="", rate_topic="", hint=""):
        self.key, self.label, self.cmd = key, label, list(cmd)
        self.autostart, self.log_path, self.hint = autostart, log_path, hint
        self.diagnostics, self.rate_topic = diagnostics, rate_topic
        self.proc = None
        self.started = 0.0
        self.stop_requested = None   # monotonic time of the Stop; None while not stopping
        self.escalated = None        # last signal sent after SIGINT

    @classmethod
    def from_spec(cls, spec: dict, workdir: str) -> "Part":
        log_path = os.path.join(workdir, f"{spec['key']}.log") if spec.get("quiet") else None
        return cls(spec["key"], spec.get("label", spec["key"]), command(spec, workdir), bool(spec.get("autostart")),
                   log_path, spec.get("diagnostics", ""), spec.get("rate_topic", ""), spec.get("hint", ""))

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        if self.running():
            return
        out = open(self.log_path, "ab") if self.log_path else None
        try:
            self.proc = subprocess.Popen(self.cmd, start_new_session=True, stdin=subprocess.DEVNULL,
                                         stdout=out, stderr=subprocess.STDOUT if out else None,
                                         env=dict(os.environ, PYTHONUNBUFFERED="1"))   # prints show up live
        finally:
            if out:
                out.close()   # the child has its own copy
        self.started = time.monotonic()
        self.stop_requested = self.escalated = None

    def send(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def stop(self):
        """Ask the part to stop like Ctrl+C would; poll() escalates if it hangs."""
        if self.running() and self.stop_requested is None:
            self.stop_requested = time.monotonic()
            self.send(signal.SIGINT)

    def poll(self):
        if not self.running() or self.stop_requested is None:
            return
        waited = time.monotonic() - self.stop_requested
        for after, sig in ((SIGKILL_AFTER_S, signal.SIGKILL), (SIGTERM_AFTER_S, signal.SIGTERM)):
            if waited > after:
                if self.escalated != sig:
                    self.escalated = sig
                    self.send(sig)
                break

    def state(self) -> tuple:
        """('running' | 'stopping' | 'stopped' | 'failed', text)."""
        if self.proc is None:
            return "stopped", "stopped"
        code = self.proc.poll()
        if code is None:
            return ("stopping", "stopping…") if self.stop_requested is not None else ("running", "running")
        if self.stop_requested is not None or code in (0, -signal.SIGINT):
            return "stopped", "stopped"
        return "failed", f"exited with code {code}, see {self.log_path or 'the launch terminal'}"


class Supervisor(Node):
    def __init__(self):
        super().__init__("supervisor")
        specs = yaml.safe_load(str(self.declare_parameter("parts", "").value)) or []
        workdir = tempfile.mkdtemp(prefix="rwrumi_parts_")
        self.parts = [Part.from_spec(spec, workdir) for spec in specs]
        self.quitting = False
        self.diagnostics = {}   # status name -> (level, message, receive time)
        self.arrivals = {}      # topic -> receive times
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 50)
        for spec in specs:
            if spec.get("rate_topic"):
                self.watch_rate(spec["rate_topic"], spec.get("rate_type", "sensor_msgs/msg/CameraInfo"))
        self.parts_pub = self.create_publisher(DiagnosticArray, "/umi/control/parts", 10)
        for part in self.parts:
            self.create_service(Trigger, f"/umi/control/{part.key}/start",
                                lambda _req, res, p=part: self.reply(res, *self.start(p)))
            self.create_service(Trigger, f"/umi/control/{part.key}/stop",
                                lambda _req, res, p=part: self.reply(res, *self.stop(p)))
        self.create_service(Trigger, "/umi/control/stop_all", lambda _req, res: self.reply(res, *self.stop_all()))
        self.create_timer(0.2, self.tick)
        for part in self.parts:
            if part.autostart:
                part.start()
        self.get_logger().info("Parts: " + ", ".join(f"{p.label} ({'on' if p.autostart else 'off'})"
                                                     for p in self.parts))

    # ------------------------------------------------------------------ actions

    @staticmethod
    def reply(response, success: bool, message: str):
        response.success, response.message = success, message
        return response

    def start(self, part: Part) -> tuple:
        if self.quitting:
            return False, "shutting down"
        if part.running():
            return True, f"{part.label} is already running"
        part.start()
        self.get_logger().info(f"started {part.label}")
        return True, f"started {part.label}" + (f". {part.hint}" if part.key == "glove" and part.hint else "")

    def stop(self, part: Part) -> tuple:
        if not part.running():
            return True, f"{part.label} is not running"
        part.stop()
        self.get_logger().info(f"stopping {part.label}")
        return True, f"stopping {part.label}" + (" (torque off)" if part.key == "orca" else "")

    def stop_all(self) -> tuple:
        running = [p for p in self.parts if p.running()]
        for part in sorted(running, key=lambda p: p.key != "orca"):   # ORCA first: torque off
            part.stop()
        if running:
            self.get_logger().info("stopping everything")
        return True, "stopping everything" if running else "everything is stopped"

    # ------------------------------------------------------------------ status

    def watch_rate(self, topic: str, type_name: str):
        if topic in self.arrivals:
            return
        self.arrivals[topic] = collections.deque(maxlen=500)
        self.create_subscription(get_message(type_name), topic,
                                 lambda _msg, t=topic: self.arrivals[t].append(time.monotonic()),
                                 qos_profile_sensor_data, raw=True)

    def rate(self, topic: str, window_s: float = 2.0) -> float:
        now = time.monotonic()
        return sum(1 for t in self.arrivals.get(topic, ()) if now - t < window_s) / window_s

    def on_diagnostics(self, msg: DiagnosticArray):
        now = time.monotonic()
        for s in msg.status:
            self.diagnostics[s.name] = (s.level, s.message, now)

    def diagnostic(self, name: str):
        entry = self.diagnostics.get(name)
        if entry is None or time.monotonic() - entry[2] > FRESH_S:
            return None
        return entry[0], entry[1]

    def describe(self, part: Part) -> tuple:
        """(state, level, message) of one part."""
        state, text = part.state()
        level = {"running": DiagnosticStatus.OK, "stopping": DiagnosticStatus.WARN,
                 "stopped": DiagnosticStatus.STALE, "failed": DiagnosticStatus.ERROR}[state]
        if state != "running":
            return state, level, text
        age = time.monotonic() - part.started
        details = []
        if part.diagnostics:
            status = self.diagnostic(part.diagnostics)
            if status is not None:
                level = worse(level, status[0])
                details.append(status[1])
            elif age > 4.0:
                level = worse(level, DiagnosticStatus.WARN)
                details.append("running, no status")
        if part.rate_topic:
            hz = self.rate(part.rate_topic)
            if hz > 0:
                details.append(f"{hz:.0f} Hz")
            elif age > 6.0:
                level = worse(level, DiagnosticStatus.WARN)
                details.append("running, no data")
        starting = age < 4.0 and (part.diagnostics or part.rate_topic)
        return state, level, ", ".join(details) or ("starting…" if starting else "running")

    def tick(self):
        for part in self.parts:
            part.poll()
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        for part in self.parts:
            state, level, text = self.describe(part)
            msg.status.append(DiagnosticStatus(
                name=part.key, hardware_id=part.label, level=level, message=text,
                values=[KeyValue(key="state", value=state), KeyValue(key="hint", value=part.hint)]))
        self.parts_pub.publish(msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # stop the parts first on Ctrl+C
    node = Supervisor()
    stop_requested = []
    signal.signal(signal.SIGINT, lambda *_: stop_requested.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop_requested.append(True))
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            if stop_requested and not node.quitting:
                node.quitting = True
                node.stop_all()
            if node.quitting:
                for part in node.parts:
                    part.poll()
                if not any(p.running() for p in node.parts):
                    break
    finally:
        for part in node.parts:   # last resort: no part outlives the supervisor
            if part.running():
                part.send(signal.SIGKILL)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
