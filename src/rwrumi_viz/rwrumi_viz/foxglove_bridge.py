#!/usr/bin/env python3
"""Foxglove WebSocket bridge for ROS 2, built on foxglove-sdk.

(RoboStack has no foxglove_bridge build for our Python 3.12 env.) Connect Foxglove to
ws://localhost:8765 and import the layout rwrumi_viz/config/teleop_layout.json.

  * every ROS topic with a publisher becomes a Foxglove channel (CDR data, ros2msg schema).
    The ROS subscription only exists while a Foxglove panel subscribes, and uses QoS that
    matches the publishers (latched topics such as /tf_static and robot_description included)
  * ROS services under `service_prefixes` (default /umi/) can be called from Foxglove with a
    JSON request, e.g. the "Zero glove" and "Enable ORCA" buttons of the layout
  * package:// URLs (URDF meshes) are served from the ROS packages' share folders
"""
import json
import os
import queue
import re
import threading
import time

import foxglove
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from foxglove import Capability, MessageSchema, Schema, Service, ServiceSchema
from foxglove.websocket import ServerListener
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py import message_to_ordereddict, set_message_fields
from rosidl_runtime_py.utilities import get_message, get_service

from rwrumi_viz.ros2msg import ros2msg_schema

LARGE_TYPES = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/PointCloud2"}
JSON_TYPES = {"boolean": "boolean", "string": "string", "wstring": "string", "float": "number",
              "double": "number", "char": "integer", "octet": "integer"}


def json_schema(msg_class) -> dict:
    """A permissive JSON schema of a ROS message (enough for Foxglove's request editor)."""
    props = {}
    for name, kind in msg_class.get_fields_and_field_types().items():
        base = kind.split("<")[0]
        if kind.startswith("sequence") or "[" in kind:
            props[name] = {"type": "array"}
        elif base in JSON_TYPES:
            props[name] = {"type": JSON_TYPES[base]}
        elif re.match(r"u?int\d+$", base):
            props[name] = {"type": "integer"}
        elif base.startswith("string"):
            props[name] = {"type": "string"}
        else:
            props[name] = {"type": "object"}
    return {"type": "object", "properties": props}


class Listener(ServerListener):
    """Foxglove calls these from its own thread; the work is queued for the ROS thread."""

    def __init__(self, ops: queue.Queue):
        self.ops = ops

    def on_subscribe(self, client, channel) -> None:
        self.ops.put(("subscribe", channel.topic))

    def on_unsubscribe(self, client, channel) -> None:
        self.ops.put(("unsubscribe", channel.topic))


class Topic:
    def __init__(self, name, type_name, msg_class, channel):
        self.name, self.type_name, self.msg_class, self.channel = name, type_name, msg_class, channel
        self.subscription = None
        self.qos_key = None
        self.clients = 0


class FoxgloveBridge(Node):
    def __init__(self):
        super().__init__("foxglove_bridge")
        host = str(self.declare_parameter("host", "127.0.0.1").value)
        port = int(self.declare_parameter("port", 8765).value)
        self.exclude = [re.compile(p) for p in self.declare_parameter(
            "exclude_topics", ["^/parameter_events$"]).value]
        self.service_prefixes = list(self.declare_parameter("service_prefixes", ["/umi/"]).value)
        self.service_timeout = float(self.declare_parameter("service_timeout_s", 10.0).value)

        self.topics = {}
        self.unsupported = set()
        self.bridged_services = {}
        self.ops = queue.Queue()
        self.client_group = ReentrantCallbackGroup()

        self.server = foxglove.start_server(
            name="rwrumi", host=host, port=port,
            capabilities=[Capability.Services],
            server_listener=Listener(self.ops),
            supported_encodings=["json"],
            asset_handler=self.asset,
        )
        self.create_timer(1.0, self.discover)
        self.create_timer(0.02, self.process_ops)
        self.get_logger().info(f"Foxglove bridge on ws://{host}:{port}: in Foxglove, Open connection -> "
                               f"Foxglove WebSocket -> ws://localhost:{port}")
        self.discover()

    # ---------------------------------------------------------------- discovery

    def discover(self):
        for name, types in self.get_topic_names_and_types():
            if name in self.topics or name in self.unsupported or any(p.search(name) for p in self.exclude):
                continue
            if self.count_publishers(name) == 0:
                continue   # only subscribers so far: nothing to show
            type_name = types[0]
            try:
                msg_class = get_message(type_name)
                schema = ros2msg_schema(type_name)
            except Exception as e:
                self.unsupported.add(name)
                self.get_logger().warn(f"not bridging {name} ({type_name}): {e}")
                continue
            channel = foxglove.Channel(
                name, schema=Schema(name=type_name, encoding="ros2msg", data=schema.encode()),
                message_encoding="cdr")
            self.topics[name] = Topic(name, type_name, msg_class, channel)

        for topic in self.topics.values():   # publishers can come and go: keep QoS compatible
            if topic.subscription is not None and self.qos_for(topic)[1] != topic.qos_key:
                self.resubscribe(topic)

        new = []
        for name, types in self.get_service_names_and_types():
            if name in self.bridged_services or not any(name.startswith(p) for p in self.service_prefixes):
                continue
            if types[0].startswith("rcl_interfaces/"):
                continue   # every node's parameter services
            try:
                srv_class = get_service(types[0])
            except Exception as e:
                self.get_logger().warn(f"not bridging service {name} ({types[0]}): {e}")
                self.bridged_services[name] = None
                continue
            client = self.create_client(srv_class, name, callback_group=self.client_group)
            self.bridged_services[name] = (client, srv_class)
            new.append(Service(name, schema=ServiceSchema(
                types[0],
                request=MessageSchema(encoding="json", schema=Schema(
                    name=f"{types[0]}_Request", encoding="jsonschema",
                    data=json.dumps(json_schema(srv_class.Request)).encode())),
                response=MessageSchema(encoding="json", schema=Schema(
                    name=f"{types[0]}_Response", encoding="jsonschema",
                    data=json.dumps(json_schema(srv_class.Response)).encode())),
            ), handler=lambda request, n=name: self.call_service(n, request)))
        if new:
            self.server.add_services(new)

    # ---------------------------------------------------------------- subscriptions

    def qos_for(self, topic: Topic) -> tuple:
        infos = self.get_publishers_info_by_topic(topic.name)
        reliable = bool(infos) and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos)
        latched = bool(infos) and all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos)
        depth = 100 if latched else (2 if topic.type_name in LARGE_TYPES else 10)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=depth,
            reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
        return qos, (reliable, latched)

    def resubscribe(self, topic: Topic):
        if topic.subscription is not None:
            self.destroy_subscription(topic.subscription)
        qos, topic.qos_key = self.qos_for(topic)
        channel = topic.channel
        topic.subscription = self.create_subscription(
            topic.msg_class, topic.name,
            lambda data: channel.log(data, log_time=time.time_ns()),
            qos, raw=True)

    def process_ops(self):
        while True:
            try:
                op, name = self.ops.get_nowait()
            except queue.Empty:
                return
            topic = self.topics.get(name)
            if topic is None:
                continue
            if op == "subscribe":
                topic.clients += 1
                # A new viewer of a latched topic needs the latched messages again.
                if topic.subscription is None or (topic.qos_key and topic.qos_key[1]):
                    self.resubscribe(topic)
            elif op == "unsubscribe":
                topic.clients = max(0, topic.clients - 1)
                if topic.clients == 0 and topic.subscription is not None:
                    self.destroy_subscription(topic.subscription)
                    topic.subscription = None

    # ---------------------------------------------------------------- services

    def call_service(self, name: str, request) -> bytes:
        entry = self.bridged_services.get(name)
        if entry is None:
            raise RuntimeError(f"{name} cannot be called from Foxglove")
        client, srv_class = entry
        if request.encoding and request.encoding != "json":
            raise RuntimeError(f"send the request as JSON, not {request.encoding}")
        fields = json.loads(request.payload or b"{}") if request.payload else {}
        ros_request = srv_class.Request()
        set_message_fields(ros_request, fields or {})
        if not client.service_is_ready():
            raise RuntimeError(f"{name} is not available (is its node running?)")
        done = threading.Event()
        future = client.call_async(ros_request)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(self.service_timeout):
            future.cancel()
            raise RuntimeError(f"{name} did not answer within {self.service_timeout:g} s")
        return json.dumps(message_to_ordereddict(future.result())).encode()

    # ---------------------------------------------------------------- assets

    def asset(self, uri: str):
        if not uri.startswith("package://"):
            return None
        package, _, rel = uri[len("package://"):].partition("/")
        try:
            share = get_package_share_directory(package)
        except (PackageNotFoundError, ValueError):
            return None
        path = os.path.normpath(os.path.join(share, rel))
        if os.path.commonpath([share, path]) != share or not os.path.isfile(path):
            return None
        with open(path, "rb") as f:
            return f.read()

    def destroy_node(self):
        self.server.stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = FoxgloveBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
