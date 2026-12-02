from rwrumi_viz.foxglove_bridge import json_schema
from rwrumi_viz.ros2msg import SEPARATOR, dependencies, ros2msg_schema, split_type


def test_split_type():
    assert split_type("sensor_msgs/msg/JointState") == ("sensor_msgs", "JointState")
    assert split_type("std_msgs/Header") == ("std_msgs", "Header")


def test_dependencies():
    text = "Header header\nstring[] name\nfloat64[] position  # rad\nKeyValue[] values\nuint8 OK=0\n"
    assert dependencies(text, "diagnostic_msgs") == [("std_msgs", "Header"), ("diagnostic_msgs", "KeyValue")]


def test_joint_state_schema():
    schema = ros2msg_schema("sensor_msgs/msg/JointState")
    sections = schema.split(SEPARATOR + "\n")
    assert "float64[] position" in sections[0]
    names = [s.splitlines()[0] for s in sections[1:]]
    assert names == ["MSG: std_msgs/Header", "MSG: builtin_interfaces/Time"]


def test_diagnostic_array_schema():
    schema = ros2msg_schema("diagnostic_msgs/msg/DiagnosticArray")
    for dep in ("std_msgs/Header", "diagnostic_msgs/DiagnosticStatus", "diagnostic_msgs/KeyValue"):
        assert f"MSG: {dep}\n" in schema


def test_json_schema():
    from std_srvs.srv import SetBool
    assert json_schema(SetBool.Request) == {"type": "object", "properties": {"data": {"type": "boolean"}}}
