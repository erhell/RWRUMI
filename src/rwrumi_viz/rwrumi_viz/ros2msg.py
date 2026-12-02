"""ROS 2 message definitions in the "ros2msg" schema format Foxglove reads for CDR data: the
message's .msg text, followed by every message it uses, each after a separator line and
"MSG: pkg/Type" (the format foxglove_bridge sends)."""
import os
import re

from ament_index_python.packages import get_package_share_directory

PRIMITIVES = {
    "bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16",
    "int32", "uint32", "int64", "uint64", "string", "wstring",
}
SEPARATOR = "=" * 80


def split_type(type_name: str) -> tuple:
    """'sensor_msgs/msg/JointState' or 'sensor_msgs/JointState' -> ('sensor_msgs', 'JointState')."""
    parts = type_name.split("/")
    if len(parts) == 3 and parts[1] == "msg":
        return parts[0], parts[2]
    if len(parts) == 2:
        return parts[0], parts[1]
    raise ValueError(f"not a message type: {type_name}")


def read_definition(package: str, name: str) -> str:
    path = os.path.join(get_package_share_directory(package), "msg", f"{name}.msg")
    with open(path) as f:
        return f.read()


def dependencies(text: str, package: str) -> list:
    """(package, name) of every message type a definition's fields use, in order."""
    out = []
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        type_token = line.split()[0]
        base = re.sub(r"\[.*\]$", "", type_token).split("<=")[0]
        if base in PRIMITIVES or "=" in type_token:
            continue
        if "/" in base:
            dep = split_type(base)
        elif base == "Header":
            dep = ("std_msgs", "Header")
        else:
            dep = (package, base)
        if dep not in out:
            out.append(dep)
    return out


def ros2msg_schema(type_name: str) -> str:
    package, name = split_type(type_name)
    root = read_definition(package, name)
    sections = [root.rstrip("\n")]
    seen = {(package, name)}
    queue = dependencies(root, package)
    while queue:
        dep = queue.pop(0)
        if dep in seen:
            continue
        seen.add(dep)
        text = read_definition(*dep)
        sections.append(f"{SEPARATOR}\nMSG: {dep[0]}/{dep[1]}\n{text.rstrip(chr(10))}")
        queue.extend(d for d in dependencies(text, dep[0]) if d not in seen)
    return "\n".join(sections) + "\n"
