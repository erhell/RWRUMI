#!/usr/bin/env python3
"""Writes the Foxglove layout of the glove -> ORCA setup (config/teleop_layout.json).

    source install/setup.bash && python src/rwrumi_viz/scripts/make_layout.py

Plot series address joints by index, so the indices are taken from the same lists the nodes
publish in: the glove config (rwrumi_joint_sensors) and ORCA's joint order (rwrumi_teleop).
"""
import os

import foxglove.layouts as fl
from ament_index_python.packages import get_package_share_directory

from rwrumi_joint_sensors.conversion import GloveModel
from rwrumi_teleop.mapping import ORCA_JOINTS

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "teleop_layout.json")
FINGERS = ["thumb", "index", "middle", "ring", "pinky"]
COLORS = {"cmc": "#e6550d", "abd": "#3182bd", "mcp": "#31a354", "pip": "#e6550d", "dip": "#756bb1"}
GREEN, YELLOW, RED, GREY = "#2e7d32", "#f9a825", "#c62828", "#616161"


def joint_color(joint: str) -> str:
    return COLORS[joint.split("_")[1]]


def series(topic: str, index: int, label: str, color: str, style: str = "solid", width: float = 1.5):
    return fl.PlotSeries(value=f"{topic}.position[{index}].@degrees", label=label, color=color,
                         line_style=style, line_size=width, timestamp_method="receiveTime")


def finger_plot(finger: str, lines: list, title: str):
    return fl.PlotPanel(title=title, config=fl.PlotConfig(
        paths=lines, show_legend=True, legend_display="floating", y_axis_label="deg",
        time_window_mode="sliding", following_view_width=10.0, show_x_axis_labels=False))


def stack(panels: list):
    return fl.SplitContainer(direction="column", items=[fl.SplitItem(proportion=1.0, content=p) for p in panels])


def row(items: list):
    return fl.SplitContainer(direction="row", items=[fl.SplitItem(proportion=w, content=p) for w, p in items])


def status_light(name: str, topic: str):
    return fl.IndicatorPanel(title=name, config=fl.IndicatorConfig(
        path=f"{topic}.level", style="background", font_size=14,
        rules=[fl.IndicatorRule(operator="=", raw_value="0", color=GREEN, label=f"{name}: OK"),
               fl.IndicatorRule(operator="=", raw_value="1", color=YELLOW, label=f"{name}: check"),
               fl.IndicatorRule(operator=">=", raw_value="2", color=RED, label=f"{name}: error")],
        fallback_color=GREY, fallback_label=f"{name}: no data"))


def button(title: str, service: str, payload: str, text: str, color: str, tooltip: str):
    return fl.ServiceCallPanel(title=title, config=fl.ServiceCallConfig(
        service_name=service, request_payload=payload, button_text=text, button_color=color,
        button_tooltip=tooltip, layout="horizontal", editing_mode=False, timeout_seconds=10.0))


def main():
    cfg = os.path.join(get_package_share_directory("rwrumi_joint_sensors"), "config", "glove_v9e.yaml")
    glove_names = GloveModel.from_file(cfg).names
    gi = {n: i for i, n in enumerate(glove_names)}
    oi = {n: i for i, n in enumerate(ORCA_JOINTS)}

    glove_tab, orca_tab = [], []
    for finger in FINGERS:
        joints = [n for n in glove_names if n.startswith(finger + "_")]
        glove_tab.append(finger_plot(finger, [
            *[series("/umi/glove/joint_states", gi[j], f"{j} glove", joint_color(j)) for j in joints],
            *[series("/umi/orca/joint_command", oi[j], f"{j} ORCA cmd", joint_color(j), "dotted", 1.0) for j in joints],
        ], f"{finger}: glove (solid) / ORCA command (dotted)"))
        orca_tab.append(finger_plot(finger, [
            *[series("/umi/orca/joint_command", oi[j], f"{j} cmd", joint_color(j)) for j in joints],
            *[series("/umi/orca/joint_states", oi[j], f"{j} measured", joint_color(j), "dashed") for j in joints],
        ], f"{finger}: ORCA command (solid) / measured (dashed)"))

    raw_tab = stack([
        fl.PlotPanel(title="Joint sensors, raw ADC (0-4095)", config=fl.PlotConfig(
            paths=[fl.PlotSeries(value="/umi/glove/raw.rotary", array_expansion="byIndex", label="raw",
                                 timestamp_method="receiveTime")],
            show_legend=True, legend_display="left", time_window_mode="sliding", following_view_width=10.0,
            min_y_value=0, max_y_value=4095)),
        fl.PlotPanel(title="Fingertip force sensors, raw ADC (thumb, index, middle, ring, pinky)", config=fl.PlotConfig(
            paths=[fl.PlotSeries(value="/umi/glove/raw.force", array_expansion="byIndex", label="force",
                                 timestamp_method="receiveTime")],
            show_legend=True, legend_display="left", time_window_mode="sliding", following_view_width=10.0)),
    ])

    status_tab = row([
        (0.5, fl.DiagnosticsSummaryPanel(title="All status", config=fl.DiagnosticsSummaryConfig(
            topic_to_render="/diagnostics", sort_by_level=True, seconds_until_stale=3.0))),
        (0.5, stack([
            fl.RawMessagesPanel(title="Glove raw", config=fl.RawMessagesConfig(topic_path="/umi/glove/raw")),
            fl.RawMessagesPanel(title="ORCA command", config=fl.RawMessagesConfig(topic_path="/umi/orca/joint_command")),
        ])),
    ])

    help_md = """### Glove -> ORCA
1. **Zero the glove**: fingers straight and together, thumb at rest (ORCA's zero pose), then press **Zero glove**.
   The glove also zeroes itself on the first second of data after start.
2. The digital ORCA in the 3D view follows the glove right away.
3. **Physical ORCA** (only with `orca:=true`, after calibrating it once with orca_core's `scripts/calibrate.py`):
   press **Enable ORCA**. It starts from where it is and follows at a limited speed.
   **Disable ORCA** turns the torque off (the fingers go limp).

The ghost "ORCA measured" layer in the 3D panel (off by default) shows the physical hand's pose.
"""

    three_d = fl.ThreeDeePanel(title="Glove v9e + ORCA v2", config=fl.ThreeDeeConfig(
        follow_tf="umi_base",
        camera_state=fl.ThreeDeeCameraState(distance=0.7, phi=55.0, theta_offset=210.0, perspective=True,
                                            target_offset=(0.09, 0.12, 0.0)),
        scene=fl.BaseRendererSceneSettings(transforms=fl.BaseRendererTransforms(
            show_label=False, axis_size=0.01, visible=False)),
        layers={
            "grid": fl.BaseRendererGridLayerSettings(
                label="Grid", frame_id="umi_base", size=0.6, divisions=12, color="#9e9e9e55",
                position=(0.09, 0.12, -0.09), order=0),
            "glove": fl.BaseRendererUrdfLayerSettings(
                label="Glove v9e", source_type="topic", topic="/umi/glove/model/robot_description", order=1),
            "orca": fl.BaseRendererUrdfLayerSettings(
                label="ORCA (command)", source_type="topic", topic="/umi/orca/model/robot_description", order=2),
            "orca_measured": fl.BaseRendererUrdfLayerSettings(
                label="ORCA measured (physical hand)", source_type="topic",
                topic="/umi/orca/model/robot_description", frame_prefix="measured/",
                control_mode="jointStates", joint_states_topic="/umi/orca/joint_states",
                opacity=0.35, visible=False, order=3),
        },
        topics={
            "/umi/camera/color/camera_info": fl.BaseRendererCameraTopicSettings(
                visible=True, distance=0.12, color="#29b6f6"),
        },
    ))

    color = fl.ImagePanel(title="Camera (color)", config=fl.ImageConfig(image_mode=fl.ImageModeConfig(
        image_topic="/umi/camera/color/image_raw/compressed", calibration_topic="/umi/camera/color/camera_info")))
    depth = fl.ImagePanel(title="Camera (depth, mm)", config=fl.ImageConfig(image_mode=fl.ImageModeConfig(
        image_topic="/umi/camera/depth/image_raw", color_mode="colormap", color_map="turbo",
        min_value=0.0, max_value=1500.0)))

    controls = row([
        (1.0, button("Glove", "/umi/glove/zero", "{}", "Zero glove", "#1565c0",
                     "Hold the glove in ORCA's zero pose, then press")),
        (1.0, button("ORCA", "/umi/orca/enable", '{"data": true}', "Enable ORCA", GREEN,
                     "Torque on: the physical ORCA follows the glove")),
        (1.0, button("ORCA", "/umi/orca/enable", '{"data": false}', "Disable ORCA", RED,
                     "Torque off: the fingers go limp")),
    ])
    lights = row([(1.0, status_light("Glove", "/umi/glove/status")),
                  (1.0, status_light("Teleop", "/umi/teleop/status")),
                  (1.0, status_light("ORCA", "/umi/orca/status"))])
    tabs = fl.TabContainer(selected_tab_index=0, tabs=[
        fl.TabItem(title="Glove angles", content=stack(glove_tab)),
        fl.TabItem(title="ORCA tracking", content=stack(orca_tab)),
        fl.TabItem(title="Raw sensors", content=raw_tab),
        fl.TabItem(title="Status", content=status_tab),
        fl.TabItem(title="Help", content=fl.MarkdownPanel(title="Help", config=fl.MarkdownConfig(
            render_mode="static", markdown=help_md))),
    ])

    layout = fl.Layout(content=row([
        (0.58, fl.SplitContainer(direction="column", items=[
            fl.SplitItem(proportion=0.62, content=three_d),
            fl.SplitItem(proportion=0.38, content=row([(0.5, color), (0.5, depth)])),
        ])),
        (0.42, fl.SplitContainer(direction="column", items=[
            fl.SplitItem(proportion=0.09, content=controls),
            fl.SplitItem(proportion=0.07, content=lights),
            fl.SplitItem(proportion=0.84, content=tabs),
        ])),
    ]))
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        f.write(layout.to_json())
    print(f"wrote {os.path.normpath(OUT)}")


if __name__ == "__main__":
    main()
