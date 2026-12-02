#!/usr/bin/env python3
"""Writes rviz/teleop.rviz: the one RViz window of teleop.launch.py.

    python src/rwrumi_bringup/scripts/make_teleop_rviz.py      (in the rwrumi env)

Left: the "RWRUMI control" panel (rwrumi_rviz), with RViz's Displays as a tab behind it.
Middle: the glove and the ORCA side by side (the ORCA's measured pose see-through on top of it).
Right: the camera's color and depth images.

RViz opens every panel and image pane as a floating window unless the config's
"QMainWindow State" (Qt's saved dock layout) says where it docks. That state is made here by
building the same docks, with the same names, in an offscreen Qt window and saving its layout.
"""
import os
import sys

import yaml

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from python_qt_binding.QtCore import Qt  # noqa: E402
from python_qt_binding.QtWidgets import QApplication, QDockWidget, QMainWindow, QWidget  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rviz", "teleop.rviz")
WINDOW = dict(X=0, Y=32, Width=1512, Height=905)      # a 14" MacBook screen; RViz keeps changes with Ctrl+S
LEFT_W, RIGHT_W = 370, 400
CONTROL, DISPLAYS, COLOR, DEPTH = "RWRUMI control", "Displays", "Camera color", "Camera depth"


def window_state() -> str:
    app = QApplication.instance() or QApplication(sys.argv[:1])
    win = QMainWindow()
    win.setCentralWidget(QWidget())
    win.addToolBar("Tools").setObjectName("Tools")

    def dock(name, area):
        d = QDockWidget(name)
        d.setObjectName(name)   # RViz names its docks after the panel / display
        d.setWidget(QWidget())
        win.addDockWidget(area, d)
        return d

    control = dock(CONTROL, Qt.LeftDockWidgetArea)
    displays = dock(DISPLAYS, Qt.LeftDockWidgetArea)
    win.tabifyDockWidget(control, displays)
    color = dock(COLOR, Qt.RightDockWidgetArea)
    depth = dock(DEPTH, Qt.RightDockWidgetArea)
    win.splitDockWidget(color, depth, Qt.Vertical)
    win.resize(WINDOW["Width"], WINDOW["Height"])
    win.show()
    app.processEvents()
    control.raise_()
    win.resizeDocks([control, color], [LEFT_W, RIGHT_W], Qt.Horizontal)
    win.resizeDocks([color, depth], [WINDOW["Height"] // 2, WINDOW["Height"] // 2], Qt.Vertical)
    app.processEvents()
    return bytes(win.saveState().toHex()).decode()


def topic(name, latched=False):
    return {"Value": name, "Depth": 1 if latched else 2,
            "Durability Policy": "Transient Local" if latched else "Volatile",
            "History Policy": "Keep Last", "Reliability Policy": "Reliable" if latched else "Best Effort"}


def robot(name, description_topic, alpha=1.0, prefix=None):
    d = {"Class": "rviz_default_plugins/RobotModel", "Enabled": True, "Name": name,
         "Description Source": "Topic", "Description Topic": topic(description_topic, latched=True),
         "Visual Enabled": True, "Collision Enabled": False, "Alpha": alpha}
    if prefix:
        d["TF Prefix"] = prefix
    return d


def config() -> dict:
    return {
        "Panels": [
            {"Class": "rwrumi_rviz/ControlPanel", "Name": CONTROL},
            {"Class": "rviz_common/Displays", "Name": DISPLAYS, "Help Height": 0,
             "Property Tree Widget": {"Expanded": None, "Splitter Ratio": 0.55}},
        ],
        "Visualization Manager": {
            "Class": "",
            "Displays": [
                {"Class": "rviz_default_plugins/Grid", "Enabled": True, "Name": "Grid (5 cm)", "Cell Size": 0.05,
                 "Plane Cell Count": 14, "Reference Frame": "<Fixed Frame>", "Color": "110; 110; 110",
                 "Offset": {"X": 0.09, "Y": 0.13, "Z": -0.08}},
                robot("Glove v9e", "/umi/glove/model/robot_description"),
                robot("ORCA command", "/umi/orca/model/robot_description"),
                # posed by the physical hand's /umi/orca/joint_states; "No transform" until the driver runs
                robot("ORCA measured", "/umi/orca/measured/robot_description", alpha=0.35, prefix="measured"),
                {"Class": "rviz_default_plugins/TF", "Enabled": False, "Name": "TF frames", "Marker Scale": 0.15,
                 "Show Arrows": False, "Show Axes": True, "Show Names": False},
                {"Class": "rviz_default_plugins/Image", "Enabled": True, "Name": COLOR,
                 "Topic": topic("/umi/camera/color/image_raw")},
                {"Class": "rviz_default_plugins/Image", "Enabled": True, "Name": DEPTH, "Normalize Range": False,
                 "Min Value": 0, "Max Value": 1500, "Topic": topic("/umi/camera/depth/image_raw")},
            ],
            "Enabled": True,
            "Global Options": {"Background Color": "40; 42; 48", "Fixed Frame": "umi_base", "Frame Rate": 30},
            "Name": "root",
            "Tools": [{"Class": "rviz_default_plugins/MoveCamera"}, {"Class": "rviz_default_plugins/FocusCamera"}],
            "Transformation": {"Current": {"Class": "rviz_default_plugins/TF"}},
            "Value": True,
            "Views": {"Current": {"Class": "rviz_default_plugins/Orbit", "Name": "Current View",
                                  "Target Frame": "<Fixed Frame>", "Focal Point": {"X": 0.09, "Y": 0.12, "Z": 0.0},
                                  "Distance": 0.62, "Pitch": 0.65, "Yaw": 4.2, "Near Clip Distance": 0.01},
                      "Saved": None},
        },
        "Window Geometry": {**WINDOW, "QMainWindow State": window_state(),
                            "Hide Left Dock": False, "Hide Right Dock": False,
                            **{name: {"collapsed": False} for name in (CONTROL, DISPLAYS, COLOR, DEPTH)}},
    }


def main():
    text = yaml.safe_dump(config(), sort_keys=False, width=200)
    with open(OUT, "w") as f:
        f.write("# The one RViz window of teleop.launch.py. Generated by scripts/make_teleop_rviz.py;\n"
                "# a layout changed in RViz and saved with Ctrl+S is kept here too.\n" + text)
    print(f"wrote {os.path.normpath(OUT)}")


if __name__ == "__main__":
    main()
