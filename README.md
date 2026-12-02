# RWRUMI

**Team 4 · [Real World Robotics (RWR)](https://rwr.ethz.ch/) · Task X: UMI for the ORCA hand v2**
Project page: **https://erhell.github.io/RWRUMI/**

This README is the working guide for Team 4: how the repository is structured, how to set
up the environment, and how we add code and files.

> **Status:** OAK-D Pro driver and AprilTag localization working ([section 7](#7-camera-and-localization)).
> Glove v9e → ORCA v2 teleoperation in one RViz window (both hands, camera, control panel),
> built and tested without hardware ([section 8](#8-glove--orca-teleoperation)).
> Next: first run on the hardware.

---

## 1. Setup (once per machine)

We use **ROS 2 Humble from [RoboStack](https://robostack.github.io)** inside a `mamba`
environment. Don't install ROS from apt, and don't use Docker.

```bash
# 1. Install mamba: Miniforge (https://github.com/conda-forge/miniforge) or micromamba
#    (micromamba users: replace `mamba` with `micromamba` everywhere)

# 2. Clone, with the ORCA driver orca_core next to it (environment.yml installs it from there)
git clone https://github.com/erhell/RWRUMI.git
git clone https://github.com/orcahand/orca_core.git external/orca_core
git -C external/orca_core checkout e7a8540
cd RWRUMI

# 3. Create the environment from environment.yml
mamba env create -f environment.yml

# 4. Build
mamba activate rwrumi
colcon build --symlink-install
```

Our machines: Ubuntu 26.04 and macOS (Apple silicon). The environment uses Python 3.12.

## 2. Daily workflow

```bash
cd RWRUMI
mamba activate rwrumi
export ROS_DOMAIN_ID=4                                # our team's ID on the lab network
git pull
mamba env update -f environment.yml --prune           # only if environment.yml changed
colcon build --symlink-install                        # always from the repo root
source install/setup.zsh                              # or install/setup.bash
```

## 3. Repository structure

```text
RWRUMI/
├── README.md                this guide
├── docs/index.html          project page (GitHub Pages), same content as this README
├── environment.yml          the shared environment (ROS 2 + all dependencies)
├── .gitignore
├── CAD/                     glove CAD (STEP) and its build scripts
├── firmware/                Arduino sketch of the glove's XIAO sensor hub
└── src/                     all ROS 2 packages
    ├── rwrumi_description/  glove + ORCA models: URDF, meshes (incl. files copied from ORCA)
    │   ├── urdf/            glove_v9e.urdf, orca_v2_right.urdf (generated)
    │   ├── meshes/
    │   ├── config/          frames.yaml: where the ORCA sits in the glove
    │   ├── scripts/         build_models.py: generates urdf/ and meshes/
    │   ├── LICENSE.orca     ORCA's license for the copied files
    │   └── SOURCE.md        where copied files come from + what we changed
    ├── rwrumi_interfaces/   custom messages (GloveRaw.msg)
    ├── rwrumi_camera/       OAK-D Pro driver
    ├── rwrumi_joint_sensors/ glove sensor hub driver (XIAO over USB)
    ├── rwrumi_teleop/       glove → ORCA retargeting
    ├── rwrumi_orca/         physical ORCA driver + one-time calibration
    ├── rwrumi_viz/          supervisor (starts/stops the parts), Foxglove bridge + layout
    ├── rwrumi_rviz/         RViz panel "RWRUMI control" (C++)
    ├── rwrumi_tactile/
    ├── rwrumi_pose/         global + relative pose estimation
    ├── rwrumi_recorder/     recording + bag → HDF5 export
    └── rwrumi_bringup/      launch files, configs, RViz setup
```

| Package | Content | Status |
|---|---|---|
| `rwrumi_description` | glove v9e + ORCA v2 URDF and meshes, camera frames | working |
| `rwrumi_interfaces` | custom `.msg` / `.srv` (`GloveRaw`) | working |
| `rwrumi_camera` | OAK-D Pro: color (+ JPEG), aligned depth, calibration, IMU | working |
| `rwrumi_joint_sensors` | glove sensor hub: raw readings, joint angles, zeroing | tested with demo data, not yet on the glove |
| `rwrumi_teleop` | glove → ORCA joint commands | tested with demo data |
| `rwrumi_orca` | physical ORCA driver, one-time calibration | tested with orca_core's simulated hand only |
| `rwrumi_viz` | supervisor (start/stop parts, STOP ALL), Foxglove bridge (foxglove-sdk) + layout | tested without hardware |
| `rwrumi_rviz` | RViz panel: parts, Zero glove, ORCA buttons, STOP ALL | tested without hardware |
| `rwrumi_tactile` | tactile sensor driver | planned |
| `rwrumi_pose` | AprilTag global + relative pose | working, not yet tested with a printed tag |
| `rwrumi_recorder` | recording + export | planned |
| `rwrumi_bringup` | launch files, configs | camera + localization, teleoperation |

## 4. How we add things

**A new ROS package**
```bash
cd src
ros2 pkg create --build-type ament_python rwrumi_<name>   # Python nodes
ros2 pkg create --build-type ament_cmake  rwrumi_<name>   # messages, URDF/mesh-only packages
```
- Every package lives directly in `src/` and starts with `rwrumi_`.
- List everything it uses in its `package.xml` (`<depend>`, `<exec_depend>`).
- Add the package to the structure above in the same pull request.

**A new dependency (library, ROS package, tool)**
- Add it to `environment.yml` (RoboStack / conda-forge name, e.g. `ros-humble-<name>`;
  pip-only packages under a `pip:` section), then run
  `mamba env update -f environment.yml --prune` and commit the file.
- Never `mamba install` or `pip install` by hand: your teammates wouldn't get it.

**Files from ORCA**
- Copy only the files you need from
  [`orcahand/orcahand_description`](https://github.com/orcahand/orcahand_description)
  into `src/rwrumi_description/` (`urdf/` or `meshes/`). No submodule.
- Note the source (repo, commit, path) and every change you make in `SOURCE.md`.
- Keep `LICENSE.orca` next to the copied files (ORCA is MIT-licensed).
- Current source version: `orcahand_description` commit `78580a5`, folder `v2/`, right hand.
  The URDFs and meshes are generated by `src/rwrumi_description/scripts/build_models.py`
  (see `SOURCE.md` for how to rerun it); don't edit them by hand.

**Referencing files in code**
- Always by package name, never by path:
  `package://rwrumi_description/meshes/…` in URDF, `FindPackageShare('rwrumi_description')`
  in launch files, `get_package_share_directory('rwrumi_description')` in Python.

## 5. Conventions

| What | Rule |
|---|---|
| Packages | `rwrumi_<name>`, all in `src/` |
| Topics | under `/umi`, e.g. `/umi/joint_states`, `/umi/tactile` |
| Frames | [REP 105](https://www.ros.org/reps/rep-0105.html): `world` → `umi_base` → hand links |
| Joint / link names | readable names (`index_mcp`, …), not ORCA's generated ones |
| ROS network | `ROS_DOMAIN_ID=4` |
| Recordings | `rosbag2` with MCAP (`ros2 bag record -s mcap`) |

## 6. Git workflow

- `main` only changes through pull requests. Work on a branch:
  `feature/<topic>` or `setup/<topic>`.
- Never commit `build/`, `install/` or `log/` (already in `.gitignore`).
- Commit `environment.yml` whenever you change it.
- If your PR adds, moves or removes a package, or settles an open decision, update this
  README and `docs/index.html` in the same PR.

## 7. Camera and localization

The OAK-D Pro gives color, depth aligned to color, and IMU. AprilTags (36h11) define a metric
world frame, so the pose recovers immediately whenever a known tag is back in view.

**Before the first run:** print a 36h11 tag, measure the side of its **black square**, and enter
the ID and size in `src/rwrumi_bringup/config/tag_map.yaml`. Every position scales with this size.

```bash
ros2 launch rwrumi_bringup camera_localization.launch.py rviz:=true
ros2 service call /umi/pose/set_anchor std_srvs/srv/Trigger   # zero the relative pose, e.g. at episode start
```

Launch arguments: `fps` (default 15, use 30 on USB 3), `ir_dot_intensity` (0.0 to 1.0, default off,
helps depth on plain surfaces), `mxid`, `tag_map`, `rviz`.

| Topic | Type | Content |
|---|---|---|
| `/umi/camera/color/image_raw` | `sensor_msgs/Image` | 960 × 540 BGR |
| `/umi/camera/depth/image_raw` | `sensor_msgs/Image` | depth in mm, aligned to color, same stamp |
| `/umi/camera/{color,depth}/camera_info` | `sensor_msgs/CameraInfo` | factory calibration |
| `/umi/camera/imu` | `sensor_msgs/Imu` | raw accelerometer + gyroscope, 200 Hz |
| `/umi/pose/camera` | `geometry_msgs/PoseStamped` | camera in `world`; also on TF |
| `/umi/pose/relative` | `geometry_msgs/PoseStamped` | camera relative to the anchor |
| `/umi/pose/status` | `diagnostic_msgs/DiagnosticStatus` | `ok`, `no_tags`, `unknown_tags`, `ambiguous`, `high_error` |
| `/umi/pose/debug_image` | `sensor_msgs/Image` | detections drawn on the image |

- No pose is published while no known tag is visible, so check `/umi/pose/status` when recording.
- The first valid pose becomes the anchor until `set_anchor` is called.
- Run the pose tests with `cd src/rwrumi_pose && python -m pytest test`.

## 8. Glove → ORCA teleoperation

The glove's 16 joint sensors drive the ORCA hand: the digital one in the viewer always, the
physical one once you enable it. One RViz window opens:

- **Middle**: the glove and the digital ORCA (the command) side by side and, once the ORCA driver
  runs, the physical hand's measured pose as a see-through ORCA on top of the digital one.
- **Right**: the camera's color and depth images.
- **Left, panel "RWRUMI control"** (RViz's *Displays* is the tab behind it):
  - *Parts*: one row per part (glove, glove → ORCA, camera, AprilTag localization, ORCA driver)
    with a status light and Start/Stop;
  - *Glove*: **Zero glove**;
  - *ORCA hand*: *Enable ORCA*, *Disable ORCA*;
  - **STOP ALL**.

```text
XIAO (USB) ─► glove ─► /umi/glove/joint_states ─► glove_to_orca ─► /umi/orca/joint_command ─► orca ─► ORCA hand
                 └─► /umi/glove/raw                                                    /umi/orca/joint_states ◄┘
OAK-D ─► oakd ─► /umi/camera/...
supervisor: starts/stops the parts, /umi/control/...  ◄── RViz panel "RWRUMI control"
```

**Start**
```bash
ros2 launch rwrumi_bringup teleop.launch.py                          # glove + camera, digital ORCA
ros2 launch rwrumi_bringup teleop.launch.py glove_demo:=true camera:=false   # no hardware at all
ros2 launch rwrumi_bringup teleop.launch.py orca:=true               # + the physical ORCA driver (starts disabled)
```
`camera`, `localization` and `orca` only choose which parts start right away: every part can be
started and stopped later in the panel (a stopped camera frees the USB device). *Stop* on a part
is like Ctrl+C for that node; the ORCA driver turns the torque off when it stops. **STOP ALL**
stops every part (the ORCA first) and keeps the window. Closing RViz, or Ctrl+C in the launch
terminal, stops everything and ends the launch. On macOS, RViz may report a crash
(`Ogre::CocoaWindow`) while it closes; that is RViz itself and does not affect the launch.
RViz keeps a rearranged window with Ctrl+S (into `src/rwrumi_bringup/rviz/teleop.rviz`);
`python src/rwrumi_bringup/scripts/make_teleop_rviz.py` writes the default again.

Foxglove instead of RViz: `viewer:=foxglove`, then open [Foxglove](https://foxglove.dev/download)
→ *Open connection* → *Foxglove WebSocket* → `ws://localhost:8765`, and import the layout
`src/rwrumi_viz/config/teleop_layout.json` (*Layouts* → *Import from file*; needs a recent
Foxglove version; it adds plots of every joint). There is no panel then; the parts are started and
stopped with `ros2 service call /umi/control/<part>/start std_srvs/srv/Trigger` (and `stop`,
`/umi/control/stop_all`).

Launch arguments: `glove_demo`, `glove_port` (empty: find the XIAO), `camera`, `fps`,
`localization` (AprilTags; then TF `world` → `umi_base`), `orca`, `orca_mock`, `orca_port`,
`viewer` (`rviz`, `foxglove`, `none`), `orca_placement` (`side`: the ORCA beside the glove,
`overlay`: inside it on the shared joint axes).

**Zeroing the glove.** The glove's angles are its own joint angles, measured from a zero pose:
ORCA's zero pose, fingers straight and together, thumb at rest. The glove zeroes itself on the
first second after it starts; to set the zero again, hold the pose and press **Zero glove** (or
`ros2 service call /umi/glove/zero std_srvs/srv/Trigger`). From the zero, each joint only shifts:
the degrees come from the sensor's own scale (330° over the ADC range, 4:1 gear on the middle and
ring MCP), not from a mapping onto the ORCA's ranges. The ORCA gets the same angles, kept within
its joint limits. The thumb's last piece (`thumb_dip`) has no sensor: it is fixed at a 30° bend on
the glove, and the glove reports 30°. Channels, directions and gears are in
`src/rwrumi_joint_sensors/config/glove_v9e.yaml`.

**The physical ORCA.** The driver uses the provided orca_core (`../external/orca_core`, see
`environment.yml`) with its own model files: `orca_core/models/v2/orcahand-right/config.yaml` and
the `calibration.yaml` next to it, which orca_core's calibration script writes. Calibrate the hand
once with orca_core's script (drives every joint, the wrist too, into its stops):
```bash
cd ../external/orca_core
python scripts/calibrate.py orca_core/models/v2/orcahand-right/config.yaml
```
The driver refuses to start without that file and never calibrates by itself. It starts
**disabled** (torque untouched); *Enable ORCA* in the panel (it asks first; or
`ros2 service call /umi/orca/enable std_srvs/srv/SetBool "{data: true}"`) makes it follow the
glove, starting from where it is, at most 150 °/s. *Disable ORCA* turns the torque off. The
wrist is held at 0°.

| Topic | Type | Content |
|---|---|---|
| `/umi/glove/raw` | `rwrumi_interfaces/GloveRaw` | raw 12-bit readings: 16 joint sensors, 5 fingertip force sensors |
| `/umi/glove/joint_states` | `sensor_msgs/JointState` | glove angles (rad, ORCA joint names), from the zero pose |
| `/umi/orca/joint_command` | `sensor_msgs/JointState` | ORCA targets (rad, 17 joints), only while glove data arrives |
| `/umi/orca/joint_states` | `sensor_msgs/JointState` | the physical ORCA's measured angles |
| `/umi/{glove,teleop,orca}/status` | `diagnostic_msgs/DiagnosticStatus` | also on `/diagnostics` |
| `/umi/control/parts` | `diagnostic_msgs/DiagnosticArray` | the supervisor's parts: running or not, their status |
| `/umi/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG, only while subscribed |

| Service | Type | |
|---|---|---|
| `/umi/glove/zero` | `std_srvs/Trigger` | the pose held now becomes ORCA's zero pose (0° for every joint) |
| `/umi/orca/enable` | `std_srvs/SetBool` | `true`: follow the glove, `false`: torque off |
| `/umi/control/<part>/{start,stop}`, `/umi/control/stop_all` | `std_srvs/Trigger` | parts: `glove`, `teleop`, `camera`, `localization`, `orca` |

Tests: `python -m pytest src/rwrumi_joint_sensors/test src/rwrumi_teleop/test src/rwrumi_orca/test src/rwrumi_viz/test`
(after `source install/setup.bash`). The panel is `src/rwrumi_rviz/src/control_panel.cpp`, the
supervisor `src/rwrumi_viz/rwrumi_viz/supervisor.py`; the launch file lists the parts. The RViz
window is generated by `src/rwrumi_bringup/scripts/make_teleop_rviz.py`, the Foxglove layout by
`src/rwrumi_viz/scripts/make_layout.py`.

## Open decisions

- [x] Camera: OAK-D Pro
- [ ] Tracking without visible tags (visual-inertial odometry / SLAM)
- [ ] Object detection model and output format
- [x] Joint sensors: Bourns 3382H rotary sensors on the glove, XIAO sensor hub over USB
- [x] Glove calibration: zero pose + the sensors' own scale (no mapping onto the ORCA's ranges)
- [ ] Tactile sensor hardware and message format
- [ ] Dataset format (episode structure, sampling rate)

## Links

- Course: [Real World Robotics](https://rwr.ethz.ch/)
- ORCA hand: [orcahand.com](https://orcahand.com) ·
  [`orcahand_description`](https://github.com/orcahand/orcahand_description) (MIT)
- [RoboStack](https://robostack.github.io) · [ROS 2 Humble docs](https://docs.ros.org/en/humble/)
