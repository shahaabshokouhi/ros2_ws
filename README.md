# ros2_ws — multi-robot SLAM, mapping and navigation for JetRacer robots

ROS 2 Humble workspace for Shahab Shokouhi's multi-agent SLAM research. Each
robot (a JetRacer with a RealSense D435i) runs ORB-SLAM3 through the node in
this workspace. Robots can share maps with each other, build an occupancy grid
from depth, and navigate with Nav2. An Isaac Sim stand-in runs the same stack
on a simulated car.

The SLAM library itself, including all multi-robot map sharing, lives in the
companion repository **ORB_SLAM3**: `~/ORB_SLAM3`
([github.com/shahaabshokouhi/ORB_SLAM3](https://github.com/shahaabshokouhi/ORB_SLAM3/tree/master)).
Its README explains the library, the multi-robot methods and their `MA_NEW_*`
settings, the build scripts and the offline evaluation harness. Both repos
have their work on their main branch (ORB_SLAM3: **`master`**, ros2_ws: **`main`**). Always pull and rebuild **both**
on every machine: a robot running an older message layout or library silently
drops the other robots' messages.

---

## Contents

1. [What do I run? (recipes)](#1-what-do-i-run-recipes)
2. [One-time setup](#2-one-time-setup)
3. [Scripts reference](#3-scripts-reference)
4. [Launch files reference](#4-launch-files-reference)
5. [SLAM node parameters](#5-slam-node-parameters)
6. [Topics and frames](#6-topics-and-frames)
7. [How the occupancy grid works](#7-how-the-occupancy-grid-works)
8. [How navigation works](#8-how-navigation-works)
9. [How the Isaac Sim stand-in works](#9-how-the-isaac-sim-stand-in-works)
10. [Multi-robot simulation, step by step](#10-multi-robot-simulation-step-by-step)
11. [Packages and files](#11-packages-and-files)
12. [Troubleshooting](#12-troubleshooting)

For the real three-robot Vicon test in `~/robot_test_manual.pdf`, see
[`docs/real_robot_test_vicon.md`](docs/real_robot_test_vicon.md) and use
`./record_robot_test.sh` on the base station to include Vicon ground truth in
the run's result bag.

---

## 1. What do I run? (recipes)

All commands run from `~/workspaces/ros2_ws`. "Robot" means the Jetson on the
car; "PC" means the desktop. Scripts that launch ROS rebuild the package they
need first.

| I want to… | On the robot | On the PC |
|---|---|---|
| Run SLAM on one robot | `./run_slam.sh` | `./run_rviz.sh <agent>` to watch |
| Run the multi-robot keyframe-sharing method (the research method) | `./run_slam.sh` (the default, same as `--method new`) on **every** robot | |
| Run the original map-point-sharing method | `./run_slam.sh --method hq-mpshare` on every robot | |
| Get an occupancy grid for planning | `./run_slam.sh --grid` | `./run_rviz.sh <agent>` |
| Drive one robot from the PC keyboard | `./run_slam.sh --teleop` | `./run_teleop.sh <agent>` (opens RViz too) |
| Send one robot to a point (Nav2) | `./run_slam.sh --nav` (add `--teleop` to also see its camera) | `./run_rviz.sh <agent>`, then the **2D Goal Pose** button |
| Same, but navigate on wheel odometry | `./run_slam.sh --nav-wheels` | same |
| Save keyframes for offline reconstruction | `./run_slam.sh --save` | |
| Drive with a gamepad (no SLAM) | `./run_joystick.sh` | |
| Follow Vicon waypoints | `./run_controller.sh` | |
| Fix a wedged RealSense ("Frames didn't arrive") | `./reset_camera.sh` | |
| Drive several simulated robots with Nav2, giving each its goals by hand | — | `./run_ma_sim_nav.sh` (Isaac window + one RViz per robot; report in `~/result/ma_nav/…`, step by step in [§10](#10-multi-robot-simulation-step-by-step)) |
| Test several robots in simulation and score them against ground truth | — | `./run_ma_sim_test.sh` (report in `~/result/ma_sim/…`, step by step in [§10](#10-multi-robot-simulation-step-by-step)) |
| Explore with the trained policy in Isaac Sim (the lab) | — | `./run_isaac_explore.sh` (the newest policy; `--planner mmpf` etc. for the published methods; report in `~/result/ma_explore/isaac/…`) |
| Explore with real robots, planners on the PC | `./run_slam.sh --nav` (several robots: `--nav --ma-frames`) | `./run_robot_explore.sh <agent> [<agent> …]` |
| Explore with real robots, policy on each robot | `./run_slam.sh --explore` (a team: `--explore --team "a b c" --ma-frames`) | optional live view: `ros2 run ma_explore_ros robot_view --ros-args -p agents:="<agent>"` |
| Test the whole stack in Isaac Sim | — | terminal 1 `./run_isaac_sim.sh`; terminal 2 `./run_sim_slam.sh --nav --teleop`; then `ROS_DOMAIN_ID=31 ./run_rviz.sh sim` and/or `ROS_DOMAIN_ID=31 ./run_teleop.sh sim` |
| Evaluate the sharing method offline on recorded data | — | `~/ORB_SLAM3/eval/kf_sharing/run_replay.sh` ([its README](https://github.com/shahaabshokouhi/ORB_SLAM3/blob/master/eval/kf_sharing/README.md)) |

Every script explains itself, its options and the scripts that go with it: `./SCRIPT.sh --help`.
Flags can be combined, for example `./run_slam.sh --method new --grid --teleop`.
`--teleop` and `--nav` are **single-robot** features: they start the motor
driver and publish robot-specific frames. Use them on one robot at a time.

---

## 2. One-time setup

### Environment (`~/.bashrc` on every machine)

| Variable | Used by | Example | Meaning |
|---|---|---|---|
| `AGENT_NAME` | `run_slam.sh`, `run_joystick.sh`, `run_controller.sh`, `run_rviz.sh` (default) | `agent_2` / `shahab` | This robot's name. It prefixes every per-robot topic (`/<agent>/…`) and is the SLAM node's name. Must be unique per robot. |
| `REALSENSE3_CONFIG` | `run_slam.sh` | `~/realsense3.yaml` | ORB-SLAM3 settings file with **this camera's** calibration (ORB-SLAM3 format: `File.version`, `Camera.type`). |
| `ORB_SLAM3_ROOT` | `run_slam.sh` | `~/ORB_SLAM3` | Where the ORB_SLAM3 repo is (for the vocabulary). |
| `ROS_DOMAIN_ID` | all ROS processes | `10` | All machines that should see each other use the same value. The simulation uses its own (31, see `SIM_DOMAIN`). |
| `RESULT_DIR` | `run_slam.sh --save` | `~/result` | Where `--save` writes its `slam_00N` dataset folders (default `~/result`). |
| `TRACKING_CPU`, `TRACKING_RTPRIO` | `run_slam.sh` | `5`, `80` | Optional: pin the tracking thread to one CPU core and give it real-time priority. |
| `SIM_DOMAIN` | `run_isaac_sim.sh`, `run_sim_slam.sh` | `31` (default) | ROS domain of the simulated robot, kept apart from the real robots. |

### Build

```bash
# 1. the SLAM library (see the ORB_SLAM3 README; first time: ./build.sh)
cd ~/ORB_SLAM3 && ./rebuild.sh
# 2. this workspace
cd ~/workspaces/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select orbslam3_msgs orb_slam3 jetracer jetracer_sim
```

`run_slam.sh` rebuilds `orb_slam3` itself each time. After a `git pull` that
changed messages (`src/orbslam3_msgs`), rebuild `orbslam3_msgs` too, on every
machine.

### Extra packages

| For | Install |
|---|---|
| Navigation (`--nav`) | `sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-diagnostic-updater` (on a robot the last one was missing and Nav2's lifecycle manager could not start) |
| Simulation (`jetracer_sim`) | `sudo apt install ros-humble-ackermann-msgs`; Isaac Sim with Isaac Lab, activated by `~/activate_isaaclab_ros2.sh` |
| Gamepad (`run_joystick.sh`) | `ros-humble-joy`, `ros-humble-robot-localization` |

If `apt install ros-humble-navigation2` fails with *libgoogle-glog-dev: Depends:
libunwind-dev … not installable*, LLVM's C++ library is in the way. Remove it
first (nothing in these repos uses it):
`sudo apt remove libc++-dev libc++-14-dev libunwind-14-dev`.

---

## 3. Scripts reference

### `run_slam.sh` — the robot's main entry point (ORB-SLAM3)

Builds the `orb_slam3` package and launches
`orb_slam3/launch/orb_slam3.launch.py` with the RealSense driver and the SLAM
node, plus whatever the flags add.

| Flag | Effect |
|---|---|
| *(none)* | RealSense + ORB-SLAM3 (RGB-D) + multi-robot map sharing with method `new` (keyframe sharing). |
| `--method M` | Multi-robot method: `new` (keyframe sharing, the current research method; the default) or `hq-mpshare` (share high-quality map points). Every robot in a run must use the same method. See the ORB_SLAM3 README. |
| `--imu` / `--imu-auto` / `--no-imu` | RGB-D-inertial (`--imu`), inertial only if the settings file has `IMU.T_b_c1` (`--imu-auto`), or plain RGB-D (`--no-imu`, the default; inertial initialisation drifts while standing still). |
| `--save` | Also save every keyframe's RGB, depth and final pose as a `slam_00N` dataset under `$RESULT_DIR` (default `~/result`), for offline reconstruction. |
| `--monitor`, `--monitor-rate HZ` | Also run the Jetson hardware monitor (`/<agent>/jetson/metrics`: CPU, GPU, RAM, power, temperatures), default 2 Hz. |
| `--grid` | Occupancy grid from depth for planning (`/<agent>/map`; a cropped, slower copy for other computers on `/<agent>/map_team`). See [§7](#7-how-the-occupancy-grid-works). |
| `--teleop` | Single robot: publish a small gray camera view (`/<agent>/orb_slam3/gray`, 320×240, 5 Hz, about 0.35 MB/s) and start the motor driver, so `run_teleop.sh` on the PC can drive the car. |
| `--nav` | Single robot: grid + Nav2 (car planner and controller) + motor driver; the robot's position comes from SLAM. Goals from RViz. See [§8](#8-how-navigation-works). |
| `--nav-wheels` | Like `--nav`, but the position comes from wheel odometry, corrected by SLAM. |
| `--no-bridge` | With `--nav`: after a tracking loss, hold the car until SLAM's new map merges back, instead of carrying on in a provisional map (below, [§8](#8-how-navigation-works)). |

Notes:

* `--teleop` and `--nav` start the motor driver (`jetracer` node, serial port
  `/dev/ttyACM0`) only if `run_joystick.sh` / `run_controller.sh` is not
  already running one. With `--nav` (SLAM pose) the script **refuses** to
  start while those scripts run, because their pose filter publishes the same
  frame SLAM does. Stop them first, or use `--nav-wheels`.
* `--nav` waits a few seconds for the floor calibration (keep the floor in
  view). Until then Nav2 prints `Timed out waiting for transform … odom`,
  which is normal.
* Any `MA_NEW_*` environment variable is passed to the SLAM node, for example
  `MA_NEW_VERBOSE=1 ./run_slam.sh --method new` (list in the ORB_SLAM3 README).

### `run_rviz.sh [AGENT [FRAME_PREFIX]]` — watch one robot (PC)

With a `FRAME_PREFIX` (several robots on one `/tf`, as in `run_ma_sim_nav.sh`) the
view uses that robot's frames (`<prefix>/map_nav`, …); the window is titled
`rviz_<agent>.rviz`.

Opens RViz with `robot_view.rviz`, filled in for the given agent (default
`$AGENT_NAME`). Fixed frame `map_nav`. It shows the occupancy grid, the
robot's pose and path, the camera view (with `--teleop`), the Nav2 plan, the
local costmap, the car's outline and the live obstacle scan. Some displays
start switched off (ORB-SLAM3 map points, global costmap). Its **2D Goal
Pose** button sends Nav2 goals: click the target, drag for the final heading.

Needs the robot's `ROS_DOMAIN_ID`. Most displays need `--grid` or `--nav` on
the robot; before the floor calibration, RViz reports that `map_nav` does not
exist.

### `run_teleop.sh AGENT [param:=value ...]` — keyboard driving (PC)

Opens RViz (`run_rviz.sh`) in the background and turns the terminal into a
keyboard controller (`ros2 run jetracer teleop`), publishing
`/<AGENT>/cmd_vel` at 20 Hz while you drive (nothing while no key is held, so
an open keyboard terminal does not fight Nav2). The robot needs `run_slam.sh --teleop` (or
`--nav`). Single robot only.

| Key | Action |
|---|---|
| `w` / `s` or ↑ / ↓ | forward / backward |
| `q` / `e` | forward while turning left / right |
| `z` / `c` | backward while turning left / right |
| `a` / `d` or ← / → | turn the front wheels only (a car cannot turn on the spot) |
| `space` or `x` | stop |
| `+` / `-` | faster / slower |
| `Ctrl-C` | stop the car and quit |

**Hold** the key: the command drops to zero 0.7 s after the last key press,
and the motor driver stops the car on its own after 1 s without commands
(e.g. if Wi-Fi drops). Parameters (as `param:=value`): `speed` (0.15 m/s),
`turn` (0.8 rad/s), `max_linear` (0.3), `max_angular` (1.5), `hold_timeout`
(0.7 s), `latch` (false; true = a key keeps its command until `space`).
Teleop goes straight to the motors: it is **not** stopped by Nav2's safety
gate, so it can always rescue a robot, also after a tracking loss. Keep your
hands off the keys while Nav2 drives.

### `run_isaac_sim.sh [options]` — the simulated robot (PC, terminal 1)

Runs `src/jetracer_sim/isaac/run_isaac.py` with Isaac Sim's own Python
(`~/activate_isaaclab_ros2.sh`) on domain `$SIM_DOMAIN` (31). The GUI opens
by default; the simulation starts playing once the terminal prints
`[jetracer_sim] running …`. See [§9](#9-how-the-isaac-sim-stand-in-works).

The window opens on a camera in the room's upper south-west corner, behind
the car's start. Five fixed views are in the viewport's camera menu (camera
icon, top left of the viewport), under `/World/SimViews`: `Top` (a flat plan
of the whole room, x to the right and y up, like RViz) and `Corner_NE`,
`Corner_NW`, `Corner_SW`, `Corner_SE` (upper corners looking at the room
centre; N = +y, E = +x). `Perspective` is the free camera again.

| Option | Default | Effect |
|---|---|---|
| `--headless` | off | no window |
| `--agent NAME` | `sim` | robot name (topic prefix) |
| `--usd FILE` | `~/Jetracer/jetracer3.usd` | scene |
| `--no-realtime` | off | run as fast as possible (default: paced to real time; images use the computer's clock) |
| `--plain-room` | off | leave the room as the `.usd` has it: bare walls, sun light, no ceiling (default: furnished for visual SLAM, see [§9](#9-how-the-isaac-sim-stand-in-works)) |
| `--light I` | 12000 | brightness of each of the 9 ceiling panels; with `--plain-room`: an even dome light (default 1000, 0 = none), without which the bare room is dark beyond ~1 m |
| `--max-steer RAD` | 0.59 | steering limit (the real car: 0.6) |
| `--width`, `--height` | 640, 480 | camera resolution (the ORB-SLAM3 settings assume 640×480) |
| `--agents N` | 1 | number of cars; with more than one they are copies named `<agent>_1 … <agent>_N`, each with its own camera and topics (used by `run_ma_sim_test.sh`) |
| `--poses "x,y,yaw;…"` | the scene's | start pose of each car (world frame, yaw in degrees) |
| `--gt-log DIR` | off | write `DIR/<agent>_gt.csv`: every simulation step, each car's true base pose and camera pose (optical frame), with the wall time |

### `run_sim_slam.sh [options]` — the robot's stack on the simulated car (PC, terminal 2)

Builds `orb_slam3`, `jetracer_sim`, `jetracer` and launches
`jetracer_sim/launch/sim.launch.py`: the same `orb_slam3.launch.py` the robot
uses, without the RealSense and motor drivers, plus a stand-in for the motor
driver. Start `run_isaac_sim.sh` first.

| Option | Effect |
|---|---|
| *(none)* | SLAM + occupancy grid |
| `--nav` | + Nav2 (position from SLAM), as `run_slam.sh --nav` |
| `--nav-wheels` | + Nav2 on "wheel odometry", which in the simulation is the true pose |
| `--teleop` | gray camera view for `run_teleop.sh` |
| `--no-grid` | no occupancy grid |
| `--agent NAME` | robot name (must match `run_isaac_sim.sh`) |

Then on the PC: `ROS_DOMAIN_ID=31 ./run_rviz.sh sim` and/or
`ROS_DOMAIN_ID=31 ./run_teleop.sh sim`.

### `run_ma_sim_test.sh` — multi-robot test in simulation, with a report (PC)

```bash
./run_ma_sim_test.sh [--spec FILE] [--method new|hq-mpshare] [--name NAME] [--gui] [--settle S] [--no-report]
```

One command runs a complete, repeatable multi-robot test and scores it against
the simulator's ground truth (about 6 minutes for the default test):

1. Isaac Sim starts with several JetRacers (default: three, `sim_1…sim_3`) at
   their start poses in the furnished room, logging every car's true pose.
2. Each car gets its own SLAM stack (`sim.launch.py`, the chosen method, the
   occupancy grid), all in one ROS domain (31) so they share maps.
3. `route_driver` drives every car along the spec's route with pure pursuit on
   its TRUE pose, so every run drives exactly the same motion whatever SLAM
   does. The default spec (`src/jetracer_sim/config/ma_room_loop3.json`) is one
   13 m loop through the free band of the room, cars a third of a lap apart
   (constant spacing, so they never meet), 1.5 laps at 0.15 m/s.
4. After driving and `--settle` seconds (default 20) for sharing to finish,
   the SLAM nodes are stopped with Ctrl-C, so each runs its final optimisation
   and writes its keyframes and map points (`MA_NEW_EVAL_DIR`).
5. `src/jetracer_sim/eval/ma_report.py` scores the run and writes the report.

Every test writes a new folder, `~/result/ma_sim/<date>_<time>_<name>_<method>/` (or
`$MA_RESULT_DIR/…`); earlier results are never overwritten. It holds:

| Path | Content |
|---|---|
| `report.html`, `report.pdf` | the report: figures and tables below |
| `metrics.json` | every number in the report |
| `figures/` | route overview, path vs ground truth per robot, accuracy summary, alignment error over time, placement of received keyframes, coverage (own vs integrated map, per robot and summary), each robot's map in 3D and from above (points and keyframes coloured by the robot they came from) |
| `tables/` | per-keyframe, live-pose, alignment and placement errors (CSV) |
| `raw/` | everything needed to re-score or analyse further: the spec, `gt/<robot>_gt.csv` (truth every step), `<robot>/eval/*.csv` (keyframes, map points with their origin robot, alignments, match verifications, timing, costs), `online/<robot>_online.csv` (the live SLAM pose), all logs, software versions (`env.txt`) |

What is measured:

* **Own path**, per robot: final keyframes **fitted** to the true camera path
  (ATE, shape only); the same keyframes **anchored** at the first keyframe's
  true pose (adds drift since the start); the **live** pose the robot drove on
  (rear axle, 2D, fitted).
* **Merging**, per host robot holding a peer's map: when the maps were first
  aligned; every logged map-to-map transform against the TRUE one (from both
  maps' first keyframes, so it does not inherit drift); where the peer's
  keyframes land in the host's map against where the peer's camera truly was;
  match verifications passed / tried; how many of the peer's points the host holds.
* **Coverage**, per robot: its own map against its integrated map (own +
  received): map points, occupied 10 cm cubes, floor area, and the share of
  the team's map it knows, alone and with sharing. The own map stands in for
  a single-robot method on the same drive.

Re-score a run (for example after changing the report): `~/venvs/env_isaaclab/bin/python
src/jetracer_sim/eval/ma_report.py <run folder>` (Isaac's Python has the
plotting libraries). A new test is a new spec file: robot names
`<prefix>_1 … <prefix>_N`, a `route` (`rounded_rect` with `xmin`, `xmax`,
`ymin`, `ymax`, `radius`), `start_fraction` per robot, `laps`, `speed`. Keep
routes 0.3 m clear of `config/room_obstacles.json` (the furniture and props).
Three robots use about 60 % of this PC's CPU and 80 % of its GPU.

### `run_ma_sim_nav.sh` — several robots with Nav2, goals by hand (PC)

```bash
./run_ma_sim_nav.sh [--spec FILE] [--method new|hq-mpshare] [--name NAME] [--headless] [--no-rviz] [--no-report]
```

Loads the furnished room with several JetRacers (default
`config/ma_room_nav3.json`: `sim_1`, `sim_2`, `sim_3` at three places in the
room), gives each its own SLAM and **Nav2**, and opens one RViz window per
robot (title `rviz_sim_k.rviz`). You design the paths: in a robot's window
click **2D Goal Pose**, then click and drag; each robot plans and drives on
its own while the robots share maps (method `new` by default). Each robot's
map starts at its own start pose, facing +x.

Each robot has its own TF frames (`sim_1/map_nav`, `sim_1/odom`,
`sim_1/base_footprint`, …; launch argument `frame_prefix`), so the robots'
Nav2 stacks cannot see each other's poses.

Press **Enter** (or Ctrl-C) in the terminal to end the session: goals are
cancelled, each robot saves its map, and the same report as
`run_ma_sim_test.sh` is written to a new folder
`~/result/ma_nav/<date>_<time>_<name>_<method>/` (paths vs ground truth, map
merging, maps; plus the goals you gave, `raw/online/<robot>_goals.csv`).
Isaac with a window, three SLAM + Nav2 stacks and three RViz windows use most
of this PC; `--headless` saves some GPU.

### Other scripts

| Script | What it does |
|---|---|
| `run_joystick.sh` | Gamepad driving without SLAM: `jetracer.launch.py` (joy node, `teleop_joy`, motor driver, wheel+IMU EKF, OLED display). Hold the dead-man button (button index 6) to drive. |
| `run_controller.sh` | Vicon waypoint follower: `pid_controller.launch.py` (PID on the Vicon pose `/vicon/<agent>/<agent>`, waypoints from `jetracer/config/waypoints.yaml`, or goals published to it with `goal_subscriber:=true`, which this script sets). |
| `reset_camera.sh` | Software unplug/replug of the RealSense (USB reset). Wait about 4 s afterwards. |
| `clean_build.sh` | Wipes `build/ install/ log/` of this workspace and builds every package again. Needed once after a package rename (`orbslam2_msgs` → `orbslam3_msgs`, 15 Oct 2026). |
| `run_isaac_explore.sh` | Exploration in Isaac Sim with an ma_explore planner (the trained policy or a baseline); the training's Isaac evaluations and the stored baselines run it. Needs `~/ma_explore`. |
| `run_robot_explore.sh` | Exploration with real robots, the planners on this PC. Needs `~/ma_explore`. |
| `~/ORB_SLAM3/eval/kf_sharing/run_replay.sh` | Offline evaluation: replays a recorded RGB-D sequence into several SLAM nodes on an isolated domain (77) and scores them against ground truth. Documented in the ORB_SLAM3 repo. |

---

## 4. Launch files reference

### `orb_slam3/launch/orb_slam3.launch.py`

What `run_slam.sh` (and, without camera and driver, `run_sim_slam.sh`) runs.

| Argument | Default | Meaning |
|---|---|---|
| `agent` | `agent_0` | robot name; node name and topic prefix |
| `vocab_file`, `settings_file` | — | ORB vocabulary, ORB-SLAM3 camera settings |
| `ma_method` | `new` | multi-robot method: `new` or `hq-mpshare` |
| `frame_prefix` | empty | prefix for every TF frame of the robot (`sim_1` → `sim_1/map`, `sim_1/map_nav`, …; Nav2's frames too); for several robots on one `/tf` (multi-robot simulation). Empty on the robots |
| `use_imu` | `false` | `false` / `true` / `auto` |
| `save_keyframes`, `result_dir` | `false`, `` | `--save` |
| `tracking_cpu`, `tracking_rtprio` | `-1`, `0` | pin / prioritise the tracking thread |
| `monitor`, `monitor_rate_hz` | `true`, `2.0` | Jetson monitor (`run_slam.sh` passes `false` unless `--monitor`) |
| `occupancy_grid` | `false` | `--grid` |
| `teleop` | `false` | `--teleop`: gray view + motor driver |
| `nav` | `false` | `--nav`: grid + navigation frames + motor driver + Nav2 |
| `nav_pose` | `slam` | `slam` or `wheels` (`--nav-wheels`) |
| `nav_bridge` | `true` | provisional maps after a tracking loss (`--no-bridge`: `false`) |
| `teleop_driver` | `true` | start the motor driver with teleop/nav (`run_slam.sh` sets `false` when another script already runs one) |
| `port_name` | `/dev/ttyACM0` | motor board serial port |
| `explore_out` | `` | with `explore`: the planner's log folder (`run_slam.sh` puts it in the run record; default `~/result/ma_explore_robot/DATE_AGENT`) |
| `camera` | `true` | start the RealSense driver (`false` in simulation) |
| `extra_params` | `` | a YAML file of SLAM node parameters applied last (the simulation uses it for its camera position) |
| `sigterm_timeout`, `sigkill_timeout` | `300`, `60` | how long Ctrl-C waits for the final bundle adjustment and exports |

With `nav:=true` it also starts the Nav2 nodes (planner, controller, velocity
smoother, behaviours, BT navigator, lifecycle manager) itself, in the robot's
namespace but on the global `/tf`. Nav2's own `navigation_launch.py` would
move TF into the namespace, where nothing publishes it.
The lifecycle manager gives each node 20 s to come up (`bond_timeout`; 4 s aborted
the bringup on a busy Jetson). The launch prints `[nav2] AGENT: Nav2 is up` once all
nodes are active, and a block of `!!!` lines if the bringup failed or nothing was
heard after 90 s: then the car cannot follow paths, and the run should be restarted.

The motor driver (`jetracer`) holds the drive at zero before a change of direction
until the wheels have stopped: at least `reverse_dwell_s` (0.3 s), at most
`reverse_dwell_max_s` (0.8 s), wheel speeds at or below `reverse_stop_speed` (3,
board units). `reverse_dwell_s:=0` turns it off. (Lab, 3 Dec 2026: agent_0's board
dropped off USB 25 times, mostly right after a direction change.)

### `jetracer_sim/launch/sim.launch.py`

Arguments `agent` (`sim`), `ma_method` (`new`), `grid` (`true`), `nav`
(`false`), `nav_pose` (`slam`), `teleop` (`false`), `frame_prefix` (empty). Includes
`orb_slam3.launch.py` with `camera:=false teleop_driver:=false monitor:=false`,
the simulated camera's settings (`jetracer_sim/config/isaac_d455.yaml`) and
the sim car's camera position (`config/sim_params.yaml`), plus the
`cmd_vel_to_ackermann` node.

### `jetracer` launch files

| File | Starts | Arguments |
|---|---|---|
| `jetracer.launch.py` | joy node, `teleop_joy.py`, motor driver, EKF (`robot_localization`), OLED display, IMU static TF | `use_sim_time`, `agent_name` |
| `pid_controller.launch.py` | Vicon PID waypoint follower + motor driver | `use_sim_time`, `agent_name`, `waypoints_file`, `goal_subscriber` |
| `joy.launch.py` | joy node + `teleop_joy.py` only | `use_sim_time` |

---

## 5. SLAM node parameters

Set through the launch file, or `extra_params`. The defaults are right for the
JetRacer.

### General

| Parameter | Default | Meaning |
|---|---|---|
| `ma_method` | `new` | multi-robot method |
| `frame_prefix` | empty | prefix for all TF frames this node and its grid publish (several robots on one `/tf`) |
| `use_imu` | `false` | `false` / `true` / `auto` |
| `save_keyframes`, `result_dir`, `output_dir` | `false`, `` , `.` | keyframe dataset; where shutdown exports go |
| `tracking_cpu`, `tracking_rtprio` | `-1`, `0` | tracking thread pinning / priority |
| `occupancy_grid` | `false` | build the grid |
| `nav_frames` | `false` | navigation frame layout ([§6](#tf-frames)); implies the grid |
| `publish_gray` | `false` | gray camera view; `gray_rate_hz` (5), `gray_width` (320) |

### Occupancy grid and navigation (`grid.*`)

| Parameter | Default | Meaning |
|---|---|---|
| `grid.max_range` | 1.0 m | obstacles and free space only this close to the camera |
| `grid.obstacle_min_height`, `grid.obstacle_max_height` | 0.03, 0.20 m | height band above the floor that counts as an obstacle (robot 15 cm + margin) |
| `grid.below_floor` | 0.03 m | points further below the floor are reflections, ignored |
| `grid.min_points` | 3 | depth points needed (within 5 cm) to call a direction blocked |
| `grid.edge_jump`, `grid.pixel_stride` | 0.05, 3 | flying-pixel filter; pixel sampling |
| `grid.resolution` | 0.05 m | cell size |
| `grid.period` | 1.0 s | how often the map is redrawn |
| `grid.scan_interval`, `grid.scan_move`, `grid.scan_turn_deg` | 0.5 s, 0.05 m, 5° | a scan is stored at most this often and only after moving or turning this much |
| `grid.scan_rate` | 10 Hz | live obstacle scan rate |
| `grid.occupied_logodds`, `grid.free_logodds` | 1.0, -0.3 | thresholds (occupied needs two hits) |
| `grid.map_margin` | 2.0 m | unknown margin around what was seen |
| `grid.map_half_size` | 0 (10 with `nav`) | the map covers at least ±this around the start |
| `grid.team_map_period`, `grid.team_map_margin` | 2.0 s, 0.5 m | `/<agent>/map_team`: the same map cropped to what was seen plus this margin, at most this often, for other computers (teammates' planners, the PC's view and recorder); < 0: off. `/<agent>/map` stays the full map for this robot's own Nav2 |
| `grid.nominal_camera_height` | 0.05 m | sanity check for the floor fit |
| `grid.mount_from_params`, `grid.camera_height`, `grid.camera_pitch_deg`, `grid.camera_roll_deg` | false, 0.05, 0, 0 | skip the floor fit and use these instead |
| `grid.camera_forward`, `grid.camera_left` | 0.21, 0.0 m | camera position relative to the rear axle (the robot's reference point) |
| `grid.pose_source` | `slam` | with `nav_frames`: `slam` or `wheels` |
| `grid.global_frame`, `grid.base_frame`, `grid.scan_frame`, `grid.odom_frame` | `map_nav`, `base_footprint`, `camera_floor`, `odom` | frame names |

### Multi-robot settings (`MA_NEW_*`)

The keyframe-sharing method is tuned with environment variables, not
parameters. They are listed in the
[ORB_SLAM3 README](https://github.com/shahaabshokouhi/ORB_SLAM3/blob/master/README.md#multi-robot-settings-ma_new_).

---

## 6. Topics and frames

### Per-robot topics (`/<agent>/…`)

| Topic | Type | From | When |
|---|---|---|---|
| `camera/realsense2_camera/color/image_raw`, `…/depth/image_rect_raw` | Image | RealSense (or Isaac) | always (depth aligned to colour; 16UC1 mm, or 32FC1 m from Isaac) |
| `orb_slam3/pose`, `orb_slam3/path` | PoseStamped, Path | SLAM node | while tracking (frame `map`) |
| `orb_slam3/merged_map` | PointCloud2 | SLAM node | own + shared map points |
| `orb_slam3/slam_metrics` | Float64MultiArray | SLAM node | per frame: tracking ms, state, map size… |
| `map` | OccupancyGrid | SLAM node | `--grid`/`--nav`, 1 Hz, frame `map_nav` |
| `orb_slam3/odom` | Odometry | SLAM node | `--grid`/`--nav`: SLAM pose of the rear axle in `map_nav` |
| `orb_slam3/scan` | LaserScan | SLAM node | `--grid`/`--nav`: live 1 m obstacle scan (frame `camera_floor`) |
| `orb_slam3/gray` | Image (mono8) | SLAM node | `--teleop` |
| `orb_slam3/provisional` | Bool (latched) | SLAM node | `--nav`: true while the pose comes from a provisional map |
| `orb_slam3/test_blind` | Bool | you | test: `true` feeds the SLAM node black frames (a tracking loss on demand) until `false` |
| `cmd_vel` | Twist | teleop, or Nav2 through the safety gate | → motor driver |
| `cmd_vel_gate_in` | Twist | Nav2 | `--nav`: Nav2's commands before the safety gate |
| `odom`, `imu` | Odometry, Imu | motor driver | wheel odometry and IMU |
| `goal_pose`, `plan`, `local_costmap/…`, `global_costmap/…` | Nav2 | Nav2 | `--nav` |
| `jetson/metrics` | | Jetson monitor | `--monitor` |
| `drive`, `ground_truth/odom`, `ground_truth/tf` | | Isaac Sim | simulation only |

### Robot-to-robot topics (global)

`/orb_slam3/mappoints`, `/orb_slam3/single_mappoint` (hq-mpshare);
`/orb_slam3/kf_bow`, `/orb_slam3/agent_request`, `/orb_slam3/camera_calib`,
`/orb_slam3/kf_data`, `/orb_slam3/owner_update`,
`/orb_slam3/back_observations` (new). Until 15 Oct 2026 these were
`/orb_slam2/...` with the `orbslam2_msgs` package: every robot must run the
same version. Message
definitions are in `src/orbslam3_msgs/msg`.

### TF frames

A TF frame has exactly one parent, so there are two layouts:

```
default:                map ─▶ camera_color_optical_frame
  --grid adds:            camera_color_optical_frame ─▶ base_footprint, camera_floor;  map ─▶ map_nav
--nav / --nav-wheels:   map ─▶ map_nav ─▶ odom ─▶ base_footprint ─▶ camera_color_optical_frame, camera_floor
```

* `map` is ORB-SLAM3's world (the first camera pose, ROS axes). It is not
  level if the camera is tilted.
* `map_nav` is level: the floor under the rear axle at the start. It's the
  global frame for the grid and Nav2.
* `base_footprint` is the floor under the **rear axle**, the point a car
  turns about.
* `camera_floor` is the floor under the camera, the origin of the scans.
* With `--nav`, `odom → base_footprint` **is** the SLAM pose and
  `map_nav → odom` is the identity. With `--nav-wheels`,
  `odom → base_footprint` is the wheel odometry, and SLAM publishes the
  correction `map_nav → odom`.

---

## 7. How the occupancy grid works

Code: `src/orb_slam3/src/occupancy_mapper.hpp`.

1. **Floor calibration.** The camera's height, pitch and roll are fitted to
   the floor in the first depth images (RANSAC). This needs the floor in view
   1–30 cm below the camera, as on the car. The node logs
   `[grid] camera mount fitted to the floor: height … pitch … roll …`; while
   it can't find the floor, it says why every 5 s.
2. **Virtual scans.** Every few centimetres of motion, depth between 3 and
   20 cm above the floor and within 1 m becomes a fan of 1° directions: the
   nearest obstacle, or how far the floor is seen free. A direction needs 3
   agreeing depth points, and pixels on depth edges are ignored. Each scan is
   stored **relative to its SLAM keyframe**.
3. **Map.** Once a second every scan is redrawn from its keyframe's *current*
   pose (log-odds; free along each ray, occupied at a hit). Corrections from
   SLAM (bundle adjustment, loop closure, map merges) therefore move the
   obstacles along, instead of leaving doubled walls.

The map lives in SLAM's main map, or before that has formed, in SLAM's first
map. So it appears immediately.

---

## 8. How navigation works

Config: `src/orb_slam3/config/nav2_jetracer.yaml`,
`navigate_car.xml`, `navigate_through_poses_car.xml`.

* **The car:** front-wheel steering, wheelbase 0.145 m, steering limit
  0.6 rad (minimum turning radius 0.21 m), 0.24 × 0.17 m, rear axle 3 cm from
  the back, camera 0.21 m ahead of the rear axle, may reverse, max 0.3 m/s.
* **Planner:** Smac Hybrid-A* with Reeds–Shepp motions. It plans over
  position and heading using car motions only, including reversing, and is
  collision-checked with the car's outline. It plans with a 0.35 m radius, so
  the controller has margin.
* **Controller:** Regulated Pure Pursuit, 0.15 m/s cruise, slower near
  obstacles, reverses when the path does, never turns on the spot.
* **Unseen space counts as free.** The map covers ±10 m around the start from
  the beginning, so a goal anywhere in it is planned at once, straight through
  what hasn't been seen. The live scan and the grid mark obstacles. The path
  is checked 5 times a second against the global costmap (updated 5 times a
  second), and a blocked path is replanned: in the simulation a box appearing
  50 cm ahead gets a path around it within 0.4 s.
* **The live scan in the costmaps** marks obstacles up to 0.95 m and clears
  free space up to 1 m. The scan reports "free to 1 m" as +inf, which Nav2
  turns into a point just inside 1 m; marking up to the full 1 m made every
  free direction an obstacle, and after a turn the car sat in a closed ring
  of them (fixed 2026-10-10). Both obstacle layers also need the layer-wide
  `min_obstacle_height: -1.0` (Nav2's default is 0): the scan lies at height
  0, and when SLAM put the car a hair below the floor every scan point was
  dropped as "too low", so the car reacted to obstacles only seconds later,
  through the slower grid (fixed 2026-10-10).
* **Recoveries:** back up 25 cm, then wait. They never clear the costmaps:
  with a 1 m sensor that made the car forget an obstacle it could no longer
  see up close. There's no spin.
* **Safety gate:** Nav2's commands go through the SLAM node
  (`cmd_vel_gate_in → cmd_vel`). It sends zero while the SLAM pose is more
  than 0.3 s old (tracking lost), because TF would otherwise keep handing out
  the last pose and Nav2 would drive blind. It sends a few stops and then
  stays silent, so the keyboard (not gated) can drive the car back. It
  **cancels the goal** only on a real loss (tracking failed, or SLAM in a
  temporary map) or once the pose is 1.5 s old; a shorter gap (a busy
  tracking thread) keeps the goal, and the car drives on when the pose is
  back. After a cancel, drive it back until SLAM relocalizes, then give the
  goal again. The gate also stops the car and cancels the goal when the base
  driver's heartbeat (`/<agent>/base_driver/ok`) says the motor board is gone
  (cable, board reset); the driver reopens the port every second by itself.
* **Provisional maps (after a tracking loss):** without the IMU, ORB-SLAM3
  tries to relocalize in the current map for 3 s, then starts a new map with
  its own origin. The SLAM node places that new map in the main map by the
  wheel odometry across the gap (position steps from the wheels, heading from
  the motor board's IMU, as the jetracer package's EKF does): from the last
  well-tracked frame before the loss to the new map's first keyframe. Once
  the new map has 300 map points and has tracked for 1 s, the robot's pose,
  the grid and Nav2 carry on in `map_nav` as before, with no time or distance
  limit, and the exploration continues. The new map's scans only fill grid
  cells the main map has not seen. When ORB-SLAM3 merges the new map into the
  main map, everything gets its true pose and the log says how far off the
  odometry placement was (`[nav] provisional map merged … off by … m and …
  deg`, for both headings). Keyframes of a provisional map are not shared
  with other robots until then. Not placed (the car is held as before) if
  the odometry jumped or stopped during the gap (motor board reconnected).
  Off: `--no-bridge`. Details at the top of `occupancy_mapper.hpp`. Test it
  without losing tracking for real: `ros2 topic pub --once
  /AGENT/orb_slam3/test_blind std_msgs/msg/Bool "{data: true}"`, drive a
  few seconds, then the same with `false`.
* **Wall margin:** the global costmap inflates obstacles to 0.45 m (cost
  scaling 3.0), so paths keep away from walls: up close the camera sees a
  bare surface and tracking is lost. The cost is not lethal beyond the car's
  outline, so narrow gaps stay passable.
* **Giving goals:** RViz **2D Goal Pose** (frame `map_nav`), or the
  `/<agent>/navigate_to_pose` action.

---

## 9. How the Isaac Sim stand-in works

```
 run_isaac_sim.sh (Isaac's Python)                    run_sim_slam.sh (ROS 2 Humble)
 ┌────────────────────────────────────┐   images      ┌───────────────────────────────────────────┐
 │ run_isaac.py + jetracer3.usd       │──────────────▶│ orb_slam3_node   (same code as the robot)  │
 │  ROS_Camera graph: RGB, depth, info│   true pose   │ Nav2             (same config)             │
 │  ROS_Odom graph ───────────────────│──────────────▶│ cmd_vel_to_ackermann (motor driver's       │
 │  ROS_Ackermann_Drive ◀── /sim/drive│◀──────────────│   stand-in): cmd_vel → drive; true → odom  │
 │  physics 60 Hz, real time          │               └───────────────────────────────────────────┘
 └────────────────────────────────────┘        both on ROS_DOMAIN_ID 31, plain DDS
```

* There is no bridge process: Isaac's `isaacsim.ros2.bridge` extension
  publishes and subscribes on DDS from OmniGraph nodes that run on every
  simulation tick.
* `run_isaac.py` opens the scene and adjusts it:
  * moves the camera's near clipping plane past the D455 housing model;
  * removes the camera's separate physics body;
  * furnishes the room (`room_dressing.py`, skipped with `--plain-room`):
    the scene's room is bare plaster walls under a strong sun light, where
    the camera, 5 cm above the floor, sees mostly flat grey and cannot track.
    It adds textured overlays on the four walls (posters, whiteboard, big
    stencilled zone letters, skirting, outlets, a door; every wall
    different, so places can be recognised), a textured concrete floor over
    the repeating checker, shelves with books and boxes, cabinets, crates
    and box stacks along the walls (static colliders, the middle of the room
    stays free), and a ceiling with 9 panel lights in place of the sun light.
    Textures are drawn with PIL from fixed seeds (same room every run) and
    cached in `~/.cache/jetracer_sim/textures_v1` (delete it after editing a
    texture). Nothing is written to the `.usd`;
  * with `--plain-room`, adds the dome light instead;
  * adds the five viewing cameras (`views.py`) and shows `Corner_SW`;
  * points the scene's drive and odometry graphs at the robot's topic names
    (odometry becomes **ground truth**, off `/tf`);
  * adds the camera graph (RGB + depth from the same camera, 30 Hz, system
    clock);
  * steps the physics in real time.
* `cmd_vel_to_ackermann` turns `cmd_vel` into a steering angle
  (atan(wheelbase · ω / v), clamped) and speed, stops after 1 s without
  commands, and republishes the true odometry as `/sim/odom`.
* Simulated car: wheelbase 0.150 m, camera 0.18 m ahead of the rear axle and
  6.15 cm high (`config/sim_params.yaml`). Camera 640×480, fx = fy = 317.04
  (`config/isaac_d455.yaml`). Room 6 × 6 m.
* Start-up: Nav2 is ready a few seconds after `run_sim_slam.sh`, once the
  floor is calibrated. The simulated car starts at the room centre facing +x.
  A toy truck and a mug sit about 0.5 m ahead on the left.
* Never save the scene from the Isaac window after a run (answer "Don't
  save" on close): everything above is applied in memory on every start, and
  a saved copy carries the run's additions into the file. To change the
  scene itself, open the `.usd` in plain Isaac Sim.

---

## 10. Multi-robot simulation, step by step

Two ways to run several robots in the simulated room, both on this PC. Both
write a report (paths against ground truth, map merging, each robot's map) to
a **new folder every time**, so earlier results are never overwritten.

| | Route test (`run_ma_sim_test.sh`) | Nav session (`run_ma_sim_nav.sh`) |
|---|---|---|
| Use it to | compare methods: the same drive every run | try things out: you choose where each robot goes |
| Who drives | a script, on the true pose, along one loop | each robot's own Nav2, to goals you click in RViz |
| Windows | none (`--gui` to watch Isaac) | Isaac + one RViz per robot |
| Length | about 6 minutes, ends by itself | until you press Enter |
| Results | `~/result/ma_sim/<date>_<time>_<name>_<method>/` | `~/result/ma_nav/<date>_<time>_<name>_<method>/` |

Before either: close any simulation you started yourself (`run_isaac_sim.sh`,
`run_sim_slam.sh`); the scripts also stop leftovers from this workspace. When
an Isaac window asks "Save changes?", always answer **Don't save**.

### A. Compare methods with the route test

1. Open a terminal in the workspace and start the test with the default
   method (`new`):
   ```bash
   cd ~/workspaces/ros2_ws
   ./run_ma_sim_test.sh
   ```
2. Watch the progress lines. The whole test takes about 6 minutes and needs no
   input:
   ```
   starting Isaac Sim ...                 (about 1 minute)
   starting 3 SLAM stacks ...
   floor calibrated on 3 of 3 robots
   driving the route ...                  (about 2 minutes: 1.5 laps)
     sim_1: drove 19.8 m along the route  (one line per robot)
   letting sharing settle for 20 s ...
   stopping SLAM (final optimisation and export) ...
     sim_1: wrote 184 keyframes, wrote 18491 map points
   scoring and writing the report ...
   report: ~/result/ma_sim/<folder>/report.html (and report.pdf)
   ```
   Add `--gui` to watch the cars in the Isaac window.
3. Run the same test with the other method, for comparison:
   ```bash
   ./run_ma_sim_test.sh --method hq-mpshare
   ```
4. Open the reports (the last line of each run names its folder):
   ```bash
   xdg-open ~/result/ma_sim/<folder>/report.pdf
   ```
5. Read a report from the top:
   * **Overview:** the room, the route and the paths the cars truly drove.
   * **1. Each robot's own path:** a table of errors (cm), then one figure per
     robot: the estimated path over the true one, and the error over time.
     *Fitted* is the usual ATE (shape only); *anchored* adds the drift since the
     start; *live* is the pose the robot drove on.
   * **2. Map merging:** one row per pair (host holding a peer's map): when the
     maps were first aligned, the final alignment error against the true
     transform, and how far the peer's keyframes land from where the peer
     really was; then the error of every alignment over time.
   * **3. Coverage, own map vs integrated map:** what sharing adds. Per robot,
     its own map (what a single-robot method would have built on the same
     drive) next to its whole map at the end (own + received), in 3D and as a
     floor plan coloured by which robot added each part; a table and a chart of
     map points, occupied 10 cm cubes, floor area (m²) and the share of the
     team's map (all robots' own maps together) the robot knows, alone and with
     sharing.
   * **4. Each robot's map:** its map points and keyframes in 3D and from
     above, coloured by the robot they came from (circles: own keyframes,
     triangles: received ones).
   * **5. Data and settings:** what is in the folder, and the software versions.
6. For your own analysis: `metrics.json` holds every number; `tables/` the
   per-keyframe, per-alignment and per-placement errors as CSV; `raw/` all
   recorded data. After changing the report script, re-score an old run with
   `~/venvs/env_isaaclab/bin/python src/jetracer_sim/eval/ma_report.py <folder>`.
7. Variations:
   * `--name label` puts a label in the folder name; `--settle 40` gives the
     robots longer to finish sharing after driving.
   * `MA_NEW_*` settings (§5) apply to every robot:
     `MA_NEW_VERBOSE=1 ./run_ma_sim_test.sh`.
   * A different test is a new spec file: copy
     `src/jetracer_sim/config/ma_room_loop3.json`, change the `route` (a
     rounded rectangle: `xmin`, `xmax`, `ymin`, `ymax`, corner `radius`), the
     robots' `start_fraction` along it, `laps` or `speed`, and run
     `./run_ma_sim_test.sh --spec my_test.json`. Keep the route 0.3 m away from
     the furniture (`config/room_obstacles.json`, grey in the report's
     overview) and the corner radius at 0.5 m or more.

### B. Drive three robots yourself with Nav2

1. Start the session:
   ```bash
   cd ~/workspaces/ros2_ws
   ./run_ma_sim_nav.sh
   ```
2. Wait about 2 minutes for `Nav2 active on 3 of 3 robots` and `Ready`. Four
   windows open: Isaac, and one RViz per robot, titled `rviz_sim_1.rviz`,
   `rviz_sim_2.rviz`, `rviz_sim_3.rviz`. Leave the terminal open: it ends the
   session.
3. Arrange the windows. In Isaac, choose **Top** in the viewport's camera menu
   (camera icon, top left) to see the whole room.
4. Where the robots start (each robot's map starts at its own start pose,
   facing +x, the red axis in its RViz):

   | Robot | Colour in the report | Starts at (room) | Facing |
   |---|---|---|---|
   | `sim_1` | blue | bottom middle (0.1, −1.6) | east (+x of the room) |
   | `sim_2` | orange | right side (1.9, 1.25) | north |
   | `sim_3` | green | left side (−1.7, 1.25) | south |

5. Give a robot a goal: in its RViz window click **2D Goal Pose**, then click
   the target on the map, hold, drag towards the final heading and release. The
   blue plan appears and the robot drives. Goals are in that robot's own map,
   so "1 m ahead" is 1 m in the direction the robot started facing.
6. Give the other robots goals the same way, at any time, in their own
   windows. A new goal replaces the current one. To stop a robot without a new
   goal (any terminal):
   ```bash
   ROS_DOMAIN_ID=31 ros2 service call /sim_1/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
   ```
   To drive one by keyboard instead (no extra RViz):
   `ROS_DOMAIN_ID=31 ros2 run jetracer teleop --ros-args -p agent_name:=sim_1`
   (only while it has no goal).
7. For the maps to merge, drive the robots through the same parts of the room:
   a robot must see places another robot has already mapped. The robots see
   each other with their cameras, like any other obstacle.
8. End the session: press **Enter** in the terminal (or Ctrl-C). Goals are
   cancelled, each robot saves its map (this can take up to a minute), the
   windows close, and the report is written:
   ```
   ending: cancelling goals, saving maps ...
     sim_1: wrote 64 keyframes, wrote 9120 map points, 4 goals   (example numbers)
   report: ~/result/ma_nav/<folder>/report.html (and report.pdf)
   ```
   The report is the same as the route test's, plus a table of the goals you
   gave (also in `raw/online/<robot>_goals.csv`).

Options: `--method hq-mpshare`, `--name label`, `--headless` (no Isaac window:
less load; RViz still opens), `--no-rviz`, `--no-report`, `--spec FILE` (other
robots or start poses: `"starts": [[x, y, heading_deg], ...]`, see
`config/ma_room_nav3.json`). Each robot has its own TF frames (`sim_1/map_nav`,
`sim_1/odom`, …), which is what keeps the three Nav2 stacks apart.

## 11. Packages and files

| Path | What |
|---|---|
| `src/orb_slam3/` | The ROS 2 node around the ORB-SLAM3 library (`src/orb_slam3_node.cpp`). Camera input, pose and map output, robot-to-robot messaging, keyframe dataset saving, evaluation logs. `src/occupancy_mapper.hpp`: grid, scans, navigation frames, safety gate. `launch/orb_slam3.launch.py`, `config/` (Nav2). |
| `src/orbslam3_msgs/` | Messages shared by all robots (map points, keyframe adverts and data, ownership updates…). |
| `src/jetracer/` | The car: motor/IMU driver `src/jetracer.cpp` (`/<agent>/cmd_vel` in, `odom`/`imu` out, stops after 1 s without commands); `scripts/teleop_keyboard.py` (`teleop`), `scripts/steer_calibration.py` (`steer_calibration`, how the car really turns), `teleop_joy.py`, `pid_controller.py` (Vicon waypoints), `display_node.py` (OLED), `odom_ekf.py`; `jetracer/jetson_monitor.py`; `config/waypoints.yaml`. |
| `src/jetracer_sim/` | Isaac Sim stand-in: `isaac/run_isaac.py` (one or several cars), `isaac/room_dressing.py`, `isaac/views.py`, `jetracer_sim/cmd_vel_to_ackermann.py`, `launch/sim.launch.py`, `config/` (camera settings, multi-robot test specs `ma_*.json`, `room_obstacles.json`). Multi-robot tests: `jetracer_sim/routes.py`, `jetracer_sim/route_driver.py`, `eval/ma_report.py` (run by `run_ma_sim_test.sh`). |
| `src/ma_explore_ros/` | The exploration planner on the robot (copied from ma_explore by the training; `policy/policy.pt` is the trained policy). |
| `robot_view.rviz` | RViz layout used by `run_rviz.sh` (`__AGENT__` is replaced). |

Run artefacts (`*mappoint_descriptors.csv`, `build/`, `install/`, `log/`) are
not tracked.

---

## 12. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Robots don't see each other's maps | Different `ROS_DOMAIN_ID`, different `--method`, or one machine not pulled/rebuilt (message layouts must match: rebuild `orbslam3_msgs` + `orb_slam3`, and the ORB_SLAM3 library, everywhere). |
| `Frames didn't arrive within 5 seconds` | `./reset_camera.sh`, wait 4 s, restart. |
| `frame [map_nav] does not exist` in RViz | Floor not calibrated yet: the camera must see the floor 1–30 cm below it. The node logs why every 5 s (`[grid] still calibrating the floor: …`). On the desk the camera is too high; put it on the floor. |
| Nav2 prints `Timed out waiting for transform … odom` | Normal for the first seconds (floor calibration). If it persists, check the line above. |
| Car stops during navigation, log says `[nav] no SLAM pose …` | The SLAM pose is late. If `… cancelling the Nav2 goal` follows, tracking was lost: it carries on by itself once `[nav] tracking continues in a new SLAM map …` appears (a provisional map). If instead it repeats `… no robot pose for Nav2 yet (…)`, the reason is in the brackets: usually the new map has too few points (camera facing a bare wall or floor): back the car away with teleop. Otherwise (a short delay) it drives on by itself when the pose is back. |
| `[nav] base driver not responding` / `Motor board … lost` | The motor board's USB serial disappeared (loose cable, board reset). The car is stopped and the goal cancelled; the driver reconnects by itself when the cable is back. |
| `Error: SLAM of other robots is running on ROS_DOMAIN_ID …` | Another robot runs on this domain. With plain frames both would publish `odom → base_footprint` and Nav2 would mix their poses: start every robot with `--ma-frames` (with `--explore`: and `--team "…"`), or give this robot its own `ROS_DOMAIN_ID`. |
| A goal does nothing: no blue path, no movement | Nav2 isn't active: `Managed nodes are active` never appeared. Look near the top of the log: `lifecycle_manager: error while loading shared libraries: libdiagnostic_updater.so` → `sudo apt install ros-humble-diagnostic-updater`; `package 'nav2_…' not found` → install Nav2 ([§2](#2-one-time-setup)); endless `Timed out waiting for transform … odom` → floor not calibrated. |
| The car reacts late to obstacles (the pink cells appear only seconds after the camera sees the object) | The costmaps were dropping the live scan; fixed 2026-10-10 (`min_obstacle_height`), pull. To check: the **Live scan** dots in RViz show the object, and the local costmap should turn pink there within half a second. |
| `GridBased: failed to create plan, exceeded maximum iterations` | The planner sees no way to the goal: the goal is inside an obstacle, or obstacles close it off. Look at the pink cells in RViz around the car and the goal. (A ring of fake obstacles around the car caused this until 2026-10-10: pull.) |
| `Failed to make progress`, and the car keeps backing up a little | Something else is publishing on `/<agent>/cmd_vel` and cancelling Nav2's commands. Until 2026-10-10 the keyboard teleop sent "stop" 20 times a second even when idle: pull and rebuild `jetracer` on the PC. Also check that `run_joystick.sh` / `run_controller.sh` aren't running. |
| The real car can't follow the planned path in turns (the sim can) | The motor board turns the turn-rate command into a servo position with its own, uncalibrated coefficients, so the car may not reach the planner's 0.35 m radius. Measure it (needs about 2 × 2 m of free floor): robot `./run_slam.sh --teleop --grid`, PC `ros2 run jetracer steer_calibration --ros-args -p agent_name:=<agent>` (with the robot's `ROS_DOMAIN_ID`). It prints the tightest radius the car drives and suggests `minimum_turning_radius` for `nav2_jetracer.yaml`. Sim reference: tightest 0.35 m, gentle curves 84 %. |
| `run_slam.sh --nav` refuses to start | `run_joystick.sh` / `run_controller.sh` is running and publishes its own robot pose. Stop it, or use `--nav-wheels`. |
| Simulation: black camera image or tracking lost after ~1 m | Use the defaults of `run_isaac_sim.sh` (clipping fix, furnished room and lights are applied automatically). |
| Simulation: Isaac exits at start, or the camera topic has 2 publishers / stray `/drive`, `/odom`, `/tf` | The `.usd` was saved after a run (possibly with the scene added twice). Restore the original file; see the note in [§9](#9-how-the-isaac-sim-stand-in-works). |
| Simulation topics invisible | Use `ROS_DOMAIN_ID=31` (or `$SIM_DOMAIN`) in every terminal that talks to the simulation. |
