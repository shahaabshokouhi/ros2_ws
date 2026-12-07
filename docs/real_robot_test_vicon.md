# Real robot test recording with Vicon ground truth

This supplements `~/robot_test_manual.pdf` (Three-Robot Exploration Test, 19 October 2026). Each robot records its own run (`run_slam.sh`: console, SLAM logs, a bag of its topics, the planner's log) in `~/result/runs/DATE_TIME_AGENT.tgz`. The PC records the Vicon ground truth and, for lining the two up, each robot's SLAM pose. The PC's bag stays in the run folder under `~/result/robot_test/`.

Lessons from the lab tests of 2 and 3 December 2026 are built in: `run_slam.sh` sends DDS data from a background thread (`RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS`), Nav2 gives each node 20 s to come up and says loudly if its bringup failed, the robots offer other computers a small copy of their map (`/<agent>/map_team`), and the planner writes its log straight into the run record.

## 1. Start of the lab day: clocks

The robots' clocks drift hours apart and have gone backwards between days. Set them before anything else, in particular before building: a clock that jumps back after a build makes `make` skip changed files. On each robot (asks the sudo password; uses NTP if it gets through, else the time of a web server, good to about a second):

```bash
cd ~/ros2_ws
./set_clock.sh                          # or, with no internet: ./set_clock.sh "YYYY-MM-DD HH:MM:SS"
```

If the PC can ssh to the robots, `./sync_robot_clock.sh jetson1@192.168.1.132 jetson2@192.168.1.133` on the PC sets both to the PC's clock instead.

`run_slam.sh` prints a NOTE with the robot's time at every start as a reminder; it cannot tell whether the clock was set by hand.

## 2. Vicon receiver (PC)

Use the same `ROS_DOMAIN_ID` on the Vicon/base station and all robots (`10`).

```bash
cd ~/vicon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10
ros2 launch vicon_receiver client.launch.py
```

That launch file connects to the Vicon server at `192.168.11.2`. The receiver publishes a `PoseStamped` per subject at `/vicon/<subject>/<segment>` (`/vicon/agent_0/agent_0`, ...), in `vicon_world`, in meters, stamped with the PC's clock at receipt.

Give each robot a clearly different marker layout in Vicon Tracker, not a mirrored or rotated copy of the other's. On 3 December half of the bad Vicon samples of one robot sat exactly on the other robot (Tracker swapped them when they came close).

## 3. Recorder (PC)

Start it before the robots:

```bash
export ROS_DOMAIN_ID=10
cd ~/ros2_ws
./record_robot_test.sh ~/result/robot_test/lab_$(date +%Y_%m_%d)_1/bag agent_0 agent_1
```

Use a new number for every run. It records `/tf_static`, the Vicon poses and, per robot, the SLAM pose, the small map copy (`map_team`), SLAM metrics, the inter-robot links, the planner's actions and goals and Nav2's plan. It no longer records `/tf` or the full `/<agent>/map`: each robot keeps those in its own record, and pulling them over the Wi-Fi was part of the traffic that stalled the robots on 2 December. The recorder checks that the requested Vicon topics are visible, then waits.

The live view (`ros2 run ma_explore_ros robot_view --ros-args -p agents:="agent_0 agent_1"`) also uses the small map copies now. It still adds traffic; leave it off for runs that matter.

## 4. Robots

On each robot:

```bash
export ROS_DOMAIN_ID=10
cd ~/ros2_ws
./run_slam.sh --explore --team "agent_0 agent_1" --ma-frames --mission 1200
```

In the first 30 s look for `[nav2] agent_X: Nav2 is up`. A block of `!!!` lines saying `NAV2 BRINGUP ... FAILED` (or `NOT ACTIVE after 90 s`) means the car cannot follow paths: Ctrl-C and start again. Also look for `Reversal dwell` (the motor driver's guard, below) and no `NO MOTOR BOARD` / `NO BASE DRIVER`.

Stop with one Ctrl-C on each robot and wait for `run saved`, then Ctrl-C the recorder.

## 5. After the run

Copy each robot's `~/result/runs/DATE_TIME_AGENT.tgz` and the PC's bag folder:

```bash
ros2 bag info ~/result/robot_test/lab_YYYY_MM_DD_1/bag
```

The planner's decisions are inside the robot's record (`planner/`). Vicon is stored as `/vicon/<agent>/<agent>` (`geometry_msgs/msg/PoseStamped`); the robot's SLAM pose in the same bag gives the clock offset between the robot and the PC.

## Motor board

The driver holds the drive at zero before a change of direction until the wheels have stopped (at least `reverse_dwell_s`, 0.3 s; at most `reverse_dwell_max_s`, 0.8 s). On 3 December agent_0's board dropped off USB 25 times, 68% of them within 1 s of a direction change. `reverse_dwell_s:=0` turns the guard off.
