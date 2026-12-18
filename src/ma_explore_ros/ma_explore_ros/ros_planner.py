# Copied from ma_explore (8ace1a7+changes) by ma_explore.robot_package: edit it there, not here.
"""ROS 2 planner for one robot: picks its next exploration goal and sends it to Nav2.

    python -m ma_explore.ros_planner --ros-args -p agent:=sim_1 -p agents:="sim_1 sim_2 sim_3" \\
        -p policy:=rl:/path/best.pt [-p device:=cpu] [-p out:=DIR]

Decentralized, like on the real robots: a robot uses only its own map and
pose, plus what it can place in its own map frame -- a teammate's map, pose and
goal once the robot's SLAM has merged with that teammate (the merge transform
on /<agent>/orb_slam3/merge_transform). The observation is built exactly as
in training (live.Decider).

Inputs (per robot a; this robot is <agent>):
  /<a>/map                         nav_msgs/OccupancyGrid in <a>/map_nav (SLAM grid)
  /<a>/orb_slam3/odom              nav_msgs/Odometry, base_footprint in <a>/map_nav
  /ma_explore/<a>/goal             geometry_msgs/PointStamped, the goal each planner publishes
                                   (z = 1: has a goal, z = 0: none)
  /<agent>/orb_slam3/merge_transform  T(<agent> map <- other's map), every 2 s while merged
  /<agent>/orb_slam3/slam_metrics  tracking state (index 1; 2 = OK)
  TF <a>/map -> <a>/map_nav        (static, from the floor fit)
Output: NavigateToPose goals on /<agent>/navigate_to_pose, the goal on
/ma_explore/<agent>/goal, each decision on /ma_explore/<agent>/action (JSON)
and the map it decided on on /ma_explore/<agent>/known_map (for the views).

Frames are '<a>/map_nav' etc. (several robots on one /tf: Isaac, or real robots
with run_slam.sh --ma-frames); -p frame_prefix:=none uses plain 'map_nav' (one
real robot with run_slam.sh --nav). The policy's team size (the training
config's n_agents) is kept: robots that are not there count as never merged, so
one robot alone explores as a robot does before its first merge.

When it decides: `decide_on` 'distance' (as policies trained with a decision
every step, env event_decisions off):
  * no goal (start, reached, failed), or
  * driven `decide_dist` m since the last decision, or
  * `decide_period` s since the last decision.
'events' (env event_decisions; 'auto', the default, takes the policy's own):
it asks only when something happens, and otherwise drives on to its goal:
  * no goal (start, reached, failed), after WAIT, or
  * a frontier goal used up: the unknown around its frontier (checked every
    `event_check_s` s) has fallen below goal_left x what it was when chosen, or
  * a new merge while heading to a frontier, or
  * trip_max_steps training steps (x 8 ticks x tick_s) on one goal, or
  * no progress: Nav2's distance remaining along its path (straight-line
    distance before its first feedback) has not shrunk by `progress_m` m in
    `progress_s` s, more than 0.4 m from the goal. The goal then counts as
    failed (blocked, as an abort). Nav2 itself gives up on an unreachable goal
    only after ~50 s of recoveries (Isaac, 14 October); training's "no path"
    ends such a trip at once.
Revisit and loop goals are driven to the end (reached, failed, or the long trip).
Action 0 keeps the current goal (or stays when there is none, then asks again
after `stay_wait` s). A goal Nav2 rejects, aborts or reaches is blocked for
`block_time` s (candidates within 0.3 m of it are masked): a frontier the car
stands on can stay a frontier under a forward camera, and choosing it again
would loop. While tracking is
lost it waits (the robot's safety gate has stopped the car). Each decision is
a row of <out>/<agent>_decisions.csv (kind: keep, stay, wait, revisit, frontier;
mate: whose pose a revisit goes to) and a JSON message on
/ma_explore/<agent>/action (latched) for the live view. No SLAM pose for
pose_timeout s also counts as lost (after a loss ORB-SLAM3 tracks in a
temporary map: tracking 'OK', but no pose until it is back in the main map; 1.5 s, when the
robot's safety gate also gives up the goal -- shorter gaps are a busy tracking thread, and the
goal is kept). While the base driver's heartbeat (/<agent>/base_driver/ok) is false or stale
(motor board unplugged, driver dead) it does not decide either (the gate cancels the goal);
each loss and recovery is a row of <out>/<agent>_slam_events.csv (where, the
heading, the goal and its bearing, how long).
Stuck car (unstick, a safety layer that does not change the policy): when
the last `unstick_aborts` goals fail (aborted, or no progress) within `unstick_window` s, all within
`unstick_move` m of where the car is, Nav2's costmaps hold obstacles all around it -- in
Isaac, teammates that drove close by stay marked beside and behind a car after
they have left, because a mark is erased only when the forward camera sees the
spot free again, and the car's Nav2 recoveries never clear the costmaps. Then:
1. clear the local and global costmaps (the camera marks real obstacles again
   at once), unblock the goals that failed meanwhile, and decide again;
2. stuck again within `unstick_reset` s: back up `unstick_back` m along the path
   just driven (known free; wheel odometry), clear again, decide;
3. stuck again: log that it needs help; start over after `unstick_reset` s.
A spell also starts over at step 1 once the car has moved `unstick_moved` m from where the last spell was,
reached a goal, or lost tracking (lab, 17 Dec 2026: without that a car that had driven on for minutes went
straight to "needs help", and a wedged one never tried its escape again). Goals that fail in the first
`unstick_grace` s after Nav2 first accepts one do not count (Nav2's servers time out while they start up).
A wedged car -- its outline, on its own grid (/<agent>/map), closer than
`escape_target` m to an obstacle, so Nav2 finds its start "in lethal" and its
back-up will not move -- escapes instead, at any step: it drives the shortest
short arc (forward or in reverse, recovery.WedgeEscape) that brings the outline
out to `escape_target` m without coming closer to an obstacle or entering
unknown ground, in up to `escape_segments` arcs at `escape_speed`, directly on
cmd_vel. It stops a segment when the wheels do not move, when tracking is lost,
or, driving forward, when the depth scan (/<agent>/orb_slam3/scan) shows an
obstacle within `escape_scan_stop` m ahead that is 2 cm closer than when the
segment began (a car wedged facing a wall sees it close from the start and may
still turn away from it); then the costmaps are cleared and it
decides again. Events 'stuck_clear', 'stuck_escape', 'stuck_escaped',
'stuck_backup', 'stuck_help' go to <agent>_slam_events.csv. /ma_explore/<agent>/enable
(std_msgs/Bool) switches exploring off (the goal is cancelled) and on.
-p policy:= takes 'rl:<file>', a .pt file (checkpoint or robot_policy.pt) or a baseline name.

SLAM-aware policies (stage 2, slam_model) also get what the SLAM node reports
about itself (/<agent>/orb_slam3/slam_metrics 7-13 and .../ma_links): backlog
(frame lag above this robot's usual lag, plus 0.1 s per keyframe waiting for
LocalMapping), tracking lost or not, metres since the last map correction,
graph links per teammate; teammates' distance-since-correction, backlog and
driven paths come from their planners (/ma_explore/<a>/status, odometry).
Their extra action WAIT stops the car where it is (the goal is kept) for one
decision, about `wait_s` seconds.

With pose_revisit, a revisit goal is a merged teammate's past pose: Nav2 gets
the heading the teammate had there (the same view, for place recognition).
With revisit_path (16 Oct 2026), a revisit (a teammate's or the robot's own
older path) is several poses of that path: Nav2 gets them one after the other,
the first with the heading the robot had there, the others with the heading
along the path; after the last the car waits up to settle_s for the correction
the revisit is for (an own loop closure in slam_metrics, or a new link with
that teammate in ma_links) and decides as soon as it comes. Events do not
interrupt a revisit path; a failed goal ends it.
With graph_model, the planner keeps its own pose-graph edges with each
teammate as training does: the merge match, then one per new link in ma_links
(minus the count at the merge: the merge match's own measurements), each
between nodes (training ticks since the start: tick_s) where both robots had a
similar view (link_model 'views'), else from its newest node to the teammate's
node where that teammate's path came closest. Unmerged teammates'
paths are kept but not used until the merge transform arrives.
"""
import csv
import json
import math
from concurrent.futures import ThreadPoolExecutor
import os
import time
from collections import deque

import numpy as np
import rclpy
import torch
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_ros import Buffer, TransformListener

from .live import Decider, Grid, Robot, load_policy, node_index
from .recovery import BackTrack, WedgeEscape

TRACKING_OK = 2          # ORB-SLAM3 Tracking::OK


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def T_of(tr):
    """geometry_msgs Transform -> 4 x 4."""
    T = np.eye(4)
    T[:3, :3] = quat_to_R(tr.rotation)
    T[:3, 3] = [tr.translation.x, tr.translation.y, tr.translation.z]
    return T


def apply3(T, xy):
    """Points on the floor (z = 0) of one frame -> (x, y) in another (4 x 4)."""
    p = np.c_[xy, np.zeros(len(xy)), np.ones(len(xy))]
    return (p @ T.T)[:, :2]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Planner(Node):
    def __init__(self):
        super().__init__('ma_explore_planner')
        dyn = ParameterDescriptor(dynamic_typing=True)          # 300 and 300.0 both fine
        p = lambda n, v: type(v)(self.declare_parameter(n, v, dyn).value)   # noqa: E731
        self.me = p('agent', 'sim_1')
        self.agents = p('agents', 'sim_1 sim_2 sim_3').split()
        policy = p('policy', 'coordinated')
        device = p('device', 'cpu')
        self.decide_on = p('decide_on', 'auto')        # auto | events | distance (module docstring)
        self.decide_dist = p('decide_dist', 0.8)
        self.decide_period = p('decide_period', 8.0)
        self.event_check_s = p('event_check_s', 2.0)
        self.progress_s = p('progress_s', 20.0)       # events: no progress for this long = the goal failed
        self.progress_m = p('progress_m', 0.25)
        self.progress_keep_m = p('progress_keep_m', 1.0)    # a goal moved less than this keeps its progress clock
        self.reoffer_min_m = p('reoffer_min_m', 0.5)        # reached goals this close to the car are not offered again
        self.stay_wait = p('stay_wait', 2.0)
        self.block_time = p('block_time', 60.0)
        self.merge_fresh = p('merge_fresh', 6.0)
        self.wait_s = p('wait_s', 5.4)            # one training decision: 8 ticks x 0.67 s
        # no SLAM pose for this long = tracking lost (after a loss ORB-SLAM3 tracks in a temporary
        # map: its tracking state says OK but no pose comes until it is back in the main map)
        self.pose_timeout = p('pose_timeout', 1.5)   # = the safety gate's cancel delay (occupancy_mapper.hpp)
        self.enabled = p('start_enabled', True)   # /ma_explore/<agent>/enable (Bool) switches it
        # mission length (s): the policy's time input is the share of the mission gone, as in training
        # (t / max_steps); 0: the number of decisions taken (policies trained to stop at a coverage goal)
        self.mission_s = p('mission_s', 0.0)
        # recovery after a tracking loss: wait, then back up along the path driven before the loss
        # (wheel odometry, reverse, slowly) so the camera sees again what it saw; recovery.py
        self.rec_on = p('recovery', True)
        self.rec_wait = p('recovery_wait', 2.0)          # s to wait first (SLAM may relocalize by itself)
        self.rec_back = p('recovery_back_m', 0.8)        # m backed up per attempt
        self.rec_speed = p('recovery_speed', 0.2)        # m/s (0.1 barely moved the real car, 21 November)
        self.rec_tries = p('recovery_attempts', 2)
        # straight: reverse straight back (wheel odometry measures the distance; timed without it): the
        # usual loss is an obstacle suddenly filling the camera (real robot, 13 October). path: follow
        # the path driven before the loss backwards (needs wheel odometry consistent with SLAM).
        self.rec_mode = p('recovery_mode', 'straight')
        self.rec_test_at = p('recovery_test_at', -1.0)   # testing: pretend a loss this many s after the start
        # stuck car (module docstring): clear the costmaps, then back up along the path driven, then ask for help
        self.unstick_on = p('unstick', True)
        self.unstick_aborts = int(p('unstick_aborts', 3))
        # s: 3 failed goals within it (a goal without progress fails only after progress_s, 20 s, and the car was
        # wedged against a pallet for 3 min while such failures came every 25-30 s: Isaac lab, 15 Oct; 40 s until then)
        self.unstick_window = p('unstick_window', 100.0)
        self.unstick_move = p('unstick_move', 0.15)          # m: moved less than this while the goals failed
        self.unstick_back = p('unstick_back', 0.3)           # m backed up in step 2
        self.unstick_reset = p('unstick_reset', 120.0)       # s: a later stuck spell starts again at step 1
        self.unstick_moved = p('unstick_moved', 0.5)         # m: ... and so does one this far from the last spell
        self.unstick_grace = p('unstick_grace', 30.0)        # s after Nav2 first accepts a goal: failures not counted
        self.nav2_since = None                               # when Nav2 first accepted a goal (monotonic)
        self.unstick_test_at = p('unstick_test_at', -1.0)    # testing: act as if stuck this many s after the start
        # wedged car (module docstring): drive out on the car's own grid; Nav2 cannot plan from inside the inflation
        self.escape_on = p('escape', True)
        self.escape_target = p('escape_target', 0.10)        # m: outline clearance at which Nav2 can plan again
        self.escape_speed = p('escape_speed', 0.08)          # m/s
        self.escape_segments = int(p('escape_segments', 4))  # arcs per escape
        self.escape_max_len = p('escape_max_len', 0.5)       # m per arc
        self.escape_scan_stop = p('escape_scan_stop', 0.12)  # m: forward segment stops at an obstacle this close ahead
        self.scan_front = (math.inf, -1e9)                   # (nearest range within 40 deg ahead, wall time)
        self.aborts = deque()                                 # (time, xy) of recent aborted goals
        self.unstick = {'step': 0, 't': -1e9, 'bt': None, 'esc': None, 'xy': None}
        # close enough: a car within near_dist m of its goal for near_s s counts as there, even if Nav2 is
        # still manoeuvring to match the goal heading (a car cannot turn on the spot; Isaac, 13 October)
        self.near_dist = p('near_dist', 0.15)
        self.near_s = p('near_s', 6.0)
        self.near_since = None
        out = os.path.expanduser(p('out', '.'))
        self.start_file = os.path.expanduser(p('start_file', ''))
        assert self.me in self.agents
        self.others = [a for a in self.agents if a != self.me]
        # TF frames: '<agent>/map_nav' (several robots on one /tf: Isaac, or real robots started
        # with run_slam.sh --ma-frames), or plain 'map_nav' (frame_prefix:=none: one real robot)
        self.prefixed = p('frame_prefix', 'agent') != 'none'
        torch.set_num_threads(2)
        pol, env_cfg, H = load_policy(policy, device, p('env_config', ''))   # env_config: baselines only
        # stand-off goals (env goal_standoff) for any policy: it changes where frontier goals are placed,
        # not the observation's size, so a policy trained without it still runs; -1 = the policy's own
        so = p('goal_standoff', -1)
        if so >= 0 and so != env_cfg.goal_standoff:
            import dataclasses
            env_cfg = dataclasses.replace(env_cfg, goal_standoff=int(so))
        if p('prefer_revisit', False):
            pol = self.revisit_first(pol, env_cfg)
        # the policy's team size: robots that are not there count as never merged (as before a merge)
        self.team = max(len(self.agents), env_cfg.n_agents)
        # new goals kept clear of known obstacles (m; Nav2's inflation is 0.25 m for the car): the rule-based
        # policies of baselines.py (coordinated, nearest, ...) that choose among the policy's candidates need it
        # on the full stack (else they pick frontier cells by walls that Nav2 cannot reach); -1 = auto: 0.25 m for
        # those, off for a trained policy (as in training). The published methods (classic_planner.py) choose
        # their own targets and do not use it.
        gc = p('goal_clearance', -1.0)
        learned = policy.startswith('rl:') or policy.endswith('.pt')     # on the robots: a plain policy file
        gc = (0.0 if learned else 0.25) if gc < 0 else gc
        self.decider = Decider(pol, env_cfg, self.team, H, device, goal_clearance=math.ceil(round(gc / 0.1, 6)))
        if self.mission_s > 0:                 # obs_time_left: the time left in the mission, in training steps
            self.decider.mission_steps = self.mission_s / (env_cfg.ticks * env_cfg.tick_s)
        if self.decide_on == 'auto':
            self.decide_on = 'events' if env_cfg.event_decisions else 'distance'
        assert self.decide_on in ('events', 'distance'), self.decide_on
        self.trip_max_s = env_cfg.trip_max_steps * env_cfg.ticks * env_cfg.tick_s
        # revisit paths (env revisit_path): the poses still to drive, then a wait of up to settle_s for the
        # correction they are for (an own loop closure, or a new link with that teammate)
        self.settle_s = env_cfg.settle_s if env_cfg.revisit_path else 0.0
        self.path, self.settle_until, self.confirm = [], None, None
        self.goal_left = env_cfg.goal_left
        self.policy_name = policy
        # warm up (the first call compiles the path-distance kernel)
        t0 = time.perf_counter()
        ring = np.array([[math.cos(a), math.sin(a)] for a in np.linspace(0, 2 * math.pi, 60)])
        self.decider.decide([Robot(ring * 0.5, ring * 1.5, (0, 0, 0))] + [Robot(known=False)] * (self.team - 1), [], 0)
        self.get_logger().info(f'{self.me}: policy ready ({time.perf_counter() - t0:.1f} s warm-up)')
        # The policy runs on a worker thread. Run inline it blocked this node for the whole decision (median
        # 1.3 s, up to 4.5 s on the Jetsons; lab, 11 Dec 2026): the pose then looked older than pose_timeout,
        # so right after nearly every decision the planner took itself for lost and dropped the goal it had
        # just sent (24 of 29 and 32 of 37 "lost" events). Now pose, heartbeat and Nav2 callbacks keep coming;
        # a decision whose situation changed while it ran (lost, base driver down, unsticking) is dropped.
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='decide')
        self.pending = None                               # the decision being computed
        self.dgen = 0                                     # bumped when a pending decision no longer applies

        self.grid, self.pose, self.goal_of, self.merge = {}, {}, {}, {}
        self.trails = {a: [] for a in self.agents}       # each robot's path, in its own map_nav
        self.tposes = {a: [] for a in self.agents}       # the same as poses (x, y, yaw, tick)
        self.edges = {a: [] for a in self.others}        # my pose-graph edges with each teammate
        self.links_n0 = {}                                # ma_links count at the merge (the merge match)
        self.rng = np.random.default_rng(0)
        self.t_start = None                               # common start (start file): tick 0
        self.status = {}                                  # teammates' (since_corr, backlog)
        self.links = {}                                   # graph links per teammate (ma_links)
        self.lags, self.lag_base = [], None
        self.metrics = [0.0] * 14
        self.paused_until = None
        self.tracking = TRACKING_OK
        self.pose_t = {}                                  # when each robot's SLAM pose last came
        self.lost_since, self.last_kind = None, ''
        self.slam_hist = deque(maxlen=400)                # my recent SLAM poses (wall time, x, y, yaw)
        self.own_edges, self.reobs_s, self.last_loop_t = [], 0.0, -1e9   # own loop edges (re-observation)
        self.corrections = None
        self.last_new_merge_t = -1e9
        self.wheel_hist = deque(maxlen=400)               # my wheel odometry (wall time, x, y, yaw)
        self.rec = None                                   # recovery state while lost
        self.test_lost = False
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for a in self.agents:
            # A teammate's grid comes over the Wi-Fi: its cropped, slower copy (map_team; lab, 2 Dec 2026, the
            # full 20 x 20 m maps were a large share of the traffic that stalled the robots). Mine is local.
            self.create_subscription(OccupancyGrid, f'/{a}/map' if a == self.me else f'/{a}/map_team',
                                     lambda m, a=a: self.on_grid(a, m), latched)
            self.create_subscription(Odometry, f'/{a}/orb_slam3/odom', lambda m, a=a: self.on_odom(a, m), 10)
            if a != self.me:
                self.create_subscription(PointStamped, f'/ma_explore/{a}/goal',
                                         lambda m, a=a: self.on_goal(a, m), latched)
        for a in self.others:
            self.create_subscription(Float64MultiArray, f'/ma_explore/{a}/status',
                                     lambda m, a=a: self.status.__setitem__(a, tuple(m.data[:2])), 10)
        self.create_subscription(String, f'/{self.me}/orb_slam3/ma_links', self.on_links, 10)
        self.status_pub = self.create_publisher(Float64MultiArray, f'/ma_explore/{self.me}/status', 10)
        self.create_subscription(TransformStamped, f'/{self.me}/orb_slam3/merge_transform', self.on_merge, 10)
        self.create_subscription(Float64MultiArray, f'/{self.me}/orb_slam3/slam_metrics', self.on_metrics, 10)
        self.goal_pub = self.create_publisher(PointStamped, f'/ma_explore/{self.me}/goal', latched)
        self.action_pub = self.create_publisher(String, f'/ma_explore/{self.me}/action', latched)
        self.known_pub = self.create_publisher(OccupancyGrid, f'/ma_explore/{self.me}/known_map', latched)
        self.create_subscription(Bool, f'/ma_explore/{self.me}/enable', self.on_enable, latched)
        self.create_subscription(Odometry, f'/{self.me}/odom', self.on_wheel, 20)     # the base driver's wheel odometry
        self.driver = None            # (ok, monotonic time) of the base driver's heartbeat; None: never seen (sim)
        # the launch started the base driver: its heartbeat must come (lab, 23 Nov: a missing motor board
        # ended the driver at once, and the planner kept sending goals to a car that could not move)
        self.expect_driver = p('expect_driver', False)
        self.node_start = time.monotonic()
        self.driver_down = False
        self.create_subscription(Bool, f'/{self.me}/base_driver/ok',
                                 lambda m: setattr(self, 'driver', (bool(m.data), time.monotonic())), 10)
        self.create_subscription(LaserScan, f'/{self.me}/orb_slam3/scan', self.on_scan,      # the depth scan (escape;
                                 qos_profile_sensor_data)                               # published best effort)
        self.cmd_pub = self.create_publisher(Twist, f'/{self.me}/cmd_vel', 10)      # direct, as the keyboard teleop
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, f'/{self.me}/navigate_to_pose')
        self.clear_srv = [self.create_client(ClearEntireCostmap, f'/{self.me}/{c}_costmap/clear_entirely_{c}_costmap')
                          for c in ('local', 'global')]

        self.goal = None              # (x, y) in my map_nav, None = no goal
        self.goal_kind = ''           # frontier, revisit, loop (what the goal is for)
        self.goal_front, self.front_gain0 = None, 0.0   # a frontier goal's frontier cell, unknown around it then
        self.goal_t0 = 0.0            # when the goal was set (or kept at an event)
        self.merge_event = False      # a new merge since the last decision
        self.nav_left = None          # Nav2's distance remaining to the current goal (feedback)
        self.best_left, self.best_t = math.inf, 0.0   # least distance left so far, and when it last shrank
        self.last_check = 0.0
        self.goal_yaw = None          # heading at a revisit pose, else None
        self.goal_handle = None
        self.goal_seq = 0
        self.blocked = []             # [(x, y, until, radius, why)]: goals reached (0.15 m) or failed (0.3 m)
        self.trail = []
        self.t_decisions = 0
        self.last_xy, self.last_t, self.next_ok = None, 0.0, 0.0
        os.makedirs(out, exist_ok=True)
        self.out = out
        self.ready = False
        self.log_f = open(os.path.join(out, f'{self.me}_decisions.csv'), 'w', newline='')
        # every tracking loss: where, heading, the goal it was driving to (bearing from the heading), how long
        self.ev_f = open(os.path.join(out, f'{self.me}_slam_events.csv'), 'w', newline='')
        self.ev = csv.writer(self.ev_f)
        self.ev.writerow(['wall', 'event', 'duration_s', 'x', 'y', 'yaw', 'goal_x', 'goal_y', 'goal_bearing_deg',
                          'goal_dist_m', 'last_kind', 'decisions'])
        self.log = csv.writer(self.log_f)
        self.log.writerow(['wall', 'decision', 'policy', 'action', 'keep', 'goal_x', 'goal_y', 'x', 'y', 'yaw',
                           'n_candidates', 'merged_with', 'decide_ms', 'reason', 'goal_yaw', 'kind', 'mate'])
        self.create_timer(0.5, self.tick)
        self.create_timer(0.1, self.recovery_tick)
        self.create_timer(0.1, self.unstick_tick)
        self.create_timer(0.05, self.poll_decision)
        self.get_logger().info(f'{self.me}: planner "{policy}" ({"learned" if learned else "rule-based"}) on {device}, '
                               f'team {self.agents}; goal stand-off {self.decider.cfg.goal_standoff * 0.1:.1f} m, '
                               f'goal clearance {self.decider.goal_clearance * 0.1:.1f} m, escape radius '
                               f'{self.decider.env.escape_cells * 0.1:.1f} m, recovery {self.rec_mode if self.rec_on else "off"}, '
                               f'decides on {self.decide_on}')

    @staticmethod
    def revisit_first(pol, cfg):
        """Testing (prefer_revisit): take the first revisit pose whenever one is
        offered, else ask the policy -- to check revisit goals and graph edges on
        the full stack, or to drive calibration runs."""
        n0 = 2 if (cfg.slam_model and cfg.wait_action) else 1
        n_rev = cfg.n_revisit if cfg.slam_model else 0

        def f(obs):
            a = pol(obs)
            if n_rev:
                rv = obs['cand_mask'][..., n0:n0 + n_rev]
                has_goal = obs['cand'][..., 0, 5] > 0.5          # keep a goal until Nav2 ends it
                a = torch.where(has_goal, torch.zeros_like(a), torch.where(rv.any(-1), n0 + rv.float().argmax(-1), a))
            return a
        return f

    # ── inputs ───────────────────────────────────────────────────────────
    def on_grid(self, a, m):
        self.grid[a] = Grid(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width),
                            m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)

    def on_odom(self, a, m):
        self.pose_t[a] = time.monotonic()
        q = m.pose.pose.orientation
        if a == self.me:
            px, py = m.pose.pose.position.x, m.pose.pose.position.y
            h = self.slam_hist
            if not h or math.hypot(px - h[-1][1], py - h[-1][2]) >= 0.02:
                h.append((time.monotonic(), px, py, yaw_of(q)))
        self.pose[a] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q))
        xy = self.pose[a][:2]
        tr = self.trails[a]
        if not tr or math.dist(tr[-1], xy) >= 0.1:
            tr.append(xy)
            self.tposes[a].append((xy[0], xy[1], self.pose[a][2], self.tick_now()))
        if a == self.me:
            self.trail = tr

    def on_goal(self, a, m):
        self.goal_of[a] = (m.point.x, m.point.y) if m.point.z > 0.5 else None

    def on_merge(self, m):
        if m.child_frame_id in self.others:
            if m.child_frame_id not in self.merge:
                self.last_new_merge_t = time.monotonic()     # a map correction now is the merge, not a loop
                self.merge_event = True
            self.merge[m.child_frame_id] = (T_of(m.transform), time.monotonic())

    def on_metrics(self, m):
        if len(m.data) > 1:
            self.tracking = int(m.data[1])
        if len(m.data) >= 14:
            self.metrics = list(m.data)
            if self.lag_base is None:              # this robot's usual frame lag (transport, not backlog)
                self.lags.append(m.data[7] / 1000)
                if len(self.lags) >= 150:
                    self.lag_base = float(np.median(self.lags))

    def own_loops(self, dt):
        """My loop edges as training forms them (env loop_model 'views'): while I see my own old
        views again -- here: an own pose at least loop_age ticks old within 1 m, heading within
        45 deg -- an edge from my newest node to that pose's node at loop_rate per second (at most
        one per loop_cooldown ticks). ORB-SLAM3's explicit loop closures (slam_metrics corrections
        without a new merge) add one too."""
        c = self.decider.cfg
        if not (self.decider.env.graph and c.loop_model in ('views', 'kf')) or not self.tposes[self.me]:
            return
        now_tick = self.tick_now()
        x, y, yaw = self.pose[self.me]
        old = [p for p in self.tposes[self.me] if now_tick - p[3] >= c.loop_age and math.hypot(p[0] - x, p[1] - y) < 1.0
               and abs((p[2] - yaw + math.pi) % (2 * math.pi) - math.pi) < math.pi / 4]
        corr = self.metrics[11]
        explicit = (self.corrections is not None and corr > self.corrections
                    and time.monotonic() - self.last_new_merge_t > 10.0)
        self.corrections = corr
        self.reobs_s = self.reobs_s + dt if old else 0.0
        cool = (time.monotonic() - self.last_loop_t) >= c.loop_cooldown * c.tick_s
        # loop_model 'kf': ORB-SLAM3's own loop closures only (its three-keyframe rule is the real one here)
        fire = explicit if c.loop_model == 'kf' else (explicit or self.reobs_s * c.loop_rate >= 1.0)
        if old and cool and fire:
            then = min(p[3] for p in old)
            self.own_edges.append((self.node(self.me, now_tick), self.node(self.me, then)))
            self.reobs_s, self.last_loop_t = 0.0, time.monotonic()

    def on_wheel(self, m):
        q = m.pose.pose.orientation
        self.wheel_hist.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q)))

    def on_scan(self, m):
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
        r = np.asarray(m.ranges, float)
        front = (np.abs(a) <= math.radians(40)) & np.isfinite(r) & (r >= m.range_min)
        self.scan_front = (float(r[front].min()) if front.any() else math.inf, time.monotonic())

    def on_links(self, m):
        """Links per teammate beyond the merge match: ORB-SLAM3 counts the merge's
        own measurements too (3-7 in Isaac; training keeps them in merge_n0)."""
        for k, v in (t.split(':') for t in m.data.split()):
            n0 = self.links_n0.setdefault(k, int(v))
            self.links[k] = max(0, int(v) - n0)

    def backlog(self):
        """Seconds of SLAM work waiting, as the training model counts it."""
        if self.lag_base is None:
            return 0.0
        return max(0.0, self.metrics[7] / 1000 - self.lag_base) + 0.1 * max(0.0, self.metrics[8])

    def mission_t(self):
        """The time input in training steps: decisions taken, or with mission_s the share of the mission
        gone x max_steps."""
        if self.mission_s > 0 and self.t_start is not None:
            return (time.monotonic() - self.t_start) / self.mission_s * self.decider.cfg.max_steps
        return self.t_decisions

    def node(self, a, tick):
        """Robot a's pose-graph node at `tick`, as the policy's training counted them: per node_ticks
        ticks of time, or (node_by 'move') of a's own motion, from the path it drove."""
        c = self.decider.cfg
        if c.node_by == 'move':
            return int(node_index(self.tposes[a], [tick], c.node_ticks)[0])
        return int(tick) // c.node_ticks

    def tick_now(self):
        """Time since the common start in training ticks (pose-graph nodes, visit times)."""
        if self.t_start is None:
            return 0
        return int((time.monotonic() - self.t_start) / self.decider.cfg.tick_s)

    def graph_edges(self, a, T):
        """My edges with teammate a, as the training model keeps them: the merge
        match, then one per link my SLAM found (ma_links). With link_model
        'views' a link joins both graphs where both robots had a shared view:
        here a random pair of poses (mine, a's) under 1 m apart and facing
        within 45 deg (Isaac: linked keyframes a median 0.6 m and 11 deg apart).
        Otherwise (or with no such pair yet) from my newest node to a's node
        where its path came closest to me."""
        e = self.edges[a]
        want = 1 + self.links.get(a, 0)
        if len(e) < want and self.tposes[a]:
            tp = np.array(self.tposes[a])
            xy = apply3(T, tp[:, :2])
            d = np.linalg.norm(xy - np.array(self.pose[self.me][:2]), axis=1)
            nearest = (self.node(self.me, self.tick_now()), self.node(a, int(tp[int(np.argmin(d)), 3])))
            pairs = ([], [])
            if self.decider.env.views and self.tposes[self.me]:
                mp = np.array(self.tposes[self.me])
                dd = np.linalg.norm(mp[:, None, :2] - xy[None], axis=2)
                yaw = tp[:, 2] + math.atan2(T[1, 0], T[0, 0])
                dy = np.abs((mp[:, None, 2] - yaw[None] + math.pi) % (2 * math.pi) - math.pi)
                pairs = np.nonzero((dd < 1.0) & (dy < math.pi / 4))
            while len(e) < want:
                if len(e) >= 1 and len(pairs[0]):
                    k = int(self.rng.integers(len(pairs[0])))
                    e.append((self.node(self.me, int(mp[pairs[0][k], 3])), self.node(a, int(tp[pairs[1][k], 3]))))
                else:
                    e.append(nearest)
        return list(e)

    # ── frames ───────────────────────────────────────────────────────────
    def map_from_nav(self, a):
        """T(<a>/map <- <a>/map_nav), static; None until TF has it."""
        try:
            return T_of(self.tf.lookup_transform(self.frame(a, 'map'), self.frame(a, 'map_nav'), rclpy.time.Time()).transform)
        except Exception:
            return None

    def T_me_from(self, a):
        """T(my map_nav <- a's map_nav) or None if not merged (or frames missing)."""
        if a == self.me:
            return np.eye(4)
        mg = self.merge.get(a)
        if mg is None or time.monotonic() - mg[1] > self.merge_fresh:
            return None
        Tm, Ta = self.map_from_nav(self.me), self.map_from_nav(a)
        if Tm is None or Ta is None:
            return None
        return np.linalg.inv(Tm) @ mg[0] @ Ta

    def robot(self, a):
        T = self.T_me_from(a)
        g, pose = self.grid.get(a), self.pose.get(a)
        if T is None or g is None or pose is None:
            return Robot(known=False)
        free, occ = g.cells()
        xy = apply3(T, np.array([pose[:2]]))[0]
        yaw = pose[2] + math.atan2(T[1, 0], T[0, 0])
        goal = self.goal if a == self.me else self.goal_of.get(a)
        if goal is not None and a != self.me:
            goal = tuple(apply3(T, np.array([goal]))[0])
        tr = np.array(self.trails[a]) if self.trails[a] else np.zeros((0, 2))
        tp = np.array(self.tposes[a], np.float64).reshape(-1, 4)
        if len(tp):
            tp = np.c_[apply3(T, tp[:, :2]), tp[:, 2] + math.atan2(T[1, 0], T[0, 0]), tp[:, 3]]
        if a == self.me:
            since, backlog, lost = self.metrics[10], self.backlog(), self.tracking != TRACKING_OK
            edges = list(self.own_edges)                  # my loop edges (own nodes), as training keeps them
        else:
            since, backlog = self.status.get(a, (0.0, 0.0))
            lost = False
            edges = self.graph_edges(a, T) if self.decider.env.graph else []
        return Robot(apply3(T, free), apply3(T, occ), (xy[0], xy[1], yaw), goal, True,
                     trail_pts=apply3(T, tr) if len(tr) else tr, backlog=backlog, lost=lost,
                     since_corr=since, links=self.links.get(a, 0), trail_pose=tp, edges=edges)

    # ── deciding ─────────────────────────────────────────────────────────
    def tick(self):
        now = time.monotonic()
        if self.me not in self.grid or self.me not in self.pose:
            return
        if not self.nav.server_is_ready():
            return
        if not self.ready:            # tell the session we are ready, then wait for the common start
            self.ready = True
            open(os.path.join(self.out, f'{self.me}.ready'), 'w').close()
        if self.start_file and not os.path.exists(self.start_file):
            return
        if self.t_start is None:
            self.t_start = time.monotonic()
        self.own_loops(0.5)
        st = Float64MultiArray()
        st.data = [float(self.metrics[10]), float(self.backlog())]
        self.status_pub.publish(st)
        if (self.rec_test_at > 0 and not self.test_lost and self.rec is None and self.t_start is not None
                and now - self.t_start > self.rec_test_at):
            self.rec_test_at = -1.0                       # once
            self.test_lost = True
            if self.goal_handle is not None:              # a real loss: the safety gate cancels the goal
                self.goal_seq += 1
                self.goal_handle.cancel_goal_async()
            self.get_logger().warn(f'{self.me}: recovery test: acting as if tracking were lost')
        # The driver's flag already says whether the board is sending (0.5 s); the heartbeat itself counts
        # as missing (driver dead) only after 2 s: a policy step (~0.6 s on the Jetson) blocks this node's
        # callbacks, and a 0.5 s limit then raised a false alarm after nearly every decision (21 November).
        never = self.driver is None and self.expect_driver and now - self.node_start > 5.0
        if never or (self.driver is not None and (not self.driver[0] or now - self.driver[1] > 2.0)):
            if not self.driver_down:              # the safety gate has stopped the car and cancelled the goal
                self.driver_down = True
                self.dgen += 1
                self.get_logger().error(
                    f'{self.me}: NO BASE DRIVER: no heartbeat since the start (the jetracer driver is not running)'
                    if never else f'{self.me}: base driver not responding (motor board unplugged?)')
                self.get_logger().error(f'{self.me}: not deciding until the base driver is back')
            return
        if self.driver_down:
            self.driver_down = False
            self.get_logger().info(f'{self.me}: base driver is back')
            self.goal, self.goal_yaw, self.paused_until, self.next_ok = None, None, None, now
            self.end_path()
            self.publish_goal()
        if self.is_lost(now):
            if self.lost_since is None:           # the safety gate has stopped the car and cancelled the goal
                self.lost_since = now
                self.dgen += 1
                self.unstick_settle()                 # the next stuck spell is about a new place in a new map
                self.slam_event('lost', 0.0)
                self.get_logger().warn(f'{self.me}: no SLAM pose (tracking lost): not deciding until it is back')
            return
        if self.lost_since is not None:
            self.slam_event('back', now - self.lost_since)
            self.get_logger().info(f'{self.me}: SLAM pose back after {now - self.lost_since:.1f} s')
            self.lost_since = None
            self.goal, self.goal_yaw, self.paused_until, self.next_ok = None, None, None, now
            self.end_path()
            self.publish_goal()
        if not self.enabled:
            return
        if self.unsticking():                       # unstick_tick drives
            return
        if (self.unstick_test_at > 0 and self.t_start is not None and now - self.t_start > self.unstick_test_at):
            self.unstick_test_at = -1.0 if self.unstick['step'] >= 1 else self.unstick_test_at + 15.0
            self.get_logger().warn(f'{self.me}: unstick test: acting as if stuck')
            self.unstuck(now, test=True)
            return
        xy = self.pose[self.me][:2]
        if self.goal is not None and self.paused_until is None and math.dist(xy, self.goal) < self.near_dist:
            self.near_since = self.near_since or now
            if now - self.near_since > self.near_s:
                self.get_logger().info(f'{self.me}: at ({self.goal[0]:.2f}, {self.goal[1]:.2f}) within '
                                       f'{math.dist(xy, self.goal):.2f} m for {self.near_s:.0f} s: counted as reached')
                self.blocked.append((self.goal[0], self.goal[1], now + self.block_time, 0.15, 'reached'))
                self.unstick_settle()
                self.on_reached(self.goal)
                if self.goal_handle is not None:
                    self.goal_seq += 1                      # the cancel must not look like a failure
                    self.goal_handle.cancel_goal_async()
                self.goal, self.goal_yaw, self.near_since = None, None, None
                self.publish_goal()
                if not self.path_step(now):
                    self.decide('close enough')
                return
        else:
            self.near_since = None
        if self.paused_until is not None:
            if now >= self.paused_until:
                self.decide('waited')
            return
        if self.settle_until is not None:           # at the end of a revisit path: wait for its correction
            ok = self.path_confirmed()
            if ok or now >= self.settle_until:
                self.settle_until, self.confirm = None, None
                self.decide('correction came' if ok else 'settled')
            return
        if self.pending is not None:                # a decision is being computed: it decides
            return
        if self.goal is None:
            reason = 'no goal' if now >= self.next_ok else None
        elif self.decide_on == 'events':
            reason = self.event(now)
        elif self.last_xy is not None and math.dist(xy, self.last_xy) >= self.decide_dist:
            reason = 'drove'
        elif now - self.last_t >= self.decide_period:
            reason = 'period'
        else:
            reason = None
        if reason:
            self.decide(reason)

    def event(self, now):
        """Event decisions, while driving to a goal: the reason to ask the policy now, or None."""
        frontier = self.goal_kind == 'frontier'
        xy = self.pose[self.me][:2]
        straight = math.dist(xy, self.goal)
        left = self.nav_left if self.nav_left is not None else straight
        if left < self.best_left - self.progress_m:
            self.best_left, self.best_t = left, now
        elif now - self.best_t >= self.progress_s and straight > 0.4:
            g = self.goal
            if self.goal_handle is not None:
                self.goal_seq += 1                          # the cancel is not Nav2's abort
                self.goal_handle.cancel_goal_async()
            self.fail(g, f'made no progress for {self.progress_s:.0f} s ({left:.2f} m left)')
            return 'no progress' if not self.unsticking() else None
        if self.merge_event and frontier:
            return 'merge'
        if now - self.goal_t0 >= self.trip_max_s:
            return 'long trip'
        if frontier and self.goal_front is not None and now - self.last_check >= self.event_check_s:
            self.last_check = now
            robots = [self.robot(self.me)] + [self.robot(a) for a in self.others]
            left = self.decider.unknown_near(robots, self.goal_front)
            if left is not None and left < self.goal_left * self.front_gain0:
                return 'frontier seen'
        return None

    def decide(self, reason):
        """Start a decision on the worker thread (poll_decision applies it); nothing if one is running."""
        if self.pending is not None:
            return
        now = time.monotonic()
        self.blocked = [b for b in self.blocked if b[2] > now]
        robots = [self.robot(self.me)] + [self.robot(a) for a in self.others]
        robots += [Robot(known=False)] * (self.team - len(robots))
        blocked = [(b[0], b[1], b[3]) for b in self.blocked]
        reoffer = ([(b[0], b[1], b[3]) for b in self.reoffer_blocks()]
                   if any(b[4] == 'reached' for b in self.blocked) else None)
        fut = self.pool.submit(self.decide_work, robots, list(self.trail), self.mission_t(), blocked, reoffer,
                               self.tick_now())
        self.pending = {'fut': fut, 'reason': reason, 'gen': self.dgen, 'robots': robots, 't0': now}

    def decide_work(self, robots, trail, t, blocked, reoffer, tick):
        """The policy (worker thread; only it touches the Decider while a decision is pending)."""
        res = self.decider.decide(robots, trail, t, blocked=blocked, tick=tick)
        n_goals = res['n_candidates'] - (1 if self.decider.env.n_fixed() == 2 else 0)
        if n_goals <= 0 and reoffer is not None:
            # only goals near ones just reached are left: offer them again rather than stand still
            # (stand-off goals are often near where the car is; real robot, 13 October)
            res = self.decider.decide(robots, trail, t, tick=tick, blocked=reoffer)
            n_goals = res['n_candidates'] - (1 if self.decider.env.n_fixed() == 2 else 0)
        res['n_goals'] = n_goals
        return res

    def poll_decision(self):
        """Apply a finished decision, unless what it was for has changed (then it is dropped)."""
        p = self.pending
        if p is None or not p['fut'].done():
            return
        self.pending = None
        try:
            res = p['fut'].result()
        except Exception as ex:                   # keep the planner alive; the next tick decides again
            self.get_logger().error(f'{self.me}: decision failed: {ex!r}')
            return
        if (p['gen'] != self.dgen or self.lost_since is not None or self.driver_down or not self.enabled
                or self.unsticking()):
            self.get_logger().info(f'{self.me}: decision ({p["reason"]}) dropped: the situation changed '
                                   f'while it was computed ({res["ms"]:.0f} ms)')
            return
        self.apply_decision(p['reason'], p['robots'], res)

    def apply_decision(self, reason, robots, res):
        now = time.monotonic()
        n_goals = res['n_goals']
        self.t_decisions += 1
        self.last_xy, self.last_t = self.pose[self.me][:2], now
        if n_goals <= 0:
            self.get_logger().info(f'{self.me}: decision {self.t_decisions}: no reachable goal on the map '
                                   f'({res["n_candidates"]} slots valid, {len(self.blocked)} goals blocked)')
            if not getattr(self, 'stall_saved', False):    # the map it saw, to replay the stall offline
                self.stall_saved = True
                np.savez_compressed(os.path.join(self.out, f'{self.me}_stall_{self.t_decisions}.npz'),
                                    planes=res['obs'].get('planes_full', res['obs']['planes'])[0, 0].cpu().numpy(), pose=np.array(self.pose[self.me]),
                                    window=np.array([res['window'].x0, res['window'].y0, res['window'].cell]),
                                    blocked=np.array([(b[0], b[1], b[3]) for b in self.blocked]).reshape(-1, 3))
        else:
            self.stall_saved = False
        x, y, yaw = self.pose[self.me]
        merged = [a for a, r in zip(self.others, robots[1:]) if r.known]
        self.merge_event = False
        if res['goal'] is not None:            # what the new goal is for (event decisions)
            self.goal_kind, self.goal_t0 = res['kind'], now
            self.goal_front, self.front_gain0 = res.get('front'), res.get('front_gain', 0.0)
        elif res['keep'] and self.goal is not None:      # kept at an event: count again from now
            self.goal_t0 = now
            if self.goal_kind == 'frontier' and self.goal_front is not None:
                left = self.decider.unknown_near(robots, self.goal_front)
                self.front_gain0 = self.front_gain0 if left is None else left
        self.publish_known(res)
        paused, self.paused_until = self.paused_until is not None, None
        if res['goal'] is not None:
            self.end_path()
            if res.get('waypoints'):                # a revisit path: its first pose now, the others in turn
                wps = res['waypoints']
                self.path = [tuple(w) for w in wps[1:]]
                self.confirm = self.confirm_ref(res['kind'], self.others[res['mate'] - 1] if res.get('mate') else None)
                res['goal'], res['goal_yaw'] = (wps[0][0], wps[0][1]), wps[0][2]
            gyaw = res.get('goal_yaw')
            if gyaw is None and math.dist(res['goal'], (x, y)) < 0.15:
                # a goal on its own cell (the unknown is behind the camera): turn around, as in training;
                # with goal_standoff it is offered only where the 0.5 m around the car is known
                gyaw = (yaw + 2 * math.pi) % (2 * math.pi) - math.pi
            self.send(res['goal'], gyaw)
        elif res.get('wait'):
            # stay here for one decision; the goal is kept
            if self.goal_handle is not None and not paused:
                self.goal_seq += 1              # the cancel below must not look like a failure
                self.goal_handle.cancel_goal_async()
            self.paused_until = now + self.wait_s
        elif paused and self.goal is not None:
            self.send(self.goal)                # "keep" after waiting: drive on
        elif self.goal is None:
            self.next_ok = now + self.stay_wait
        g = res['goal'] or self.goal or (float('nan'), float('nan'))
        kind = res['kind'] if (res['kind'] != 'keep' or self.goal is not None) else 'stay'
        self.last_kind = kind
        mate = self.others[res['mate'] - 1] if res.get('mate') else ''
        self.log.writerow([f'{time.time():.3f}', self.t_decisions, self.policy_name, res['action'], int(res['keep']),
                           f'{g[0]:.3f}', f'{g[1]:.3f}', f'{x:.3f}', f'{y:.3f}', f'{yaw:.3f}',
                           res['n_candidates'], ' '.join(merged), f"{res['ms']:.1f}", reason,
                           '' if res.get('goal_yaw') is None else f"{res['goal_yaw']:.3f}", kind, mate])
        self.log_f.flush()
        # for the live view (isaac_view.py): what was decided, and the robot's SLAM state then
        self.action_pub.publish(String(data=json.dumps({
            'decision': self.t_decisions, 'kind': kind, 'mate': mate, 'reason': reason,
            'goal': None if self.goal is None else [float(self.goal[0]), float(self.goal[1])],
            'goal_yaw': self.goal_yaw, 'wait_s': self.wait_s if kind == 'wait' else 0.0,
            'waypoints': res.get('waypoints'),
            'links': {a: self.links.get(a, 0) for a in merged}, 'backlog': round(float(self.backlog()), 2),
            'since_corr': round(float(self.metrics[10]), 2), 'pose': [float(x), float(y), float(yaw)],
            'mates': {a: [float(v) for v in r.pose] for a, r in zip(self.others, robots[1:]) if r.known},
            'offered': res.get('offered', []), 'probs': res.get('probs')})))

    def is_lost(self, now):
        return (self.test_lost or self.tracking != TRACKING_OK
                or now - self.pose_t.get(self.me, -1e9) > self.pose_timeout)

    # ── recovery after a tracking loss ───────────────────────────────────
    def recovery_tick(self):
        now = time.monotonic()
        if self.lost_since is None:
            if self.rec is not None:                    # tracking is back
                if self.rec['stage'] in ('drive', 'pause'):
                    self.stop_car()
                    self.slam_event('recovery_ok', now - self.rec['t_lost'])
                    self.get_logger().info(f"{self.me}: recovered after backing up {self.rec['driven']:.2f} m")
                self.rec = None
            return
        if not self.rec_on:
            return
        r = self.rec
        if r is None:
            r = self.rec = {'stage': 'wait', 't': now, 't_lost': self.lost_since, 'tries': 0, 'driven': 0.0,
                            'loss': self.slam_hist[-1] if self.slam_hist else None}
        if r['stage'] in ('failed', 'none'):
            return
        if r['stage'] in ('wait', 'pause') and now - r['t'] >= self.rec_wait:
            if r['tries'] >= self.rec_tries:
                r['stage'] = 'failed'
                self.slam_event('recovery_failed', now - r['t_lost'])
                self.get_logger().warn(f'{self.me}: tracking still lost after {r["tries"]} back-ups: '
                                       'needs help (drive it back with the keyboard)')
                return
            wheel_ok = bool(self.wheel_hist) and now - self.wheel_hist[-1][0] < 0.5
            bt = None
            if self.rec_mode == 'path':
                bt = self.backtrack(r, (r['tries'] + 1) * self.rec_back)
                if bt is None:
                    self.get_logger().warn(f'{self.me}: cannot follow the path back (no wheel odometry on '
                                           f'/{self.me}/odom, or no path driven): backing up straight')
            r.update(stage='drive', bt=bt, tries=r['tries'] + 1, t=now, t_drive=now,
                     start=self.wheel_hist[-1][1:3] if wheel_ok else None,
                     check=(now, self.wheel_hist[-1][1:3] if wheel_ok else None))
            self.slam_event('recovery_start', now - r['t_lost'])
            self.get_logger().info(f'{self.me}: backing up {"along the last %.2f m driven" % bt.length if bt else "straight %.2f m" % self.rec_back}'
                                   f' at {self.rec_speed:.2f} m/s (attempt {r["tries"]}; wheel odometry '
                                   f'{"yes" if wheel_ok else "no: timed"})')
        if r['stage'] == 'drive':
            w = self.wheel_hist[-1] if self.wheel_hist else None
            wheel_ok = w is not None and now - w[0] < 0.5
            if r['bt'] is not None:
                if not wheel_ok:
                    self.stop_car()
                    r.update(stage='pause', t=now)
                    self.get_logger().warn(f'{self.me}: back-up stopped: wheel odometry stopped')
                    return
                v, wz, done = r['bt'].command(w[1:])
                why = 'end of the path' if done else ''
            else:                                         # straight back
                v, wz = -self.rec_speed, 0.0
                dist = math.dist(r['start'], w[1:3]) if (wheel_ok and r['start'] is not None) else None
                done = (dist is not None and dist >= self.rec_back) or \
                       (now - r['t_drive'] >= 1.5 * self.rec_back / max(self.rec_speed, 1e-3))
                why = f'{dist:.2f} m by wheel odometry' if dist is not None else 'time up'
            if done:
                self.stop_car()
                d_ = r['bt'].driven if r['bt'] is not None else (math.dist(r['start'], w[1:3]) if (wheel_ok and r['start']) else 0.0)
                r['driven'] += d_
                r.update(stage='pause', t=now)
                self.get_logger().info(f'{self.me}: back-up done ({why}); waiting {self.rec_wait:.0f} s for tracking')
                if self.test_lost:                        # test: the back-up itself is what is tested
                    self.test_lost = False
                return
            t0, xy0 = r['check']
            if now - t0 > 3.0 and xy0 is not None and wheel_ok:   # not moving although commanded
                if math.dist(xy0, w[1:3]) < 0.03:
                    if r['bt'] is not None:                       # path mode relies on the wheels: stop
                        self.stop_car()
                        r['driven'] += r['bt'].driven
                        r.update(stage='pause', t=now, tries=self.rec_tries)
                        self.get_logger().warn(f'{self.me}: backing up is blocked; stopping')
                        return
                    self.get_logger().warn(f'{self.me}: wheel odometry shows no motion while backing up '
                                           '(blocked, or odometry not updating); going on by time')
                r['check'] = (now, w[1:3])
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(v), float(wz)
            self.cmd_pub.publish(cmd)

    def backtrack(self, r, back_m):
        """A BackTrack over the last back_m metres driven before the loss, or None."""
        if r['loss'] is None or not self.wheel_hist or len(self.slam_hist) < 3:
            return None
        hist = [h for h in self.slam_hist if h[0] <= r['loss'][0]]
        path, dist = [hist[-1]], 0.0
        for h in reversed(hist[:-1]):
            dist += math.hypot(h[1] - path[-1][1], h[2] - path[-1][2])
            path.append(h)
            if dist >= back_m:
                break
        path = [(h[1], h[2], h[3]) for h in reversed(path)]
        t_loss = r['loss'][0]
        wl = min(self.wheel_hist, key=lambda w: abs(w[0] - t_loss))          # wheel pose at the loss
        if abs(wl[0] - t_loss) > 1.0 or len(path) < 3:
            return None
        bt = BackTrack(path, r['loss'][1:], wl[1:], speed=self.rec_speed)
        bt.sync(self.wheel_hist[-1][1:])
        return bt

    def stop_car(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())

    def slam_event(self, kind, duration):
        x, y, yaw = self.pose[self.me]
        g = self.goal
        bearing = dist = ''
        if g is not None:
            bearing = f'{math.degrees((math.atan2(g[1] - y, g[0] - x) - yaw + math.pi) % (2 * math.pi) - math.pi):.0f}'
            dist = f'{math.dist((x, y), g):.2f}'
        self.ev.writerow([f'{time.time():.3f}', kind, f'{duration:.1f}', f'{x:.3f}', f'{y:.3f}', f'{yaw:.3f}',
                          '' if g is None else f'{g[0]:.3f}', '' if g is None else f'{g[1]:.3f}', bearing, dist,
                          self.last_kind, self.t_decisions])
        self.ev_f.flush()

    def on_enable(self, m):
        if bool(m.data) == self.enabled:
            return
        self.enabled = bool(m.data)
        self.get_logger().info(f'{self.me}: exploring {"on" if self.enabled else "off (goal cancelled)"}')
        if not self.enabled:
            if self.goal_handle is not None:
                self.goal_seq += 1
                self.goal_handle.cancel_goal_async()
            self.goal, self.goal_yaw, self.paused_until = None, None, None
            self.end_path()
            self.publish_goal()

    def frame(self, a, name):
        return f'{a}/{name}' if self.prefixed else name

    def publish_known(self, res):
        """The map the policy decided on (own + merged teammates' grids, the
        training window) as an OccupancyGrid in my map_nav: for the live view."""
        planes, win = res['obs'].get('planes_full', res['obs']['planes'])[0, 0], res['window']
        free, occ = planes[0].cpu().numpy().astype(bool), planes[1].cpu().numpy().astype(bool)
        g = np.full(free.shape, -1, np.int8)
        g[free], g[occ] = 0, 100
        m = OccupancyGrid()
        m.header.frame_id = self.frame(self.me, 'map_nav')
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = float(win.cell)
        m.info.width, m.info.height = int(win.W), int(win.H)
        m.info.origin.position.x, m.info.origin.position.y = float(win.x0), float(win.y0)
        m.info.origin.orientation.w = 1.0
        m.data = g.reshape(-1).tolist()
        self.known_pub.publish(m)

    def send(self, goal, goal_yaw=None):
        x, y, _ = self.pose[self.me]
        if goal_yaw is None and goal == self.goal:
            goal_yaw = self.goal_yaw                    # resending a revisit pose keeps its heading
        prev = self.goal
        self.goal, self.goal_yaw = goal, goal_yaw
        self.goal_seq += 1
        seq = self.goal_seq
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = self.frame(self.me, 'map_nav')
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(goal[0]), float(goal[1])
        # a revisit pose: the heading the teammate had there (the same view); else the straight line from
        # the car to the goal: the way it drives in, so Nav2 (yaw tolerance 0.6 rad) does not turn the car
        # on the spot at the goal, where the camera could swing towards an obstacle it has not seen. (The
        # last step of the grid path was tried: it can differ from the car's heading by more than the
        # tolerance, and the cars then manoeuvred at their goals for minutes; Isaac, 13 October.)
        if goal_yaw is not None:
            yaw = goal_yaw
        else:
            yaw = math.atan2(goal[1] - y, goal[0] - x)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        # progress watch: from now for a new goal; a goal moved by less than progress_keep_m (a planner revising
        # its target every second) keeps the time of the last real progress, so replanning cannot hold off the
        # no-progress failure of a car that does not advance
        if prev is not None and math.dist(prev, goal) < self.progress_keep_m:
            self.nav_left, self.best_left = None, math.dist((x, y), goal)
        else:
            self.nav_left, self.best_left, self.best_t = None, math.inf, time.monotonic()
        self.nav.send_goal_async(msg, feedback_callback=lambda fb: self.on_feedback(fb, seq)).add_done_callback(
            lambda f: self.on_accepted(f, seq, goal))
        self.publish_goal()

    def on_feedback(self, fb, seq):
        if seq == self.goal_seq:
            d = float(fb.feedback.distance_remaining)
            self.nav_left = d if d > 0.0 else None          # 0 before Nav2 has a path

    def on_accepted(self, fut, seq, goal):
        h = fut.result()
        if seq != self.goal_seq:
            return
        if not h.accepted:
            self.fail(goal, 'rejected')
            return
        self.goal_handle = h
        if self.nav2_since is None:
            self.nav2_since = time.monotonic()
        h.get_result_async().add_done_callback(lambda f: self.on_result(f, seq, goal))

    def on_result(self, fut, seq, goal):
        if seq != self.goal_seq:
            return            # replaced by a newer goal
        st = fut.result().status
        if st == GoalStatus.STATUS_ABORTED:
            self.fail(goal, 'aborted')
        else:             # reached, or cancelled (the safety gate on a tracking loss)
            if st == GoalStatus.STATUS_SUCCEEDED:
                # A reached goal is not offered again for a while: with a forward camera a
                # frontier the car stands on can stay a frontier (training's sensor saw all around).
                self.blocked.append((goal[0], goal[1], time.monotonic() + self.block_time, 0.15, 'reached'))
                self.unstick_settle()
                self.on_reached(goal)
                x, y, yaw = self.pose[self.me]
                msg = f'{self.me}: reached ({goal[0]:.2f}, {goal[1]:.2f}) at {math.dist((x, y), goal):.2f} m'
                if self.goal_yaw is not None:
                    err = (yaw - self.goal_yaw + math.pi) % (2 * math.pi) - math.pi
                    msg += f'; revisit pose, heading off by {math.degrees(err):.0f} deg'
                self.get_logger().info(msg)
            self.goal = None
            self.publish_goal()
            if st == GoalStatus.STATUS_SUCCEEDED:
                self.path_step(time.monotonic())
            else:
                self.end_path()

    def reoffer_blocks(self):
        """The blocked goals that stay blocked when only goals near ones just reached are left: failed goals, and
        reached goals within reoffer_min_m of the car (it would reach them again at once, and decide again and
        again: a frontier under a car whose camera looks forward, Isaac, 16 Oct 2026)."""
        xy = self.pose[self.me][:2]
        return [b for b in self.blocked if b[4] != 'reached' or math.dist(xy, b[:2]) < self.reoffer_min_m]

    def on_reached(self, goal):
        """A goal was reached (Nav2 success, or within near_dist for near_s s); planners may keep track."""

    def unsticking(self):
        """The stuck-car layer is driving the car (back-up or wedge escape): nothing else may send goals."""
        return self.unstick['bt'] is not None or self.unstick['esc'] is not None

    # ── revisit paths ─────────────────────────────────────────────────────
    def confirm_ref(self, kind, mate):
        """What the correction of a revisit path will look like: a loop closure of my own map (own path), or
        a new link with that teammate; counted from now."""
        if not self.settle_s:
            return None
        if kind == 'loop':
            return {'kind': 'loop', 'corr': self.metrics[11], 'edges': len(self.own_edges)}
        return {'kind': 'link', 'mate': mate, 'links': self.links.get(mate, 0)}

    def path_confirmed(self):
        cf = self.confirm
        if cf is None:
            return False
        if cf['kind'] == 'loop':
            loop = self.metrics[11] > cf['corr'] and time.monotonic() - self.last_new_merge_t > 10.0
            return loop or len(self.own_edges) > cf['edges']
        return self.links.get(cf['mate'], 0) > cf['links']

    def path_step(self, now):
        """A pose of a revisit path reached: on to the next one, or (the last) wait for the correction unless
        it has come. Returns False when there is no revisit path (decide as usual)."""
        if self.path:
            x, y, yaw = self.path.pop(0)
            self.goal_t0 = now                      # each leg is a trip of its own (training: trip per pose)
            self.send((x, y), yaw)
            return True
        if self.confirm is None:
            return False
        if self.path_confirmed():
            self.confirm = None
            return False
        self.settle_until = now + self.settle_s
        self.get_logger().info(f'{self.me}: end of the revisit path: waiting up to {self.settle_s:.0f} s for the correction')
        return True

    def end_path(self):
        self.path, self.settle_until, self.confirm = [], None, None

    def fail(self, goal, why):
        self.end_path()
        self.get_logger().info(f'{self.me}: goal ({goal[0]:.2f}, {goal[1]:.2f}) {why}; blocked for {self.block_time:.0f} s')
        now = time.monotonic()
        self.blocked.append((goal[0], goal[1], now + self.block_time, 0.3, 'failed'))
        self.goal = None
        self.publish_goal()
        if self.nav2_since is None or now - self.nav2_since < self.unstick_grace:
            return                     # Nav2 starting up: its servers time out (lab, 17 Dec 2026), the car is not stuck
        if self.unstick_on and self.me in self.pose:
            xy = self.pose[self.me][:2]
            self.aborts.append((now, xy))
            while self.aborts and now - self.aborts[0][0] > self.unstick_window:
                self.aborts.popleft()
            # the last N failures, not all in the window: an older failure elsewhere (before a back-up)
            # kept the car "moving" while 6 goals failed at one spot (lab, 23 Nov)
            last = list(self.aborts)[-self.unstick_aborts:]
            # A wedged car (its outline into an obstacle on its own grid: Nav2's "start in lethal") does not
            # wait for more failures: every goal fails there, and the policy's WAITs between them only add
            # time (lab, 11 Dec 2026: 3 failures took 79 s, the car stood still 136 s in all).
            wedged = self.escape_on and self.wedge() is not None
            if wedged or (len(last) >= self.unstick_aborts
                          and all(math.dist(a[1], xy) < self.unstick_move for a in last)):
                while len(self.aborts) > self.unstick_aborts:   # unstuck() reports these
                    self.aborts.popleft()
                self.unstuck(now)

    # ── stuck car: costmaps walled in (module docstring) ──────────────────
    def clear_costmaps(self):
        for c in self.clear_srv:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().warn(f'{self.me}: costmap clearing service {c.srv_name} not available')

    def unstick_settle(self):
        """The car is out of its stuck spell (it reached a goal, or lost tracking): the next spell starts at
        step 1. Not while the stuck layer is driving (back-up or escape)."""
        u = self.unstick
        if u['bt'] is None and u['esc'] is None:
            u['step'], u['xy'] = 0, None

    def unstuck(self, now, test=False):
        self.dgen += 1                                  # a decision being computed no longer applies
        u, first = self.unstick, (self.aborts[0][0] if self.aborts else now)
        if self.goal_handle is not None and self.goal is not None:   # Nav2 must not drive meanwhile
            self.goal_seq += 1                                         # (the cancel is not a failure)
            self.goal_handle.cancel_goal_async()
            self.goal = None
            self.publish_goal()
        xy = self.pose[self.me][:2] if self.me in self.pose else None
        if now - u['t'] > self.unstick_reset or (xy is not None and u['xy'] is not None
                                                 and math.dist(xy, u['xy']) > self.unstick_moved):
            u['step'] = 0
        u['step'] += 1
        u['t'], u['xy'] = now, xy
        n = len(self.aborts)
        self.aborts.clear()
        what = ('test' if test else f'{n} goal{"s" if n != 1 else ""} aborted in {now - first:.0f} s without moving')
        # the goals that failed while stuck failed because of the walls, not because of where they are
        self.blocked = [b for b in self.blocked if not (b[4] == 'failed' and b[2] - self.block_time >= first - 1.0)]
        # a wedged car escapes at any step: every goal fails there, and the arc is short and keeps clear
        # (lab, 17 Dec 2026: at step 3 a wedged car only logged "needs help" for 140 s)
        esc = self.wedge() if self.escape_on else None
        label = {1: 'stuck', 2: 'stuck again'}.get(u['step'], 'still stuck')
        if esc is not None and self.start_escape(esc, f'{label} ({what})'):
            self.clear_costmaps()
            return
        if esc is not None and u['step'] == 1:
            # wedged with no arc out: the obstacle is on the car's own grid (Nav2's static layer), so
            # clearing the costmaps changes nothing; retracing the path driven in is what got the car out
            # (lab, 11 Dec 2026: 60 s later, at step 2). Go to that step now.
            u['step'] = 2
            what += '; wedged with no arc out'
        if u['step'] == 1:
            self.clear_costmaps()
            self.slam_event('stuck_clear', 0.0)
            self.get_logger().warn(f'{self.me}: stuck ({what}): cleared the costmaps')
        elif u['step'] == 2:
            bt = self.path_back(self.unstick_back)
            if bt is None:
                self.clear_costmaps()
                self.slam_event('stuck_clear', 0.0)
                self.get_logger().warn(f'{self.me}: stuck again ({what}); no path to back up along '
                                       '(no wheel odometry or no path driven): cleared the costmaps again')
                return
            u.update(bt=bt, t_drive=now, check=(now, self.wheel_hist[-1][1:3]))
            self.slam_event('stuck_backup', 0.0)
            self.get_logger().warn(f'{self.me}: stuck ({what}): retracing {bt.length:.2f} m of the path driven '
                                   f'({"forwards: it was driven in reverse" if bt.sign > 0 else "in reverse"}), '
                                   'then clearing the costmaps')
        else:
            self.slam_event('stuck_help', 0.0)
            self.get_logger().error(f'{self.me}: still stuck ({what}) after clearing the costmaps and backing up: '
                                    f'needs help (trying again after {self.unstick_reset:.0f} s)')

    # ── wedged car: drive out on the car's own grid (module docstring) ────
    def wedge(self):
        """A WedgeEscape for the car where it is now if it is wedged (outline closer than escape_target to an
        obstacle on its own grid), else None."""
        g = self.grid.get(self.me)
        if g is None or self.me not in self.pose or self.lost_since is not None:
            return None
        hist = list(self.slam_hist)[-150:]                 # the last few metres driven: passable ground
        esc = WedgeEscape(g.data, g.resolution, g.origin_x, g.origin_y, self.pose[self.me],
                          driven=[(h[1], h[2], h[3]) for h in hist], target=self.escape_target,
                          max_len=self.escape_max_len)
        return esc if esc.wedged() else None

    def start_escape(self, esc, why):
        """Drive the first escape arc; False if there is none (the usual step runs instead)."""
        plan = esc.plan()
        c0 = esc.clearance(esc.pose)
        if plan is None:
            self.get_logger().warn(f'{self.me}: {why}: wedged ({100 * c0:.0f} cm from an obstacle on its grid), '
                                   'but no short arc leads out over known ground')
            return False
        u = self.unstick
        n = 1 if u['esc'] is None else u['esc']['segments'] + 1
        self.begin_segment(plan, n)
        if n == 1:
            self.slam_event('stuck_escape', 0.0)
        sign, k, length, _, c1 = plan
        self.get_logger().warn(f'{self.me}: {why}: wedged, {100 * c0:.0f} cm from an obstacle on its grid; '
                               f'escape arc {n}: {"forward" if sign > 0 else "reverse"} {length:.2f} m at '
                               f'radius {"inf" if k == 0 else f"{1 / k:+.2f}"} m, to {100 * c1:.0f} cm')
        return True

    def begin_segment(self, plan, n):
        now = time.monotonic()
        w = self.wheel_hist[-1] if self.wheel_hist else None
        wheel = w if (w is not None and now - w[0] < 0.5) else None
        front0 = self.scan_front[0] if now - self.scan_front[1] < 0.5 else math.inf
        self.unstick['esc'] = {'plan': plan, 'segments': n, 't_drive': now, 'driven': 0.0, 'front0': front0,
                               'last': wheel[1:3] if wheel else None, 'check': (now, wheel[1:3] if wheel else None)}

    def escape_tick(self, now):
        u, e = self.unstick, self.unstick['esc']
        sign, k, length, _, _ = e['plan']
        w = self.wheel_hist[-1] if self.wheel_hist else None
        wheel = w if (w is not None and now - w[0] < 0.5) else None
        if wheel is not None and e['last'] is not None:
            e['driven'] += math.dist(e['last'], wheel[1:3])
        e['last'] = wheel[1:3] if wheel else e['last']
        stop = None
        if self.lost_since is not None:
            stop = 'tracking lost'
        elif wheel is not None and e['driven'] >= length:
            stop = 'done'
        elif wheel is None and now - e['t_drive'] >= length / max(self.escape_speed, 1e-3):
            stop = 'done (timed: no wheel odometry)'
        elif now - e['t_drive'] > 3.0 * length / max(self.escape_speed, 1e-3) + 2.0:
            stop = 'time up'
        elif (sign > 0 and now - self.scan_front[1] < 0.5 and self.scan_front[0] < self.escape_scan_stop
              and self.scan_front[0] < e['front0'] - 0.02):
            stop = f'obstacle {100 * self.scan_front[0]:.0f} cm ahead and closer than at the start'
        else:
            t0, xy0 = e['check']
            if now - t0 > 3.0:
                if wheel is not None and xy0 is not None and math.dist(xy0, wheel[1:3]) < 0.02:
                    stop = 'blocked (the wheels do not move)'
                e['check'] = (now, wheel[1:3] if wheel else None)
        if stop is None:
            cmd = Twist()
            cmd.linear.x = float(sign * self.escape_speed)
            cmd.angular.z = float(sign * self.escape_speed * k)
            self.cmd_pub.publish(cmd)
            return
        self.stop_car()
        self.get_logger().info(f"{self.me}: escape arc {e['segments']}: {stop} after {e['driven']:.2f} m")
        if stop == 'tracking lost':                        # the tracking recovery takes over
            u['esc'] = None
            return
        nxt = self.wedge()
        if nxt is None:
            u['esc'] = None
            self.clear_costmaps()
            self.slam_event('stuck_escaped', 0.0)
            self.get_logger().info(f'{self.me}: out of the wedge; clearing the costmaps and deciding again')
            return
        plan = nxt.plan() if e['segments'] < self.escape_segments else None
        if plan is None:
            u['esc'] = None
            self.clear_costmaps()
            self.get_logger().warn(f"{self.me}: still wedged after {e['segments']} escape arcs "
                                   f'({100 * nxt.clearance(nxt.pose):.0f} cm); clearing the costmaps and deciding again')
            return
        self.begin_segment(plan, e['segments'] + 1)
        sign, k, length, c0, c1 = plan
        self.get_logger().info(f"{self.me}: escape arc {e['segments']}: {'forward' if sign > 0 else 'reverse'} "
                               f"{length:.2f} m at radius {'inf' if k == 0 else f'{1 / k:+.2f}'} m, "
                               f'{100 * c0:.0f} -> {100 * c1:.0f} cm')

    def path_back(self, back_m):
        """A BackTrack over the last back_m metres driven, from where the car is now, or None."""
        now = time.monotonic()
        if not self.wheel_hist or now - self.wheel_hist[-1][0] > 0.5 or len(self.slam_hist) < 3:
            return None
        hist = list(self.slam_hist)
        path, dist = [hist[-1]], 0.0
        for h in reversed(hist[:-1]):
            dist += math.hypot(h[1] - path[-1][1], h[2] - path[-1][2])
            path.append(h)
            if dist >= back_m:
                break
        if len(path) < 3:
            return None
        here = (*self.pose[self.me][:2], self.pose[self.me][2])
        pts, wheel = [(h[1], h[2], h[3]) for h in reversed(path)], self.wheel_hist[-1][1:]
        bt = BackTrack(pts, here, wheel, speed=self.rec_speed)
        bt.sync(wheel)
        if bt.target_in_front(wheel):        # the last stretch was driven in reverse (a Nav2 manoeuvre):
            bt = BackTrack(pts, here, wheel, speed=self.rec_speed, forward=True)   # retrace it forwards
            bt.sync(wheel)
        return bt

    def unstick_tick(self):
        u = self.unstick
        if u['esc'] is not None:
            self.escape_tick(time.monotonic())
            return
        if u['bt'] is None:
            return
        now = time.monotonic()
        w = self.wheel_hist[-1] if self.wheel_hist else None
        if self.lost_since is not None or w is None or now - w[0] > 0.5:
            self.stop_car()
            u['bt'] = None
            self.get_logger().warn(f'{self.me}: back-up out of the stuck spot stopped (tracking lost or no wheel odometry)')
            return
        v, wz, done = u['bt'].command(w[1:])
        t0, xy0 = u['check']
        blocked = now - t0 > 3.0 and math.dist(xy0, w[1:3]) < 0.03
        if now - t0 > 3.0:
            u['check'] = (now, w[1:3])
        if done or blocked or now - u['t_drive'] > 3.0 * self.unstick_back / max(self.rec_speed, 1e-3):
            self.stop_car()
            self.get_logger().info(f"{self.me}: retraced {u['bt'].driven:.2f} m"
                                   f"{' (blocked)' if blocked else ''}; clearing the costmaps and deciding again")
            u['bt'] = None
            self.clear_costmaps()
            return
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(wz)
        self.cmd_pub.publish(cmd)

    def publish_goal(self):
        m = PointStamped()
        m.header.frame_id = self.frame(self.me, 'map_nav')
        m.header.stamp = self.get_clock().now().to_msg()
        if self.goal is not None:
            m.point.x, m.point.y, m.point.z = float(self.goal[0]), float(self.goal[1]), 1.0
        self.goal_pub.publish(m)

    def shutdown(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
        self.log_f.close()
        self.ev_f.close()


def main():
    rclpy.init()
    node = Planner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:                          # a second Ctrl-C (ros2 launch sends one) must not abort the cleanup
            node.shutdown()
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
