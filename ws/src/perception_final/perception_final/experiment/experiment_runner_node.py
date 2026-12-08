#!/usr/bin/env python3
"""
experiment_runner — [EXPERIMENT] repeat the same start -> goal run N times, time it, log it

  ros2 run perception_final experiment_runner --ros-args \
      --params-file ~/Perception_Final/ws/src/perception_final/config/experiment.yaml \
      -p case:=static            # static | cross_rl | cross_lr | free

Needs navigation.launch.py running (controller:=dwb or mppi). The controller name
is read from /controller_server automatically and goes into the file names.

One run
  1. [Enter]  you confirm the robot is ready (person / box in place)
  2. first run only: publish /initialpose = start pose (robot must be on the tape)
  3. send NavigateToPose(goal); the clock starts when Nav2 ACCEPTS the goal
  4. while driving, log at log_rate Hz: map pose (TF), cmd_vel, odom speed,
     LiDAR clearance, Nav2 recoveries
  5. when the robot is cue_along metres along the straight segment:
     big "GO" + sound + /experiment/cue  -> the person starts walking (cross cases)
  6. Nav2 result -> metrics -> results/<controller>_<case>/run_XX.csv + summary.csv
  7. return_to_start: Nav2 drives back to the start pose (AMCL keeps tracking,
     so the initial pose is NOT reset again); otherwise carry it back and the
     initial pose is re-sent before the next run.

Straight segment (the part the assignment measures) = line seg_a -> seg_b in the
map. "along" = progress on that line, "lateral" = signed offset (+ = left).

Metrics per run (summary.csv)
  status            SUCCEEDED / ABORTED / CANCELED / TIMEOUT
  t_total           goal accepted -> result [s]
  t_straight        time spent inside the straight segment [s]
  path_len          driven length (map frame) [m]
  max_abs_lat       largest |lateral| inside the segment [m]   (how far it swerved)
  mean_abs_lat      mean |lateral| inside the segment [m]
  heading_drift_deg mean heading error vs the segment direction while |lateral| < 5 cm
                    and no obstacle within 0.6 m — "does it drive crooked?" check
  min_front         smallest LiDAR range in the front +-front_half_angle sector [m]
  min_all           smallest LiDAR range all around [m] (walls included)
  n_stops           times the robot stood still > stop_time inside the segment
  recoveries        Nav2 number_of_recoveries
  final_err         distance robot -> goal at the end [m]

Parameters: config/experiment.yaml
"""
import csv
import math
import os
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from perception_final.common.utils import quat_from_yaw, wrap, yaw_from_quat

STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
SAMPLE_FIELDS = ['t', 'x', 'y', 'yaw', 'along', 'lateral', 'v_cmd', 'w_cmd',
                 'v_odom', 'w_odom', 'min_front', 'min_all', 'recoveries', 'cue']
SUMMARY_FIELDS = ['run', 'controller', 'case', 'stamp', 'status', 't_total', 't_straight',
                  'path_len', 'max_abs_lat', 'mean_abs_lat', 'heading_drift_deg',
                  'min_front', 'min_all', 'n_stops', 'recoveries', 'final_err', 'note']
SOUND = '/usr/share/sounds/freedesktop/stereo/complete.oga'


def banner(text):
    line = '█' * 60
    print(f'\n{line}\n██{text.center(56)}██\n{line}\n', flush=True)


class ExperimentRunner(Node):

    def __init__(self):
        super().__init__('experiment_runner')
        p = self.declare_parameter
        p('case', 'free')                     # static | cross_rl | cross_lr | free
        p('n_runs', 10)
        p('start', [0.0, 0.0, 0.0])           # x, y, yaw[deg] in map
        p('goal', [2.69, -2.95, -90.0])
        p('seg_a', [2.65, -0.45])             # straight segment start (map)
        p('seg_b', [2.69, -2.95])             # straight segment end (map)
        p('seg_half_width', 0.5)              # |lateral| larger than this = not in segment
        p('cue_along', 1.0)                   # [m] along the segment -> "GO" for the person
        p('cue_sound', True)
        p('timeout', 120.0)                   # [s] cancel the goal after this
        p('return_to_start', True)
        p('log_rate', 20.0)                   # [Hz]
        p('front_half_angle', 30.0)           # [deg] sector for min_front
        p('stop_speed', 0.01)                 # [m/s] slower than this = standing
        p('stop_time', 0.5)                   # [s] standing this long = one stop
        p('results_dir', '~/Perception_Final/results')
        p('global_frame', 'map')
        p('base_frame', 'base_footprint')
        p('scan_topic', '/scan_fixed')
        p('cmd_topic', '/cmd_vel')
        p('controller_label', '')             # '' = ask /controller_server
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cue_pub = self.create_publisher(Bool, '/experiment/cue', 10)
        self.create_subscription(LaserScan, g('scan_topic'), self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, g('cmd_topic'), self._on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)

        self.lock = threading.Lock()
        self.scan_min_front = float('nan')
        self.scan_min_all = float('nan')
        self.cmd = (0.0, 0.0)
        self.odom = (0.0, 0.0)
        self.recoveries = 0
        self.recording = False
        self.goal_handle = None            # active Nav2 goal (cancelled on Ctrl+C)
        self.last_scan = self.last_odom = 0.0   # wall time of the last message
        self.odom_age = 0.0                      # smoothed delay of /odom [s] (2026-12-02: 2 s lag)
        self.max_odom_age = 0.0                  # worst delay during the current run
        self.warned_late = False
        self.samples = []
        self.t0 = None
        self.cued = False
        self.create_timer(1.0 / g('log_rate'), self._log_tick)

        ax, ay = g('seg_a')
        bx, by = g('seg_b')
        L = math.hypot(bx - ax, by - ay)
        self.seg = (ax, ay, (bx - ax) / L, (by - ay) / L, L)   # origin, unit dir, length

    # ── sensors ─────────────────────────────────────────────────────────────
    def _on_scan(self, m: LaserScan):
        self.last_scan = time.time()
        half = math.radians(self.g('front_half_angle'))
        front, allr = float('inf'), float('inf')
        a = m.angle_min
        for r in m.ranges:
            if m.range_min < r < m.range_max:
                allr = min(allr, r)
                if abs(wrap(a)) <= half:
                    front = min(front, r)
            a += m.angle_increment
        with self.lock:
            self.scan_min_front, self.scan_min_all = front, allr

    def _on_cmd(self, m: Twist):
        self.cmd = (m.linear.x, m.angular.z)

    def _on_odom(self, m: Odometry):
        self.last_odom = time.time()
        # age of the data when it arrives (robot and PC clocks agree: /scan is ~0.02 s)
        age = self.last_odom - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        self.odom_age = 0.8 * self.odom_age + 0.2 * age
        self.odom = (m.twist.twist.linear.x, m.twist.twist.angular.z)

    def robot_pose(self):
        try:
            t = self.tf.lookup_transform(self.g('global_frame'), self.g('base_frame'), Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation)

    def seg_coords(self, x, y):
        ax, ay, ux, uy, _ = self.seg
        dx, dy = x - ax, y - ay
        along = dx * ux + dy * uy
        lateral = -dx * uy + dy * ux          # + = left of the travel direction
        return along, lateral

    def _log_tick(self):
        if not self.recording:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        x, y, yaw = pose
        along, lat = self.seg_coords(x, y)
        if not self.cued and along >= self.g('cue_along') and abs(lat) < self.g('seg_half_width'):
            self.cued = True
            self.cue_pub.publish(Bool(data=True))
            threading.Thread(target=self._announce_go, daemon=True).start()
        self.max_odom_age = max(self.max_odom_age, self.odom_age)
        if self.odom_age > 0.5 and not self.warned_late:
            self.warned_late = True
            print(f'\n  !! /odom is {self.odom_age:.1f} s late DURING the run (WiFi) - '
                  'robot may oscillate; consider x (discard)', flush=True)
        with self.lock:
            mf, ma = self.scan_min_front, self.scan_min_all
        self.samples.append([time.time() - self.t0, x, y, yaw, along, lat, *self.cmd,
                             *self.odom, mf, ma, self.recoveries, int(self.cued)])

    def _announce_go(self):
        banner('GO !  WALK NOW')
        if self.g('cue_sound') and os.path.exists(SOUND) and shutil.which('paplay'):
            subprocess.Popen(['paplay', SOUND], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        else:
            print('\a', end='', flush=True)

    # ── Nav2 helpers ────────────────────────────────────────────────────────
    def robot_data_ok(self, max_age=1.0, max_odom_delay=0.5):
        now = time.time()
        if not (now - self.last_odom < max_age and now - self.last_scan < max_age):
            print('  !! no /odom or /scan from the robot in the last second (WiFi / bringup?)')
            return False
        if self.odom_age > max_odom_delay:
            print(f'  !! /odom arrives {self.odom_age:.1f} s late (WiFi / robot CPU) - '
                  'Nav2 would use a stale pose')
            return False
        return True

    def controller_name(self):
        if self.g('controller_label'):
            return self.g('controller_label')
        cli = self.create_client(GetParameters, '/controller_server/get_parameters')
        if not cli.wait_for_service(timeout_sec=30.0):
            return 'unknown'
        fut = cli.call_async(GetParameters.Request(names=['FollowPath.plugin']))
        t_end = time.time() + 5.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        if not fut.done() or not fut.result().values:
            return 'unknown'
        plugin = fut.result().values[0].string_value.lower()
        return 'mppi' if 'mppi' in plugin else 'dwb' if 'dwb' in plugin else plugin

    def make_pose(self, xyyaw):
        x, y, yaw_deg = xyyaw
        ps = PoseStamped()
        ps.header.frame_id = self.g('global_frame')
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        q = quat_from_yaw(math.radians(yaw_deg))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        return ps

    def pose_near_start(self, tol_xy=0.25, tol_yaw_deg=15.0):
        pose = self.robot_pose()
        if pose is None:
            return False
        sx, sy, syaw = self.g('start')
        return (math.hypot(pose[0] - sx, pose[1] - sy) < tol_xy
                and abs(math.degrees(wrap(pose[2] - math.radians(syaw)))) < tol_yaw_deg)

    def set_initial_pose_checked(self):
        """Send the initial pose and wait until AMCL's map pose is really at the start.
        (mppi_cross_rl run 5: the first samples were still at the previous goal.)"""
        for attempt in range(3):
            self.set_initial_pose()
            t_end = time.time() + 5.0
            while time.time() < t_end:
                if self.pose_near_start():
                    return True
                time.sleep(0.2)
            print(f'  initial pose not accepted yet (attempt {attempt + 1}/3), sending again')
        return False

    def set_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        ps = self.make_pose(self.g('start'))
        msg.header, msg.pose.pose = ps.header, ps.pose
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.02 ** 2 * 4      # (4 cm)^2-ish position
        cov[35] = math.radians(3.0) ** 2     # 3 deg yaw
        msg.pose.covariance = cov
        for _ in range(3):
            self.init_pub.publish(msg)
            time.sleep(0.3)
        time.sleep(1.5)                        # let AMCL settle

    def wait_fresh_tf(self, max_age=0.6, hold=1.0, timeout=15.0):
        """Wait until map->odom (AMCL) and odom->base (robot, over WiFi) are both fresh for
        `hold` seconds. 8 Dec: a goal sent during a 1.5-2.4 s WiFi stall of the robot's TF made
        Nav2 answer "Reached the goal!" without moving (goal transformed with stale TF)."""
        t_end, ok_since = time.time() + timeout, None
        while time.time() < t_end:
            try:
                now = time.time()
                a1 = self.tf.lookup_transform('odom', 'base_footprint', Time())
                a2 = self.tf.lookup_transform('map', 'odom', Time())
                age_odom = now - (a1.header.stamp.sec + a1.header.stamp.nanosec * 1e-9)
                age_map = now - (a2.header.stamp.sec + a2.header.stamp.nanosec * 1e-9)
                fresh = age_odom < max_age and age_map < max_age + 0.3
            except Exception:
                fresh = False
            if fresh:
                ok_since = ok_since or time.time()
                if time.time() - ok_since >= hold:
                    return True
            else:
                ok_since = None
            time.sleep(0.05)
        print('  !! TF still stale after %.0f s (robot WiFi?) - sending the goal anyway' % timeout)
        return False

    def navigate(self, xyyaw, record):
        """Send a goal and block until it finishes. Returns (status, t_total)."""
        self.recoveries = 0
        self.wait_fresh_tf()
        goal = NavigateToPose.Goal(pose=self.make_pose(xyyaw))
        fut = self.nav.send_goal_async(goal, feedback_callback=self._on_feedback)
        while not fut.done():
            time.sleep(0.02)
        handle = fut.result()
        if not handle.accepted:
            return 'REJECTED', 0.0
        self.goal_handle = handle
        t_start = time.time()
        if record:
            self.samples, self.cued, self.t0 = [], False, t_start
            self.max_odom_age, self.warned_late = 0.0, False
            self.recording = True
        res_fut = handle.get_result_async()
        timeout = self.g('timeout')
        while not res_fut.done():
            if time.time() - t_start > timeout:
                handle.cancel_goal_async()
                time.sleep(1.0)
                self.recording = False
                return 'TIMEOUT', time.time() - t_start
            time.sleep(0.02)
        t_total = time.time() - t_start
        self.recording = False
        self.goal_handle = None
        status = STATUS.get(res_fut.result().status, str(res_fut.result().status))
        if status == 'SUCCEEDED' and t_total < 5.0:
            # 8 Dec: Nav2 "Reached the goal!" after 1 s without moving (stale map->odom TF)
            print(f'  !! Nav2 says SUCCEEDED after {t_total:.1f} s - the robot cannot have driven '
                  f'there. Counted as FAKE_SUCCESS (stale TF?). Check the robot, then repeat.')
            status = 'FAKE_SUCCESS'
        return status, t_total

    def _on_feedback(self, fb):
        self.recoveries = fb.feedback.number_of_recoveries

    # ── metrics ─────────────────────────────────────────────────────────────
    def metrics(self, status, t_total):
        S = self.samples
        g = self.g
        if not S:
            return dict(status=status, t_total=round(t_total, 2), note='no samples')
        _, _, ux, uy, L = self.seg
        seg_dir = math.atan2(uy, ux)
        inside = [s for s in S if 0.0 <= s[4] <= L and abs(s[5]) < g('seg_half_width')]
        dt = 1.0 / g('log_rate')
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(S, S[1:]))
        lat = [abs(s[5]) for s in inside]
        # heading drift: only where the robot is near the line and nothing is close
        straight = [wrap(s[3] - seg_dir) for s in inside if abs(s[5]) < 0.05 and s[10] > 0.6]
        # stops: consecutive samples slower than stop_speed inside the segment
        n_stops, run_len = 0, 0
        for s in inside:
            if abs(s[8]) < g('stop_speed'):
                run_len += 1
                if run_len * dt >= g('stop_time') and run_len * dt < g('stop_time') + dt:
                    n_stops += 1
            else:
                run_len = 0
        gx, gy, _ = g('goal')
        last = S[-1]
        fin = lambda v: round(v, 3) if math.isfinite(v) else ''  # noqa: E731
        return dict(
            status=status, t_total=round(t_total, 2),
            t_straight=round(len(inside) * dt, 2), path_len=round(path, 3),
            max_abs_lat=fin(max(lat)) if lat else '', mean_abs_lat=fin(sum(lat) / len(lat)) if lat else '',
            heading_drift_deg=fin(math.degrees(sum(straight) / len(straight))) if straight else '',
            min_front=fin(min(s[10] for s in S)), min_all=fin(min(s[11] for s in S)),
            n_stops=n_stops, recoveries=max(s[12] for s in S),
            final_err=fin(math.hypot(last[1] - gx, last[2] - gy)), note='')

    # ── main loop (runs in the main thread; ROS spins in another) ───────────
    def run(self):
        g = self.g
        if not self.nav.wait_for_server(timeout_sec=10.0):
            print('Nav2 navigate_to_pose not available — is navigation.launch.py running?')
            return
        ctrl = self.controller_name()
        if ctrl == 'unknown':
            print('Cannot read the controller from /controller_server (Nav2 still starting?).\n'
                  'Wait until RViz shows the map, then start again '
                  '(or pass -p controller_label:=dwb|mppi).')
            return
        case = g('case')
        out_dir = os.path.join(os.path.expanduser(g('results_dir')), f'{ctrl}_{case}')
        os.makedirs(out_dir, exist_ok=True)
        summary = os.path.join(out_dir, 'summary.csv')
        done = 0
        if os.path.exists(summary):
            with open(summary) as f:
                done = sum(1 for _ in f) - 1
        print(f'\ncontroller={ctrl}  case={case}  -> {out_dir}  ({done} runs already there)')
        print(f'start={g("start")}  goal={g("goal")}  segment {g("seg_a")} -> {g("seg_b")}  '
              f'cue at {g("cue_along")} m')

        need_init = True
        run = done + 1
        while run <= g('n_runs'):
            ans = input(f'\n[run {run}/{g("n_runs")}] Enter = start, '
                        f'i = re-send initial pose first, q = quit: ').strip().lower()
            if ans == 'q':
                break
            if not self.robot_data_ok():
                print('  not started')
                continue
            if need_init or ans == 'i':
                print('initial pose -> start (robot must be on the tape)')
                if not self.set_initial_pose_checked():
                    print('  !! AMCL pose is not at the start - check RViz '
                          '(2D Pose Estimate), then Enter again')
                    continue
                need_init = False
            elif not self.pose_near_start(tol_xy=0.5, tol_yaw_deg=30.0) and not g('return_to_start'):
                print('  !! robot pose is not near the start - press i to re-send the initial pose')
                continue
            print('driving ...')
            status, t_total = self.navigate(g('goal'), record=True)
            for _ in range(5):                     # Nav2 activates only after the first pose
                if status != 'REJECTED':
                    break
                print('  goal rejected (Nav2 still activating?) - retrying in 3 s')
                time.sleep(3.0)
                status, t_total = self.navigate(g('goal'), record=True)
            if status == 'REJECTED':
                print('  !! Nav2 rejected the goal (not active yet / not localized) - not saved, '
                      'same run number again')
                continue
            m = self.metrics(status, t_total)
            m.update(run=run, controller=ctrl, case=case, stamp=time.strftime('%Y-%m-%d %H:%M:%S'))
            if self.max_odom_age > 0.5:
                print(f'  !! /odom was up to {self.max_odom_age:.1f} s late in this run - '
                      'results unreliable, type x to discard')
            if isinstance(m.get('path_len'), float) and m['path_len'] < 0.5:
                print(f'  !! robot moved only {m["path_len"]:.2f} m - this run is probably bogus '
                      '(stale TF / Nav2 not ready): type x to discard')
            note = input(f'  {status}  {t_total:.1f} s  max|lat| {m.get("max_abs_lat")} m  '
                         f'stops {m.get("n_stops")}  -> note (Enter = none, x = discard run): ').strip()
            if note.lower() == 'x':
                print('  discarded (not saved)')
            else:
                m['note'] = note
                with open(os.path.join(out_dir, f'run_{run:02d}.csv'), 'w', newline='') as f:
                    w = csv.writer(f)
                    w.writerow(SAMPLE_FIELDS)
                    w.writerows([[round(v, 4) if isinstance(v, float) else v for v in s]
                                 for s in self.samples])
                new = not os.path.exists(summary)
                with open(summary, 'a', newline='') as f:
                    w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
                    if new:
                        w.writeheader()
                    w.writerow({k: m.get(k, '') for k in SUMMARY_FIELDS})
                print(f'  saved run_{run:02d}.csv')
                run += 1

            if g('return_to_start'):
                input('  clear the field, Enter = drive back to start: ')
                st, tt = self.navigate(g('start'), record=False)
                print(f'  back at start: {st} ({tt:.0f} s)')
                if st != 'SUCCEEDED':
                    print('  return failed: put the robot on the tape, initial pose will be re-sent')
                    need_init = True
            else:
                print('  carry the robot back to the tape; initial pose will be re-sent')
                need_init = True
        print(f'\nfinished. summary: {summary}')


def main():
    rclpy.init()
    node = ExperimentRunner()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        node.run()
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
        if node.goal_handle is not None:          # do not leave Nav2 driving
            print('cancelling the active Nav2 goal')
            node.goal_handle.cancel_goal_async()
            time.sleep(1.0)
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
