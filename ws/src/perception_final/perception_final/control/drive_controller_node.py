#!/usr/bin/env python3
"""
drive_controller_node — [CONTROL / PID] inner loop that makes the robot drive what it is told

Ported from Week 9 (tb3_ekf_pid/drive_controller.py).

Problem: our burger turns +1-2 deg per metre by itself (wheels not identical),
so even when Nav2 or teleop says "angular.z = 0" the robot curves. This node
sits between every command source and the robot and closes the loop on the
yaw rate / heading measured by the EKF (gyro).

                 /cmd_vel_manual (teleop, straight_test) ─┐
   Nav2 ─► velocity_smoother ─► /cmd_vel_auto ────────────┼─► drive_controller ─► /cmd_vel ─► robot
                                   /ekf/odom (yaw, w) ────┘

Source selection: manual wins while it is fresh and non-zero, else auto, else stop.

Modes
  STOP  no fresh command (or all zero)        -> publish zero
  PASS  enable_correction = false             -> forward the command unchanged
                                                 (use this as the "before tuning" baseline)
  HOLD  |w_ref| < w_deadband and the source is manual (or hold_on_auto = true)
        -> lock the current yaw, heading PID keeps it:  w = PID(yaw_locked - yaw)
  RATE  otherwise -> make the real yaw rate follow the command:
        w = w_ref + PID(w_ref - w_measured)
        Nav2's controller still decides WHERE to go; this only removes the
        robot's own bias so the controller's command is executed faithfully.

Subscribes: /cmd_vel_manual, /cmd_vel_auto (geometry_msgs/Twist), /ekf/odom (nav_msgs/Odometry)
Publishes:  /cmd_vel (Twist, or TwistStamped if stamped_cmd_vel)
            /drive_controller/debug  std_msgs/Float64MultiArray  fields = DEBUG_FIELDS

SAFETY (added after the first mapping run, 2026-12-01): over a congested WiFi
the robot answered commands 2-3 s late; the heading PID then over-corrected,
the error grew and the robot spun +-150 deg by itself. Two guards:
  max_correction    the PID may change w by at most this much [rad/s]
  feedback_timeout  if the EKF state has not advanced for this long [s]
                    (odom/imu stuck on WiFi) -> PASS mode, no correction
A feedback loop cannot work with seconds of delay: fix the network first
(fewer subscribers to robot topics, camera off when not needed).

Gains can be changed live, e.g.
  ros2 param set /drive_controller heading_gains "[3.0, 0.5, 0.0]"
  ros2 param set /drive_controller enable_correction false
Parameters: config/control.yaml
"""
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

from perception_final.common.utils import Pid, clamp, spin_node, wrap, yaw_from_quat

# order of values in /drive_controller/debug
DEBUG_FIELDS = ['mode', 'v_ref', 'w_ref', 'v_out', 'w_out', 'yaw', 'hold_yaw', 'heading_err', 'w_meas']
MODE_ID = {'STOP': 0, 'HOLD': 1, 'RATE': 2, 'PASS': 3}
LIVE_PARAMS = ('enable_correction', 'heading_gains', 'rate_gains', 'hold_on_auto', 'test_w_bias',
               'max_correction', 'feedback_timeout')


class DriveControllerNode(Node):

    def __init__(self):
        super().__init__('drive_controller')
        p = self.declare_parameter
        p('rate', 50.0)                    # control loop [Hz]
        p('max_v', 0.22)                   # [m/s]  burger hardware limit 0.22
        p('max_w', 2.84)                   # [rad/s] burger hardware limit 2.84
        p('cmd_timeout', 0.5)              # command older than this [s] is ignored
        p('enable_correction', True)       # false = PASS mode (baseline)
        p('heading_gains', [2.0, 0.5, 0.0])  # HOLD: yaw error [rad] -> w [rad/s]
        p('rate_gains', [0.5, 1.0, 0.0])     # RATE: w error [rad/s] -> extra w [rad/s]
        p('w_deadband', 0.01)              # |w_ref| below this counts as "go straight"
        p('hold_on_auto', False)           # also lock heading when Nav2 says w=0
        p('stamped_cmd_vel', False)        # true if the robot expects TwistStamped
        p('test_w_bias', 0.0)              # add constant w (simulate bad wheels, sim only)
        p('max_correction', 0.3)           # [rad/s] PID may change w by at most this
        p('feedback_timeout', 0.3)         # [s] EKF not updated this long -> PASS (no correction)
        p('manual_topic', '/cmd_vel_manual')
        p('auto_topic', '/cmd_vel_auto')
        p('odom_topic', '/ekf/odom')
        p('out_topic', '/cmd_vel')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.dt = 1.0 / g('rate')
        self.max_v, self.max_w = g('max_v'), g('max_w')
        self.timeout = g('cmd_timeout')
        self.enable = g('enable_correction')
        self.w_deadband = g('w_deadband')
        self.hold_on_auto = g('hold_on_auto')
        self.stamped = g('stamped_cmd_vel')
        self.test_w_bias = g('test_w_bias')
        self.max_corr = g('max_correction')
        self.fb_timeout = g('feedback_timeout')
        self.heading_pid = Pid(*g('heading_gains'), out_limit=1.0, i_limit=0.5)
        self.rate_pid = Pid(*g('rate_gains'), out_limit=1.0, i_limit=0.5)

        self.cmd = {'manual': None, 'auto': None}   # source -> (Twist, receive time)
        self.yaw = None          # [rad] from EKF
        self.w_meas = 0.0        # [rad/s] from EKF
        self.fb_stamp = None     # last EKF header stamp seen
        self.fb_time = None      # PC time when that stamp last CHANGED
        self.hold_yaw = None     # locked yaw in HOLD mode
        self.mode = 'STOP'

        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, g('out_topic'), 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, '/drive_controller/debug', 10)
        self.create_subscription(Twist, g('manual_topic'), lambda m: self._on_cmd('manual', m), 10)
        self.create_subscription(Twist, g('auto_topic'), lambda m: self._on_cmd('auto', m), 10)
        self.create_subscription(Odometry, g('odom_topic'), self._on_odom, 20)
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info(
            f'{g("manual_topic")} | {g("auto_topic")} -> {g("out_topic")}  '
            f'correction={"ON" if self.enable else "OFF"} heading={g("heading_gains")} '
            f'rate={g("rate_gains")}')

    # ── parameters / inputs ─────────────────────────────────────────────────
    def _on_params(self, params):
        for prm in params:
            if prm.name in ('heading_gains', 'rate_gains') and len(prm.value) != 3:
                return SetParametersResult(successful=False, reason='needs [kp, ki, kd]')
        for prm in params:
            if prm.name not in LIVE_PARAMS:
                continue
            if prm.name == 'heading_gains':
                self.heading_pid = Pid(*prm.value, out_limit=1.0, i_limit=0.5)
            elif prm.name == 'rate_gains':
                self.rate_pid = Pid(*prm.value, out_limit=1.0, i_limit=0.5)
            elif prm.name == 'enable_correction':
                self.enable = prm.value
            elif prm.name == 'hold_on_auto':
                self.hold_on_auto = prm.value
            elif prm.name == 'test_w_bias':
                self.test_w_bias = prm.value
            elif prm.name == 'max_correction':
                self.max_corr = prm.value
            elif prm.name == 'feedback_timeout':
                self.fb_timeout = prm.value
            self.get_logger().info(f'param {prm.name} -> {prm.value}')
        return SetParametersResult(successful=True)

    def _on_cmd(self, source, msg):
        self.cmd[source] = (msg, self.get_clock().now())

    def _on_odom(self, msg):
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.w_meas = msg.twist.twist.angular.z
        # ekf_node republishes the same state at 50 Hz even when no sensor data
        # arrives; the header stamp only advances with new odom/imu data.
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp != self.fb_stamp:
            self.fb_stamp = stamp
            self.fb_time = self.get_clock().now()

    def _feedback_ok(self):
        if self.yaw is None or self.fb_time is None:
            return False
        age = (self.get_clock().now() - self.fb_time).nanoseconds * 1e-9
        if age > self.fb_timeout:
            self.get_logger().warn(f'EKF feedback {age:.2f} s old -> PASS (no correction)',
                                   throttle_duration_sec=2.0)
            return False
        return True

    def _fresh(self, source):
        c = self.cmd[source]
        if c is None:
            return None
        age = (self.get_clock().now() - c[1]).nanoseconds * 1e-9
        return c[0] if age < self.timeout else None

    def _select(self):
        manual = self._fresh('manual')
        if manual is not None and (manual.linear.x != 0.0 or manual.angular.z != 0.0):
            return 'manual', manual
        auto = self._fresh('auto')
        if auto is not None:
            return 'auto', auto
        return None, None

    def _set_mode(self, mode):
        if mode != self.mode:
            self.heading_pid.reset()
            self.rate_pid.reset()
            self.hold_yaw = None
            self.mode = mode
            self.get_logger().info(f'mode -> {mode}')

    # ── control loop ────────────────────────────────────────────────────────
    def _on_timer(self):
        source, ref = self._select()
        v_ref = ref.linear.x if ref else 0.0
        w_ref = ref.angular.z if ref else 0.0

        if ref is None or (abs(v_ref) < 1e-3 and abs(w_ref) < 1e-3):
            self._set_mode('STOP')
            v_out, w_out = 0.0, 0.0
        elif not self.enable or not self._feedback_ok():
            self._set_mode('PASS')
            v_out, w_out = v_ref, w_ref
        elif abs(w_ref) < self.w_deadband and (source == 'manual' or self.hold_on_auto):
            self._set_mode('HOLD')
            if self.hold_yaw is None:
                self.hold_yaw = self.yaw
            v_out = v_ref
            w_out = clamp(self.heading_pid.step(wrap(self.hold_yaw - self.yaw), self.dt),
                          -self.max_corr, self.max_corr)
        else:
            self._set_mode('RATE')
            v_out = v_ref
            w_out = w_ref + clamp(self.rate_pid.step(w_ref - self.w_meas, self.dt),
                                  -self.max_corr, self.max_corr)

        if v_out != 0.0 or w_out != 0.0:
            w_out += self.test_w_bias
        v_out = clamp(v_out, -self.max_v, self.max_v)
        w_out = clamp(w_out, -self.max_w, self.max_w)
        self.publish(v_out, w_out)

        nan = float('nan')
        yaw = self.yaw if self.yaw is not None else nan
        hold = self.hold_yaw if self.hold_yaw is not None else nan
        err = wrap(hold - yaw) if self.hold_yaw is not None and self.yaw is not None else nan
        self.debug_pub.publish(Float64MultiArray(data=[
            float(MODE_ID[self.mode]), v_ref, w_ref, v_out, w_out, yaw, hold, err, self.w_meas]))

    def publish(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        if self.stamped:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist = t
            self.pub.publish(m)
        else:
            self.pub.publish(t)

    def on_shutdown(self):
        # TB3 keeps executing the last command -> send zeros a few times
        for _ in range(3):
            self.publish(0.0, 0.0)


def main():
    spin_node(DriveControllerNode, keep_context=True)


if __name__ == '__main__':
    main()
