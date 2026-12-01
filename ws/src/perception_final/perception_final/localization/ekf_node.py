#!/usr/bin/env python3
"""
ekf_node — [LOCALIZATION] Extended Kalman Filter: wheel odometry + IMU gyro -> /ekf/odom

Ported from Week 9 (tb3_ekf_pid/ekf_node.py).

Why: the wheel encoders measure yaw rate badly when a wheel slips, and the
robot drifts +1-2 deg per metre by itself. The gyro (IMU) measures the true
yaw rate. Fusing both gives a yaw / yaw-rate estimate that the drive PID
(control/drive_controller_node) can trust to keep the robot straight.

State  x = [px, py, theta, v, w]   (position, heading, forward speed, yaw rate)
Model  unicycle, v and w are random walks:
         px'    = px + v cos(theta) dt
         py'    = py + v sin(theta) dt
         theta' = theta + w dt
Measurements
  /odom  -> z = [v, w]   (encoder speeds, noise r_odom_v, r_odom_w)
  /imu   -> z = [w]      (gyro z,          noise r_imu_w)

This node does NOT publish TF: Nav2/AMCL keep using the robot's own
odom->base_footprint TF. /ekf/odom is used by the drive PID and logged by the
experiment runner so you can compare it with /odom.

Subscribes:  odom_topic /odom (nav_msgs/Odometry), imu_topic /imu (sensor_msgs/Imu)
Publishes:   /ekf/odom  nav_msgs/Odometry (frame odom -> base_footprint)

Parameters (config/localization.yaml): rate, use_imu, q[5], r_odom_v, r_odom_w, r_imu_w
"""
import math

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from perception_final.common.utils import spin_node, wrap


class EkfNode(Node):

    def __init__(self):
        super().__init__('ekf_node')
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('out_topic', '/ekf/odom')
        self.declare_parameter('use_imu', True)
        # process noise std per sqrt(s) for [px, py, theta, v, w]
        self.declare_parameter('q', [0.01, 0.01, 0.01, 0.5, 1.0])
        # measurement noise std
        self.declare_parameter('r_odom_v', 0.02)
        self.declare_parameter('r_odom_w', 0.10)
        self.declare_parameter('r_imu_w', 0.02)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.Qd = np.array(g('q'), dtype=float) ** 2          # variance per second
        self.R_odom = np.diag([g('r_odom_v'), g('r_odom_w')]) ** 2
        self.R_imu = np.array([[g('r_imu_w') ** 2]])

        self.x = np.zeros(5)
        self.P = np.eye(5) * 1e-3
        self.last_t = None

        self.pub = self.create_publisher(Odometry, g('out_topic'), 10)
        self.create_subscription(Odometry, g('odom_topic'), self._on_odom, 20)
        if g('use_imu'):
            self.create_subscription(Imu, g('imu_topic'), self._on_imu, qos_profile_sensor_data)
        self.create_timer(1.0 / g('rate'), self._on_timer)
        self.get_logger().info(f'EKF: {g("odom_topic")} + '
                               f'{g("imu_topic") if g("use_imu") else "(no IMU)"} -> {g("out_topic")}')

    # ── EKF core ────────────────────────────────────────────────────────────
    def _predict(self, t: Time):
        """Propagate the state to time t with the unicycle model."""
        if self.last_t is None:
            self.last_t = t
            return
        dt = (t - self.last_t).nanoseconds * 1e-9
        if dt <= 0.0:          # out-of-order message: skip prediction
            return
        self.last_t = t

        px, py, th, v, w = self.x
        self.x = np.array([px + v * math.cos(th) * dt,
                           py + v * math.sin(th) * dt,
                           wrap(th + w * dt), v, w])
        # Jacobian of the motion model
        F = np.eye(5)
        F[0, 2] = -v * math.sin(th) * dt
        F[0, 3] = math.cos(th) * dt
        F[1, 2] = v * math.cos(th) * dt
        F[1, 3] = math.sin(th) * dt
        F[2, 4] = dt
        self.P = F @ self.P @ F.T + np.diag(self.Qd) * dt

    def _update(self, z, H, R):
        """Standard Kalman update (measurements are linear in the state)."""
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(5) - K @ H) @ self.P

    # ── ROS callbacks ───────────────────────────────────────────────────────
    def _on_odom(self, msg: Odometry):
        self._predict(Time.from_msg(msg.header.stamp))
        H = np.zeros((2, 5))
        H[0, 3] = H[1, 4] = 1.0
        self._update(np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z]),
                     H, self.R_odom)

    def _on_imu(self, msg: Imu):
        self._predict(Time.from_msg(msg.header.stamp))
        H = np.zeros((1, 5))
        H[0, 4] = 1.0
        self._update(np.array([msg.angular_velocity.z]), H, self.R_imu)

    def _on_timer(self):
        if self.last_t is None:
            return
        # Publish the latest filtered state. We do NOT predict to "now" here
        # because the robot clock and PC clock may differ (WiFi); sensor stamps
        # are the only consistent time base.
        px, py, th, v, w = self.x
        msg = Odometry()
        msg.header.stamp = self.last_t.to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.position.x = float(px)
        msg.pose.pose.position.y = float(py)
        msg.pose.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.pose.orientation.w = math.cos(th / 2.0)
        msg.twist.twist.linear.x = float(v)
        msg.twist.twist.angular.z = float(w)
        # 6x6 covariances: pose (x, y, z, roll, pitch, yaw), twist (vx, .., wz)
        pc = np.zeros((6, 6))
        pc[np.ix_([0, 1, 5], [0, 1, 5])] = self.P[np.ix_([0, 1, 2], [0, 1, 2])]
        tc = np.zeros((6, 6))
        tc[np.ix_([0, 5], [0, 5])] = self.P[np.ix_([3, 4], [3, 4])]
        msg.pose.covariance = pc.flatten().tolist()
        msg.twist.covariance = tc.flatten().tolist()
        self.pub.publish(msg)


def main():
    spin_node(EkfNode)


if __name__ == '__main__':
    main()
