"""Small helpers shared by every module (math, PID, safe shutdown).

Nothing here talks to ROS topics; it is plain Python so it can be unit-tested
or reused in offline analysis scripts.
"""
import math
import signal

import rclpy
from rclpy.signals import SignalHandlerOptions


# ── angles ──────────────────────────────────────────────────────────────────
def wrap(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q) -> float:
    """Yaw (rotation about z) from a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float):
    """(x, y, z, w) quaternion for a pure yaw rotation."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


# ── PID ─────────────────────────────────────────────────────────────────────
class Pid:
    """Discrete PID with output clamp and integral anti-windup.

    kp  proportional: bigger = faster response, too big = overshoot / oscillation
    ki  integral:     removes steady-state error (e.g. one wheel slightly smaller),
                      too big = slow oscillation
    kd  derivative:   damps fast changes, too big = jitter from sensor noise
    """

    def __init__(self, kp, ki, kd, out_limit, i_limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit = out_limit   # |output| is clamped to this
        self.i_limit = i_limit       # |integral| is clamped to this (anti-windup)
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_err = None

    def step(self, err: float, dt: float) -> float:
        self.integral = clamp(self.integral + err * dt, -self.i_limit, self.i_limit)
        deriv = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.prev_err = err
        u = self.kp * err + self.ki * self.integral + self.kd * deriv
        return clamp(u, -self.out_limit, self.out_limit)


# ── process lifecycle ───────────────────────────────────────────────────────
def init_rclpy_keep_context():
    """rclpy.init() that turns SIGINT/SIGTERM into KeyboardInterrupt.

    Default rclpy shuts the context down on Ctrl+C, so a node that drives the
    robot can no longer publish its final zero cmd_vel — and the TurtleBot3
    keeps executing the LAST command it received. With this the context stays
    alive and the node can stop the robot in its `finally:` block.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)


def spin_node(node_cls, keep_context=False):
    """Create `node_cls`, spin it, and clean up quietly on Ctrl+C.

    keep_context=True: see init_rclpy_keep_context(); the node may define
    `on_shutdown()` which is called before destroy (e.g. publish a stop).
    """
    if keep_context:
        init_rclpy_keep_context()
    else:
        rclpy.init()
    node = None
    try:
        node = node_cls()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        # ExternalShutdownException / RCLError "context is not valid" are raised
        # when launch already shut the context down: a normal exit, not a bug.
        if rclpy.ok():
            raise
    finally:
        # Ctrl+C in a launch terminal delivers SIGINT twice; do not let the
        # second one interrupt the cleanup with a traceback.
        try:
            if node is not None:
                if hasattr(node, 'on_shutdown'):
                    node.on_shutdown()
                node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass
