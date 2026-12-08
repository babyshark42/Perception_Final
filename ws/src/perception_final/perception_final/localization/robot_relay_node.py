#!/usr/bin/env python3
"""
robot_relay_node — [LOCALIZATION / NETWORK] take the robot's /odom and /tf ONCE over WiFi,
republish them locally for every Nav2 node.

Why (2 Dec, measured): in ROS 2 every subscriber gets its own copy of a topic. With Nav2
running, ~12 nodes on the PC subscribed to the robot's /tf and ~5 to /odom, so the
Raspberry Pi had to send each message 12 times. turtlebot3_ros went from 11 % to 38 % CPU,
the Pi's 5 V supply sagged (vcgencmd get_throttled = 0x50005, clock locked at 600 MHz) and
/odom arrived 1-2 s late. With this relay the robot sends one copy of each topic.

  robot /odom        ──(WiFi, 1 copy)──► relay ──► /odom_pc        (EKF, Nav2, runner)
  robot /tf          ──(WiFi, 1 copy)──► relay ──► /tf_pc          (all tf listeners)
  robot /tf_static   ──(WiFi, 1 copy)──► relay ──► /tf_static_pc   (transient local)

navigation.launch.py (relay:=true) remaps every PC node /tf -> /tf_pc, /tf_static ->
/tf_static_pc, /odom -> /odom_pc. AMCL's map->odom goes to /tf_pc directly (PC only).

Parameters: odom_in, odom_out, tf_in, tf_out, tf_static_in, tf_static_out
"""
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

from perception_final.common.utils import spin_node

TF_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
STATIC_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)


class RobotRelayNode(Node):

    def __init__(self):
        super().__init__('robot_relay')
        p = self.declare_parameter
        p('odom_in', '/odom')
        p('odom_out', '/odom_pc')
        p('tf_in', '/tf')
        p('tf_out', '/tf_pc')
        p('tf_static_in', '/tf_static')
        p('tf_static_out', '/tf_static_pc')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.odom_pub = self.create_publisher(Odometry, g('odom_out'), 20)
        self.tf_pub = self.create_publisher(TFMessage, g('tf_out'), TF_QOS)
        self.static_pub = self.create_publisher(TFMessage, g('tf_static_out'), STATIC_QOS)
        self.static = {}   # child_frame_id -> latest static transform (republished as one list)

        self.create_subscription(Odometry, g('odom_in'), self.odom_pub.publish, 20)
        self.create_subscription(TFMessage, g('tf_in'), self.tf_pub.publish, TF_QOS)
        self.create_subscription(TFMessage, g('tf_static_in'), self._on_static, STATIC_QOS)
        self.n_odom = 0
        self.get_logger().info(
            f"relay {g('odom_in')}->{g('odom_out')}, {g('tf_in')}->{g('tf_out')}, "
            f"{g('tf_static_in')}->{g('tf_static_out')}")

    def _on_static(self, msg: TFMessage):
        # several publishers may send /tf_static; keep the union so late joiners get everything
        for t in msg.transforms:
            self.static[t.child_frame_id] = t
        self.static_pub.publish(TFMessage(transforms=list(self.static.values())))


def main():
    spin_node(RobotRelayNode)


if __name__ == '__main__':
    main()
