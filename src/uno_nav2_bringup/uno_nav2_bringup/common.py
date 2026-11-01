"""Shared helpers for experiment nodes: ground-truth + estimated pose and stamped velocity commands."""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PoseWatcher(Node):
    """gt = Gazebo ground truth (world == map frame); est = TF map->base_link (what Nav2 believes)."""

    def __init__(self, name):
        super().__init__(name)
        self.gt = None
        self.create_subscription(Odometry, '/uno/ground_truth', self._gt, 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        # health monitor: raw controller odometry (rate gaps, publisher count) -> flags runs hit by stalls/cross-talk
        self.raw = None; self.raw_last = None; self.raw_gap = 0.0
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self._raw, 50)

    def _raw(self, m):
        now = time.time()
        if self.raw_last is not None: self.raw_gap = max(self.raw_gap, now - self.raw_last)
        self.raw_last = now
        p = m.pose.pose; self.raw = (p.position.x, p.position.y, yaw_of(p.orientation))

    def health_reset(self):
        self.raw_gap = 0.0

    def publishers_ok(self):
        # exactly one odometry publisher and one ground-truth publisher on this ROS domain
        return (self.count_publishers('/diff_drive_controller/odom') == 1 and
                self.count_publishers('/uno/ground_truth') == 1)

    def _gt(self, m):
        p = m.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_of(p.orientation))

    def est(self, frame='map', wait=2.0):
        end = time.time() + wait
        while True:
            e = self._est(frame)
            if e is not None or time.time() > end: return e
            rclpy.spin_once(self, timeout_sec=0.02)

    def _est(self, frame='map'):
        try:
            t = self.tf.lookup_transform(frame, 'base_link', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except Exception:
            return None

    def drive(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd.publish(m)

    def spin_for(self, dt):
        end = time.time() + dt
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_ready(self, timeout=60.0):
        end = time.time() + timeout
        while time.time() < end and (self.gt is None or self.raw is None or self._est() is None):
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.gt is not None and self._est() is not None
