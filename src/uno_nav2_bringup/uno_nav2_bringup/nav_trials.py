"""Sequential NavigateToPose trials; logs outcome vs Gazebo ground truth plus a 5 Hz trajectory.
Usage: ros2 run uno_nav2_bringup nav_trials --ros-args -p config:=inferred -p session:=0 -p goals:="[x1,y1,x2,y2,...]" -p out:=... -p traj:=..."""
import csv
import math
import os
import time
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from .common import PoseWatcher

STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


class Trials(PoseWatcher):
    def __init__(self):
        super().__init__('nav_trials')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.cfg, self.sess, self.goals = g('config', '?'), g('session', 0), g('goals', [3.0, 1.0])
        self.out, self.traj, self.timeout, self.tol = g('out', '/tmp/nav.csv'), g('traj', ''), g('timeout', 90.0), g('success_tol', 0.25)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def log_traj(self, w, k):
        e = self.est(wait=0.0)
        if w and self.gt and e: w.writerow([self.cfg, self.sess, k, round(time.time(), 2), *[round(v, 3) for v in self.gt + e]])

    def run(self):
        if not self.wait_ready() or not self.ac.wait_for_server(timeout_sec=60): self.get_logger().error('not ready'); return
        self.spin_for(3.0)
        new = not os.path.exists(self.out)
        tf = open(self.traj, 'a', newline='') if self.traj else None
        tw = csv.writer(tf) if tf else None
        with open(self.out, 'a', newline='') as f:
            wr = csv.writer(f)
            if new: wr.writerow(['config', 'session', 'trial', 'goal_x', 'goal_y', 'nav2_status', 'success', 'time_s',
                                 'true_err_m', 'believed_err_m', 'drift_m', 'odom_max_gap_s', 'single_publisher'])
            for k in range(len(self.goals) // 2):
                gx, gy = self.goals[2 * k], self.goals[2 * k + 1]
                goal = NavigateToPose.Goal(); ps = PoseStamped(); ps.header.frame_id = 'map'
                ps.header.stamp = self.get_clock().now().to_msg(); ps.pose.position.x, ps.pose.position.y = gx, gy
                ps.pose.orientation.w = 1.0; goal.pose = ps
                self.health_reset(); pub_ok = self.publishers_ok()
                t0 = time.time(); fut = self.ac.send_goal_async(goal)
                while not fut.done(): self.spin_for(0.05)
                gh = fut.result(); status = 'REJECTED'
                if gh.accepted:
                    rf = gh.get_result_async(); last = 0
                    while not rf.done():
                        self.spin_for(0.05)
                        if time.time() - last > 0.2: self.log_traj(tw, k); last = time.time()
                        if time.time() - t0 > self.timeout:
                            gh.cancel_goal_async(); self.spin_for(2.0); status = 'TIMEOUT'; break
                    if status != 'TIMEOUT': status = STATUS.get(rf.result().status, str(rf.result().status))
                dt = time.time() - t0; self.spin_for(0.5)
                g, e = self.gt, self.est()
                te, be, dr = math.hypot(g[0] - gx, g[1] - gy), math.hypot(e[0] - gx, e[1] - gy), math.hypot(g[0] - e[0], g[1] - e[1])
                row = [self.cfg, self.sess, k, gx, gy, status, int(status == 'SUCCEEDED' and te < self.tol), round(dt, 2),
                       round(te, 3), round(be, 3), round(dr, 3), round(self.raw_gap, 3), int(pub_ok and self.publishers_ok())]
                wr.writerow(row); f.flush(); self.get_logger().info(str(row))
        if tf: tf.close()


def main():
    rclpy.init(); n = Trials(); n.run(); n.destroy_node(); rclpy.shutdown()
