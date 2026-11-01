"""UMBmark-style 1 m square test (Borenstein & Feng 1996), closed-loop on the robot's own odometry.
Runs N CW + N CCW squares; the final position error is measured against Gazebo ground truth.
Usage: ros2 run uno_nav2_bringup umbmark --ros-args -p config:=inferred -p runs:=5 -p out:=/ws/x.csv"""
import csv
import math
import os
import time
import rclpy
from .common import PoseWatcher, wrap


class UMB(PoseWatcher):
    def __init__(self):
        super().__init__('umbmark')
        g = lambda n, v: self.declare_parameter(n, v).value
        self.side, self.runs, self.out, self.cfg = g('side', 1.0), g('runs', 5), g('out', '/tmp/umbmark.csv'), g('config', '?')
        self.v, self.w = g('v', 0.15), g('w', 0.8)
        self.dirs = g('directions', 'CCW,CW').split(',')

    def leg(self, h0, sign):
        ok = True
        s = self.est('odom'); t0 = time.time()
        while True:                                   # straight 'side' metres by odometry, heading hold
            e = self.est('odom'); d = math.hypot(e[0] - s[0], e[1] - s[1])
            if d >= self.side: break
            if time.time() - t0 > 3 * self.side / self.v: ok = False; break
            self.drive(self.v if self.side - d > 0.05 else 0.08, 1.5 * wrap(h0 - e[2])); self.spin_for(0.02)
        self.drive(0, 0); self.spin_for(0.4)
        target = wrap(h0 + sign * math.pi / 2); t0 = time.time()
        while True:                                   # turn 90 deg by odometry
            err = wrap(target - self.est('odom')[2])
            if abs(err) < 0.02: break
            if time.time() - t0 > 15: ok = False; break
            self.drive(0, math.copysign(max(0.35, min(self.w, 2.0 * abs(err))), err)); self.spin_for(0.02)
        self.drive(0, 0); self.spin_for(0.4)
        return ok

    def run(self):
        if not self.wait_ready(): self.get_logger().error('no gt/tf'); return
        self.spin_for(1.0)
        new = not os.path.exists(self.out)
        with open(self.out, 'a', newline='') as f:
            wr = csv.writer(f)
            # ex/ey/err = true return error (ground truth); odom_err = |true - odometry-believed| displacement, i.e. odometry error
            if new: wr.writerow(['config', 'direction', 'run', 'completed', 'ex_m', 'ey_m', 'err_m', 'eyaw_deg',
                                 'odom_ex_m', 'odom_ey_m', 'odom_err_m', 'duration_s',
                                 'odom_max_gap_s', 'ekf_vs_raw_m', 'single_publisher'])
            for direction, sign in [(d, 1 if d == 'CCW' else -1) for d in self.dirs]:
                for r in range(self.runs):
                    self.health_reset(); r0 = self.raw; pub_ok = self.publishers_ok()
                    g0, o0, t0 = self.gt, self.est('odom'), time.time()
                    ok = all([self.leg(wrap(o0[2] + sign * k * math.pi / 2), sign) for k in range(4)])
                    g1, o1 = self.gt, self.est('odom')
                    c, s = math.cos(-g0[2]), math.sin(-g0[2])   # error in run's start frame
                    dx, dy = g1[0] - g0[0], g1[1] - g0[1]
                    ex, ey = c * dx - s * dy, s * dx + c * dy
                    c, s = math.cos(-o0[2]), math.sin(-o0[2])
                    dx, dy = o1[0] - o0[0], o1[1] - o0[1]
                    ox, oy = ex - (c * dx - s * dy), ey - (s * dx + c * dy)
                    row = [self.cfg, direction, r, int(ok), round(ex, 4), round(ey, 4), round(math.hypot(ex, ey), 4),
                           round(math.degrees(wrap(g1[2] - g0[2])), 2), round(ox, 4), round(oy, 4), round(math.hypot(ox, oy), 4),
                           round(time.time() - t0, 1)]
                    # EKF vs raw controller odometry displacement (0 when the EKF is off): a large value = filter divergence
                    r1 = self.raw; rd = math.hypot(r1[0] - r0[0], r1[1] - r0[1]) if (r0 and r1) else float('nan'); ed = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
                    row += [round(self.raw_gap, 3), round(abs(ed - rd), 4), int(pub_ok and self.publishers_ok())]
                    wr.writerow(row); f.flush(); self.get_logger().info(str(row))


def main():
    rclpy.init(); n = UMB(); n.run(); n.drive(0, 0); n.destroy_node(); rclpy.shutdown()
