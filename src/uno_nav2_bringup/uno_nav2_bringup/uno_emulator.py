"""Uno emulator: behaves like firmware/uno_nav2/uno_nav2.ino on a pseudo-terminal, so the real ros2_control plugin
can be tested end-to-end without hardware.

Firmware behaviour mirrored: line protocol (V/E), 300 ms command watchdog, reply per command, sonar every 60 ms.
Physical models (the "realistic sensors" of the Gazebo twin):
  motor   : PWM dead-band, first-order lag (tau) -> wheels coast after a PWM sign flip; per-motor gain mismatch
  encoder : 'slots20'  = 20 slots/rev, DIRECTION-LESS (count always increases), quantised
            'ideal'    = 4096 counts/rev, signed (what Nav2 tutorials assume)
  sonar   : narrow cone (min of a 9-ray fan from Gazebo, or a 2-D ray-cast in 'internal' mode), gaussian noise,
            random dropouts (no echo -> 0), max range 4 m
  serial  : byte time at the configured baud + Uno loop/processing time, so the measured RTT is realistic-ish.
backend 'gz'      : wheel velocities go to Gazebo joints, joint angles + sonar rays + IMU come back from Gazebo.
backend 'internal': self-contained kinematic model in a 5 x 4 m empty room (no ROS sim needed)."""
import math, os, pty, random, threading, time, tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState, LaserScan, Imu


class Motor:
    def __init__(self, wmax, deadband, tau, gain):
        self.wmax, self.db, self.tau, self.gain, self.w = wmax, deadband, tau, gain, 0.0

    def step(self, pwm, dt):
        a = abs(pwm)
        target = 0.0 if a < self.db else math.copysign((a - self.db) / (255 - self.db) * self.wmax * self.gain, pwm)
        self.w += (target - self.w) * min(1.0, dt / self.tau)
        if a < self.db and abs(self.w) < 0.05: self.w = 0.0
        return self.w


class UnoEmulator(Node):
    def __init__(self):
        super().__init__('uno_emulator'); p = lambda n, v: self.declare_parameter(n, v).value
        self.link = p('link', '/tmp/uno_nav2'); self.backend = p('backend', 'internal')
        self.enc_mode = p('encoder_mode', 'slots20'); self.baud = p('baud', 115200)
        self.proc_ms = p('uno_processing_ms', 1.0)               # Uno parse + format time (approx.)
        self.watchdog = p('watchdog_s', 0.3)
        self.sonar_sigma = p('sonar_noise_m', 0.005); self.sonar_rel = p('sonar_noise_rel', 0.01)
        self.dropout = p('sonar_dropout', 0.05); self.sonar_max = p('sonar_max_m', 4.0)
        wr = p('wheel_radius', 0.0365); self.wb = p('wheel_sep', 0.1125); self.wr = wr
        wmax, db, tau = p('max_wheel_speed', 15.0), p('deadband_pwm', 60), p('motor_tau_s', 0.12)
        self.motors = [Motor(wmax, db, tau, gn) for gn in (p('gain_left', 1.0), p('gain_right', 0.95))]
        self.seed = p('seed', 1); random.seed(self.seed)
        self.pwm = [0, 0]; self.last_cmd = 0.0; self.last_seq = 0; self.t0 = time.monotonic()
        self.angle = [0.0, 0.0]; self.prev_angle = None; self.abs_acc = [0.0, 0.0]
        self.sonar_mm = 0; self.lock = threading.Lock()
        self.x, self.y, self.th = p('x0', 1.0), p('y0', 1.0), 0.0     # internal backend only
        self.rays = None
        if self.backend == 'gz':
            self.pub = [self.create_publisher(Float64, '/uno/left_cmd', 10), self.create_publisher(Float64, '/uno/right_cmd', 10)]
            self.create_subscription(JointState, '/uno/joint_states', self.on_js, 10)
            self.create_subscription(LaserScan, '/uno/sonar_rays', self.on_rays, 10)
            self.imu_pub = self.create_publisher(Imu, '/imu', 10)
            self.create_subscription(Imu, '/uno/imu', self.on_imu, 10)
        self.master, slave = pty.openpty(); tty.setraw(slave)
        try: os.unlink(self.link)
        except FileNotFoundError: pass
        os.symlink(os.ttyname(slave), self.link)
        self.create_timer(0.005, self.physics)
        self.create_timer(0.06, self.sonar)
        threading.Thread(target=self.serial_loop, daemon=True).start()
        self.get_logger().info(f'Uno emulator on {self.link} -> {os.ttyname(slave)} backend={self.backend} encoder={self.enc_mode}')
        self.tlast = time.monotonic()

    # ---------------- Gazebo callbacks ----------------
    def on_js(self, m):
        d = dict(zip(m.name, m.position))
        with self.lock:
            for i, n in enumerate(('left_wheel_joint', 'right_wheel_joint')):
                if n in d: self.angle[i] = d[n]

    def on_rays(self, m): self.rays = [r for r in m.ranges if math.isfinite(r) and m.range_min <= r <= m.range_max]

    def on_imu(self, m):
        m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'imu_link'
        m.angular_velocity_covariance = [0.0] * 9; m.angular_velocity_covariance[8] = 1e-4
        self.imu_pub.publish(m)

    # ---------------- physics / sensors ----------------
    def physics(self):
        now = time.monotonic(); dt = now - self.tlast; self.tlast = now
        with self.lock:
            if now - self.last_cmd > self.watchdog: self.pwm = [0, 0]          # firmware watchdog
            w = [self.motors[i].step(self.pwm[i], dt) for i in range(2)]
            if self.backend == 'gz':
                for i in range(2): self.pub[i].publish(Float64(data=w[i]))
            else:
                for i in range(2): self.angle[i] += w[i] * dt
                v = self.wr * (w[0] + w[1]) / 2; om = self.wr * (w[1] - w[0]) / self.wb
                self.x += v * math.cos(self.th) * dt; self.y += v * math.sin(self.th) * dt; self.th += om * dt
            if self.prev_angle is not None:
                for i in range(2): self.abs_acc[i] += abs(self.angle[i] - self.prev_angle[i])
            self.prev_angle = list(self.angle)

    def ticks(self):
        if self.enc_mode == 'ideal':
            return [int(math.floor(a * 4096 / (2 * math.pi))) for a in self.angle]
        return [int(math.floor(a * 20 / (2 * math.pi))) for a in self.abs_acc]   # direction-less 20-slot

    def true_range(self):
        if self.backend == 'gz':
            return min(self.rays) if self.rays else None
        best = None
        for da in (-0.13, 0.0, 0.13):            # ray-cast the 5 x 4 m room walls
            a = self.th + da; c, s = math.cos(a), math.sin(a)
            for t in ([(5.0 - self.x) / c, (0 - self.x) / c] if abs(c) > 1e-6 else []) + ([(4.0 - self.y) / s, (0 - self.y) / s] if abs(s) > 1e-6 else []):
                if t > 0: best = t if best is None else min(best, t)
        return best

    def sonar(self):
        r = self.true_range(); mm = 0
        if r is not None and r <= self.sonar_max and random.random() > self.dropout:
            r += random.gauss(0, self.sonar_sigma + self.sonar_rel * r); mm = max(20, int(r * 1000))
        with self.lock: self.sonar_mm = mm

    # ---------------- serial ----------------
    def serial_loop(self):
        buf = b''; byte_t = 10.0 / self.baud
        while rclpy.ok():
            try: chunk = os.read(self.master, 256)
            except OSError: time.sleep(0.01); continue
            time.sleep(len(chunk) * byte_t)                      # bytes arrive at baud rate
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1); f = line.decode(errors='ignore').strip().split(',')
                if len(f) != 4 or f[0] != 'V': continue
                try: seq, l, r = int(f[1]), int(f[2]), int(f[3])
                except ValueError: continue
                with self.lock:
                    self.pwm = [max(-255, min(255, l)), max(-255, min(255, r))]; self.last_cmd = time.monotonic()
                    t = self.ticks(); mm = self.sonar_mm
                out = f'E,{seq},{t[0]},{t[1]},{mm},{int((time.monotonic() - self.t0) * 1000)}\n'.encode()
                time.sleep(self.proc_ms / 1000 + len(out) * byte_t)  # Uno processing + transmit time
                os.write(self.master, out)


def main():
    rclpy.init(); n = UnoEmulator()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
