// Line protocol shared with firmware/uno_nav2/uno_nav2.ino and the Python emulator.
//   PC -> Uno : "V,<seq>,<pwmL>,<pwmR>\n"                     pwm -255..255, sign = commanded direction
//   Uno -> PC : "E,<seq>,<ticksL>,<ticksR>,<sonar_mm>,<ms>\n"  seq = last V received (for latency); ticks cumulative,
//               direction-less (always increasing) on the real robot; sonar_mm = 0 means no echo / timeout.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <string>

namespace uno_nav2_hardware {
struct Feedback { unsigned seq = 0; long tl = 0, tr = 0; long sonar_mm = 0; unsigned long ms = 0; };

inline bool parse_feedback(const std::string & line, Feedback & f) {
  unsigned seq; long a, b, c; unsigned long ms;
  if (std::sscanf(line.c_str(), "E,%u,%ld,%ld,%ld,%lu", &seq, &a, &b, &c, &ms) != 5) return false;
  f.seq = seq; f.tl = a; f.tr = b; f.sonar_mm = c; f.ms = ms; return true;
}
inline std::string make_command(unsigned seq, int l, int r) {
  char buf[48]; std::snprintf(buf, sizeof buf, "V,%u,%d,%d\n", seq, l, r); return buf;
}
// wheel velocity (rad/s) -> PWM with dead-band offset (open loop, calibrated by min_pwm / max_wheel_speed)
inline int velocity_to_pwm(double w, double max_w, int min_pwm) {
  if (std::fabs(w) < 1e-3) return 0;
  double mag = min_pwm + (255.0 - min_pwm) * std::fabs(w) / max_w;
  int p = static_cast<int>(std::lround(std::fmin(255.0, mag)));
  return w > 0 ? p : -p;
}

// Direction-less encoder sign estimator ("the fix").
// The sign of each tick is taken from the commanded PWM sign, BUT after a commanded reversal the wheel is still
// coasting the old way, so the old sign is kept until either (a) no tick has arrived for stop_timeout (wheel stopped)
// or (b) dead_time has elapsed since the reversal command.  PWM 0 keeps the last sign (coasting).
class DirectionEstimator {
public:
  DirectionEstimator(double dead_time = 0.15, double stop_timeout = 0.25) : dead_(dead_time), stop_(stop_timeout) {}
  void command(int pwm_sign, double t) {
    if (pwm_sign == 0 || pwm_sign == est_) { pending_ = 0; return; }
    if (pending_ != pwm_sign) { pending_ = pwm_sign; since_ = t; }
  }
  // call once per read cycle; returns the sign to apply to the ticks counted in this cycle
  int update(double t, long new_ticks) {
    if (pending_ != 0 && ((t - last_tick_) > stop_ || (t - since_) >= dead_)) { est_ = pending_; pending_ = 0; }
    if (new_ticks > 0) last_tick_ = t;
    return est_;
  }
  int sign() const { return est_; }
private:
  double dead_, stop_, since_ = 0, last_tick_ = -1e9; int est_ = 1, pending_ = 0;
};

// v2 of the fix: motor-lag model ("lag" mode, default).
// The dead-time rule above switches sign on a timer, so a short PWM reversal (pure-pursuit / UMBmark turn
// overshoot near a heading target) flips the tick sign while the wheel is still coasting the old way.
// Here each wheel's speed is predicted from the commanded PWM through the same first-order lag + dead-band
// the motor has (tau and dead-band are MEASURE-ME on the real robot), and ticks take the sign of the
// PREDICTED wheel speed. When the prediction is ~0 the last non-zero sign is held (coasting / deadband).
class LagDirectionEstimator {
public:
  LagDirectionEstimator(double tau = 0.12, int deadband_pwm = 60) : tau_(tau), db_(deadband_pwm) {}
  void command(int pwm, double t) {
    advance(t);
    int a = std::abs(pwm);
    target_ = a < db_ ? 0.0 : std::copysign(static_cast<double>(a - db_) / (255 - db_), pwm);
  }
  int update(double t, long /*new_ticks*/) {
    advance(t);
    if (std::fabs(w_) > 0.02) est_ = w_ > 0 ? 1 : -1;
    return est_;
  }
  int sign() const { return est_; }
  double predicted() const { return w_; }
private:
  void advance(double t) {
    if (t_ > 0) { double dt = std::max(0.0, t - t_); w_ += (target_ - w_) * std::min(1.0, dt / tau_); }
    t_ = t;
  }
  double tau_; int db_; double w_ = 0, target_ = 0, t_ = -1; int est_ = 1;
};
}  // namespace uno_nav2_hardware
