#include "uno_nav2_hardware/uno_system.hpp"
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <chrono>
#include <cmath>
#include <limits>
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace uno_nav2_hardware {
static rclcpp::Logger LOG() { return rclcpp::get_logger("UnoSystem"); }
static std::string P(const hardware_interface::HardwareInfo & i, const std::string & k, const std::string & d) {
  auto it = i.hardware_parameters.find(k); return it == i.hardware_parameters.end() ? d : it->second;
}
double UnoSystem::now_s() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

UnoSystem::CallbackReturn UnoSystem::on_init(const hardware_interface::HardwareInfo & info) {
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  port_ = P(info, "port", "/dev/ttyACM0"); baud_ = std::stoi(P(info, "baud", "115200"));
  ticks_per_rev_ = std::stoi(P(info, "ticks_per_rev", "20")); min_pwm_ = std::stoi(P(info, "min_pwm", "60"));
  signed_ = P(info, "encoder_signed", "false") == "true"; infer_ = P(info, "direction_inference", "true") == "true";
  max_w_ = std::stod(P(info, "max_wheel_speed", "15.0")); startup_delay_ = std::stod(P(info, "startup_delay_s", "0.0"));
  latency_log_ = P(info, "latency_log", "");
  double dead = std::stod(P(info, "dead_time_s", "0.15")), stop = std::stod(P(info, "stop_timeout_s", "0.25"));
  dir_[0] = DirectionEstimator(dead, stop); dir_[1] = DirectionEstimator(dead, stop);
  use_lag_ = P(info, "direction_model", "lag") == "lag";
  double tau = std::stod(P(info, "motor_tau_s", "0.12"));
  lag_[0] = LagDirectionEstimator(tau, min_pwm_); lag_[1] = LagDirectionEstimator(tau, min_pwm_);
  if (info.joints.size() != 2) { RCLCPP_ERROR(LOG(), "need exactly 2 wheel joints"); return CallbackReturn::ERROR; }
  RCLCPP_INFO(LOG(), "port=%s ticks/rev=%d signed=%d inference=%d min_pwm=%d max_w=%.1f", port_.c_str(),
              ticks_per_rev_, signed_, infer_, min_pwm_, max_w_);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> UnoSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> s;
  for (int i = 0; i < 2; ++i) {
    s.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_[i]);
    s.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_[i]);
  }
  if (!info_.sensors.empty()) s.emplace_back(info_.sensors[0].name, "range", &range_);
  return s;
}
std::vector<hardware_interface::CommandInterface> UnoSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> c;
  for (int i = 0; i < 2; ++i) c.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &cmd_[i]);
  return c;
}

UnoSystem::CallbackReturn UnoSystem::on_activate(const rclcpp_lifecycle::State &) {
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) { RCLCPP_ERROR(LOG(), "cannot open %s", port_.c_str()); return CallbackReturn::ERROR; }
  termios tio{}; tcgetattr(fd_, &tio); cfmakeraw(&tio);
  speed_t sp = baud_ == 57600 ? B57600 : baud_ == 9600 ? B9600 : B115200;
  cfsetispeed(&tio, sp); cfsetospeed(&tio, sp); tio.c_cflag |= (CLOCAL | CREAD); tcsetattr(fd_, TCSANOW, &tio);
  if (startup_delay_ > 0) std::this_thread::sleep_for(std::chrono::duration<double>(startup_delay_));  // Uno auto-reset
  tcflush(fd_, TCIOFLUSH);
  if (!latency_log_.empty()) { lat_.open(latency_log_); lat_ << "t_s,seq,rtt_ms\n"; }
  t0_ = now_s(); first_ = true; run_ = true; reader_ = std::thread(&UnoSystem::reader_loop, this);
  for (int i = 0; i < 2; ++i) { cmd_[i] = 0; vel_[i] = 0; }
  RCLCPP_INFO(LOG(), "activated on %s", port_.c_str());
  return CallbackReturn::SUCCESS;
}
UnoSystem::CallbackReturn UnoSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  if (fd_ >= 0) { auto s = make_command(seq_++, 0, 0); (void)!::write(fd_, s.data(), s.size()); }
  run_ = false; if (reader_.joinable()) reader_.join();
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
  if (lat_.is_open()) lat_.close();
  if (!lat_samples_.empty()) {
    double sum = 0; for (double v : lat_samples_) sum += v;
    RCLCPP_INFO(LOG(), "serial RTT mean %.2f ms over %zu replies", sum / lat_samples_.size(), lat_samples_.size());
  }
  return CallbackReturn::SUCCESS;
}
UnoSystem::~UnoSystem() { run_ = false; if (reader_.joinable()) reader_.join(); if (fd_ >= 0) ::close(fd_); }

void UnoSystem::reader_loop() {
  std::string buf; char tmp[256];
  while (run_) {
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, 20) <= 0) continue;
    ssize_t n = ::read(fd_, tmp, sizeof tmp);
    if (n <= 0) continue;
    double t = now_s(); buf.append(tmp, n);
    size_t pos;
    while ((pos = buf.find('\n')) != std::string::npos) {
      std::string line = buf.substr(0, pos); buf.erase(0, pos + 1);
      Feedback f;
      if (!parse_feedback(line, f)) continue;
      std::lock_guard<std::mutex> lk(m_);
      double sent = sent_at_[f.seq % 256];
      if (sent > 0) {
        double rtt = (t - sent) * 1e3; sent_at_[f.seq % 256] = 0;
        if (rtt < 1000) { lat_samples_.push_back(rtt); if (lat_.is_open()) { lat_ << (t - t0_) << "," << f.seq << "," << rtt << "\n"; if (lat_samples_.size() % 50 == 0) lat_.flush(); } }
      }
      fb_ = f; have_fb_ = true; ++n_fb_;
    }
  }
}

hardware_interface::return_type UnoSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
  Feedback f; bool have;
  { std::lock_guard<std::mutex> lk(m_); f = fb_; have = have_fb_; }
  double t = now_s();
  if (!have) return hardware_interface::return_type::OK;
  long ticks[2] = {f.tl, f.tr};
  if (first_) { prev_t_[0] = ticks[0]; prev_t_[1] = ticks[1]; first_ = false; last_read_t_ = t; return hardware_interface::return_type::OK; }
  const double k = 2.0 * M_PI / ticks_per_rev_;
  double dt = std::max(1e-3, t - last_read_t_); last_read_t_ = t;
  for (int i = 0; i < 2; ++i) {
    long d = ticks[i] - prev_t_[i]; prev_t_[i] = ticks[i];
    double dpos;
    if (signed_) dpos = d * k;                                    // ideal quadrature-like encoder
    else if (infer_) dpos = std::labs(d) * k * (use_lag_ ? lag_[i].update(t, std::labs(d)) : dir_[i].update(t, std::labs(d)));   // the fix
    else dpos = std::labs(d) * k;                                 // naive: every tick counted forward
    pos_[i] += dpos;
    vel_[i] = 0.7 * vel_[i] + 0.3 * (dpos / dt);                  // coarse ticks -> low-pass velocity
  }
  range_ = f.sonar_mm > 0 ? f.sonar_mm / 1000.0 : std::numeric_limits<double>::infinity();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type UnoSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
  if (fd_ < 0) return hardware_interface::return_type::ERROR;
  int pwm[2]; double t = now_s();
  for (int i = 0; i < 2; ++i) {
    double c = std::isfinite(cmd_[i]) ? cmd_[i] : 0.0;
    pwm[i] = velocity_to_pwm(c, max_w_, min_pwm_);
    dir_[i].command(pwm[i] > 0 ? 1 : pwm[i] < 0 ? -1 : 0, t); lag_[i].command(pwm[i], t);
  }
  unsigned s = seq_++ % 100000;
  { std::lock_guard<std::mutex> lk(m_); sent_at_[s % 256] = t; }
  auto line = make_command(s, pwm[0], pwm[1]);
  if (::write(fd_, line.data(), line.size()) < 0) RCLCPP_WARN_THROTTLE(LOG(), *rclcpp::Clock::make_shared(), 2000, "serial write failed");
  return hardware_interface::return_type::OK;
}
}  // namespace uno_nav2_hardware
PLUGINLIB_EXPORT_CLASS(uno_nav2_hardware::UnoSystem, hardware_interface::SystemInterface)
