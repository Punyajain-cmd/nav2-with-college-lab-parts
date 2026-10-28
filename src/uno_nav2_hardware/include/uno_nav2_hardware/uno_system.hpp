#pragma once
#include <atomic>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "hardware_interface/system_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "uno_nav2_hardware/protocol.hpp"

namespace uno_nav2_hardware {
class UnoSystem : public hardware_interface::SystemInterface {
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
  ~UnoSystem() override;
private:
  void reader_loop();
  double now_s() const;
  std::string port_, latency_log_; int baud_ = 115200, ticks_per_rev_ = 20, min_pwm_ = 60;
  bool signed_ = false, infer_ = true; double max_w_ = 15.0, startup_delay_ = 0.0;
  int fd_ = -1; std::thread reader_; std::atomic<bool> run_{false};
  std::mutex m_; Feedback fb_; bool have_fb_ = false; unsigned long n_fb_ = 0;
  double sent_at_[256] = {0}; unsigned seq_ = 0; std::ofstream lat_;
  long prev_t_[2] = {0, 0}; bool first_ = true;
  double pos_[2] = {0, 0}, vel_[2] = {0, 0}, cmd_[2] = {0, 0}, range_ = 0.0, last_read_t_ = 0;
  int last_pwm_[2] = {0, 0};
  DirectionEstimator dir_[2]; LagDirectionEstimator lag_[2]; bool use_lag_ = true;
  double t0_ = 0; std::vector<double> lat_samples_;
};
}  // namespace uno_nav2_hardware
