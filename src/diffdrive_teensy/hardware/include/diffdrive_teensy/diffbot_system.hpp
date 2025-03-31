#ifndef DIFFDRIVE_TEENSY__DIFFBOT_SYSTEM_HPP_
#define DIFFDRIVE_TEENSY__DIFFBOT_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "diffdrive_teensy/visibility_control.h"

#include "diffdrive_teensy/teensy_comms.hpp"
#include "diffdrive_teensy/wheel.hpp"

namespace diffdrive_teensy
{
class DiffDriveTeensyHardware : public hardware_interface::SystemInterface
{
struct Config
{
  std::string left_wheel_name = "";
  std::string right_wheel_name = "";
  float loop_rate = 0.0; // Control loop rate (e.g., 30 Hz)
  std::string device = "";
  int baud_rate = 0;
  int timeout_ms = 0;
  int enc_counts_per_rev = 0;
  int pid_p = 0; // PID proportional gain
  int pid_d = 0; // PID derivative gain
  int pid_i = 0; // PID integral gain
  int pid_o = 0; // PID output scaling
  // double wheel_radius = 0.0; // Keep this for conversions
};

public:
  RCLCPP_SHARED_PTR_DEFINITIONS(DiffDriveTeensyHardware);

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  DIFFDRIVE_TEENSY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  DIFFDRIVE_TEENSY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  DIFFDRIVE_TEENSY_PUBLIC
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  TeensyComms comms_;
  Config cfg_;
  Wheel wheel_l_;
  Wheel wheel_r_;
};

}  // namespace diffdrive_teensy

#endif  // DIFFDRIVE_TEENSY__DIFFBOT_SYSTEM_HPP_