#include "agv_hardware/diffbot_system.hpp"
#include "agv_hardware/arduinocomms.hpp"
#include "agv_hardware/wheel.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>
#include <algorithm>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

// ZMENA: Nový namespace pre tvoj balík
namespace agv_hardware
{

hardware_interface::CallbackReturn AgvSystemHardware::on_init(
  const hardware_interface::HardwareInfo & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  try
  {
    cfg_.left_wheel_name    = info_.hardware_parameters.at("left_wheel_name");
    cfg_.right_wheel_name   = info_.hardware_parameters.at("right_wheel_name");
    cfg_.loop_rate          = std::stof(info_.hardware_parameters.at("loop_rate"));
    cfg_.device             = info_.hardware_parameters.at("device");
    cfg_.baud_rate          = std::stoi(info_.hardware_parameters.at("baud_rate"));
    cfg_.timeout_ms         = std::stoi(info_.hardware_parameters.at("timeout_ms"));
    cfg_.enc_counts_per_rev = std::stoi(info_.hardware_parameters.at("enc_counts_per_rev"));
  }
  catch (const std::exception & e)
  {
    RCLCPP_FATAL(get_logger(), "Failed to parse parameters: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  wheel_l_.setup(cfg_.left_wheel_name, cfg_.enc_counts_per_rev);
  wheel_r_.setup(cfg_.right_wheel_name, cfg_.enc_counts_per_rev);

  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %zu command interfaces. 1 expected.",
        joint.name.c_str(), joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has wrong command interface.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has %zu state interfaces. 2 expected.",
        joint.name.c_str(), joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvSystemHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring hardware interface...");
  for (const auto & [name, descr] : joint_state_interfaces_)   set_state(name, 0.0);
  for (const auto & [name, descr] : joint_command_interfaces_) set_command(name, 0.0);
  RCLCPP_INFO(get_logger(), "Successfully configured!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvSystemHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  comms_.connect(cfg_.device, cfg_.baud_rate, cfg_.timeout_ms);
  RCLCPP_INFO(get_logger(), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  comms_.disconnect();
  RCLCPP_INFO(get_logger(), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type AgvSystemHardware::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  comms_.read_encoder_values(wheel_l_.enc, wheel_r_.enc);

  double delta_seconds = period.seconds();

  double pos_prev_l = wheel_l_.pos;
  wheel_l_.pos = wheel_l_.calc_enc_angle();
  wheel_l_.vel = (wheel_l_.pos - pos_prev_l) / delta_seconds;

  double pos_prev_r = wheel_r_.pos;
  wheel_r_.pos = wheel_r_.calc_enc_angle();
  wheel_r_.vel = (wheel_r_.pos - pos_prev_r) / delta_seconds;

  set_state(info_.joints[0].name + "/position", wheel_l_.pos);
  set_state(info_.joints[0].name + "/velocity", wheel_l_.vel);
  set_state(info_.joints[1].name + "/position", wheel_r_.pos);
  set_state(info_.joints[1].name + "/velocity", wheel_r_.vel);

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type AgvSystemHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const double cmd_l = get_command(info_.joints[0].name + "/velocity");
  const double cmd_r = get_command(info_.joints[1].name + "/velocity");

  const double rads_to_counts = cfg_.enc_counts_per_rev / (2.0 * M_PI);
  int counts_l = static_cast<int>(cmd_l * rads_to_counts / cfg_.loop_rate);
  int counts_r = static_cast<int>(cmd_r * rads_to_counts / cfg_.loop_rate);

  // ZMENA: Clamp na 400! Toto je to, èo opraví to mekajúce koleso!
  counts_l = std::clamp(counts_l, -400, 400);
  counts_r = std::clamp(counts_r, -400, 400);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
    "CMD: L=%.2f R=%.2f | COUNTS/LOOP: L=%d R=%d",
    cmd_l, cmd_r, counts_l, counts_r);

  comms_.set_motor_values(counts_l, counts_r);
  return hardware_interface::return_type::OK;
}

}  // namespace agv_hardware

#include "pluginlib/class_list_macros.hpp"
// ZMENA: Exportujeme správnu triedu pre tvoj plugin
PLUGINLIB_EXPORT_CLASS(
  agv_hardware::AgvSystemHardware, hardware_interface::SystemInterface)
