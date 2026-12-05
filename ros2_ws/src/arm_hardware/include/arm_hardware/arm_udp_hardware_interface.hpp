#ifndef ARM_HARDWARE__ARM_UDP_HARDWARE_INTERFACE_HPP_
#define ARM_HARDWARE__ARM_UDP_HARDWARE_INTERFACE_HPP_

#include <string>
#include <vector>
#include <memory>
#include <netinet/in.h>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "arm_hardware/protocol.h"

namespace arm_hardware
{

class ArmUdpHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ArmUdpHardwareInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Network configuration
  std::string robot_ip_;
  int robot_port_;
  int local_port_;
  int watchdog_timeout_ms_;

  int sock_fd_;
  struct sockaddr_in robot_addr_;
  struct sockaddr_in local_addr_;

  uint16_t tx_seq_;
  rclcpp::Time last_rx_time_;
  bool link_active_;

  // Joint storage (6 arm joints + 1 gripper)
  std::vector<double> hw_commands_positions_;
  std::vector<double> hw_states_positions_;
  std::vector<double> hw_states_velocities_;

  // Robot telemetry state
  uint8_t robot_mode_;
  uint8_t robot_fault_code_;
  uint16_t robot_battery_mv_;
};

}  // namespace arm_hardware

#endif  // ARM_HARDWARE__ARM_UDP_HARDWARE_INTERFACE_HPP_
