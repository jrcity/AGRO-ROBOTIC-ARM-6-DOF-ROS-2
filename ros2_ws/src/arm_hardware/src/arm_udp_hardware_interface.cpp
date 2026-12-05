#include "arm_hardware/arm_udp_hardware_interface.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <cstring>
#include <cmath>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arm_hardware
{

hardware_interface::CallbackReturn ArmUdpHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse hardware parameters from URDF ros2_control tag
  robot_ip_ = info_.hardware_parameters.count("robot_ip") ? info_.hardware_parameters.at("robot_ip") : "192.168.4.1";
  robot_port_ = info_.hardware_parameters.count("robot_port") ? std::stoi(info_.hardware_parameters.at("robot_port")) : DEFAULT_ROBOT_UDP_PORT;
  local_port_ = info_.hardware_parameters.count("local_port") ? std::stoi(info_.hardware_parameters.at("local_port")) : DEFAULT_PC_UDP_PORT;
  watchdog_timeout_ms_ = info_.hardware_parameters.count("watchdog_timeout_ms") ? std::stoi(info_.hardware_parameters.at("watchdog_timeout_ms")) : WATCHDOG_TIMEOUT_MS;

  sock_fd_ = -1;
  tx_seq_ = 0;
  link_active_ = false;
  robot_mode_ = MODE_MANUAL_A;
  robot_fault_code_ = FAULT_NONE;
  robot_battery_mv_ = 0;

  // Initialize joint vectors (supports up to 6 arm joints + 1 gripper joint)
  size_t num_joints = info_.joints.size();
  hw_commands_positions_.assign(num_joints, 0.0);
  hw_states_positions_.assign(num_joints, 0.0);
  hw_states_velocities_.assign(num_joints, 0.0);

  RCLCPP_INFO(
    rclcpp::get_logger("ArmUdpHardwareInterface"),
    "Initialized ArmUdpHardwareInterface targeting Robot AP at %s:%d (Local UDP port: %d)",
    robot_ip_.c_str(), robot_port_, local_port_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmUdpHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 1. Create UDP socket
  sock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmUdpHardwareInterface"), "Failed to create UDP socket: %s", strerror(errno));
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 2. Set socket to non-blocking mode
  int flags = fcntl(sock_fd_, F_GETFL, 0);
  if (fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmUdpHardwareInterface"), "Failed to set non-blocking socket: %s", strerror(errno));
    close(sock_fd_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 3. Bind to local UDP port
  std::memset(&local_addr_, 0, sizeof(local_addr_));
  local_addr_.sin_family = AF_INET;
  local_addr_.sin_addr.s_addr = INADDR_ANY;
  local_addr_.sin_port = htons(local_port_);

  if (bind(sock_fd_, (struct sockaddr *)&local_addr_, sizeof(local_addr_)) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmUdpHardwareInterface"), "Failed to bind to local port %d: %s", local_port_, strerror(errno));
    close(sock_fd_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 4. Configure destination Robot Address
  std::memset(&robot_addr_, 0, sizeof(robot_addr_));
  robot_addr_.sin_family = AF_INET;
  robot_addr_.sin_port = htons(robot_port_);
  if (inet_pton(AF_INET, robot_ip_.c_str(), &robot_addr_.sin_addr) <= 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmUdpHardwareInterface"), "Invalid Robot IP address: %s", robot_ip_.c_str());
    close(sock_fd_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("ArmUdpHardwareInterface"), "Socket successfully bound and configured.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmUdpHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_positions_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmUdpHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    command_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_positions_[i]);
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn ArmUdpHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  tx_seq_ = 0;
  link_active_ = false;
  // Initialize commands to current state to prevent jumping on start
  for (size_t i = 0; i < hw_commands_positions_.size(); ++i) {
    hw_commands_positions_[i] = hw_states_positions_[i];
  }
  RCLCPP_INFO(rclcpp::get_logger("ArmUdpHardwareInterface"), "ArmUdpHardwareInterface activated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmUdpHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Send emergency stop frame before deactivating
  UdpJointCommandPacket stop_pkt;
  std::memset(&stop_pkt, 0, sizeof(stop_pkt));
  stop_pkt.magic[0] = UDP_MAGIC_0;
  stop_pkt.magic[1] = UDP_MAGIC_1;
  stop_pkt.version  = UDP_PROTOCOL_VERSION;
  stop_pkt.length   = sizeof(UdpJointCommandPacket);
  stop_pkt.cmd_type = CMD_EMERGENCY_STOP;
  stop_pkt.flags    = 0x01; // E-Stop flag
  stop_pkt.crc      = calculate_crc16((const uint8_t *)&stop_pkt, sizeof(stop_pkt) - sizeof(uint16_t));

  sendto(sock_fd_, &stop_pkt, sizeof(stop_pkt), 0, (struct sockaddr *)&robot_addr_, sizeof(robot_addr_));
  RCLCPP_INFO(rclcpp::get_logger("ArmUdpHardwareInterface"), "ArmUdpHardwareInterface deactivated (E-Stop sent).");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ArmUdpHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (sock_fd_ < 0) {
    return hardware_interface::return_type::ERROR;
  }

  // Non-blocking read: drain buffer to process the newest telemetry frame
  UdpJointFeedbackPacket rx_pkt;
  struct sockaddr_in src_addr;
  socklen_t addr_len = sizeof(src_addr);
  bool packet_received = false;

  while (true) {
    ssize_t bytes = recvfrom(
      sock_fd_, &rx_pkt, sizeof(rx_pkt), 0, (struct sockaddr *)&src_addr, &addr_len);
    if (bytes < 0) {
      break; // No more packets in buffer (EWOULDBLOCK / EAGAIN)
    }

    if (bytes == sizeof(UdpJointFeedbackPacket)) {
      if (rx_pkt.magic[0] == UDP_MAGIC_0 && rx_pkt.magic[1] == UDP_MAGIC_1 &&
          rx_pkt.version == UDP_PROTOCOL_VERSION) {
        uint16_t computed_crc = calculate_crc16(
          (const uint8_t *)&rx_pkt, sizeof(UdpJointFeedbackPacket) - sizeof(uint16_t));
        if (computed_crc == rx_pkt.crc) {
          packet_received = true;
          last_rx_time_ = time;
          link_active_ = true;

          robot_mode_ = (rx_pkt.status_flags & 0x02) ? MODE_MANUAL_A : MODE_ROS;
          robot_fault_code_ = (rx_pkt.status_flags & 0x01) ? FAULT_HARDWARE_ESTOP : FAULT_NONE;
          robot_battery_mv_ = rx_pkt.battery_mv;

          // Update joint state positions from telemetry feedback (mrad -> rad)
          size_t arm_joints = std::min((size_t)5, hw_states_positions_.size());
          for (size_t i = 0; i < arm_joints; ++i) {
            hw_states_positions_[i] = (double)rx_pkt.joint_positions[i] / 1000.0;
          }
          // If gripper joint is present, map gripper feedback [0, 1000] -> rad
          if (hw_states_positions_.size() > 6) {
            hw_states_positions_[6] = ((double)rx_pkt.gripper_feedback / 1000.0) * 0.7854;
          }

          // Rule Check: If Handheld is in manual mode, notify ROS
          if (robot_mode_ != MODE_ROS) {
            RCLCPP_WARN_THROTTLE(
              rclcpp::get_logger("ArmUdpHardwareInterface"), *rclcpp::get_current_clock(), 2000,
              "[OVERRIDE] Handheld Controller has Manual Authority (Mode: %d). ROS commands ignored.",
              robot_mode_);
          }

          if (robot_fault_code_ != FAULT_NONE) {
            RCLCPP_WARN_THROTTLE(
              rclcpp::get_logger("ArmUdpHardwareInterface"), *rclcpp::get_current_clock(), 2000,
              "[ALARM] Robot reports Fault Code: 0x%02X (Battery: %d mV)",
              robot_fault_code_, robot_battery_mv_);
          }
        }
      }
    }
  }

  // Watchdog timeout check on incoming UDP stream
  if (link_active_ && (time - last_rx_time_).nanoseconds() > (watchdog_timeout_ms_ * 1000000LL)) {
    RCLCPP_ERROR_THROTTLE(
      rclcpp::get_logger("ArmUdpHardwareInterface"), *rclcpp::get_current_clock(), 1000,
      "[COMM FAULT] No telemetry from robot for > %d ms!", watchdog_timeout_ms_);
    link_active_ = false;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmUdpHardwareInterface::write(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (sock_fd_ < 0) {
    return hardware_interface::return_type::ERROR;
  }

  // Construct binary UDP command packet (21 bytes packed)
  UdpJointCommandPacket tx_pkt;
  std::memset(&tx_pkt, 0, sizeof(tx_pkt));

  tx_pkt.magic[0]     = UDP_MAGIC_0;
  tx_pkt.magic[1]     = UDP_MAGIC_1;
  tx_pkt.version      = UDP_PROTOCOL_VERSION;
  tx_pkt.seq          = ++tx_seq_;
  tx_pkt.flags        = 0x02; // Bit 1: Request Telemetry
  tx_pkt.reach_status = REACH_NONE;

  // Convert double radians -> int16 milliradians (-3142 to +3142)
  size_t arm_joints = std::min((size_t)5, hw_commands_positions_.size());
  for (size_t i = 0; i < arm_joints; ++i) {
    tx_pkt.joint_targets[i] = (int16_t)std::round(hw_commands_positions_[i] * 1000.0);
  }

  // Gripper command: radians [0, 0.7854] -> [0, 1000]
  if (hw_commands_positions_.size() > 5) {
    tx_pkt.gripper_target = (int16_t)std::round((hw_commands_positions_[5] / 0.7854) * 1000.0);
  } else {
    tx_pkt.gripper_target = 0;
  }

  // Calculate CRC-16 across bytes preceding the CRC field
  tx_pkt.crc = calculate_crc16(
    (const uint8_t *)&tx_pkt, sizeof(UdpJointCommandPacket) - sizeof(uint16_t));

  // Transmit non-blocking over UDP to Robot AP
  ssize_t sent = sendto(
    sock_fd_, &tx_pkt, sizeof(tx_pkt), 0, (struct sockaddr *)&robot_addr_, sizeof(robot_addr_));
  if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger("ArmUdpHardwareInterface"), *rclcpp::get_current_clock(), 1000,
      "Failed to transmit UDP command packet: %s", strerror(errno));
  }

  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware

PLUGINLIB_EXPORT_CLASS(
  arm_hardware::ArmUdpHardwareInterface, hardware_interface::SystemInterface)
