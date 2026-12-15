#ifndef ROS2_MOTOR_DRIVER_DIFFERENTIAL_CONTROLLER_HPP_
#define ROS2_MOTOR_DRIVER_DIFFERENTIAL_CONTROLLER_HPP_  

#include <memory>
#include <string>
#include <vector>
#include <chrono>


#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include <boost/asio.hpp>
#include "ros2_motor_driver/motordriver.hpp"

namespace differential_controller
{
class DifferentialController : public hardware_interface::SystemInterface
{

public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

private:
  std::thread executor_thread_;

  std::unique_ptr<motor_driver::MotorHardware> left_motor;
  std::unique_ptr<motor_driver::MotorHardware> right_motor;
  std::unique_ptr<motor_driver::PID> left_pid_;
  std::unique_ptr<motor_driver::PID> right_pid_;

  boost::asio::io_context io_context_;
  boost::asio::serial_port serial_{io_context_};
  std::string port_name;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr rpm_pub_;
  rclcpp::TimerBase::SharedPtr rpm_timer_;

  std::string serial_buffer_;

  double left_rpm_ = 0.0;
  double right_rpm_ = 0.0;
  std::chrono::steady_clock::time_point last_rx_time_{};

  double last_left_rpm_ = 0.0;
  double last_right_rpm_ = 0.0;

  double left_wheel_velocity_command_ = 0.0;
  double right_wheel_velocity_command_ = 0.0;

  double left_wheel_velocity_state_ = 0.0;
  double left_wheel_position_state_ = 0.0;

  double right_wheel_velocity_state_ = 0.0;
  double right_wheel_position_state_ = 0.0;

  // Max wheel speed can be defined based on the motor specifications and gear ratio.
  // theoretical RPM/ gear ratio * 2 * pi / 60  
  const double MAX_WHEEL_SPEED_RAD_S = 2.617;

  bool new_sample_{false};
  double sample_dt_{0.0};
  double left_duty_{0.0};
  double right_duty_{0.0};
  int left_dir_{0};
  int right_dir_{0};
};

} 

#endif 