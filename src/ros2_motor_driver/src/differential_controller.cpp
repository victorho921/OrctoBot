
#include "ros2_motor_driver/differential_controller.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>
#include <regex>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace differential_controller
{

hardware_interface::CallbackReturn DifferentialController::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (gpioInitialise() < 0)
  {
    RCLCPP_WARN(
      rclcpp::get_logger("DifferentialController"),
      "Failed to initialize pigpio library; continuing without hardware access.");
  }

  try
  {
    int stby_pin = std::stoi(info.hardware_parameters.at("stby_pin"));
    
    int left_pwm = std::stoi(info.hardware_parameters.at("left_pwm_pin"));
    int left_for = std::stoi(info.hardware_parameters.at("left_for_dir_pin"));
    int left_bck = std::stoi(info.hardware_parameters.at("left_bck_dir_pin"));

    int right_pwm = std::stoi(info.hardware_parameters.at("right_pwm_pin"));
    int right_for = std::stoi(info.hardware_parameters.at("right_for_dir_pin"));
    int right_bck = std::stoi(info.hardware_parameters.at("right_bck_dir_pin"));

    // STBY Pin initiate
    try
    {
      gpioSetMode(stby_pin, PI_OUTPUT);
      gpioWrite(stby_pin, PI_HIGH); // Take motor out of standby
    }
    catch (const std::exception& e)
    {
      RCLCPP_FATAL(rclcpp::get_logger("DifferentialController"), "Failed to initialize STBY pin: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
    // gpioSetMode(stby_pin, PI_OUTPUT);

    left_motor = std::make_unique<motor_driver::MotorHardware>(left_pwm, left_for, left_bck);
    right_motor = std::make_unique<motor_driver::MotorHardware>(right_pwm, right_for, right_bck);

    left_pid_ = std::make_unique<motor_driver::PID>(0.002, 0.005, 0.0, -0.45, 0.45);  
    right_pid_ = std::make_unique<motor_driver::PID>(0.002, 0.005, 0.0, -0.45, 0.45);

  //   RCLCPP_INFO(
  // rclcpp::get_logger("DifferentialController"),
  // "PID Gains - Kp: %.4f, Ki: %.4f, Kd: %.4f", kp, ki, kd);

  //   left_pid_->setGains(kp, ki, kd);
  //   right_pid_->setGains(kp, ki, kd);

    node_ = std::make_shared<rclcpp::Node>("hardware_interface_utility_node");
    rpm_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/motor_rpms", 10);
    rpm_timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(50),   // 20 Hz is plenty
      [this]() {
        auto message = std_msgs::msg::Float64MultiArray();
        message.data = {last_left_rpm_, last_right_rpm_};
        rpm_pub_->publish(message);
      });

    executor_thread_ = std::thread([this]() 
    {
      rclcpp::spin(node_);
    });
    executor_thread_.detach();
  }
  catch (const std::exception& e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("DifferentialController"), "Failed to instantiate motor hardware: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!left_motor->init()) 
  {
    RCLCPP_ERROR(rclcpp::get_logger("DifferentialController"), "Failed to initialize left motor");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!right_motor->init()) 
  {
    RCLCPP_ERROR(rclcpp::get_logger("DifferentialController"), "Failed to initialize right motor");
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DifferentialController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  try
  {
    port_name = "/dev/ttyACM0"; // Default port name, can be parameterized later
    serial_.open(port_name);
    serial_.set_option(boost::asio::serial_port_base::baud_rate(115200));
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));

    RCLCPP_INFO(rclcpp::get_logger("DifferentialController"), "Serial port %s opened successfully!", port_name.c_str());

    if (serial_.is_open())
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      RCLCPP_INFO(rclcpp::get_logger("DifferentialController"), "Sending activation signal 'G' to Arduino...");
      boost::asio::write(serial_, boost::asio::buffer("G\r\n", 3));
    }
  }
  catch (const boost::system::system_error& e)
  {
    RCLCPP_WARN(
      rclcpp::get_logger("DifferentialController"),
      "Serial port %s is unavailable: %s. Continuing without hardware I/O.",
      port_name.c_str(), e.what());
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DifferentialController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  left_pid_->reset();
  right_pid_->reset();
  left_duty_ = 0.0;
  right_duty_ = 0.0;
  new_sample_ = false;
  last_rx_time_ = std::chrono::steady_clock::now();

  if (serial_.is_open())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    RCLCPP_INFO(rclcpp::get_logger("DifferentialController"), "Sending activation signal 'G' to Arduino...");
    boost::asio::write(serial_, boost::asio::buffer("G\r\n", 3));
  }
  else
  {
    RCLCPP_WARN(
      rclcpp::get_logger("DifferentialController"),
      "Serial port %s is not open; skipping activation signal.",
      port_name.c_str());
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DifferentialController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (serial_.is_open())
  {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    RCLCPP_INFO(rclcpp::get_logger("DifferentialController"), "Sending stop signal 'S' to Arduino...");
    boost::asio::write(serial_, boost::asio::buffer("S\r\n", 3));
    RCLCPP_INFO(rclcpp::get_logger("DifferentialController"), "Successfully deactivated!");
  }
  else
  {
    RCLCPP_WARN(
      rclcpp::get_logger("DifferentialController"),
      "Serial port %s is not open; skipping deactivation signal.",
      port_name.c_str());
  }

    left_motor->setSpeed(0.0);
    right_motor->setSpeed(0.0);
    left_pid_->reset();
    right_pid_->reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DifferentialController::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!serial_.is_open())
  {
    return hardware_interface::return_type::OK;
  }

  bool got_sample = false;
  constexpr double RPM_TO_RADS = 0.10471975;

  try
  {
    int bytes_available = 0;
    ioctl(serial_.native_handle(), FIONREAD, &bytes_available);

    if (bytes_available > 0) 
    {
      std::vector<char> buf(bytes_available);
      boost::asio::read(serial_, boost::asio::buffer(buf, bytes_available));
      serial_buffer_.append(buf.begin(), buf.end());

      size_t newline_pos;
      while ((newline_pos = serial_buffer_.find('\n')) != std::string::npos) 
      {
        std::string line = serial_buffer_.substr(0, newline_pos);
        serial_buffer_.erase(0, newline_pos + 1);

        if (!line.empty() && line.back() == '\r') 
        {
          line.pop_back();
        }

        size_t comma_pos = line.find(',');
        if (comma_pos != std::string::npos) 
        {
          try 
          {
            double left_rpm = std::stod(line.substr(0, comma_pos));
            double right_rpm = std::stod(line.substr(comma_pos + 1));

            last_left_rpm_  = left_rpm;
            last_right_rpm_ = right_rpm;

            got_sample = true;
          }
          catch (const std::exception& e){}
        }
        if (serial_buffer_.size() > 1024) 
        {
          serial_buffer_.clear();
        }
      }
    }
  }
  catch(const boost::system::system_error& e)
  {
    RCLCPP_WARN(
      rclcpp::get_logger("DifferentialController"),
      "Serial buffer overflow; clearing buffer.");
  }

  if (got_sample)
  {
    const auto now = std::chrono::steady_clock::now();
    sample_dt_ = std::min(std::chrono::duration<double>(now - last_rx_time_).count(), 0.2); // Cap at 200ms to avoid large jumps
    last_rx_time_ = now;
    new_sample_ = true;

    left_wheel_velocity_state_  = -last_left_rpm_ * RPM_TO_RADS; 
    right_wheel_velocity_state_ = last_right_rpm_ * RPM_TO_RADS;
  }

  left_wheel_position_state_  += left_wheel_velocity_state_ * period.seconds();
  right_wheel_position_state_ += right_wheel_velocity_state_ * period.seconds();

  return hardware_interface::return_type::OK;
}


hardware_interface::return_type DifferentialController::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  constexpr double RADS_TO_RPM = 60.0 / (2.0 * M_PI);
  constexpr double MIN_DUTY = 0.05;
  constexpr double MAX_DUTY = 0.45;

  const bool feedback_ok =
    (std::chrono::steady_clock::now() - last_rx_time_) < std::chrono::milliseconds(250);

  if (!feedback_ok) {
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("DifferentialController"),
      *node_->get_clock(), 2000, "No recent encoder data; stopping motors.");
    left_pid_->reset();  right_pid_->reset();
    left_duty_ = right_duty_ = 0.0;
    left_dir_ = right_dir_ = 0;
    new_sample_ = false;
    left_motor->setSpeed(0.0);
    right_motor->setSpeed(0.0);
    return hardware_interface::return_type::OK;
  }

  auto update = [&](motor_driver::PID & pid, double cmd_rad_s, double meas_rad_s,
                    double & duty, int & dir)
  {
    const double target_rpm = cmd_rad_s * RADS_TO_RPM;
    const double meas_rpm   = meas_rad_s * RADS_TO_RPM;

    if (std::abs(target_rpm) < 0.5) 
    {  
      pid.reset();  
      duty = 0.0;  
      dir = 0;
      return;
    }
    const int new_dir = target_rpm > 0.0 ? 1 : -1;
    if (new_dir != dir) { pid.reset(); dir = new_dir; }

    if (!new_sample_) { return; }          // no new encoder data: keep last duty

    const double out = pid.compute(target_rpm, meas_rpm, sample_dt_);
    if (out * target_rpm <= 0.0) 
    {
      duty = 0.0;                          // overshoot: coast
    } 
    else 
    {
      duty = std::copysign(std::clamp(std::max(std::abs(out), MIN_DUTY), 0.0, MAX_DUTY), out);
    }
  };

  update(*left_pid_,  left_wheel_velocity_command_,  left_wheel_velocity_state_,  left_duty_,  left_dir_);
  update(*right_pid_, right_wheel_velocity_command_, right_wheel_velocity_state_, right_duty_, right_dir_);
  new_sample_ = false;

  left_motor->setSpeed(left_duty_);
  right_motor->setSpeed(right_duty_);

  // RCLCPP_INFO_THROTTLE(rclcpp::get_logger("DifferentialController"),
  //   *node_->get_clock(), 500,
  //   "L cmd %.1f meas %.1f duty %.3f | R cmd %.1f meas %.1f duty %.3f (rpm)",
  //   left_wheel_velocity_command_ * RADS_TO_RPM, left_wheel_velocity_state_ * RADS_TO_RPM, left_duty_,
  //   right_wheel_velocity_command_ * RADS_TO_RPM, right_wheel_velocity_state_ * RADS_TO_RPM, right_duty_);

  return hardware_interface::return_type::OK;
}

std::vector<hardware_interface::CommandInterface> DifferentialController::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  // Link ROS "velocity" commands for the left wheel to our internal C++ variable
  command_interfaces.emplace_back(hardware_interface::CommandInterface(
      "left_wheel_joint", hardware_interface::HW_IF_VELOCITY, &left_wheel_velocity_command_));

  // Link ROS "velocity" commands for the right wheel to our internal C++ variable
  command_interfaces.emplace_back(hardware_interface::CommandInterface(
      "right_wheel_joint", hardware_interface::HW_IF_VELOCITY, &right_wheel_velocity_command_));

  return command_interfaces;
}

std::vector<hardware_interface::StateInterface> DifferentialController::export_state_interfaces()  
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  // Left Wheel Sensors
  state_interfaces.emplace_back(hardware_interface::StateInterface(
      "left_wheel_joint", hardware_interface::HW_IF_VELOCITY, &left_wheel_velocity_state_));
  state_interfaces.emplace_back(hardware_interface::StateInterface(
      "left_wheel_joint", hardware_interface::HW_IF_POSITION, &left_wheel_position_state_));

  // Right Wheel Sensors
  state_interfaces.emplace_back(hardware_interface::StateInterface(
      "right_wheel_joint", hardware_interface::HW_IF_VELOCITY, &right_wheel_velocity_state_));
  state_interfaces.emplace_back(hardware_interface::StateInterface(
      "right_wheel_joint", hardware_interface::HW_IF_POSITION, &right_wheel_position_state_));

  return state_interfaces;
}

}  

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  differential_controller::DifferentialController, hardware_interface::SystemInterface)