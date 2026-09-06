#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "ros2_motor_driver/motordriver.hpp"
#include <functional>
#include <regex>
#include <memory>
#include <iostream>
#include <vector>
#include <string>

#include "boost/asio.hpp"

using namespace std::chrono_literals;

class MotorRosNode : public rclcpp::Node {
public:
    MotorRosNode() : Node("motor_ros_wrapper"),
                     io_context_(),
                     serial_(io_context_) {
        // Instantiate the library class with chosen pin mappings
        // Pins: PWM=12, DIR=23, STBY=22
        try {
            motor_ = std::make_unique<motor_driver::MotorHardware>(12, 23, 24);
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to instantiate motor hardware!");
            throw;
        }

        // Standard ROS setup
        sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                // Simply forward the velocity percentage into your library object
                motor_->setSpeed(msg->linear.x); 
            });

        pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("wheel_velocities", 10);

        std::string port_name = "/dev/ttyACM0";
        
        try{
            serial_.open(port_name);
            serial_.set_option(boost::asio::serial_port_base::baud_rate(115200));
            serial_.set_option(boost::asio::serial_port_base::character_size(8));
            serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
            serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
            serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));

            RCLCPP_INFO(this->get_logger(), "Serial port %s opened successfully!", port_name.c_str());
            
            if (serial_.is_open()) {
                std::this_thread::sleep_for(std::chrono::seconds(2));
                RCLCPP_INFO(this->get_logger(), "Sending activation signal 'G' to Arduino...");
                boost::asio::write(serial_, boost::asio::buffer("G\r\n", 3));
            } else {
                RCLCPP_ERROR(this->get_logger(), "Serial port %s is not open after opening attempt!", port_name.c_str());
                throw std::runtime_error("Serial Port Not Open");
            }

        }
        catch (const boost::system::system_error& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port %s: %s", port_name.c_str(), e.what());
            throw e;
        }
        
        timer_ = this->create_wall_timer(10ms, std::bind(&MotorRosNode::read_serial_and_publish, this));
    }

private:
    std::unique_ptr<motor_driver::MotorHardware> motor_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    boost::asio::io_context io_context_;
    boost::asio::serial_port serial_;

    void read_serial_and_publish()
    {
        try {
            // Check if there is data waiting in the OS serial buffer
            // This prevents read_until from completely blocking your ROS2 executor loop
            int bytes_available = 0;
            // Native handle command to probe the port descriptor
            ioctl(serial_.native_handle(), FIONREAD, &bytes_available);

            if (bytes_available > 0) {
                // Read a complete string line until the newline '\n' delimiter
                boost::asio::streambuf response;
                boost::asio::read_until(serial_, response, '\n');
                
                // Convert the stream buffer into a standard C++ string
                std::string line;
                std::istream response_stream(&response);
                std::getline(response_stream, line);

                // Parse if the line contains your expected Arduino tags
                if (line.find("L_RPM:") != std::string::npos && line.find("R_RPM:") != std::string::npos) {
                    
                    // std::regex num_regex("[-+]?\\d*\\.\\d+|\\d+");
                    // std::smatch match;
                    // std::vector<double> values;

                    // std::string::const_search_iterator<std::string::const_iterator> search_start(line.cbegin());
                    // while (std::regex_search(search_start, line.cend(), match, num_regex)) {
                    //     values.push_back(std::stod(match[0]));
                    //     search_start = match.suffix().first;
                    // }

                    std::regex num_regex("[-+]?\\d*\\.\\d+|\\d+");
                    std::vector<double> values;

                    // Use sregex_iterator to automatically find all matches in the line
                    auto search_start = std::sregex_iterator(line.begin(), line.end(), num_regex);
                    auto search_end = std::sregex_iterator();

                    for (std::sregex_iterator i = search_start; i != search_end; ++i) {
                        std::smatch match = *i;
                        values.push_back(std::stod(match.str()));
                    }

                    // Index mapping: values[0]=L_Ticks, values[1]=L_RPM, values[2]=R_Ticks, values[3]=R_RPM
                    if (values.size() >= 4) {
                        double left_rpm = values[1];
                        double right_rpm = values[3];

                        // Convert RPM to Radians per Second
                        float left_rad_sec = left_rpm * (2.0 * 3.14159265 / 60.0);
                        float right_rad_sec = right_rpm * (2.0 * 3.14159265 / 60.0);

                        auto message = std_msgs::msg::Float32MultiArray();
                        message.data = {left_rad_sec, right_rad_sec};
                        
                        pub_->publish(message);
                        RCLCPP_INFO(this->get_logger(), "Boost Published -> L: %.2f rad/s, R: %.2f rad/s", left_rad_sec, right_rad_sec);
                    }
                }
            }
        }
        catch (boost::system::system_error& e) {
            RCLCPP_WARN(this->get_logger(), "Boost read error: %s", e.what());
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorRosNode>());
    rclcpp::shutdown();
    return 0;
}