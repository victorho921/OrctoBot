#ifndef ROS2_MOTOR_DRIVER__MOTORDRIVER_HPP_
#define ROS2_MOTOR_DRIVER__MOTORDRIVER_HPP_

#include <atomic>
#include <cstdint>
#include <chrono>
#include <iostream>
#include <thread>
#include <pigpio.h>

namespace motor_driver {

class MotorHardware {
public:
    // Pass pin numbers during initialization to keep the library flexible
    MotorHardware(int pwm_pin, int for_dir_pin, int bck_dir_pin);
    ~MotorHardware();

    // Core lifecycle functions
    bool init();
    void shutdown();

    // Motor control interface
    // speed_pct scales from -1.0 (Full Reverse) to 1.0 (Full Forward)
    void setSpeed(double speed_pct);

private:
    // Pin definitions
    int pwm_pin_;
    int for_dir_pin_;
    int bck_dir_pin_;
    // int stby_pin_;

    bool is_initialized_;
};

class PID {
public:
    PID(double kp, double ki, double kd, double out_min = -1.0, double out_max = 1.0);

    void setGains(double kp, double ki, double kd);

    void reset();

    // setpoint and measured in the same units (RPM). dt in seconds.
    double compute(double setpoint, double measured, double dt);

private:
    double kp_, ki_, kd_;
    double out_min_, out_max_;
    double integral_;
    double prev_measured_;
    double last_output_;
    bool first_;
};

} // namespace motor_driver


#endif // ROS2_MOTOR_DRIVER__MOTORDRIVER_HPP_