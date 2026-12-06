#include "ros2_motor_driver/motordriver.hpp"

#include <algorithm>
#include <cmath>

namespace motor_driver {

// Initialize the static atomic variable
// std::atomic<int32_t> MotorHardware::global_ticks_{0};
// int MotorHardware::encoder_a = 0; 
// int MotorHardware::encoder_b = 0; 
// std::atomic<int> MotorHardware::last_encoded{0};

MotorHardware::MotorHardware(int pwm_pin, int for_dir_pin, int bck_dir_pin)
    : pwm_pin_(pwm_pin), for_dir_pin_(for_dir_pin), bck_dir_pin_(bck_dir_pin),
      is_initialized_(false) {
      }

MotorHardware::~MotorHardware() {
    shutdown();
}

auto last_time = std::chrono::steady_clock::now();

bool MotorHardware::init() {
    if (is_initialized_) return true;

    // Set up motor output pins
    gpioSetMode(pwm_pin_, PI_OUTPUT);
    gpioSetMode(for_dir_pin_, PI_OUTPUT);
    gpioSetMode(bck_dir_pin_, PI_OUTPUT);
    gpioSetPWMfrequency(pwm_pin_, 8000); 

    is_initialized_ = true;
    return true;
}

void MotorHardware::shutdown() {
    if (is_initialized_) {
        // gpioSetPWMdutycycle(pwm_pin_, 0);
        gpioPWM(pwm_pin_, 0); 
        gpioSetMode(pwm_pin_, PI_INPUT);
        gpioSetMode(for_dir_pin_, PI_INPUT);
        gpioSetMode(bck_dir_pin_, PI_INPUT);

        gpioTerminate();
        is_initialized_ = false;
    }
}

void MotorHardware::setSpeed(double speed_pct) {
    if (!is_initialized_) return;

    // Clamp input safely between -1.0 and 1.0
    speed_pct = std::clamp(speed_pct, -1.0, 1.0);

    // Direction Pin Handling
    if (speed_pct >= 0.0) 
    {
        gpioWrite(for_dir_pin_, PI_HIGH);
        gpioWrite(bck_dir_pin_, PI_LOW);
    } 
    else 
    {
        gpioWrite(bck_dir_pin_, PI_HIGH);
        gpioWrite(for_dir_pin_, PI_LOW);
    }

    // Map 0.0 -> 1.0 to 0 -> 255 PWM value range
    int pwm_value = static_cast<int>(std::abs(speed_pct) * 255.0);
    gpioPWM(pwm_pin_, pwm_value);
}

PID::PID(double kp, double ki, double kd, double out_min, double out_max)
    : kp_(kp), ki_(ki), kd_(kd), out_min_(out_min), out_max_(out_max),
      integral_(0.0), prev_measured_(0.0), last_output_(0.0), first_(true) {}



void PID::setGains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PID::reset() {
    integral_ = 0.0;
    prev_measured_ = 0.0;
    first_ = true;
    last_output_ = 0.0;
}

double PID::compute(double setpoint, double measured, double dt) {
    if (dt <= 0.0) return last_output_;

    double error = setpoint - measured;

    // Derivative on measurement (avoids spikes when the setpoint changes)
    double d_term = 0.0;
    if (!first_) {
        d_term = -kd_ * (measured - prev_measured_) / dt;
    }
    first_ = false;
    prev_measured_ = measured;

    double p_term = kp_ * error;

    // Tentative integral
    double new_integral = integral_ + ki_ * error * dt;
    double output = p_term + new_integral + d_term;

    // Anti-windup: only keep the integral if the output isn't saturated,
    // or if the error is pulling the output back toward the valid range
    if (output > out_max_) {
        output = out_max_;
        if (error < 0.0) integral_ = new_integral;
    } else if (output < out_min_) {
        output = out_min_;
        if (error > 0.0) integral_ = new_integral;
    } else {
        integral_ = new_integral;
    }

    last_output_ = output;
    return output;
}



} // namespace motor_driver
