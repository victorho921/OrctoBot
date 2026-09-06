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

    // encoder_a = encoder_a_pin_;
    // encoder_b = encoder_b_pin_;

    // Initialize pigpio library system-wide
    // If used in ros2 control, this should be done in the main node before any hardware interface is initialized
    // if (gpioInitialise() < 0) {
    //     return false; 
    // }

    // Set up motor output pins
    gpioSetMode(pwm_pin_, PI_OUTPUT);
    gpioSetMode(for_dir_pin_, PI_OUTPUT);
    gpioSetMode(bck_dir_pin_, PI_OUTPUT);
    gpioSetPWMfrequency(pwm_pin_, 20000); // 20kHz ultrasonics
    // gpioSetMode(stby_pin_, PI_OUTPUT);
    // gpioWrite(stby_pin_, PI_HIGH); // Take motor out of standby

    // Set up encoder input pins with pull-ups
    // gpioSetMode(encoder_a_pin_, PI_INPUT);
    // gpioSetMode(encoder_b_pin_, PI_INPUT);
    // gpioSetPullUpDown(encoder_a_pin_, PI_PUD_UP);
    // gpioSetPullUpDown(encoder_b_pin_, PI_PUD_UP);

    // Register our static wrapper to listen to Phase A changes
    // gpioSetISRFunc(encoder_a_pin_, EITHER_EDGE, 0, MotorHardware::encoderIsrWrapper);
    // gpioSetISRFunc(encoder_a_pin_, EITHER_EDGE, 0, nullptr);
    // gpioSetISRFunc(encoder_b_pin_, EITHER_EDGE, 0, MotorHardware::encoderIsrWrapper);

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
        // gpioSetMode(stby_pin_, PI_INPUT);
            
        // Remove interrupts safely
        // gpioSetISRFunc(encoder_a_pin_, EITHER_EDGE, 0, nullptr);
        // gpioSetISRFunc(encoder_b_pin_, EITHER_EDGE, 0, nullptr);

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
    } else 
    {
        gpioWrite(bck_dir_pin_, PI_HIGH);
        gpioWrite(for_dir_pin_, PI_LOW);
        speed_pct = std::abs(speed_pct);
    }

    // Map 0.0 -> 1.0 to 0 -> 255 PWM value range
    int pwm_value = static_cast<int>(speed_pct * 255.0);
    gpioPWM(pwm_pin_, pwm_value);
}

} // namespace motor_driver