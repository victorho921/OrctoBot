#include "ros2_motor_driver/motordriver.hpp"
#include <iostream>
#include <thread>
#include <chrono>

int main() {
    motor_driver::MotorHardware motor1(12, 23, 24 );
    motor_driver::MotorHardware motor2(1, 17, 27);

    if (!motor1.init()) {
        std::cerr << "Failed to initialize pigpio hardware!" << std::endl;
        return -1;
    }

    if (!motor2.init()) {
        std::cerr << "Failed to initialize pigpio hardware!" << std::endl;
        return -1;
    }

    std::cout << "Testing Forward Motion at 20% speed with live RPM monitoring..." << std::endl;
    motor1.setSpeed(0.2);
    motor2.setSpeed(0.2);
    // 0.6 is the maximum speed for accuarte encoder reading 
    // required further test when loaded 

    for (int i = 0; i < 25; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        
        // double current_rpm = motor.calculateRPM();
        // int32_t current_ticks = motor.getEncoderTicks();
        
        // std::cout << "Time: " << (i * 0.2) << "s | Ticks: " << current_ticks 
                //   << " | Live Velocity: " << current_rpm << " RPM" << std::endl;
    }

    motor1.setSpeed(0.0); // Stop motor safely
    motor2.setSpeed(0.0);
    motor1.shutdown();
    motor2.shutdown();
    std::cout << "Test Complete." << std::endl;
    return 0;
}