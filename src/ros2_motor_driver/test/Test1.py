from gpiozero import PWMOutputDevice, DigitalOutputDevice
from time import sleep

# --- Pin Setup (BCM Numbering) ---
# Motor A Controls
PWM_A = PWMOutputDevice(12)  # Speed control (0.0 to 1.0)
AIN1 = DigitalOutputDevice(23) # Direction pin 1
AIN2 = DigitalOutputDevice(24) # Direction pin 2

# PWM_A = PWMOutputDevice(1)  # Speed control (0.0 to 1.0)
# AIN1 = DigitalOutputDevice(17) # Direction pin 1
# AIN2 = DigitalOutputDevice(27) # Direction pin 2
# # Standby Pin
STBY = DigitalOutputDevice(22)

def setup():
    # Take driver out of standby mode
    STBY.on()

def motor_forward(speed):
    # For forward: AIN1 is HIGH, AIN2 is LOW
    PWM_A.value = speed
    AIN1.on()
    AIN2.off()

def motor_backward(speed):
    # For backward: AIN1 is LOW, AIN2 is HIGH
    AIN1.off()
    AIN2.on()
    PWM_A.value = speed

def motor_stop():
    # To stop: Turn off speed or set both direction pins the same
    PWM_A.value = 0
    AIN1.off()
    AIN2.off()

# --- Main Test Loop ---
try:
    setup()
    print("Testing TB6612FNG Motor Driver...")
    
    while True:
        # print("Moving Forward at 60% speed")
        motor_forward(0.03)
        # sleep(3)
        
        # print("Stopping")
        # motor_stop()
        # sleep(1)

        # motor_forward(0.1)
        # sleep(3)
        
        # print("Moving Backward at 100% speed")
        # motor_backward(0.1)
        # sleep(3)
        
        # print("Stopping")
        # motor_stop()
        # sleep(2)

except KeyboardInterrupt:
    print("\nStopping script and cleaning up pins.")
    motor_stop()
    STBY.off()