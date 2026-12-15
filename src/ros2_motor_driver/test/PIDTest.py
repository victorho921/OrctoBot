import serial
import time
from gpiozero import PWMOutputDevice, DigitalOutputDevice
from time import sleep

# Motor A Controls
PWM_A = PWMOutputDevice(12)  # Speed control (0.0 to 1.0)
AIN1 = DigitalOutputDevice(23) # Direction pin 1
AIN2 = DigitalOutputDevice(24) # Direction pin 2

PWM_B = PWMOutputDevice(1)  # Speed control (0.0 to 1.0)
AIN3 = DigitalOutputDevice(17) # Direction pin 1
AIN4 = DigitalOutputDevice(27) # Direction pin 2

STBY = DigitalOutputDevice(22)

PORT = "/dev/ttyACM0"
BAUD = 115200

def setup():
    # Take driver out of standby mode
    STBY.on()

def motor_forward(speed):
    # For forward: AIN1 is HIGH, AIN2 is LOW
    PWM_A.value = speed
    AIN1.on()
    AIN2.off()

    PWM_B.value = speed
    AIN3.on()
    AIN4.off()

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

    PWM_B.value = 0
    AIN3.off()
    AIN4.off()

try:
    print(f"Connecting to Arduino on {PORT}...")

    ser = serial.Serial(
        PORT,
        BAUD,
        timeout=1
    )

    # Arduino may reset when serial connection opens
    time.sleep(2)
    
    setup()

    print("Successfully connected to Arduino!")

    # Start encoder streaming
    ser.write(b'G')
    print("Sent command: G")
    print("Waiting for encoder data...")
    print("--------------------------------")

    while True:

        motor_forward(0.6)

        line = ser.readline().decode(
            "utf-8",
            errors="ignore"
        ).strip()

        if line:
            print(f"Arduino: {line}")

except serial.SerialException as e:
    print(f"Connection failed: {e}")

except KeyboardInterrupt:
    print("\nTest stopped by user.")
    motor_stop()
    STBY.off()

finally:
    try:
        if 'ser' in locals() and ser.is_open:
            ser.write(b'S')
            ser.close()
            print("Serial connection closed.")
    except Exception:
        pass