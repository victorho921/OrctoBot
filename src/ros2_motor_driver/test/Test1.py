# from gpiozero import PWMOutputDevice, DigitalOutputDevice
# from time import sleep

# # --- Pin Setup (BCM Numbering) ---
# # Motor A Controls
# # Right motor
# PWM_A = PWMOutputDevice(12)  # Speed control (0.0 to 1.0)
# AIN1 = DigitalOutputDevice(23) # Direction pin 1
# AIN2 = DigitalOutputDevice(24) # Direction pin 2

# # Left motor
# # PWM_A = PWMOutputDevice(1)  # Speed control (0.0 to 1.0)
# # AIN1 = DigitalOutputDevice(17) # Direction pin 1
# # AIN2 = DigitalOutputDevice(27) # Direction pin 2
# # # Standby Pin
# STBY = DigitalOutputDevice(22)

# def setup():
#     # Take driver out of standby mode
#     STBY.on()

# def motor_forward(speed):
#     # For forward: AIN1 is HIGH, AIN2 is LOW
#     PWM_A.value = speed
#     AIN1.on()
#     AIN2.off()

# def motor_backward(speed):
#     # For backward: AIN1 is LOW, AIN2 is HIGH
#     AIN1.off()
#     AIN2.on()
#     PWM_A.value = speed

# def motor_stop():
#     # To stop: Turn off speed or set both direction pins the same
#     PWM_A.value = 0
#     AIN1.off()
#     AIN2.off()

# # --- Main Test Loop ---
# try:
#     setup()
#     print("Testing TB6612FNG Motor Driver...")
    
#     while True:
#         # print("Moving Forward at 60% speed")
#         motor_forward(0.3)
#         # sleep(3)
        
#         # print("Stopping")
#         # motor_stop()
#         # sleep(1)

#         # motor_forward(0.1)
#         # sleep(3)
        
#         # print("Moving Backward at 100% speed")
#         # motor_backward(0.1)
#         # sleep(3)
        
#         # print("Stopping")
#         # motor_stop()
#         # sleep(2)

# except KeyboardInterrupt:
#     print("\nStopping script and cleaning up pins.")
#     motor_stop()
#     STBY.off()




import serial
import time
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# =====================================================
# Hardware configuration
# =====================================================

PORT = "/dev/ttyACM0"
BAUD = 115200

# Motor A (Left)
PWM_A = PWMOutputDevice(12)
AIN1 = DigitalOutputDevice(23)
AIN2 = DigitalOutputDevice(24)

# Motor B (Right)
PWM_B = PWMOutputDevice(1)
AIN3 = DigitalOutputDevice(17)
AIN4 = DigitalOutputDevice(27)

STBY = DigitalOutputDevice(22)

# =====================================================
# Control configuration
# =====================================================

# Forward target RPM:
# Left negative, right positive
TARGET_LEFT_RPM = 60.0
TARGET_RIGHT_RPM = 60.0

# Initial P-only gains
KP_LEFT = 0.002
KP_RIGHT = 0.002

KI_LEFT = 0.01
KI_RIGHT = 0.01

KD_LEFT = 0.0
KD_RIGHT = 0.0

PWM_MIN = 0.1
PWM_MAX = 0.45

LEFT_ENCODER_SIGN = -1
RIGHT_ENCODER_SIGN = 1

# Minimum effective motor PWM.
# Adjust after measuring your motors' deadband.
MIN_PWM_LEFT = 0.05
MIN_PWM_RIGHT = 0.05

FEEDBACK_TIMEOUT = 0.30

# =====================================================
# PID controller
# =====================================================

class PID:
    def __init__(self, kp, ki, kd, output_min, output_max):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.output_min = output_min
        self.output_max = output_max

        self.integral = 0.0
        self.previous_measurement = None
        self.last_output = 0.0

    def compute(self, setpoint, measured, dt):

        if dt <= 0:
            return self.last_output

        error = setpoint - measured
        # print(f"PID compute: setpoint={setpoint}, measured={measured}, error={error}, dt={dt}")

        # Derivative on measurement
        derivative = 0.0

        if self.previous_measurement is not None:
            derivative = (
                -(measured - self.previous_measurement) / dt
            )

        self.previous_measurement = measured

        p_term = self.kp * error
        d_term = self.kd * derivative

        new_integral = self.integral + error * dt

        output = (
            p_term
            + self.ki * new_integral
            + d_term
        )

        # Conditional integration anti-windup
        if output > self.output_max:
            output = self.output_max
            if error < 0:
                self.integral = new_integral

        elif output < self.output_min:
            output = self.output_min
            if error > 0:
                self.integral = new_integral

        else:
            self.integral = new_integral

        self.last_output = output

        return output

    def reset(self):
        self.integral = 0.0
        self.previous_measurement = None
        self.last_output = 0.0


# =====================================================
# Create PID controllers
# =====================================================

pid_left = PID(
    KP_LEFT, KI_LEFT, KD_LEFT,
    PWM_MIN, PWM_MAX
)

pid_right = PID(
    KP_RIGHT, KI_RIGHT, KD_RIGHT,
    PWM_MIN, PWM_MAX
)

# =====================================================
# Motor control
# =====================================================

def setup():
    STBY.on()


def set_right_motor(pwm):
    pwm = max(0.0, min(pwm, PWM_MAX))
    # print(f"Setting right motor PWM: {pwm:.3f}")

    if pwm > 0:
        PWM_A.value = pwm
        AIN1.on()
        AIN2.off()
    else:
        PWM_A.value = 0
        AIN1.off()
        AIN2.off()


def set_left_motor(pwm):
    pwm = max(0.0, min(pwm, PWM_MAX))
    # print(f"Setting left motor PWM: {pwm:.3f}")

    if pwm > 0:
        PWM_B.value = pwm
        AIN3.on()
        AIN4.off()
    else:
        PWM_B.value = 0
        AIN3.off()
        AIN4.off()


def motor_stop():
    PWM_A.value = 0
    PWM_B.value = 0

    AIN1.off()
    AIN2.off()
    AIN3.off()
    AIN4.off()


def apply_minimum_pwm(output, minimum):
    if output <= 0:
        return 0.0

    return max(output, minimum)


# =====================================================
# Main program
# =====================================================

ser = None

try:
    print("Connecting to Arduino...")

    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    time.sleep(2)

    ser.reset_input_buffer()

    setup()

    ser.write(b'G')

    print("PID controller started.")
    print("Press Ctrl+C to stop.")

    last_update = time.monotonic()
    last_feedback = time.monotonic()

    measured_left = 0.0
    measured_right = 0.0

    while True:

        line = ser.readline().decode(
            "utf-8", errors="ignore"
        ).strip()

        if not line:
            if time.monotonic() - last_feedback > FEEDBACK_TIMEOUT:
                motor_stop()
                pid_left.reset()
                pid_right.reset()
                raise TimeoutError("Encoder feedback lost")

            continue

        try:
            values = line.split(",")

            if len(values) != 2:
                continue

            measured_left = LEFT_ENCODER_SIGN * float(values[0])
            measured_right = RIGHT_ENCODER_SIGN * float(values[1])

        except ValueError:
            # Ignore Arduino initialization messages
            continue

        now = time.monotonic()
        dt = now - last_update
        last_update = now
        last_feedback = now

        # Calculate PID outputs
        output_left = pid_left.compute(
            TARGET_LEFT_RPM,
            measured_left,
            dt
        )

        output_right = pid_right.compute(
            TARGET_RIGHT_RPM,
            measured_right,
            dt
        )

        # Apply minimum PWM compensation
        output_left = apply_minimum_pwm(
            output_left, MIN_PWM_LEFT
        )

        output_right = apply_minimum_pwm(
            output_right, MIN_PWM_RIGHT
        )

        # Apply motor outputs
        set_left_motor(output_left)
        set_right_motor(output_right)

        print(
            f"Target: ({TARGET_LEFT_RPM:.1f}, "
            f"{TARGET_RIGHT_RPM:.1f}) | "
            f"Measured: ({measured_left:.1f}, "
            f"{measured_right:.1f}) | "
            f"PWM: ({output_left:.3f}, "
            f"{output_right:.3f})"
        )

except KeyboardInterrupt:
    print("\nStopping motors...")

except Exception as e:
    print(f"Error: {e}")

finally:
    motor_stop()
    STBY.off()

    if ser is not None and ser.is_open:
        try:
            ser.write(b'S')
            ser.close()
        except Exception:
            pass

    print("Program stopped.")