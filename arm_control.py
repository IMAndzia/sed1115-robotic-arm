import config, inputs, kinematics, time
import math
from machine import PWM, AC, Pin

# These are the lengths of the two arm segments in mm, taken from config.py file. 
L1 = config.L1
L2 = config.L2

# Tune these to match your paper workspace in mm
X_MIN, X_MAX = -120.0, 120.0
Y_MIN, Y_MAX = 40.0, 220.0
DEADBAND = 400  # ADC counts (0..65535) to ignore knob jitter

#DEADBAND: Small ADC flunctuations on one potentiometer will not trigger spurious updates on the axis while we adjust the other therefore the movement of the arm should be smoother. 
# The deadband value is set to 400 ADC counts, which is a small fraction of the full range (0..65535). This means that if the change in the potentiometer reading is less than 400 counts, it will be ignored, preventing jittery movements of the arm.

def map_range(val, in_min, in_max, out_min, out_max): 
  # Guard against division by zero if the input range has zero span.
    if in_max == in_min:
        return out_min
    #Clamp input value so out-of-range readings stay inside [in_minm in_max]
    clamped = max(min(val, in_max), in_min)
    #Linearly scale the clamoed input from [in_min, inmax] to [out_min, out_max] and return the result.
    return out_min + (clamped - in_min) * (out_max - out_min) / (in_max - in_min)


def clamp_angle(angle):
    # Convert to float and restrict servo angle to the valid [0.0, 180.0] degree range.
    return max(0.0, min(180.0, float(angle)))


def safe_duty(servo, duty):
    #Only apply the PWM duty cycle if it falls within safe hardware limits.
    if config.D_MIN <= duty <= config.D_MAX:
        servo.duty_u16(int(duty))
    else:
        # Log out-of-bounds values instead of sending potentially damaging pulses.
        print("Duty cycle " + str(duty) + " is out of range (" + str(config.D_MIN) + ".." + str(config.D_MAX) + ").")

def safe_angle(servo, angle, name="servo"):
    # Restrict target angle to safe [0, 180] degree bounds before computing PWM.
    clamped = clamp_angle(angle)
    # Notify on serial output when an angle exceeds physical limits.
    if clamped != angle:
        print("Warning: " + name + " angle " + str(angle) + " clamped to " + str(clamped))
    # Convert clamped angles into a PWM duty cycle and apply it safley.
    duty = inputs.translate(clamped)
    safe_duty(servo, duty)


def main(shoulder_servo, elbow_servo, pen_servo):
    # Track previous raw ADC readings to filter out monor knob jitter.
    last_x = None
    last_y = None
    # Initialize starting target coordinates in mm within arm reach.
    cur_x = 0.0
    cur_y = 120.0

    while True:
        # 1. Manual pen toggle (only flips when button transitions to pressed)
        pen_down = inputs.pen_control()
        safe_duty(pen_servo, config.PEN_DOWN if pen_down else config.PEN_UP)

        # 2. Manual knob read (no automatic circle / ITS_ALIVE motion)
        raw_x, raw_y = inputs.read_knobs()

        if last_x is None or abs(raw_x - last_x) > DEADBAND:
            last_x = raw_x
            cur_x = map_range(raw_x, 0, 65535, X_MIN, X_MAX) + config.PAPER_X_OFFSET

        if last_y is None or abs(raw_y - last_y) > DEADBAND:
            last_y = raw_y
            cur_y = map_range(raw_y, 0, 65535, Y_MIN, Y_MAX) + config.PAPER_Y_OFFSET

        # 3. Solve joint angles and move the shoulder and elbow separately
        theta1, theta2 = kinematics.inverse_kinematics(cur_x, cur_y, L1, L2)
        if theta1 is not None and theta2 is not None:
            shoulder_angle = theta1 + 90.0 # calculates the shoulder angle and passes it to safe_angle(shoulder_servo, shoulder_angle, "shoulder")
            elbow_angle = theta2 # sets a seperate angle for the elbow and passes it to safe_angle(elbow_servo, elbow_angle, "elbow").
            safe_angle(shoulder_servo, shoulder_angle, "shoulder")# # translates that angle duty cycle and writes it only to shoulder_servo.
            safe_angle(elbow_servo, elbow_angle, "elbow")

        time.sleep(0.05)
