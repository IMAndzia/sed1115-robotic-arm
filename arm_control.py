import time
import config
import inputs
import kinematics

# Physical arm link lengths from config.py
L1 = config.L1
L2 = config.L2

# Wider workspace box in mm (keep inside your arm's max reach: L1 + L2)
X_MIN, X_MAX = -90.0, 90.0 #40,40 # -90, 90
Y_MIN, Y_MAX = 60.0, 250.0 #20,120 # 60, 250

# Adjust these if printing raw_x, raw_y shows knobs only span part of 0..65535
RAW_X_MIN, RAW_X_MAX = 0, 65535
RAW_Y_MIN, RAW_Y_MAX = 0, 65535

# Smaller deadband so gentle knob turns register smoothly without jitter
DEADBAND = 250


def map_range(val, in_min, in_max, out_min, out_max):
    # Avoid division by zero if input span is zero
    if in_max == in_min:
        return out_min
    # Clamp input to expected range, then scale linearly to output range
    clamped = max(min(val, in_max), in_min)
    return out_min + (clamped - in_min) * (out_max - out_min) / (in_max - in_min)


def clamp_angle(angle):
    # Keep target servo angles inside standard 0..180 degree limits
    return max(0.0, min(180.0, float(angle)))


def safe_duty(servo, duty):
    # Send PWM pulse only when inside safe hardware duty limits
    if config.D_MIN <= duty <= config.D_MAX:
        servo.duty_u16(int(duty))
    else:
        print(f"Duty cycle {duty} is out of range ({config.D_MIN}..{config.D_MAX}).")


def safe_angle(servo, angle, name="servo"):
    # Clamp angle, warn if out of bounds, convert to duty cycle, and apply safely
    clamped = clamp_angle(angle)
    if clamped != angle:
        print("Warning: " + name + " angle " + str(angle) + " clamped to " + str(clamped))
    duty = inputs.translate(clamped)
    safe_duty(servo, duty)


def main(shoulder_servo, elbow_servo, pen_servo):
    # Track last accepted knob readings for deadband filtering
    last_x = None
    last_y = None
    # Start near center-front of the workspace
    cur_x = 0.0
    cur_y = (Y_MIN + Y_MAX) / 2.0 + config.PAPER_Y_OFFSET
    target_x = 0.0
    target_y = cur_y
    pen_down = False
    last_btn = 1

    while True:
        # Toggle pen up/down only when button state changes
        pen_down = inputs.pen_control()
        safe_duty(pen_servo, config.PEN_DOWN if pen_down else config.PEN_UP)

        # Read knobs manually (no automatic circle motion)
        raw_x, raw_y = inputs.read_knobs()

        # Update X coordinate when knob moves past deadband
        if last_x is None or abs(raw_x - last_x) > DEADBAND:
            last_x = raw_x
            cur_x = map_range(raw_x, RAW_X_MIN, RAW_X_MAX, X_MIN, X_MAX) + config.PAPER_X_OFFSET

        # Update Y coordinate when knob moves past deadband
        if last_y is None or abs(raw_y - last_y) > DEADBAND:
            last_y = raw_y
            cur_y = map_range(raw_y, RAW_Y_MIN, RAW_Y_MAX, Y_MIN, Y_MAX) + config.PAPER_Y_OFFSET

        # Compute inverse kinematics and drive shoulder and elbow servos independently
        theta1, theta2 = kinematics.inverse_kinematics(cur_x, cur_y, L1, L2)
        shoulder_angle = theta1 + 90.0 if theta1 is not None else None
        elbow_angle = theta2 if theta2 is not None else None
        if theta1 is not None and theta2 is not None:
            shoulder_angle = theta1 + 90.0
            elbow_angle = theta2
            safe_angle(shoulder_servo, shoulder_angle, "shoulder")
            safe_angle(elbow_servo, elbow_angle, "elbow")

        time.sleep(0.05)