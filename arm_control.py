import config
import inputs
import kinematics
import math
import time


def safe_duty(servo, duty):
    """Write a PWM duty cycle only when it is within the configured limits."""
    if config.D_MIN <= duty <= config.D_MAX:
        servo.duty_u16(duty)
    else:
        print(f"Duty cycle {duty} is out of range.")


def safe_angle(servo, angle):
    """Convert a valid angle to PWM and write it to a servo."""
    if 0 <= angle <= 180:
        duty = inputs.translate(angle)
        safe_duty(servo, duty)
    else:
        print(f"Angle {angle:.2f} is outside the safe 0-180 degree range.")


def clamp_paper_position(x_cord, y_cord):
    """Keep manual knob movement within the configured paper rectangle."""
    half_width = config.PAPER_WIDTH / 2

    x_cord = max(config.PAPER_X_OFFSET - half_width,
                 min(config.PAPER_X_OFFSET + half_width, x_cord))
    y_cord = max(config.PAPER_Y_OFFSET,
                 min(config.PAPER_Y_OFFSET + config.PAPER_HEIGHT, y_cord))

    return x_cord, y_cord


def sleep_ms(milliseconds):
    """Use time.sleep_ms on MicroPython and time.sleep on CPython."""
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(milliseconds)
    else:
        time.sleep(milliseconds / 1000)


def move_to_xy(x_mm, y_mm):
    """Move both arm joints to one Cartesian (x, y) position."""
    theta1, theta2 = kinematics.inverse_kinematics(
        x_mm, y_mm, config.L1, config.L2
    )

    if theta1 is None or theta2 is None:
        raise ValueError(
            f"Point ({x_mm:.2f}, {y_mm:.2f}) mm is outside the arm's reach"
        )

    if not (0 <= theta1 <= 180 and 0 <= theta2 <= 180):
        raise ValueError(
            f"Point ({x_mm:.2f}, {y_mm:.2f}) mm requires unsafe angles"
        )

    safe_angle(config.shoulder_pwm, theta1)
    safe_angle(config.elbow_pwm, theta2)


def draw_circle(center_x=0, center_y=220, radius=25, points=120):
    """Draw a smooth circle as a series of closely spaced Cartesian points."""
    # The circle must stay inside the arm's workspace and paper area.
    maximum_radius = radius + math.hypot(center_x, center_y)
    if maximum_radius > config.L1 + config.L2:
        raise ValueError("Circle center/radius is outside the arm's maximum reach")

    # Move to the starting point with the pen raised.
    config.pen_pwm.duty_u16(config.PEN_UP)
    move_to_xy(center_x + radius, center_y)
    sleep_ms(500)

    # Lower the pen and follow the circle.
    config.pen_pwm.duty_u16(config.PEN_DOWN)
    sleep_ms(300)

    for i in range(points + 1):
        angle = 2 * math.pi * i / points
        x_mm = center_x + radius * math.cos(angle)
        y_mm = center_y + radius * math.sin(angle)
        move_to_xy(x_mm, y_mm)
        sleep_ms(20)

    # Raise the pen after completing the circle.
    config.pen_pwm.duty_u16(config.PEN_UP)


def ITS_ALIVE():
    """Read the potentiometers once and move the arm to that position."""
    print("The robot arm is alive and ready to move!")

    x_raw, y_raw = inputs.read_knobs()

    x_cord = ((x_raw / 65535) * config.PAPER_WIDTH
              - (config.PAPER_WIDTH / 2)
              + config.PAPER_X_OFFSET)
    y_cord = ((y_raw / 65535) * config.PAPER_HEIGHT
              + config.PAPER_Y_OFFSET)
    x_cord, y_cord = clamp_paper_position(x_cord, y_cord)

    try:
        move_to_xy(x_cord, y_cord)
    except ValueError as error:
        print(error)
        return

    print(f"Position: x={x_cord:.2f}, y={y_cord:.2f} mm")
    inputs.pen_control()


def main():
    """Draw one circle, then continue with potentiometer control."""
    print("Starting Arm Control...")

    print("Drawing a circle...")
    draw_circle(center_x=0, center_y=220, radius=25, points=120)

    while True:
        ITS_ALIVE()
        sleep_ms(50)
