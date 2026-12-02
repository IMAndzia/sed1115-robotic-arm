import config, inputs, kinematics, time
import math
from machine import PWM, ADC, Pin

def safe_duty(servo, duty):
    if config.D_MIN <= duty <= config.D_MAX:
        servo.duty_u16(duty)
    else:
        print(f"Duty cycle {duty} is out of range.")

def safe_angle(servo, angle, name="servo"):
    if angle < 0 or angle > 180:
        print(f"Warning: {name} angle {angle:.1f} clamped to [0, 180]")
    clamped = max(0.0, min(180.0, angle))
    duty = inputs.translate(clamped)
    safe_duty(servo, duty)

L1 = config.L1
L2 = config.L2

# Circle Parameters
CENTER_X = config.PAPER_WIDTH / 2 + config.PAPER_X_OFFSET
CENTER_Y = config.PAPER_HEIGHT / 2 + config.PAPER_Y_OFFSET
RADIUS = 25     # mm (start small and increase once verified on hardware)
SPEED = 0.05    # radians per step

phi = 0.0

def ITS_ALIVE():
    global phi

    x_cord = CENTER_X + RADIUS * math.cos(phi)
    y_cord = CENTER_Y + RADIUS * math.sin(phi)

    theta1, theta2 = kinematics.inverse_kinematics(x_cord, y_cord, L1, L2)

    if theta1 is None or theta2 is None:
        print(f"Out of reach at x={x_cord:.2f}, y={y_cord:.2f}")
    else:
        shoulder_angle = theta1 + 90
        elbow_angle = theta2
        print(f"x={x_cord:.2f}, y={y_cord:.2f} -> s={shoulder_angle:.1f}, e={elbow_angle:.1f}")
        safe_angle(config.shoulder_pwm, shoulder_angle, "shoulder")
        safe_angle(config.elbow_pwm, elbow_angle, "elbow")

    phi += SPEED
    if phi >= 2 * math.pi:
        phi = 0.0

def main():
    """Main entry point to run the robotic arm control."""
    print("Starting Arm Control...")
    inputs.pen_control()
    while True:
        inputs.pen_control()
        ITS_ALIVE()
        time.sleep(0.05)
