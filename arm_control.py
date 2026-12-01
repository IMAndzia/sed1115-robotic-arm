import config, inputs, kinematics, time
import math # Added for trigonometric functions (sin, cos)
from machine import PWM, ADC, Pin

def safe_duty(servo, duty):
    # Make sure the angle is within the range of 0 to 180 degrees
    if config.D_MIN <= duty <= config.D_MAX:
        servo.duty_u16(duty)
    else:
        print(f"Duty cycle {duty} is out of range.")
        return

# Make sure angle set safe
def safe_angle(servo, angle):
    if 0 <= angle <= 180:
        duty = inputs.translate(angle)
        safe_duty(servo, duty)

L1 = 155
L2 = 155

# Circle Parameters
CENTER_X = config.PAPER_WIDTH / 2 + config.PAPER_X_OFFSET
CENTER_Y = config.PAPER_HEIGHT / 2 + config.PAPER_Y_OFFSET
RADIUS = 40  # Adjust the radius of the circle (in mm or your grid scale)
SPEED = 0.05 # Speed of drawing (angular step in radians)

# We track the angle globally or pass it through
phi = 0.0

def ITS_ALIVE():
    global phi
    
    # Calculate circle coordinates based on phi (trig math)
    x_cord = CENTER_X + RADIUS * math.cos(phi)
    y_cord = CENTER_Y + RADIUS * math.sin(phi)
    
    # #Ugly math (Inverse Kinematics)
    theta1, theta2 = kinematics.inverse_kinematics(x_cord, y_cord, -1000, 1600, L1=L1, L2=L2)
    
    print(f"Drawing: x={x_cord:.2f}, y={y_cord:.2f}, theta1={theta1:.2f}, theta2={theta2:.2f}")
    
    safe_angle(config.shoulder_pwm, theta1 + 90)
    safe_angle(config.elbow_pwm, theta2)
    
    # Increment angle to continue around the circle (reset at 2*pi)
    phi += SPEED
    if phi >= 2 * math.pi:
        phi = 0.0

#PEN!
inputs.pen_control()  # Set the initial pen state

def main():
    """Main entry point to run the robotic arm control."""
    print("Starting Arm Control...")
    while True:
        ITS_ALIVE()
        time.sleep(0.05) # Reduced delay for a smoother motion
