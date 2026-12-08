from machine import PWM, Pin, ADC
import math
import time

# Arm length (mm)
L1 = 155
L2 = 155

# Potentiometer inputs
x_axis = ADC(Pin(26))  # X potentiometer on GPIO 26
y_axis = ADC(Pin(27))  # Y potentiometer on GPIO 27

# PWM for shoulder and elbow servos
shoulder_pwm = PWM(Pin(0))  # Shoulder servo on GPIO 0
elbow_pwm = PWM(Pin(1))     # Elbow servo on GPIO 1

shoulder_pwm.freq(50)
elbow_pwm.freq(50)

# Duty cycle limits and pen positions
D_MIN = 500
D_MAX = 7500
PEN_UP = 2300
PEN_DOWN = 3000

# Paper dimensions and offset (kept comfortably inside ~310 mm arm reach)
PAPER_WIDTH = 215.9   # mm, US Letter
PAPER_HEIGHT = 279.4  # mm
PAPER_X_OFFSET = 0  # shifts center X closer to arm base -20
PAPER_Y_OFFSET = 0   # keeps circle within L1 + L2 reach  45

pen_switch = Pin(12, Pin.IN, Pin.PULL_DOWN)
pen_pwm = PWM(Pin(2))
pen_pwm.freq(50)
pen_write = False
last_pen_button_state = 0

Maximum_coordinates_x, Maximum_coordinates_y = 100, 200 # 200,200, 10
Minimum_coordinates_x, Minimum_coordinates_y = -220, 20 # 200, 20