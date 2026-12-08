from machine import PWM, ADC, Pin
import config, arm_control

pen_switch = Pin(12, Pin.IN, Pin.PULL_DOWN)
pen_write = False          # False = up, True = down
last_pen_button_state = 0

def read_knobs():
    """Read raw ADC values from X and Y potentiometers (0-65535)."""
    x_value = config.x_axis.read_u16()
    y_value = config.y_axis.read_u16()
    return x_value, y_value

def translate(angle: float) -> int:
    """Convert a servo angle (0-180 deg) into a clamped 16-bit PWM duty cycle."""
    pulse_width = 500 + (2500 - 500) * angle / 180
    duty_cycle = pulse_width / 20000
    duty_u16_value = int(duty_cycle * 65535)
    return max(config.D_MIN, min(config.D_MAX, duty_u16_value))

def pen_control():
    """Toggle pen up/down when the switch transitions from 0 to 1."""
    global pen_write, last_pen_button_state
    current_pen_button_state = pen_switch.value()
    if current_pen_button_state == 1 and last_pen_button_state == 0:
        pen_write = not pen_write
        print(f"Pen state changed: {'Ready!' if pen_write else 'Waiting!'}")
        pen_state = config.PEN_DOWN if pen_write else config.PEN_UP
        arm_control.safe_duty(config.pen_pwm, pen_state)
    last_pen_button_state = current_pen_button_state    