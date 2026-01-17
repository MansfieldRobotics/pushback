# ---------------------------------------------------------------------------- #
#                                                                              #
#   Module:       main.py                                                      #
#   Author:       Vansh Mookim                                                 #
#   Created:      8/18/2025                                                    #
#   Description:  X-Drive with field-relative control + heading lock via PID   #
#                                                                              #
# ---------------------------------------------------------------------------- #

from vex import *
import math

# Initialize brain, controller, inertial sensor
brain = Brain()
controller = Controller()
inertial = Inertial(Ports.PORT8)
inertial.calibrate()
while inertial.is_calibrating():
    brain.screen.print("Calibrating Inertial...")
    wait(100, MSEC)
brain.screen.clear_screen()

# Motors
fl = Motor(Ports.PORT15, GearSetting.RATIO_6_1, True)
fr = Motor(Ports.PORT1, GearSetting.RATIO_6_1)
bl = Motor(Ports.PORT20, GearSetting.RATIO_6_1, True)
br = Motor(Ports.PORT10, GearSetting.RATIO_6_1)

# ---------------- NEW MECHANISM MOTORS ---------------- #
hopper = Motor(Ports.PORT9, GearSetting.RATIO_18_1, True)
height1 = Motor(Ports.PORT14, GearSetting.RATIO_18_1, True)
height2 = Motor(Ports.PORT13, GearSetting.RATIO_18_1, True)
height3 = Motor(Ports.PORT12, GearSetting.RATIO_18_1, True)

hopper.set_velocity(100, PERCENT)
hopper.set_max_torque(100, PERCENT)
height1.set_velocity(100, PERCENT)
height1.set_max_torque(100, PERCENT)
height2.set_velocity(100, PERCENT)
height2.set_max_torque(100, PERCENT)
height3.set_velocity(100, PERCENT)
height3.set_max_torque(100, PERCENT)

# ---------------- MECHANISM CONTROL FUNCTIONS ---------------- #

def intake():
    hopper.spin(FORWARD)      # CCW
    height1.spin(FORWARD)     # CCW
    height2.spin(REVERSE)     # CW
    height3.stop()

def low_score():
    hopper.spin(REVERSE)      # CW
    height1.spin(REVERSE)     # CW
    height2.spin(REVERSE)     # CW
    height3.stop()

def medium_score():
    hopper.spin(FORWARD)      # CW
    height1.spin(FORWARD)     # CW
    height2.spin(FORWARD)     # CW
    height3.spin(REVERSE)     # CCW

def high_score():
    hopper.spin(FORWARD)      # CW
    height2.set_velocity(100, PERCENT)
    height1.spin(FORWARD)     # CCW
    height2.spin(FORWARD)     # CCW
    height3.spin(FORWARD)     # CCW

# PID class
class PID:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.prev_error = 0
        self.integral = 0

    def compute(self, target, current):
        error = target - current
        if error > 180:
            error -= 360
        elif error < -180:
            error += 360
        self.integral += error
        derivative = error - self.prev_error
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative

# Heading PID controller
heading_pid = PID(1.625, 0.05, 0.25)

# Toggles and state tracking
field_relative = False
prev_toggle = False
last_rotating = False
r_deadband = 0.15

# Initial heading for PID lock
target_heading = inertial.heading()

# Main loop
while True:
    # Toggle field-relative mode
    if controller.buttonA.pressing() and not prev_toggle:
        field_relative = not field_relative
        brain.screen.clear_screen()
        brain.screen.print("Field Relative: " + ("ON" if field_relative else "OFF"))
    prev_toggle = controller.buttonA.pressing()

    # Read joystick axes
    y = controller.axis3.position() / 100
    x = controller.axis4.position() / 100
    r_input = controller.axis1.position() / 100

    # Apply joystick deadband to rotation input
    if abs(r_input) < r_deadband:
        r_input = 0
    is_rotating = abs(r_input) > 0

    # Check if robot is moving (so we only correct heading while driving)
    is_moving = abs(x) > 0.05 or abs(y) > 0.05

    # Field-relative transformation
    if field_relative:
        heading_deg = inertial.heading()
        heading_rad = math.radians(heading_deg)
        temp_x = x * math.cos(heading_rad) - y * math.sin(heading_rad)
        temp_y = x * math.sin(heading_rad) + y * math.cos(heading_rad)
        x = temp_x
        y = temp_y

    # Heading correction
    current_heading = inertial.heading()

    # When user releases rotation stick, update target heading
    if last_rotating and not is_rotating:
        target_heading = current_heading
        heading_pid.prev_error = 0
        heading_pid.integral = 0

    # Determine rotation value
    if not is_rotating and is_moving:
        r_correction = heading_pid.compute(target_heading, current_heading)

        # Clamp and deadzone PID output
        max_pid_output = 30  # degrees/sec
        r_correction = max(-max_pid_output, min(max_pid_output, r_correction))
        if abs(r_correction) < 2:
            r_correction = 0

        r = r_correction / 100  # scale to motor input
    else:
        r = r_input

    # Update rotation state
    last_rotating = is_rotating

    # Motor mixing for X-Drive
    fl_speed = y + x + r
    fr_speed = y - x - r
    bl_speed = y - x + r
    br_speed = y + x - r

    # Normalize speeds
    max_speed = max(abs(fl_speed), abs(fr_speed), abs(bl_speed), abs(br_speed))
    if max_speed > 1:
        fl_speed /= max_speed
        fr_speed /= max_speed
        bl_speed /= max_speed
        br_speed /= max_speed

    # Set and spin motors
    fl.set_velocity(fl_speed * 100, PERCENT)
    fr.set_velocity(fr_speed * 100, PERCENT)
    bl.set_velocity(bl_speed * 100, PERCENT)
    br.set_velocity(br_speed * 100, PERCENT)

    fl.spin(FORWARD)
    fr.spin(FORWARD)
    bl.spin(FORWARD)
    br.spin(FORWARD)

    # ---------------- MECHANISM BUTTON BINDINGS ---------------- #
    if controller.buttonR1.pressing():
        intake()
    elif controller.buttonR2.pressing():
        low_score()
    elif controller.buttonL1.pressing():
        medium_score()
    elif controller.buttonL2.pressing():
        high_score()
    else:
        hopper.stop()
        height1.stop()
        height2.stop()
        height3.stop()

    wait(20, MSEC)
