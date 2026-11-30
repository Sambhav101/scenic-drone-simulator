"""Flight core shared by the drone controllers (delivery autopilot, follow controller).

Webots' stock mavic2pro_patrol.py stabilisation and motor mixing, plus the
position hold added for this project. Moved here unchanged from
delivery_autopilot.py, so both controllers fly with the same laws.
A controller decides WHERE to go (a target x, y and altitude); this module
makes the drone go there.
"""

import math


def default_control_config():
    """Every gain and limit of the stabilisation and the position hold."""
    return {
        # --- stock constants, copied unchanged from mavic2pro_patrol.py ---
        "k_vertical_thrust": 68.5,   # propeller speed at which the drone just lifts
        "k_vertical_offset": 0.6,    # the stock altitude law aims 0.6 m high to settle on target
        "k_vertical_p": 3.0,         # altitude gain (applied to the cubed, clamped error)
        "k_roll_p": 50.0,            # roll stabilisation gain
        "k_pitch_p": 30.0,           # pitch stabilisation gain

        # --- position hold (new; the stock controller has none) ---
        # Command = k_position_p * (distance to target) - k_position_d * (speed),
        # along the drone's forward axis and its left axis separately, clamped.
        # DESIGN CHOICE: gains picked from a simple model (tilt command of 1
        # gives about 1/3 m/s^2) and then checked in the empty-world test.
        "k_position_p": 1.5,
        "k_position_d": 2.2,
        # DESIGN CHOICE: largest tilt command 8 (about 13 degrees of lean measured, top
        # speed 3.3 m/s measured). The stock patrol uses 1 (very slow). Above about
        # 10 the stock altitude law should no longer be able to hold the height
        # (estimate from a simple model, not tested).
        "max_tilt_command": 8.0,
        # DESIGN CHOICE: the tilt command may change by at most 2 per second.
        # A sudden jump from 0 to the maximum flipped the drone over in the
        # first test (the stock stabilisation is tuned for small commands).
        "tilt_change_per_s": 2.0,
        # KNOWN FLAW in the delivery batches (value 1 = flaw present): the stock roll
        # gain (50) is larger than the stock pitch gain (30), so the same push
        # leans the drone less sideways than forwards and straight legs are flown
        # as curves. 50/30 makes the two axes equal (tested in the empty world,
        # see drone/AUTOPILOT.md).
        "roll_push_scale": 1.0,
        # DESIGN CHOICE: the drone keeps the heading it started with. Position
        # hold then needs no turning.
        "k_yaw_p": 0.5,
        "max_yaw_command": 0.4,      # stock MAX_YAW_DISTURBANCE
    }


def clamp(value, low, high):
    return min(max(value, low), high)


def wrap_angle(angle):
    """Bring an angle into -pi..pi."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def setup_devices(robot, time_step):
    """Switch on the sensors and put the four propeller motors in speed mode (as the stock controller does)."""
    devices = {
        "imu": robot.getDevice("inertial unit"),
        "gps": robot.getDevice("gps"),
        "gyro": robot.getDevice("gyro"),
    }
    for sensor in devices.values():
        sensor.enable(time_step)
    motor_names = ["front left propeller", "front right propeller",
                   "rear left propeller", "rear right propeller"]
    devices["motors"] = []
    for name in motor_names:
        motor = robot.getDevice(name)
        motor.setPosition(float("inf"))
        motor.setVelocity(1)
        devices["motors"].append(motor)
    return devices


def position_hold_commands(position, velocity, yaw, target_x, target_y, config):
    """Tilt commands that push the drone toward (target_x, target_y).

    Returns (pitch_command, roll_command) in the stock controller's sign
    convention: negative pitch command = fly forward, positive roll command
    = fly to the left.
    """
    error_x = target_x - position[0]
    error_y = target_y - position[1]
    # Turn world-frame error and velocity into the drone's own frame:
    # "forward" is where its nose points (yaw), "left" is 90 degrees to the left of that.
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    error_forward = cos_yaw * error_x + sin_yaw * error_y
    error_left = -sin_yaw * error_x + cos_yaw * error_y
    speed_forward = cos_yaw * velocity[0] + sin_yaw * velocity[1]
    speed_left = -sin_yaw * velocity[0] + cos_yaw * velocity[1]

    push_forward = config["k_position_p"] * error_forward - config["k_position_d"] * speed_forward
    push_left = config["k_position_p"] * error_left - config["k_position_d"] * speed_left
    # Limit the size of the combined push (not each axis on its own), so a
    # diagonal flight does not lean harder than a straight one.
    size = math.hypot(push_forward, push_left)
    limit = config["max_tilt_command"]
    if size > limit:
        push_forward = push_forward * limit / size
        push_left = push_left * limit / size
    return -push_forward, push_left * config["roll_push_scale"]


def limit_change(previous, wanted, max_change):
    """Move from the previous command toward the wanted one, by at most max_change."""
    return previous + clamp(wanted - previous, -max_change, max_change)


def motor_speeds(roll, pitch, roll_rate, pitch_rate, altitude, target_altitude,
                 pitch_command, roll_command, yaw_command, config):
    """Stock stabilisation and motor mixing from mavic2pro_patrol.py, unchanged.

    Returns speeds for (front left, front right, rear left, rear right).
    """
    roll_input = config["k_roll_p"] * clamp(roll, -1, 1) + roll_rate + roll_command
    pitch_input = config["k_pitch_p"] * clamp(pitch, -1, 1) + pitch_rate + pitch_command
    yaw_input = yaw_command
    clamped_altitude_error = clamp(target_altitude - altitude + config["k_vertical_offset"], -1, 1)
    vertical_input = config["k_vertical_p"] * clamped_altitude_error ** 3

    base = config["k_vertical_thrust"] + vertical_input
    front_left = base - yaw_input + pitch_input - roll_input
    front_right = base + yaw_input + pitch_input + roll_input
    rear_left = base + yaw_input - pitch_input - roll_input
    rear_right = base - yaw_input - pitch_input + roll_input
    # Two of the propellers spin the other way round, hence the minus signs (stock).
    return front_left, -front_right, -rear_left, rear_right


class PositionHold:
    """Reads the sensors and flies toward a target point, one call per simulation step.

    Keeps the state the laws need between steps: the rate-limited tilt
    commands and the heading to hold.
    """

    def __init__(self, devices, config, dt):
        self.devices = devices
        self.config = config
        self.dt = dt
        self.pitch_command = 0.0
        self.roll_command = 0.0
        self.hold_yaw = None

    def read(self):
        """The sensor readings as a dict, or None while the GPS has no reading (first step)."""
        roll, pitch, yaw = self.devices["imu"].getRollPitchYaw()
        position = self.devices["gps"].getValues()
        velocity = self.devices["gps"].getSpeedVector()
        roll_rate, pitch_rate, _ = self.devices["gyro"].getValues()
        if math.isnan(position[0]) or math.isnan(velocity[0]):
            return None
        if self.hold_yaw is None:
            self.hold_yaw = yaw
        return {"roll": roll, "pitch": pitch, "yaw": yaw, "position": position, "velocity": velocity,
                "roll_rate": roll_rate, "pitch_rate": pitch_rate}

    def fly_towards(self, sensors, target_x, target_y, target_altitude):
        """Set the four motor speeds for one step toward the target point."""
        config = self.config
        wanted_pitch, wanted_roll = position_hold_commands(
            sensors["position"], sensors["velocity"], sensors["yaw"], target_x, target_y, config)
        max_change = config["tilt_change_per_s"] * self.dt
        self.pitch_command = limit_change(self.pitch_command, wanted_pitch, max_change)
        self.roll_command = limit_change(self.roll_command, wanted_roll, max_change)
        yaw_command = clamp(config["k_yaw_p"] * wrap_angle(self.hold_yaw - sensors["yaw"]),
                            -config["max_yaw_command"], config["max_yaw_command"])
        speeds = motor_speeds(sensors["roll"], sensors["pitch"], sensors["roll_rate"], sensors["pitch_rate"],
                              sensors["position"][2], target_altitude,
                              self.pitch_command, self.roll_command, yaw_command, config)
        for motor, speed in zip(self.devices["motors"], speeds):
            motor.setVelocity(speed)
