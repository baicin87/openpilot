import math

from openpilot.selfdrive.controls.lib.curve_limit import COMFORT_DECEL, advised_speed, required_decel

DECEL_ON = COMFORT_DECEL     # m/s^2, braking needed to reach the curve at a speed the car can steer
DECEL_OFF = 0.25             # m/s^2, releases the warning
MIN_SPEED = 15 / 3.6         # m/s
ON_FRAMES = 4                # 0.2 s at the model's 20 Hz
COOLDOWN = 4.0               # s between two warnings
BLINKER_COOLDOWN = 3.0       # s after the turn signal is released
STEERING_COOLDOWN = 0.5      # s after the driver stops steering, short: openpilot has to make the curve again


class CurveWarning:
  """Warns when the car can't steer through the curve ahead at the current speed, however low that is."""

  def __init__(self):
    self.active = False
    self.frames = 0
    self.last_warning_t = -math.inf
    self.last_blinker_t = -math.inf
    self.last_steering_t = -math.inf
    self.advised_speed = math.inf  # m/s

  def update(self, t, v_ego, lat_accel_limit, roll, blinker, brake_pressed, steering_pressed, yaw_rates, speeds, distances, times):
    """Call once per modelV2 message. t is monotonic time in seconds, roll the road bank in radians."""
    if blinker:
      self.last_blinker_t = t
    if steering_pressed:
      self.last_steering_t = t

    valid = len(times) > 0 and len(yaw_rates) == len(speeds) == len(distances) == len(times)
    self.advised_speed = advised_speed(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times) if valid else math.inf
    # The driver is already handling the curve: braking, turning or steering
    driver_handling = brake_pressed or t - self.last_blinker_t < BLINKER_COOLDOWN or t - self.last_steering_t < STEERING_COOLDOWN
    if not valid or v_ego < MIN_SPEED or driver_handling:
      self.active = False
      self.frames = 0
      return False

    decel = required_decel(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times)
    if self.active:
      self.active = decel > DECEL_OFF
      self.last_warning_t = t
    else:
      self.frames = self.frames + 1 if decel > DECEL_ON else 0
      if self.frames >= ON_FRAMES and t - self.last_warning_t > COOLDOWN:
        self.active = True
        self.last_warning_t = t
    return self.active
