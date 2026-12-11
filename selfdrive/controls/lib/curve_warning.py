import math

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

# Steering authority: the lateral accel reached at full torque on a flat road.
# On the Impreza 2020 (learned factor 1.67) it was measured at 1.35-1.9 m/s^2 at 27-48 km/h at full torque,
# the spread explained by the road bank, which is added per curve like latcontrol_torque does
TORQUE_USE = 1.0             # fraction of latAccelFactor that can be relied on
MIN_LAT_ACCEL = 0.5          # m/s^2, floor for roads banked away from the curve
MAX_LAT_ACCEL = 2.5          # m/s^2, margin below the 3 m/s^2 openpilot never exceeds, for cars with more torque
DEFAULT_LAT_ACCEL = 1.6      # m/s^2, cars without a torque tune

# The model sees tight curves wider than they are: it predicts ~85% of the real curvature 1 s ahead, ~75% at 3 s.
# Measured at 27-49 km/h, so the correction fades out above that
CURVATURE_GAIN_BP = [50 / 3.6, 70 / 3.6]  # m/s
CURVATURE_GAIN_V = [0.1, 0.0]             # 1/s
CURVATURE_GAIN_MAX_T = 3.0   # s

DECEL_ON = 0.5               # m/s^2, braking needed to reach the curve at a speed the car can steer
DECEL_OFF = 0.25             # m/s^2, releases the warning
REACTION_TIME = 1.5          # s, driver reaction before braking starts
MIN_SPEED = 15 / 3.6         # m/s
MIN_T = 0.3                  # s, skip the part of the prediction that is under the car
MAX_T = 7.0                  # s, the prediction is too noisy further ahead
MIN_MODEL_SPEED = 1.5        # m/s, curvature is unreliable below this
ON_FRAMES = 4                # 0.2 s at the model's 20 Hz
COOLDOWN = 4.0               # s between two warnings
BLINKER_COOLDOWN = 3.0       # s after the turn signal is released
STEERING_COOLDOWN = 0.5      # s after the driver stops steering, short: openpilot has to make the curve again


def get_lat_accel_limit(lat_accel_factor):
  """Lateral accel the steering can hold. lat_accel_factor is None if the car has no torque tune."""
  if lat_accel_factor is None or lat_accel_factor <= 0:
    return DEFAULT_LAT_ACCEL
  return min(TORQUE_USE * lat_accel_factor, MAX_LAT_ACCEL)


def _curve_points(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times):
  """(distance, top speed the steering can hold there) for each usable point of the predicted path.
  roll is the road bank in radians: the steering only has to provide the lateral accel gravity doesn't."""
  gain = float(np.interp(v_ego, CURVATURE_GAIN_BP, CURVATURE_GAIN_V))
  for r, v, d, t in zip(yaw_rates, speeds, distances, times, strict=True):
    if not MIN_T <= t <= MAX_T or v < MIN_MODEL_SPEED or r == 0.0:
      continue
    # Curvature, not r * v: the model already slows down for curves, the cruise control does not
    curvature = abs(r) / v * (1 + gain * min(t, CURVATURE_GAIN_MAX_T))
    # Same sign convention as latcontrol_torque: the torque follows desired lateral accel minus roll * g
    limit = max(lat_accel_limit + roll * ACCELERATION_DUE_TO_GRAVITY * math.copysign(1.0, r), MIN_LAT_ACCEL)
    yield d, math.sqrt(limit / curvature)


def required_decel(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times):
  """Strongest constant braking needed along the predicted path, after the reaction time."""
  worst = 0.0
  for d, v_curve in _curve_points(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times):
    if v_ego <= v_curve:
      continue
    braking_distance = max(d - v_ego * REACTION_TIME, 1.0)
    worst = max(worst, (v_ego**2 - v_curve**2) / (2 * braking_distance))
  return worst


def advised_speed(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times):
  """Top speed from which the curves ahead can still be taken braking at DECEL_ON after the reaction time:
  the boundary of the warning. math.inf if the path has no curve."""
  best = math.inf
  a, rt = DECEL_ON, REACTION_TIME
  for d, v_curve in _curve_points(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times):
    # solves v^2 - v_curve^2 = 2 * a * (d - v * rt)
    v = -a * rt + math.sqrt((a * rt)**2 + v_curve**2 + 2 * a * max(d, 0.0))
    if d - v * rt < 1.0:
      v = math.sqrt(v_curve**2 + 2 * a)
    best = min(best, v)
  return best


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
