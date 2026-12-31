import math

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.selfdrive.controls.lib.curve_speed import MAX_LAT_ACCEL

# Steering authority: the lateral accel reached at full torque on a flat road.
# On the Impreza 2020 (learned factor 1.67) it was measured at 1.35-1.9 m/s^2 at 27-48 km/h at full torque,
# the spread explained by the road bank, which is added per curve like latcontrol_torque does
# Fraction of latAccelFactor to plan the curves with. The factor is learned above 54 km/h and overestimates slow, tight curves:
# in 89 minutes with the Impreza at 2.0, 0.95 warned at least 2 s ahead in 13 of the 18 curves that ran out of torque, 1.0 in 11
TORQUE_USE = 0.95
TORQUE_USE_CAUTIOUS = 0.8    # keeps more steering in reserve: about 8% slower than TORQUE_USE in the same curve
MIN_LAT_ACCEL = 0.5          # m/s^2, floor for roads banked away from the curve
DEFAULT_LAT_ACCEL = 1.6      # m/s^2, cars without a torque tune

# The model sees tight curves wider than they are: it predicts ~85% of the real curvature 1 s ahead, ~75% at 3 s.
# Measured at 27-49 km/h, so the correction fades out above that
CURVATURE_GAIN_BP = [50 / 3.6, 70 / 3.6]  # m/s
CURVATURE_GAIN_V = [0.1, 0.0]             # 1/s
CURVATURE_GAIN_MAX_T = 3.0   # s

COMFORT_DECEL = 0.5          # m/s^2, comfortable braking before the curve
REACTION_TIME = 1.5          # s, reaction before braking starts, of the driver or of the car
MIN_T = 0.3                  # s, skip the part of the prediction that is under the car
MAX_T = 7.0                  # s, the prediction is too noisy further ahead
MIN_MODEL_SPEED = 1.5        # m/s, curvature is unreliable below this


def get_lat_accel_limit(lat_accel_factor, cautious=False):
  """Lateral accel the steering can hold, up to where openpilot slows down for any car.
  lat_accel_factor is None if the car has no torque tune."""
  if lat_accel_factor is None or lat_accel_factor <= 0:
    return DEFAULT_LAT_ACCEL
  return min((TORQUE_USE_CAUTIOUS if cautious else TORQUE_USE) * lat_accel_factor, MAX_LAT_ACCEL)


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
  """Top speed from which the curves ahead can still be taken braking at COMFORT_DECEL after the reaction time:
  the boundary of the warning. math.inf if the path has no curve."""
  best = math.inf
  a, rt = COMFORT_DECEL, REACTION_TIME
  for d, v_curve in _curve_points(v_ego, lat_accel_limit, roll, yaw_rates, speeds, distances, times):
    # solves v^2 - v_curve^2 = 2 * a * (d - v * rt)
    v = -a * rt + math.sqrt((a * rt)**2 + v_curve**2 + 2 * a * max(d, 0.0))
    if d - v * rt < 1.0:
      v = math.sqrt(v_curve**2 + 2 * a)
    best = min(best, v)
  return best
