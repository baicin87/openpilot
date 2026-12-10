import math

LAT_ACCEL_LIMIT = 1.5    # m/s^2, ~80% of this car's full-torque steering (latAccelFactor 1.87)
DECEL_ON = 0.8           # m/s^2, braking needed to reach the curve at a speed that respects the limit
DECEL_OFF = 0.4          # m/s^2, releases the warning
REACTION_TIME = 1.5      # s, driver reaction before braking starts
MIN_SPEED = 40 / 3.6     # m/s
MIN_T = 0.3              # s, skip the part of the prediction that is under the car
MAX_T = 7.0              # s, the prediction is too noisy further ahead
MIN_MODEL_SPEED = 3.0    # m/s, curvature is unreliable below this
ON_FRAMES = 6            # 0.3 s at the model's 20 Hz
COOLDOWN = 8.0           # s between two warnings
BLINKER_COOLDOWN = 3.0   # s after the turn signal is released


def required_decel(v_ego, yaw_rates, speeds, distances, times):
  """Strongest constant braking needed along the predicted path, after the reaction time."""
  worst = 0.0
  for r, v, d, t in zip(yaw_rates, speeds, distances, times, strict=True):
    if not MIN_T <= t <= MAX_T or v < MIN_MODEL_SPEED:
      continue
    # Curvature, not r * v: the model already slows down for curves, the cruise control does not
    curvature = abs(r) / v
    if curvature * v_ego**2 <= LAT_ACCEL_LIMIT:
      continue
    v_safe_sq = LAT_ACCEL_LIMIT / curvature
    braking_distance = max(d - v_ego * REACTION_TIME, 1.0)
    worst = max(worst, (v_ego**2 - v_safe_sq) / (2 * braking_distance))
  return worst


class CurveWarning:
  def __init__(self):
    self.active = False
    self.frames = 0
    self.last_warning_t = -math.inf
    self.last_blinker_t = -math.inf

  def update(self, t, v_ego, blinker, brake_pressed, yaw_rates, speeds, distances, times):
    """Call once per modelV2 message. t is monotonic time in seconds."""
    if blinker:
      self.last_blinker_t = t

    valid = len(times) > 0 and len(yaw_rates) == len(speeds) == len(distances) == len(times)
    allowed = valid and v_ego > MIN_SPEED and not brake_pressed and t - self.last_blinker_t > BLINKER_COOLDOWN
    # Already in the curve: too late to warn, steerSaturated covers it
    if allowed and abs(yaw_rates[0]) / max(speeds[0], MIN_MODEL_SPEED) * v_ego**2 > LAT_ACCEL_LIMIT:
      allowed = False
    if not allowed:
      self.active = False
      self.frames = 0
      return False

    decel = required_decel(v_ego, yaw_rates, speeds, distances, times)
    if self.active:
      self.active = decel > DECEL_OFF
      self.last_warning_t = t
    else:
      self.frames = self.frames + 1 if decel > DECEL_ON else 0
      if self.frames >= ON_FRAMES and t - self.last_warning_t > COOLDOWN:
        self.active = True
        self.last_warning_t = t
    return self.active
