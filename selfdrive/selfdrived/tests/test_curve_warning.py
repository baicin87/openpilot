from openpilot.selfdrive.controls.lib.curve_warning import DEFAULT_LAT_ACCEL, MAX_LAT_ACCEL, CurveWarning, get_lat_accel_limit

T_IDXS = [10 * (i / 32)**2 for i in range(33)]
DT = 0.05
CURVE_START = 300.0
LIMIT = get_lat_accel_limit(1.87)  # Impreza 2020


def first_warning(v_kph, radius, model_kph=None, blinker=False, brake=False, steering=False, limit=LIMIT):
  """Seconds left before the curve at the first warning, None if it never warns."""
  v_ego, v_model = v_kph / 3.6, (model_kph or v_kph) / 3.6
  warning, t, x = CurveWarning(), 100.0, 0.0
  while x < CURVE_START:
    distances = [v_model * i for i in T_IDXS]
    yaw_rates = [v_model / radius if x + d > CURVE_START else 0.0 for d in distances]
    if warning.update(t, v_ego, limit, blinker, brake, steering, yaw_rates, [v_model] * len(T_IDXS), distances, T_IDXS):
      return (CURVE_START - x) / v_ego
    t += DT
    x += v_ego * DT
  return None


class TestCurveWarning:
  def test_warns_in_time(self):
    assert first_warning(90, 150) > 3.0
    assert first_warning(50, 60) > 3.0

  def test_low_speed(self):
    # tight curves the steering can't follow at 30 km/h, but can when slower
    assert first_warning(30, 22) > 2.0
    assert first_warning(30, 30) > 2.0
    assert first_warning(18, 22) is None
    assert first_warning(30, 60) is None

  def test_depends_on_steering_authority(self):
    assert first_warning(30, 35, limit=get_lat_accel_limit(1.87)) is not None
    assert first_warning(30, 35, limit=get_lat_accel_limit(3.0)) is None
    assert get_lat_accel_limit(None) == DEFAULT_LAT_ACCEL
    assert get_lat_accel_limit(10.0) == MAX_LAT_ACCEL

  def test_model_slowing_down_does_not_hide_the_curve(self):
    assert first_warning(90, 150, model_kph=60) > 3.0

  def test_quiet_when_not_needed(self):
    assert first_warning(130, 1e9) is None
    assert first_warning(90, 450) is None
    assert first_warning(90, 150, blinker=True) is None
    assert first_warning(90, 150, brake=True) is None
    assert first_warning(30, 22, steering=True) is None

  def test_empty_model(self):
    assert not CurveWarning().update(1.0, 20.0, LIMIT, False, False, False, [], [], [], [])

  def test_warns_again_after_the_driver_lets_go(self):
    warning, v = CurveWarning(), 30 / 3.6
    distances = [v * i for i in T_IDXS]
    yaw_rates = [v / 22 if d > 25 else 0.0 for d in distances]
    active = [warning.update(i * DT, v, LIMIT, False, False, i < 40, yaw_rates, [v] * len(T_IDXS), distances, T_IDXS) for i in range(80)]
    assert not any(active[:40])
    assert any(active[40:60])
