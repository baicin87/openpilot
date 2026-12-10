from openpilot.selfdrive.controls.lib.curve_warning import CurveWarning

T_IDXS = [10 * (i / 32)**2 for i in range(33)]
DT = 0.05
CURVE_START = 300.0


def first_warning(v_kph, radius, model_kph=None, blinker=False, brake=False):
  """Seconds left before the curve at the first warning, None if it never warns."""
  v_ego, v_model = v_kph / 3.6, (model_kph or v_kph) / 3.6
  warning, t, x = CurveWarning(), 100.0, 0.0
  while x < CURVE_START:
    distances = [v_model * i for i in T_IDXS]
    yaw_rates = [v_model / radius if x + d > CURVE_START else 0.0 for d in distances]
    if warning.update(t, v_ego, blinker, brake, yaw_rates, [v_model] * len(T_IDXS), distances, T_IDXS):
      return (CURVE_START - x) / v_ego
    t += DT
    x += v_ego * DT
  return None


class TestCurveWarning:
  def test_warns_in_time(self):
    assert first_warning(90, 150) > 3.0
    assert first_warning(50, 60) > 3.0

  def test_model_slowing_down_does_not_hide_the_curve(self):
    assert first_warning(90, 150, model_kph=60) > 3.0

  def test_quiet_when_not_needed(self):
    assert first_warning(130, 1e9) is None
    assert first_warning(90, 450) is None
    assert first_warning(35, 20) is None
    assert first_warning(90, 150, blinker=True) is None
    assert first_warning(90, 150, brake=True) is None

  def test_empty_model(self):
    assert not CurveWarning().update(1.0, 20.0, False, False, [], [], [], [])
