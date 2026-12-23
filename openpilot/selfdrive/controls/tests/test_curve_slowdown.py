import math

from opendbc.car.structs import car
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_MIN
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, LongitudinalPlanner

LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource
SET_SPEED = 45.  # km/h


def simulate(curve_speeds, model_accel=0.5, lateral_tuning='torque', engage_frame=0):
  """Drives at the set speed, with one advised curve speed per model frame, all in km/h. Returns speeds and accels."""
  CP = CarInterface.get_non_essential_params(CAR.SUBARU_IMPREZA_2020)
  CP.openpilotLongitudinalControl = True
  if lateral_tuning != 'torque':
    CP.lateralTuning.init(lateral_tuning)

  v_ego, a_ego = SET_SPEED * CV.KPH_TO_MS, 0.
  planner = LongitudinalPlanner(CP, init_v=v_ego)
  speeds, accels = [], []
  for i, curve_speed in enumerate(curve_speeds):
    enabled = i >= engage_frame
    model = log.ModelDataV2()
    model.action.desiredAcceleration = model_accel
    planner.update({
      'radarState': log.RadarState(),
      'modelV2': model,
      'carState': car.CarState(vEgo=v_ego, aEgo=a_ego, vCruise=SET_SPEED),
      'controlsState': log.ControlsState(longControlState=LongCtrlState.pid if enabled else LongCtrlState.off),
      'selfdriveState': log.SelfdriveState(),
      'vehicleParameters': log.VehicleParameters(),
    }, curve_speed * CV.KPH_TO_MS)
    a_ego = float(planner.output_a_target) if enabled else 0.
    v_ego = max(v_ego + a_ego * DT_MDL, 0.)
    speeds.append(v_ego * CV.MS_TO_KPH)
    accels.append(a_ego)
  assert not planner.output_should_stop
  return speeds, accels, planner.mpc.source


class TestCurveSlowdown(OpenpilotTestCase):
  def test_slows_down_gently_to_the_advised_speed(self):
    speeds, accels, source = simulate([36.] * 400)
    assert source == LongitudinalPlanSource.curve
    self.assertAlmostEqual(speeds[-1], 36., delta=0.5)
    assert min(speeds) > 35.
    assert min(accels) >= A_CRUISE_MIN - 1e-3
    # no jerk when the curve shows up
    assert max(abs(b - a) for a, b in zip([0.] + accels, accels, strict=False)) < 0.1

  def test_speeds_up_again_after_the_curve(self):
    speeds, _, source = simulate([36.] * 200 + [math.inf] * 400)
    assert source == LongitudinalPlanSource.cruise
    self.assertAlmostEqual(speeds[-1], SET_SPEED, delta=0.5)

  def test_no_effect_without_a_tighter_limit(self):
    straight = simulate([math.inf] * 200)
    assert min(straight[0]) > SET_SPEED - 0.5
    assert simulate([SET_SPEED + 10.] * 200) == straight

  def test_never_slower_than_the_lowest_set_speed(self):
    speeds, _, _ = simulate([3.] * 800)
    self.assertAlmostEqual(speeds[-1], V_CRUISE_MIN, delta=0.5)

  def test_only_adds_braking(self):
    # the model asks for more braking than the curve does: it wins
    _, accels, source = simulate([36.] * 40, model_accel=-2.)
    assert source == LongitudinalPlanSource.e2e
    self.assertAlmostEqual(min(accels), -2., delta=1e-3)

  def test_ignored_without_a_torque_tune(self):
    assert simulate([20.] * 200, lateral_tuning='pid') == simulate([math.inf] * 200, lateral_tuning='pid')

  def test_engaging_before_a_curve_starts_gently(self):
    _, accels, _ = simulate([20.] * 200, engage_frame=100)
    assert -0.15 < accels[100] < 0.
    assert min(accels) < -0.4
