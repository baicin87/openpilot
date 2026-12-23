import numpy as np

from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.car.subaru.values import CAR as SUBARU
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.values import PLATFORMS
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.latcontrol_torque import INTERP_SPEEDS, KP_INTERP, LatControlTorque, get_kp_table


def get_controller(car_name, kp_scale=None):
  CP = interfaces[car_name].get_non_essential_params(car_name)
  if kp_scale is not None:
    CP.lateralTuning.torque.kpScaleBP, CP.lateralTuning.torque.kpScaleV = kp_scale
  return CP, LatControlTorque(CP.as_reader(), interfaces[car_name](CP), DT_CTRL)


def kp(controller, speed):
  controller.pid.speed = speed
  return float(controller.pid.k_p)


def shared_kp(speed):
  return float(np.interp(speed, INTERP_SPEEDS, KP_INTERP))


class TestLatControlTorqueKpScale(OpenpilotTestCase):

  def test_shared_gain_without_scale(self):
    CP, controller = get_controller(TOYOTA.TOYOTA_COROLLA_TSS2)
    assert get_kp_table(CP.lateralTuning.torque) == [INTERP_SPEEDS, KP_INTERP]
    for speed in np.linspace(0, 40, 81):
      assert kp(controller, speed) == shared_kp(speed)

  def test_scale_from_any_car(self):
    # breakpoints that are not in the shared table
    _, controller = get_controller(TOYOTA.TOYOTA_COROLLA_TSS2, ([4., 12.], [0.25, 2.]))
    for speed, scale in ((1., 0.25), (4., 0.25), (12., 2.), (30., 2.)):
      self.assertAlmostEqual(kp(controller, speed), shared_kp(speed) * scale, places=3)

  def test_impreza_2020(self):
    _, controller = get_controller(SUBARU.SUBARU_IMPREZA_2020)
    for speed, scale in ((1., 0.5), (3., 0.5), (7.5, 0.5), (10., 2 / 3), (15., 1.), (22., 1.), (30., 1.)):
      self.assertAlmostEqual(kp(controller, speed), shared_kp(speed) * scale, places=3)
    gains = [kp(controller, speed) for speed in np.linspace(1, 30, 200)]
    assert all(np.diff(gains) <= 1e-6)

  def test_scale_reaches_the_output(self):
    p = {}
    for scale in (None, ([], [])):
      CP, controller = get_controller(SUBARU.SUBARU_IMPREZA_2020, scale)
      CS = car.CarState.new_message(vEgo=6., steeringAngleDeg=5.)
      _, _, lac_log = controller.update(True, CS, VehicleModel(CP), log.VehicleParameters.new_message(), False, 0., False, 0.3)
      p[scale is None] = lac_log.p
    assert p[False] != 0.
    self.assertAlmostEqual(p[True], p[False] * 0.5, places=4)

  def test_all_cars_valid(self):
    for car_name in PLATFORMS:
      CP = interfaces[car_name].get_non_essential_params(car_name)
      if CP.lateralTuning.which() != 'torque':
        continue
      speeds, scales = list(CP.lateralTuning.torque.kpScaleBP), list(CP.lateralTuning.torque.kpScaleV)
      assert len(speeds) == len(scales), car_name
      assert speeds == sorted(set(speeds)), car_name
      assert all(scale > 0 for scale in scales), car_name
