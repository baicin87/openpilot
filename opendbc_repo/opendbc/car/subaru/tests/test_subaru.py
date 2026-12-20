import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC


class SubaruSteering:
  """Feeds a car's CAN messages to its interface at 100 Hz and reads back the steering command."""
  def __init__(self, platform=CAR.SUBARU_IMPREZA_2020):
    CarInterface = interfaces[platform]
    CP = CarInterface.get_params(platform, dict.fromkeys(range(7), {}), [], alpha_long=False, is_release=False, docs=False)
    self.CI, self.packer = CarInterface(CP), CANPacker(DBC[platform][Bus.pt])
    self.t = 0
    self.step(0)  # the parser drops the first messages

  def step(self, angle, vdc_angle=None, speed=20, driver_torque=0, lat_active=True):
    """One steering message (2 frames). Returns carState, the steer request and the commanded torque."""
    for _ in range(self.CI.CC.p.STEER_STEP):
      self.t += round(DT_CTRL * 1e9)
      msgs = [
        self.packer.make_can_msg("Steering_Torque", 0, {"Steering_Angle": angle, "Steer_Torque_Sensor": driver_torque}),
        self.packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": angle if vdc_angle is None else vdc_angle}),
        self.packer.make_can_msg("Brake_Pedal", 0, {"Speed": speed}),
      ]
      CS = self.CI.update([(self.t, [CanData(*m) for m in msgs])])
      CC = structs.CarControl(latActive=lat_active)
      CC.actuators.torque = 0.2
      actuators, can_sends = self.CI.apply(CC.as_reader(), self.t)
      for addr, dat, _ in can_sends:
        if addr == 0x122:
          request = bool(dat[3] & 0x20)
    return CS, request, actuators.torqueOutputCan


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruSteerRateLimit(unittest.TestCase):
  def _requests(self, deg_per_s, seconds):
    car = SubaruSteering()
    return [car.step(deg_per_s * i * 2 * DT_CTRL)[1] for i in range(round(seconds / (2 * DT_CTRL)))]

  def test_request_cut_before_20_deg_in_a_second(self):
    # slower than MAX_STEER_RATE, only the total angle change can catch it
    requests = self._requests(21, 1.0)
    assert 21 * requests.index(False) * 2 * DT_CTRL < 20

  def test_request_cut_for_a_single_message(self):
    requests = self._requests(21, 3.0)
    assert not any(not a and not b for a, b in zip(requests, requests[1:], strict=False))

  def test_slow_wheel_keeps_request(self):
    assert all(self._requests(10, 3.0))
