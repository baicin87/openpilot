import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carstate import HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_GATE_SPEED_KPH, HIGH_ANGLE_HANDS_ON_TORQUE, HIGH_ANGLE_RESTORE_DEG
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import DBC, SubaruFlags


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruHighAngleGuard(unittest.TestCase):
  def _interface(self, car):
    CarInterface = interfaces[car]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(car, fingerprints, [], alpha_long=False, is_release=False, docs=False)
    ci, packer = CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self._step(ci, packer, 0)  # the parser drops the first frame after construction
    return ci, packer

  def _step(self, ci, packer, angle, warning=0, torque=0, speed=0, eps_angle=None):
    eps_angle = angle if eps_angle is None else eps_angle
    frames = [
      packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": angle}),
      packer.make_can_msg("Brake_Pedal", 0, {"Speed": speed}),
      packer.make_can_msg("Steering_Torque", 0, {"Steering_Angle": eps_angle, "Steer_Warning": warning, "Steer_Torque_Sensor": torque}),
    ]
    cs = ci.update([(0, [CanData(*f) for f in frames])])
    return cs.steerFaultTemporary

  def test_follows_the_eps_generation(self):
    for car in ("SUBARU_FORESTER", "SUBARU_OUTBACK", "SUBARU_LEGACY", "SUBARU_IMPREZA_2020"):
      ci, packer = self._interface(car)
      assert ci.CP.flags & SubaruFlags.STEER_RATE_LIMITED, car
      assert self._step(ci, packer, HIGH_ANGLE_CUT_DEG + 30), car
    ci, packer = self._interface("SUBARU_IMPREZA")
    assert not self._step(ci, packer, HIGH_ANGLE_CUT_DEG + 30)

  def test_latch_with_hysteresis(self):
    ci, packer = self._interface("SUBARU_IMPREZA_2020")
    # Steering_Angle is quantized to 0.0217 deg, keep test angles a degree clear of the thresholds
    cut, restore = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_RESTORE_DEG
    for angle in (0, 50, cut - 1):
      assert not self._step(ci, packer, angle), angle
    assert self._step(ci, packer, cut + 1)
    # inside the band the latch holds, in either direction
    for angle in (cut - 1, restore + 1, cut + 5, restore + 1):
      assert self._step(ci, packer, angle), angle
    assert not self._step(ci, packer, restore - 1)
    assert not self._step(ci, packer, cut - 1)
    # sign does not matter
    assert self._step(ci, packer, -(cut + 1))
    assert not self._step(ci, packer, -(restore - 1))

  def test_one_transition_per_excursion(self):
    ci, packer = self._interface("SUBARU_IMPREZA_2020")
    profile = list(range(130)) + list(range(130, -1, -1))
    flags = [self._step(ci, packer, a) for a in profile]
    edges = sum(1 for a, b in zip(flags, flags[1:], strict=False) if a != b)
    assert edges == 2, edges
    assert flags[profile.index(HIGH_ANGLE_CUT_DEG + 1)]
    assert not flags[-1]

  def test_hands_on_defers_cut(self):
    ci, packer = self._interface("SUBARU_IMPREZA_2020")
    cut, restore, hands_on = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_RESTORE_DEG, HIGH_ANGLE_HANDS_ON_TORQUE + 10
    for angle in (cut + 1, cut + 40, cut + 80, -(cut + 80)):
      assert not self._step(ci, packer, angle, torque=hands_on), angle
    assert not self._step(ci, packer, cut + 80, torque=-hands_on)
    # steered through by hand the whole way: no cut, whatever the grip does once back under the band
    assert not self._step(ci, packer, restore - 1, torque=0)
    # grip relaxes at the apex: cut, held through a re-grip until the wheel unwinds
    assert not self._step(ci, packer, cut + 80, torque=hands_on)
    assert self._step(ci, packer, cut + 80, torque=HIGH_ANGLE_HANDS_ON_TORQUE - 10)
    assert self._step(ci, packer, cut + 80, torque=hands_on)
    assert self._step(ci, packer, restore + 1, torque=hands_on)
    assert not self._step(ci, packer, restore - 1, torque=hands_on)

  def test_reads_the_vdc_angle(self):
    ci, packer = self._interface("SUBARU_IMPREZA_2020")
    cut = HIGH_ANGLE_CUT_DEG
    assert not self._step(ci, packer, cut - 5, eps_angle=cut + 20)
    assert self._step(ci, packer, cut + 5, eps_angle=cut - 20)

  def test_only_below_the_gate_speed(self):
    ci, packer = self._interface("SUBARU_IMPREZA_2020")
    cut, fast = HIGH_ANGLE_CUT_DEG, HIGH_ANGLE_GATE_SPEED_KPH + 5
    for angle in (cut + 1, cut + 80):
      assert not self._step(ci, packer, angle, speed=fast), angle
    # a latch taken at parking speed releases as soon as the module's gate disarms
    assert self._step(ci, packer, cut + 40, speed=HIGH_ANGLE_GATE_SPEED_KPH - 5)
    assert not self._step(ci, packer, cut + 40, speed=fast)

  def test_real_warning_still_reported(self):
    ci, packer = self._interface("SUBARU_IMPREZA_2020")
    assert self._step(ci, packer, 0, warning=1)
    assert not self._step(ci, packer, 0, warning=0)


class TestSubaruSteerRateFaultAvoidance(unittest.TestCase):
  def _request_bits(self, deg_per_s, seconds=1.0):
    """LKAS_Request of each ES_LKAS frame while the wheel turns at a steady rate with lateral active."""
    CarInterface = interfaces["SUBARU_IMPREZA_2020"]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params("SUBARU_IMPREZA_2020", fingerprints, [], alpha_long=False, is_release=False, docs=False)
    ci, packer = CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])
    CC = structs.CarControl(latActive=True)
    CC.actuators.torque = 0.2
    bits = []
    for frame in range(round(seconds / DT_CTRL)):
      angle = deg_per_s * frame * DT_CTRL
      frames = [packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": angle}),
                packer.make_can_msg("Steering_Torque", 0, {"Steering_Angle": angle})]
      ci.update([(frame * 10_000_000, [CanData(*f) for f in frames])])
      _, can_sends = ci.apply(CC.as_reader(), frame * 10_000_000)
      bits += [bool(dat[3] & 0x20) for address, dat, _ in can_sends if address == 0x122]
    return bits

  def test_request_cut_before_the_wheel_turns_20_deg_in_a_second(self):
    # 21 deg/s is under MAX_STEER_RATE, and the EPS warns at 20 deg within a second of unbroken request
    bits = self._request_bits(21)
    cut = bits.index(False)
    assert 21 * cut * DT_CTRL * 2 < 20  # ES_LKAS goes out every second frame
    assert all(bits[:cut])

  def test_a_slow_wheel_keeps_the_request(self):
    assert all(self._request_bits(10, seconds=3.0))
