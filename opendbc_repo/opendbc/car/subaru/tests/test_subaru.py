import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carcontroller import STEER_PAUSE_ANGLE, STEER_PAUSE_MAX_DRIVER_TORQUE, STEER_PAUSE_MAX_SPEED, STEER_RESUME_ANGLE
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC, SubaruFlags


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


class TestSubaruSteerPause(unittest.TestCase):
  LIGHT_HAND = STEER_PAUSE_MAX_DRIVER_TORQUE - 10
  FIRM_HAND = STEER_PAUSE_MAX_DRIVER_TORQUE + 10

  def setUp(self):
    self.car = SubaruSteering()

  def _paused(self, angle, **kwargs):
    _, request, torque = self.car.step(angle, **kwargs)
    # a request without torque, or torque without a request, would be blocked by panda or fault the EPS
    if self.car.CI.CC.steer_paused:
      assert not request and torque == 0
    return self.car.CI.CC.steer_paused

  def test_pause_and_resume(self):
    for sign in (1, -1):
      assert not self._paused(sign * (STEER_PAUSE_ANGLE - 1))
      assert self._paused(sign * (STEER_PAUSE_ANGLE + 1))
      assert self._paused(sign * (STEER_RESUME_ANGLE + 1))
      assert not self._paused(sign * (STEER_RESUME_ANGLE - 1))
      assert not self._paused(sign * (STEER_PAUSE_ANGLE - 1))

  def test_firm_hand(self):
    assert not self._paused(STEER_PAUSE_ANGLE + 50, driver_torque=self.FIRM_HAND)
    assert self._paused(STEER_PAUSE_ANGLE + 50, driver_torque=self.LIGHT_HAND)
    # doesn't resume on a new grip, only once the wheel is back
    assert self._paused(STEER_PAUSE_ANGLE + 50, driver_torque=self.FIRM_HAND)

  def test_only_at_low_speed(self):
    assert not self._paused(STEER_PAUSE_ANGLE + 50, speed=STEER_PAUSE_MAX_SPEED + 1)
    assert self._paused(STEER_PAUSE_ANGLE + 50, speed=STEER_PAUSE_MAX_SPEED - 1)
    assert not self._paused(STEER_PAUSE_ANGLE + 50, speed=STEER_PAUSE_MAX_SPEED + 1)

  def test_only_while_steering(self):
    assert not self._paused(STEER_PAUSE_ANGLE + 50, lat_active=False)
    assert self._paused(STEER_PAUSE_ANGLE + 50)
    assert not self._paused(STEER_PAUSE_ANGLE + 50, lat_active=False)

  def test_uses_vdc_angle(self):
    assert not self._paused(STEER_PAUSE_ANGLE + 20, vdc_angle=STEER_PAUSE_ANGLE - 5)
    assert self._paused(STEER_PAUSE_ANGLE - 20, vdc_angle=STEER_PAUSE_ANGLE + 5)

  def test_reported_in_car_state(self):
    self.car.step(STEER_PAUSE_ANGLE + 5)
    CS, _, _ = self.car.step(STEER_PAUSE_ANGLE + 5)
    assert CS.steerPaused and not CS.steerFaultTemporary

  def test_torque_ramps_after_resuming(self):
    self._paused(STEER_PAUSE_ANGLE + 5)
    _, request, torque = self.car.step(0)
    assert request and 0 < abs(torque) <= self.car.CI.CC.p.STEER_DELTA_UP

  def test_other_platforms(self):
    self.car = SubaruSteering(CAR.SUBARU_FORESTER)
    assert self._paused(STEER_PAUSE_ANGLE + 50)
    self.car = SubaruSteering(CAR.SUBARU_IMPREZA)  # no known high angle fault
    assert not self._paused(STEER_PAUSE_ANGLE + 50)


class TestSubaruLkasButton(unittest.TestCase):
  """Each press turns EyeSight's own lane keeping on or off, there's no message for the button itself."""
  def setUp(self):
    CarInterface = interfaces[CAR.SUBARU_IMPREZA_2020]
    self.CI = CarInterface(CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, dict.fromkeys(range(7), {}), [], alpha_long=False,
                                                   is_release=False, docs=False))
    self.packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt])
    self.parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt], [("ES_LKAS_State", 10)], 0)
    self.t = 0

  def _run(self, seconds, lkas_on, enabled=False):
    """EyeSight's state is None when it's silent. Returns the presses, self.lines has the lines sent to the dash."""
    presses, self.lines = 0, []
    for _ in range(round(seconds / DT_CTRL)):
      self.t += round(DT_CTRL * 1e9)
      values = {"LKAS_Dash_State": lkas_on, "LKAS_Left_Line_Enable": lkas_on, "LKAS_Right_Line_Enable": lkas_on}
      msgs = [] if lkas_on is None else [CanData(*self.packer.make_can_msg("ES_LKAS_State", 2, values))]
      events = self.CI.update([(self.t, msgs)]).buttonEvents
      assert all(e.type == structs.CarState.ButtonEvent.Type.lkas for e in events)
      presses += sum(e.pressed for e in events)
      sent = [CanData(*m) for m in self.CI.apply(structs.CarControl(enabled=enabled).as_reader(), self.t)[1] if m[0] == 0x322]
      if sent:
        self.parser.update([(self.t, sent)])
        vl = self.parser.vl["ES_LKAS_State"]
        self.lines.append((vl["LKAS_Left_Line_Enable"], vl["LKAS_Right_Line_Enable"]))
    return presses

  def test_every_press_once(self):
    for first in (0, 1):
      self.setUp()
      assert self._run(0.5, first) == 0
      assert [self._run(0.5, state) for state in (1 - first, first, first, 1 - first)] == [1, 1, 0, 1]

  def test_starting_is_not_a_press(self):
    assert self._run(0.5, None) == 0
    assert self._run(0.5, 1) == 0

  def test_lines_stay_on(self):
    for enabled in (False, True):
      for lkas_on in (0, 1, 0):
        self._run(0.5, lkas_on, enabled)
        assert set(self.lines) == {(1, 1)}


class TestSubaruBrakePressed(unittest.TestCase):
  @staticmethod
  def _brake_pressed(platform=CAR.SUBARU_IMPREZA_2020, firm=False, light=False, own_braking=False):
    CarInterface = interfaces[platform]
    CI = CarInterface(CarInterface.get_params(platform, dict.fromkeys(range(7), {}), [], alpha_long=False, is_release=False, docs=False))
    packer = CANPacker(DBC[platform][Bus.pt])
    alt_bus = 1 if CI.CP.flags & SubaruFlags.GLOBAL_GEN2 else 0
    msgs = [
      packer.make_can_msg("BodyInfo", 0, {"BRAKE": light}),
      packer.make_can_msg("Brake_Status", alt_bus, {"Brake": firm, "ES_Brake": own_braking}),
      packer.make_can_msg("Brake_Pedal", alt_bus, {"Brake_Lights": firm or light or own_braking}),
    ]
    for t in range(1, 4):  # the parser drops the first messages
      CS = CI.update([(round(t * DT_CTRL * 1e9), [CanData(*m) for m in msgs])])
    return CS.brakePressed

  def test_either_signal(self):
    for platform in (CAR.SUBARU_IMPREZA_2020, CAR.SUBARU_OUTBACK):
      assert self._brake_pressed(platform, light=True)
      assert self._brake_pressed(platform, firm=True)
      assert self._brake_pressed(platform, firm=True, light=True)
      assert not self._brake_pressed(platform)

  def test_own_braking_is_not_the_driver(self):
    assert not self._brake_pressed(own_braking=True)
    assert self._brake_pressed(light=True, own_braking=True)
