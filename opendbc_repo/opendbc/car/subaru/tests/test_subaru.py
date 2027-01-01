import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carcontroller import BRAKE_OFF_ACCEL, BRAKE_ON_ACCEL, PITCH_OFFSET, \
                                              STEER_PAUSE_ANGLE, STEER_PAUSE_MAX_DRIVER_TORQUE, STEER_PAUSE_MAX_SPEED, STEER_RESUME_ANGLE
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC, LONG_TUNES, CarControllerParams, SubaruFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState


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


class SubaruLong:
  """Runs the controller with openpilot longitudinal and reads back throttle, rpm and brake."""
  def __init__(self, platform=CAR.SUBARU_IMPREZA_2020, alpha_long=True):
    CarInterface = interfaces[platform]
    self.CP = CarInterface.get_params(platform, dict.fromkeys(range(7), {}), [], alpha_long=alpha_long, is_release=False, docs=False)
    self.CI = CarInterface(self.CP)
    self.CI.update([(0, [])])
    self.t = 0

  def step(self, accel, v_ego=15., a_ego=None, pitch=0., long_active=True, state=LongCtrlState.pid, seconds=0.05):
    CC = structs.CarControl(enabled=True, longActive=long_active, orientationNED=[0., PITCH_OFFSET + pitch, 0.])
    CC.actuators.accel = accel
    CC.actuators.longControlState = state
    self.CI.CS.out.vEgo = v_ego
    self.CI.CS.out.aEgo = accel if a_ego is None else a_ego
    self.CI.CS.out.standstill = v_ego == 0
    values = {}
    for _ in range(round(seconds / DT_CTRL)):
      self.t += round(DT_CTRL * 1e9)
      for addr, dat, _ in self.CI.apply(CC.as_reader(), self.t)[1]:
        values[addr] = int.from_bytes(dat[2:4], "little")
        if addr == 0x220:
          self.brake_lights = bool(dat[4] & 0x10)
        elif addr == 0x321:
          self.dash_brake_lights = bool(dat[6] & 0x08)
    return SimpleNamespace(throttle=values[0x221] & 0x1fff, rpm=values[0x222] & 0x1fff, brake=values[0x220])

  def engage(self, accel, v_ego=15.):
    """First command after engaging, with the car already doing what is asked: no correction yet."""
    self.step(accel, v_ego, long_active=False)
    return self.step(accel, v_ego)


class TestSubaruLong(unittest.TestCase):
  def setUp(self):
    self.car = SubaruLong()
    self.tune = LONG_TUNES[self.car.CP.carFingerprint]

  def test_only_cars_with_a_tune(self):
    for platform in CAR:
      CP = interfaces[platform].get_params(platform, dict.fromkeys(range(7), {}), [], alpha_long=True, is_release=False, docs=False)
      assert CP.openpilotLongitudinalControl == (platform in LONG_TUNES), platform

  def test_throttle_follows_speed(self):
    for v, hold, gain in zip(self.tune.speed_bp, self.tune.throttle_hold, self.tune.throttle_gain, strict=True):
      self.assertAlmostEqual(self.car.engage(0., v).throttle, hold, delta=1)
      # on the motorway the same request can reach the panda's limit
      self.assertAlmostEqual(self.car.engage(0.5, v).throttle, min(hold + 0.5 * gain, CarControllerParams.THROTTLE_MAX_V[-1]), delta=1)

  def test_throttle_limits(self):
    assert self.car.step(2., 25.).throttle == CarControllerParams.THROTTLE_MAX_V[-1]
    for v in np.arange(0., 10., 0.1):
      limit = np.interp(v, CarControllerParams.THROTTLE_MAX_BP, CarControllerParams.THROTTLE_MAX_V)
      assert self.car.step(2., float(v), pitch=0.1, seconds=0.2).throttle <= limit
    assert self.car.engage(-0.35, 25.).throttle >= CarControllerParams.THROTTLE_INACTIVE

  def test_eyesight_cannot_add_throttle_through_the_high_bits(self):
    packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt])
    parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt], [("ES_Distance", 20)], 0)
    for alpha_long, cancel in ((True, False), (True, True), (False, True)):
      car = SubaruLong(alpha_long=alpha_long)
      for high_bits in (1, 2, 7):
        sent = []
        for _ in range(10):
          car.t += round(DT_CTRL * 1e9)
          msg = packer.make_can_msg("ES_Distance", 2, {"Cruise_Throttle": 100, "Signal2": high_bits})
          car.CI.update([(car.t, [CanData(*msg)])])
          car.CI.CS.out.cruiseState.enabled = True
          CC = structs.CarControl(enabled=True, longActive=alpha_long and not cancel, orientationNED=[0., PITCH_OFFSET, 0.])
          CC.cruiseControl.cancel = cancel
          CC.actuators.accel = -1.
          sent += [m for m in car.CI.apply(CC.as_reader(), car.t)[1] if m[0] == 0x221]
        assert car.CI.CS.es_distance_msg["Signal2"] == high_bits
        parser.update([(car.t, [CanData(*sent[-1])])])
        assert parser.vl["ES_Distance"]["Cruise_Throttle"] in (CarControllerParams.THROTTLE_ENGINE_BRAKE, CarControllerParams.THROTTLE_INACTIVE)
        assert parser.vl["ES_Distance"]["Signal2"] == 1

  def test_inactive(self):
    self.car.step(1.)
    out = self.car.step(1., long_active=False)
    assert out.throttle == CarControllerParams.THROTTLE_INACTIVE and out.brake == 0

  def test_slope(self):
    flat = self.car.engage(0.).throttle
    uphill = self.car.step(0., pitch=0.03, seconds=5).throttle
    downhill = self.car.step(0., pitch=-0.01, seconds=5).throttle
    gain = np.interp(15., self.tune.speed_bp, self.tune.throttle_gain)
    self.assertAlmostEqual(uphill - flat, gain * 0.03 * ACCELERATION_DUE_TO_GRAVITY, delta=3)
    self.assertAlmostEqual(flat - downhill, gain * 0.01 * ACCELERATION_DUE_TO_GRAVITY, delta=3)

  def test_corrects_missing_acceleration(self):
    first = self.car.step(0.5, a_ego=0.2).throttle
    assert self.car.step(0.5, a_ego=0.2, seconds=2).throttle > first
    first = self.car.step(0.5, a_ego=0.8).throttle
    assert self.car.step(0.5, a_ego=0.8, seconds=4).throttle < first

  def test_correction_stops_at_the_throttle_limit(self):
    self.car.step(1.5, v_ego=25., a_ego=0.3, seconds=20)
    assert self.car.CI.CC.long_pid.i < 0.1

  def test_correction_resets(self):
    for kwargs in ({"long_active": False}, {"state": LongCtrlState.stopping, "v_ego": 0.}):
      self.car.step(0.5, a_ego=0., seconds=2)
      assert self.car.CI.CC.long_pid.i > 0.1
      self.car.step(0., **kwargs)
      assert self.car.CI.CC.long_pid.i == 0

  def test_never_gas_and_brake_together(self):
    for v in (0.5, 5., 15., 25.):
      for accel in np.arange(-3.5, 2., 0.05):
        out = self.car.step(float(accel), v)
        assert out.brake == 0 or out.throttle == CarControllerParams.THROTTLE_ENGINE_BRAKE

  def test_brake_follows_the_tune(self):
    for accel, brake in zip(self.tune.brake_bp[1:-1], self.tune.brake[1:-1], strict=True):
      self.assertAlmostEqual(self.car.engage(accel).brake, brake, delta=1)

  def test_brake_does_not_flicker(self):
    between = (BRAKE_ON_ACCEL + BRAKE_OFF_ACCEL) / 2
    assert self.car.step(between).throttle >= CarControllerParams.THROTTLE_INACTIVE
    self.car.step(BRAKE_ON_ACCEL - 0.1)
    assert self.car.step(between).throttle == CarControllerParams.THROTTLE_ENGINE_BRAKE
    assert self.car.step(BRAKE_OFF_ACCEL + 0.05).throttle >= CarControllerParams.THROTTLE_INACTIVE

  def test_downhill_brakes_more(self):
    flat = self.car.engage(-1.).brake
    assert self.car.step(-1., pitch=-0.05, seconds=5).brake > flat

  def test_stopped_uphill_keeps_the_brake(self):
    flat = self.car.step(-2., 0., 0., state=LongCtrlState.stopping).brake
    assert self.car.step(-2., 0., 0., pitch=0.1, state=LongCtrlState.stopping, seconds=5).brake == flat

  def test_creep_brake(self):
    for v in self.tune.creep_speed_bp[:-1]:
      # EyeSight never releases the brakes before the car has stopped
      brakes = [self.car.engage(accel, v).brake for accel in (-0.2, -0.3, -0.5)]
      assert 0 < brakes[0] < brakes[1] < brakes[2] < 150
      # an undecided request keeps them, a request to go releases them with the next command
      assert self.car.step(0.05, v).brake > 0 or v > 1.
      assert self.car.step(0.4, v).brake == 0
      assert self.car.step(0.4, v).throttle > CarControllerParams.THROTTLE_INACTIVE
      # and they don't come back until it asks to slow down again
      assert self.car.step(0.05, v).brake == 0

  def test_creep_brake_only_at_a_crawl(self):
    for v in (self.tune.creep_speed_bp[-1], 5., 15.):
      assert self.car.engage(-0.3, v).brake == 0
    for accel in (-1.4, -2.):
      self.assertAlmostEqual(self.car.engage(accel, 0.5).brake, self.car.engage(accel, 15.).brake, delta=1)

  def test_more_deceleration_never_brakes_less(self):
    for v in (0.2, 1., 2.):
      brakes = [self.car.engage(float(accel), v).brake for accel in np.arange(0.5, -3.5, -0.05)]
      assert all(np.diff(brakes) >= 0)

  def test_stopping_keeps_the_added_brake(self):
    self.car.step(-0.3, 0.5, a_ego=0.2, seconds=2)
    added = self.car.CI.CC.long_pid.i
    assert added < -0.1
    before = self.car.step(-0.3, 0.5, a_ego=0.2).brake
    assert self.car.step(-0.35, 0.25, a_ego=0., state=LongCtrlState.stopping).brake > before / 2
    assert self.car.CI.CC.long_pid.i < -0.1

  def test_brake_lights(self):
    def lights(brake):
      accel = float(np.interp(brake, self.tune.brake[::-1], self.tune.brake_bp[::-1]))
      self.car.CI.CC.long_pid.reset()
      self.car.CI.CC.a_ego.x = accel  # the car already does what is asked: no correction
      self.assertAlmostEqual(self.car.step(accel).brake, brake, delta=1)
      return self.car.brake_lights

    on, off = CarControllerParams.BRAKE_LIGHTS_ON, CarControllerParams.BRAKE_LIGHTS_OFF
    assert not lights(on - 3)
    assert lights(on + 3)
    assert lights(off + 3)
    assert not lights(off - 3)
    assert not lights(on - 3)
    assert lights(300)
    self.car.step(-2., long_active=False)
    assert not self.car.brake_lights

  def test_dash_shows_the_real_brake_lights(self):
    # whoever brakes, openpilot or the driver
    packer = CANPacker(DBC[self.car.CP.carFingerprint][Bus.pt])
    for long_active in (True, False):
      for on in (True, False):
        for _ in range(2):  # the parser drops the first message
          self.car.t += round(DT_CTRL * 1e9)
          self.car.CI.update([(self.car.t, [CanData(*packer.make_can_msg("Brake_Pedal", 0, {"Brake_Lights": on}))])])
        self.car.step(0., long_active=long_active, seconds=0.1)
        assert self.car.dash_brake_lights == on

  def test_rpm(self):
    cruise, accelerating, braking = self.car.engage(0.), self.car.engage(0.8), self.car.engage(-1.)
    assert self.tune.rpm_idle <= braking.rpm < cruise.rpm < accelerating.rpm < CarControllerParams.RPM_MAX
    assert self.car.step(-2., 0., 0.).rpm == self.tune.rpm_idle
