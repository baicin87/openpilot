import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carcontroller import BRAKE_OFF_ACCEL, BRAKE_ON_ACCEL, PITCH_OFFSET, STANDSTILL_HOLD_FRAMES, \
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


def eyesight_throttle(throttle):
  """Like EyeSight, which goes on in Signal2 above 8191."""
  return {"Cruise_Throttle": throttle % 2**13, "Signal2": 1 + throttle // 2**13}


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
    self.CI.CS.out.cruiseState.enabled = True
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


class TestSubaruStandstillHold(unittest.TestCase):
  def setUp(self):
    self.car = SubaruLong()
    self.packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt])

  def _step(self, frames, stopping=True, v_ego=0., long_active=True, resume=False, camera_hold=False):
    state = LongCtrlState.stopping if stopping else LongCtrlState.pid
    for _ in range(frames):
      self.car.t += round(DT_CTRL * 1e9)
      msgs = [
        self.packer.make_can_msg("Cruise_Buttons", 0, {"Resume": resume}),
        self.packer.make_can_msg("ES_DashStatus", 2, {"Cruise_State": 3 if camera_hold else 0}),
        self.packer.make_can_msg("Wheel_Speeds", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), v_ego * 3.6)),
      ]
      CS = self.car.CI.update([(self.car.t, [CanData(*m) for m in msgs])])
      CC = structs.CarControl(enabled=True, longActive=long_active, orientationNED=[0., PITCH_OFFSET, 0.])
      CC.actuators.accel = -1. if stopping else 1.
      CC.actuators.longControlState = state
      self.car.CI.apply(CC.as_reader(), self.car.t)
    return CS.cruiseState.standstill

  def _hold(self):
    assert self._step(STANDSTILL_HOLD_FRAMES + 10)

  def test_holds_after_a_while(self):
    assert not self._step(STANDSTILL_HOLD_FRAMES - 5)
    assert self._step(10)
    assert self._step(3000)

  def test_short_stop_leaves_by_itself(self):
    for _ in range(3):
      assert not self._step(STANDSTILL_HOLD_FRAMES - 5)
      assert not self._step(20, stopping=False)

  def test_only_the_driver_releases(self):
    for release in ({"resume": True}, {"long_active": False}):
      self._hold()
      assert self._step(100, stopping=False)  # openpilot wants to leave
      assert self._step(20, v_ego=0.3)  # a small roll
      self._step(4, **release)
      assert not self._step(STANDSTILL_HOLD_FRAMES * 2, stopping=False)  # free to leave, however slowly

  def test_holds_again_if_it_stays_stopped(self):
    self._hold()
    self._step(4, resume=True)
    assert not self._step(STANDSTILL_HOLD_FRAMES - 10)
    assert self._step(20)

  def test_not_while_moving(self):
    assert not self._step(STANDSTILL_HOLD_FRAMES * 2, v_ego=2.)

  def test_ignores_the_camera(self):
    assert not self._step(STANDSTILL_HOLD_FRAMES * 2, stopping=False, camera_hold=True)

  def test_stock_long_uses_the_camera(self):
    CarInterface = interfaces[CAR.SUBARU_IMPREZA_2020]
    self.car.CP = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, dict.fromkeys(range(7), {}), [], alpha_long=False, is_release=False, docs=False)
    self.car.CI = CarInterface(self.car.CP)
    self.car.CI.update([(0, [])])
    assert not self._step(STANDSTILL_HOLD_FRAMES * 2)
    assert self._step(5, camera_hold=True)


class TestSubaruResumeAlert(unittest.TestCase):
  """The screen and the dash tell the driver when openpilot would leave."""
  def setUp(self):
    self.car = SubaruLong()
    self.packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt])
    self._run(STANDSTILL_HOLD_FRAMES * DT_CTRL + 0.1, resume=False)

  def _run(self, seconds, resume=True, eyesight=0, long_active=True):
    """Returns the alerts sent to the dash, 10 per second."""
    parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt], [("ES_LKAS_State", 10)], 0)
    alerts = []
    self.screen = []
    for _ in range(round(seconds / DT_CTRL)):
      self.car.t += round(DT_CTRL * 1e9)
      msg = self.packer.make_can_msg("ES_LKAS_State", 2, {"LKAS_Alert": eyesight})
      self.screen.append(self.car.CI.update([(self.car.t, [CanData(*msg)])]).cruiseState.resumeRequired)
      CC = structs.CarControl(enabled=True, longActive=long_active, orientationNED=[0., PITCH_OFFSET, 0.])
      CC.cruiseControl.resume = resume
      CC.actuators.longControlState = LongCtrlState.stopping
      sent = [CanData(*m) for m in self.car.CI.apply(CC.as_reader(), self.car.t)[1] if m[0] == 0x322]
      if sent:
        parser.update([(self.car.t, sent)])
        alerts.append(parser.vl["ES_LKAS_State"]["LKAS_Alert"])
    return alerts

  def test_one_second_after_half_a_second(self):
    alerts = self._run(5.)
    assert alerts.count(14) == 10
    assert 4 <= alerts.index(14) <= 5
    assert set(alerts[alerts.index(14):][:10]) == {14}  # in one go

  def test_screen_starts_with_the_dash_and_stays(self):
    self._run(5.)
    start = self.screen.index(True)
    assert abs(start * DT_CTRL - 0.5) < 0.05
    assert all(self.screen[start:])

  def test_not_when_openpilot_changes_its_mind(self):
    for _ in range(5):
      assert set(self._run(0.4)) == {0}
      assert not any(self.screen)
      assert set(self._run(0.1, resume=False)) == {0}

  def test_stops_when_the_car_leaves(self):
    assert 14 in self._run(0.8)
    assert set(self._run(1., resume=False, long_active=False)) == {0}
    assert not any(self.screen[2:])
    self._run(2., resume=False)
    assert 14 in self._run(1.)  # and works again at the next stop

  def test_eyesights_alerts_come_first(self):
    for alert in (1, 2, 5, 14, 25):
      self._run(0.1, resume=False)
      assert set(self._run(2., eyesight=alert)[1:]) == {alert}

  def test_screen_follows_eyesight(self):
    self._run(0.5, resume=False, eyesight=14)
    assert all(self.screen[1:])
    self._run(0.5, resume=False, eyesight=25)
    assert not any(self.screen[1:])

  def test_eyesight_alone_while_openpilot_does_not_hold(self):
    assert set(self._run(0.5, resume=False, eyesight=14, long_active=False)[1:]) == {14}
    assert not any(self.screen[2:])

  def test_not_with_stock_acc(self):
    CarInterface = interfaces[CAR.SUBARU_IMPREZA_2020]
    self.car.CP = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, dict.fromkeys(range(7), {}), [], alpha_long=False, is_release=False, docs=False)
    self.car.CI = CarInterface(self.car.CP)
    self.car.CI.update([(0, [])])
    assert set(self._run(3.)) == {0}
    self._run(1., eyesight=14)
    assert not any(self.screen)


class TestSubaruCameraCopies(unittest.TestCase):
  """What EyeSight gets about the car while openpilot controls gas and brakes."""
  def setUp(self):
    self.car = SubaruLong()
    self.tune = LONG_TUNES[CAR.SUBARU_IMPREZA_2020]
    dbc = DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt]
    self.packer = CANPacker(dbc)
    self.parser = CANParser(dbc, [("Throttle", 100), ("Brake_Status", 50)], 2)

  def _step(self, accel=0., v_ego=15., camera_brake=False, camera_throttle=1818, pedal=0, brake_pedal=False, long_active=True, frames=10):
    """Returns every Throttle and Brake_Status the camera got."""
    throttle, brake_status = [], []
    for _ in range(frames):
      self.car.t += round(DT_CTRL * 1e9)
      msgs = [
        self.packer.make_can_msg("Throttle", 0, {"Throttle_Pedal": pedal, "Throttle_Cruise": 99, "Throttle_Combo": pedal or 99, "Engine_RPM": 1500}),
        self.packer.make_can_msg("Brake_Status", 0, {"Brake": brake_pedal, "ES_Brake": not camera_brake}),
        self.packer.make_can_msg("ES_Brake", 2, {"Cruise_Brake_Active": camera_brake}),
        self.packer.make_can_msg("ES_Distance", 2, eyesight_throttle(camera_throttle)),
      ]
      self.car.CI.update([(self.car.t, [CanData(*m) for m in msgs])])
      CC = structs.CarControl(enabled=True, longActive=long_active, orientationNED=[0., PITCH_OFFSET, 0.])
      CC.actuators.accel = accel
      CC.actuators.longControlState = LongCtrlState.pid
      self.car.CI.CS.out.vEgo = v_ego
      self.car.CI.CS.out.aEgo = accel
      self.car.CI.CS.out.standstill = v_ego == 0
      sent = [CanData(*m) for m in self.car.CI.apply(CC.as_reader(), self.car.t)[1] if m[2] == 2]
      self.parser.update([(self.car.t, sent)])
      throttle += [dict(self.parser.vl["Throttle"])] * any(m.address == 0x40 for m in sent)
      brake_status += [dict(self.parser.vl["Brake_Status"])] * any(m.address == 0x13c for m in sent)
    return throttle, brake_status

  def test_rate_and_counters(self):
    self._step()
    throttle, brake_status = self._step(frames=40)
    assert (len(throttle), len(brake_status)) == (40, 20)
    for msgs in (throttle, brake_status):
      assert all((b["COUNTER"] - a["COUNTER"]) % 16 == 1 for a, b in zip(msgs, msgs[1:], strict=False))

  def test_brake_answers_the_camera(self):
    # whatever openpilot does with the brakes, engaged or not
    for long_active in (True, False):
      for accel in (-2., 0.5):
        for camera_brake in (True, False):
          self._step(accel, camera_brake=camera_brake, long_active=long_active)
          assert all(m["ES_Brake"] == camera_brake for m in self._step(accel, camera_brake=camera_brake, long_active=long_active)[1])

  def test_throttle_answers_the_camera(self):
    answers = list(zip(self.tune.throttle_cruise_bp, self.tune.throttle_cruise, strict=True))
    for command, answer in answers + [(8500, answers[-1][1])]:
      self._step(camera_throttle=command)
      for m in self._step(-2., camera_throttle=command)[0]:
        assert m["Throttle_Cruise"] == m["Throttle_Combo"] == answer
        assert m["Engine_RPM"] == 1500

  def test_camera_requests_stay_off_the_car(self):
    for _ in range(2):  # the parser drops the first message
      self.car.t += round(DT_CTRL * 1e9)
      self.car.CI.update([(self.car.t, [CanData(*self.packer.make_can_msg("ES_Distance", 2, {"Cruise_EPB": 1})),
                                        CanData(*self.packer.make_can_msg("ES_Brake", 2, {"AEB_Status": 8, "Brake_Pressure": 300}))])])
    assert self.car.CI.CS.es_distance_msg["Cruise_EPB"] == 1 and self.car.CI.CS.es_brake_msg["AEB_Status"] == 8
    self.car.CI.CS.out.cruiseState.enabled = True
    parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt], [("ES_Distance", 20), ("ES_Brake", 20)], 0)
    CC = structs.CarControl(enabled=True, longActive=True, orientationNED=[0., PITCH_OFFSET, 0.])
    for _ in range(20):
      self.car.t += round(DT_CTRL * 1e9)
      parser.update([(self.car.t, [CanData(*m) for m in self.car.CI.apply(CC.as_reader(), self.car.t)[1] if m[2] == 0])])
    assert parser.vl["ES_Distance"]["Cruise_Throttle"] != 0  # the messages did arrive
    assert parser.vl["ES_Distance"]["Cruise_EPB"] == 0
    assert parser.vl["ES_Brake"]["AEB_Status"] == 0

  def test_driver_pedals_stay_real(self):
    for pedal, brake_pedal in ((0, False), (40, False), (0, True)):
      self._step(pedal=pedal, brake_pedal=brake_pedal)
      throttle, brake_status = self._step(pedal=pedal, brake_pedal=brake_pedal)
      assert all(m["Throttle_Pedal"] == pedal for m in throttle)
      assert all(m["Brake"] == brake_pedal for m in brake_status)
      if pedal:
        assert all(m["Throttle_Combo"] == pedal for m in throttle)


class TestSubaruSetSpeed(unittest.TestCase):
  def test_drives_at_eyesight_speed(self):
    dash = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt]).make_can_msg("ES_DashStatus", 2, {"Cruise_Set_Speed": 50})
    for alpha_long, speed in ((True, 50 / 3.6 - LONG_TUNES[CAR.SUBARU_IMPREZA_2020].set_speed_offset), (False, 50 / 3.6)):
      CarInterface = interfaces[CAR.SUBARU_IMPREZA_2020]
      CI = CarInterface(CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, dict.fromkeys(range(7), {}), [], alpha_long=alpha_long,
                                                is_release=False, docs=False))
      assert CI.update([(0, [])]).cruiseState.speed == 0  # not set yet
      for i in range(1, 3):
        CS = CI.update([(i * round(DT_CTRL * 1e9), [CanData(*dash)])])
      self.assertAlmostEqual(CS.cruiseState.speed, speed, places=4)
      self.assertAlmostEqual(CS.cruiseState.speedCluster, 50 / 3.6, places=4)  # what the screen shows


class TestSubaruEyeSightTakesOver(unittest.TestCase):
  """EyeSight's own gas, brake and rpm go through while the car's cruise is off, and in an emergency."""
  LONG_MSGS = {0x220, 0x221, 0x222}

  def setUp(self):
    self.car = SubaruLong()
    self.packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt])
    self.counter = 0  # EyeSight's
    self._run(cruise=False)

  def _run(self, cruise, seconds=1., dash=None, alert=0, aeb_status=0, brake=0):
    """Returns the counters of openpilot's gas, brake and rpm by address, and what the dash shows."""
    counters: dict[int, list[int]] = {}
    parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt], [("ES_DashStatus", 10), ("ES_LKAS_State", 10)], 0)
    for frame in range(round(seconds / DT_CTRL)):
      self.car.t += round(DT_CTRL * 1e9)
      msgs = [self.packer.make_can_msg("Wheel_Speeds", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), 50.))]
      if frame % 5 == 0:
        self.counter = (self.counter + 1) % 16
        msgs += [
          self.packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": cruise}),
          self.packer.make_can_msg("ES_Brake", 2, {"COUNTER": self.counter, "AEB_Status": aeb_status, "Brake_Pressure": brake}),
          self.packer.make_can_msg("ES_Status", 2, {"COUNTER": self.counter}),
        ]
      if frame % 10 == 0:
        msgs += [
          self.packer.make_can_msg("ES_LKAS_State", 2, {"LKAS_Alert": alert}),
          self.packer.make_can_msg("ES_DashStatus", 2, dash or {}),
        ]
      self.car.CI.update([(self.car.t, [CanData(*m) for m in msgs])])
      CC = structs.CarControl(enabled=cruise, longActive=cruise, orientationNED=[0., PITCH_OFFSET, 0.])
      CC.actuators.accel = 0.5
      CC.actuators.longControlState = LongCtrlState.pid
      can_sends = self.car.CI.apply(CC.as_reader(), self.car.t)[1]
      parser.update([(self.car.t, [CanData(*m) for m in can_sends if m[2] == 0])])
      for addr, dat, _ in can_sends:
        if addr in self.LONG_MSGS:
          counters.setdefault(addr, []).append(dat[1] & 0xF)
    self.dash_alert = parser.vl["ES_LKAS_State"]["LKAS_Alert"]
    return counters, parser.vl["ES_DashStatus"]

  def test_silent_while_cruise_is_off(self):
    assert self._run(cruise=False)[0] == {}
    assert self._run(cruise=True)[0].keys() == self.LONG_MSGS
    assert self._run(cruise=False)[0] == {}

  def test_counters_continue_from_eyesight(self):
    # each time cruise goes on, and all three together
    for i in range(5):
      self._run(cruise=False, seconds=0.5 + i * 0.35)
      last = self.counter
      counters = self._run(cruise=True, seconds=3)[0]
      assert counters.keys() == self.LONG_MSGS
      for sent in counters.values():
        assert (sent[0] - last) % 16 == 2  # the one between is EyeSight's, on its way when cruise went on
        assert all((b - a) % 16 == 1 for a, b in zip(sent, sent[1:], strict=False))
        assert abs((sent[-1] - self.counter + 8) % 16 - 8) <= 1

  def test_counters_do_not_copy_eyesight_while_cruise_is_on(self):
    # copying it would send duplicates and skip numbers, the two aren't in step
    self._run(cruise=True, seconds=0.5)
    last = self._run(cruise=True, seconds=0.5)[0][0x220][-1]
    self.counter += 5
    for sent in self._run(cruise=True)[0].values():
      assert sent == [(last + 1 + i) % 16 for i in range(20)]

  def test_dash_is_eyesights_while_cruise_is_off(self):
    camera = {"Cruise_Fault": 1, "Brake_Lights": 1, "Cruise_State": 3, "LDW_Off": 1, "PCB_Off": 1}
    openpilot = {"Cruise_Fault": 1, "Brake_Lights": 0, "Cruise_State": 0, "LDW_Off": 1, "PCB_Off": 1}
    for cruise, expected in ((False, camera), (True, openpilot), (False, camera)):
      dash = self._run(cruise, dash=camera)[1]
      assert {s: dash[s] for s in expected} == expected

  def test_eyesight_turns_its_warning_lights_on_and_off(self):
    lights = ("PCB_Off", "LDW_Off", "Cruise_Fault")
    for cruise in (False, True):
      for on in ((), ("PCB_Off", "LDW_Off"), lights, ("LDW_Off",), ()):  # working, suspended, faulted, turned off by the driver
        dash = self._run(cruise, dash=dict.fromkeys(on, 1))[1]
        assert dash["COUNTER"] != 0
        assert {s for s in lights if dash[s]} == set(on)

  def test_eyesight_sounds_when_it_stops_and_restarts(self):
    for cruise in (False, True):
      for alert in (24, 25, 26, 0):
        self._run(cruise, alert=alert)
        assert self.dash_alert == alert

  def test_openpilot_does_not_push_against_an_emergency(self):
    pid = self.car.CI.CC.long_pid
    for emergency in ({"alert": 2, "brake": 100}, {"aeb_status": 8, "brake": 300}):
      self._run(cruise=False)
      self._run(cruise=True, seconds=0.5)
      before = pid.i
      assert before > 0  # the car isn't accelerating as asked
      self._run(cruise=True, seconds=2, **emergency)
      assert pid.i <= before + 0.05  # it takes a message to know
      self._run(cruise=True, seconds=2)
      assert pid.i > before + 0.05


class TestSubaruCombinesWithEyeSight(unittest.TestCase):
  """EyeSight's own ACC runs behind openpilot longitudinal: the more cautious of the two drives."""
  INACTIVE = CarControllerParams.THROTTLE_INACTIVE
  ENGINE_BRAKE = CarControllerParams.THROTTLE_ENGINE_BRAKE

  def setUp(self):
    self.car = SubaruLong()
    self.car.CI.CC.combine_with_stock_acc = True
    self.packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020][Bus.pt])
    self._eyesight()  # the parser drops the first messages

  def _eyesight(self, throttle=4000, brake=0, brake_active=None, active=True, soft_disable=False, fault=False):
    self.car.t += round(DT_CTRL * 1e9)
    msgs = [
      self.packer.make_can_msg("ES_Brake", 2, {"Cruise_Activated": active, "Brake_Pressure": brake,
                                                   "Cruise_Brake_Active": brake > 0 if brake_active is None else brake_active}),
      self.packer.make_can_msg("ES_Distance", 2, {**eyesight_throttle(throttle), "Cruise_Soft_Disable": soft_disable, "Cruise_Fault": fault}),
    ]
    self.car.CI.update([(self.car.t, [CanData(*m) for m in msgs])])

  def _step(self, accel, v_ego=15., a_ego=None, long_active=True, seconds=0.05, **eyesight):
    self._eyesight(**eyesight)
    return self.car.step(accel, v_ego, a_ego, long_active=long_active, seconds=seconds)

  def _alone(self, accel, v_ego=15.):
    return SubaruLong().engage(accel, v_ego)

  def _engage(self, accel, v_ego=15., **eyesight):
    self._step(accel, v_ego, long_active=False, **eyesight)
    return self._step(accel, v_ego, **eyesight)

  def test_off_by_default(self):
    assert not SubaruLong().CI.CC.combine_with_stock_acc
    self.car.CI.CC.combine_with_stock_acc = False
    alone = self._alone(0.5)
    self._engage(0.5)
    for eyesight in ({"throttle": 2000}, {"brake": 200}):
      out = self._step(0.5, **eyesight)
      assert out.brake == 0
      self.assertAlmostEqual(out.throttle, alone.throttle, delta=5)
      assert not self.car.CI.CC.limited_by_eyesight

  def test_lower_throttle(self):
    alone = self._alone(0.5)
    out = self._engage(0.5)
    assert (out.throttle, out.brake) == (alone.throttle, 0)
    out = self._step(0.5, throttle=alone.throttle - 200)
    assert out.throttle == alone.throttle - 200 and out.brake == 0 and out.rpm < alone.rpm

  def test_eyesight_never_adds_throttle(self):
    for accel in (-2., -0.3, 0., 0.5):
      for throttle in (5400, 8191, 8192, 9200, 16000):
        assert self._engage(accel, throttle=throttle).throttle == self._alone(accel).throttle
        assert not self.car.CI.CC.limited_by_eyesight

  def test_stays_within_the_limits(self):
    # panda drops any message outside of them, instead of limiting it
    for throttle in (0, 500, 8191, 8192, 16000):
      for brake in (0, 60, 65535):
        self._engage(0.5)
        out = self._step(0.5, throttle=throttle, brake=brake)
        assert CarControllerParams.THROTTLE_MIN <= out.throttle <= CarControllerParams.THROTTLE_MAX_V[-1]
        assert CarControllerParams.BRAKE_MIN <= out.brake <= CarControllerParams.BRAKE_MAX

  def test_stronger_brake(self):
    alone = self._alone(-1.5).brake
    assert self._engage(-1.5, brake=alone - 50).brake == alone
    assert self._step(-1.5, brake=alone + 50).brake == alone + 50
    assert self._step(0.5, brake=60).brake == 60
    assert self._step(0.5, brake=1000).brake == CarControllerParams.BRAKE_MAX
    # the pressure alone isn't a request, it also moves while EyeSight gets ready for AEB
    assert self._step(0.5, brake=200, brake_active=False).brake == 0

  def test_brake_lights(self):
    self._engage(0.5, brake=CarControllerParams.BRAKE_LIGHTS_ON)
    assert self.car.brake_lights

  def test_never_gas_and_brake_together(self):
    # its throttle can still be high when it starts to brake
    assert self._engage(0.5, throttle=4000, brake=20).throttle == self.INACTIVE
    assert self._step(0.5, throttle=self.ENGINE_BRAKE, brake=20).throttle == self.ENGINE_BRAKE
    assert self._step(-1.5, throttle=4000).throttle == self.ENGINE_BRAKE

  def test_starts_again_with_its_throttle(self):
    # it may climb from inactive, openpilot must not jump ahead
    for restart in ({"active": False}, {"soft_disable": True}, {"long_active": False}):
      self._engage(0.5)
      self._step(0.5, throttle=self.INACTIVE, **restart)
      for throttle in (self.INACTIVE, self.INACTIVE + 10, 2000):
        assert self._step(0.5, throttle=throttle).throttle == throttle

  def test_wanting_no_throttle_counts(self):
    # also when it never asks for any, and doesn't brake
    for throttle in (self.INACTIVE, self.ENGINE_BRAKE):
      self._engage(0.5, throttle=throttle)
      assert self._step(0.5, seconds=5, throttle=throttle).throttle == throttle

  def test_ignores_it_while_it_is_not_driving(self):
    alone = self._alone(0.5)
    for off in ({"active": False}, {"soft_disable": True}, {"fault": True}):
      self._engage(0.5)
      out = self._step(0.5, throttle=2000, brake=200, **off)
      self.assertAlmostEqual(out.throttle, alone.throttle, delta=5)
      assert out.brake == 0

  def test_nothing_while_openpilot_is_not_driving(self):
    out = self._step(0.5, long_active=False, throttle=2000, brake=200)
    assert (out.throttle, out.brake) == (self.INACTIVE, 0)

  def test_openpilot_does_not_push_against_it(self):
    self._engage(0.5)
    for eyesight in ({"throttle": 2000}, {"brake": 60}):
      self._step(0.5, **eyesight)
      self._step(0.5, a_ego=-0.5, seconds=5, **eyesight)
      assert self.car.CI.CC.long_pid.i < 0.05
    self._engage(-1.)
    self._step(-1., brake=300)
    self._step(-1., a_ego=-2., seconds=5, brake=300)
    assert self.car.CI.CC.long_pid.i < 0.05
    # on its own it does, also right after EyeSight has stopped
    self._engage(0.5)
    self._step(0.5, throttle=2000)
    self._step(0.5, active=False)
    assert not self.car.CI.CC.limited_by_eyesight
    self._step(0.5, a_ego=0., seconds=2)
    assert self.car.CI.CC.long_pid.i > 0.1


class TestSubaruLongRequests(unittest.TestCase):
  """What the UI shows: both requests as they are, and which one goes to the car."""
  def _run(self, alpha_long=True, combine=True, cruise=True, accel=0.5, throttle=4000, brake=0, aeb_status=0, dash=None, active=None):
    platform = CAR.SUBARU_IMPREZA_2020
    CarInterface = interfaces[platform]
    CI = CarInterface(CarInterface.get_params(platform, dict.fromkeys(range(7), {}), [], alpha_long=alpha_long, is_release=False, docs=False))
    CI.CC.combine_with_stock_acc = combine
    packer = CANPacker(DBC[platform][Bus.pt])
    CI.update([(0, [])])
    self.sent = {}
    for frame in range(1, 101):
      t = frame * round(DT_CTRL * 1e9)
      msgs = [packer.make_can_msg("Wheel_Speeds", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), 50.))]
      if frame % 5 == 0:
        msgs += [
          packer.make_can_msg("CruiseControl", 0, {"Cruise_Activated": cruise}),
          packer.make_can_msg("ES_Brake", 2, {"COUNTER": frame // 5 % 16, "Cruise_Activated": cruise if active is None else active, "AEB_Status": aeb_status,
                                                   "Brake_Pressure": brake, "Cruise_Brake_Active": brake > 0 and not aeb_status}),
          packer.make_can_msg("ES_Distance", 2, eyesight_throttle(throttle)),
          packer.make_can_msg("ES_Status", 2, {"COUNTER": frame // 5 % 16}),
        ]
      if frame % 10 == 0:
        msgs.append(packer.make_can_msg("ES_DashStatus", 2, dash or {}))
      CI.update([(t, [CanData(*m) for m in msgs])])
      CC = structs.CarControl(enabled=cruise, longActive=cruise and alpha_long, orientationNED=[0., PITCH_OFFSET, 0.])
      CC.actuators.accel = accel
      CC.actuators.longControlState = LongCtrlState.pid
      for addr, dat, bus in CI.apply(CC.as_reader(), t)[1]:
        if bus == 0:
          self.sent[addr] = int.from_bytes(dat[2:4], "little")
    return CI.CC.long_requests

  def test_lower_gas_drives(self):
    r = self._run(throttle=5400)
    assert r.source == "openpilot" and r.openpilot.gas > 0 and r.stock.gas == 1 and r.openpilot.brake == r.stock.brake == 0
    r = self._run(throttle=8500)
    assert r.source == "openpilot" and r.stock.gas == 1
    r = self._run(throttle=1900)
    assert r.source == "stock" and 0 < r.stock.gas < r.openpilot.gas

  def test_stronger_brake_drives(self):
    r = self._run(accel=-2., throttle=1818, brake=10)
    assert r.source == "openpilot" and r.openpilot.brake > r.stock.brake > 0 and r.openpilot.gas == r.stock.gas == 0
    r = self._run(accel=-1., throttle=1818, brake=600)
    assert r.source == "stock" and r.stock.brake == 1 and 0 < r.openpilot.brake < 1

  def test_openpilots_request_is_its_own(self):
    # not what is left of it after EyeSight has limited it
    r = self._run(accel=0.5, throttle=3000, brake=20)
    assert r.source == "stock" and r.openpilot.gas > 0 and r.openpilot.brake == 0
    assert self.sent[0x221] & 0x1fff <= CarControllerParams.THROTTLE_INACTIVE

  def test_cruise_off(self):
    for alpha_long in (False, True):
      r = self._run(alpha_long=alpha_long, cruise=False)
      assert r.source == "none" and r.openpilot.gas == r.openpilot.brake == r.stock.gas == r.stock.brake == 0

  def test_only_who_can_drive_is_used(self):
    for alpha_long, combine, used in ((True, True, (True, True)), (True, False, (True, False)), (False, False, (False, True)), (False, True, (False, True))):
      r = self._run(alpha_long=alpha_long, combine=combine, throttle=1900)
      assert (r.openpilot.used, r.stock.used) == used
      assert r.source == ("stock" if used[1] else "openpilot")
      assert (r.openpilot.gas > 0, r.stock.gas > 0) == used

  def test_emergency_with_any_settings(self):
    for settings in ({}, {"combine": False}, {"alpha_long": False}, {"cruise": False}, {"cruise": False, "alpha_long": False}):
      r = self._run(aeb_status=8, brake=300, **settings)
      assert r.source == "stock" and r.stock.brake == 0.5

  def test_eyesight_unavailable(self):
    for cruise in (False, True):
      for dash, unavailable in (({}, False), ({"LDW_Off": 1}, False), ({"PCB_Off": 1, "LDW_Off": 1}, True), ({"Cruise_Fault": 1}, True)):
        r = self._run(cruise=cruise, active=not unavailable and cruise, dash=dash)
        assert r.stockAebUnavailable == unavailable
        if cruise and unavailable:
          assert r.source == "openpilot" and r.stock.gas == r.stock.brake == 0

  def test_empty_without_eyesights_messages(self):
    for platform in (CAR.SUBARU_FORESTER_PREGLOBAL, CAR.SUBARU_FORESTER_HYBRID):
      CC = interfaces[platform](interfaces[platform].get_params(platform, dict.fromkeys(range(7), {}), [], alpha_long=False, is_release=False, docs=False)).CC
      assert not CC.long_requests.openpilot.used and not CC.long_requests.stock.used
