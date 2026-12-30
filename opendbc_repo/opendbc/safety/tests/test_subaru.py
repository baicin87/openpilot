#!/usr/bin/env python3
import enum
import unittest

import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from functools import partial


class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  BodyInfo          = 0x3ac
  ES_LKAS           = 0x122
  ES_Brake          = 0x220
  ES_Distance       = 0x221
  ES_Status         = 0x222
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323


SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_LKAS,           SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def long_tx_msgs():
  return [[SubaruMsg.ES_Brake,          SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Status,         SUBARU_MAIN_BUS],
          [SubaruMsg.Brake_Status,      SUBARU_CAM_BUS],
          [SubaruMsg.Throttle,          SUBARU_CAM_BUS]]


def fwd_blacklisted_addr():
  return {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest, common.VehicleSpeedSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed * CV.MS_TO_KPH for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _light_brake_msg(self, brake):
    values = {"BRAKE": brake}
    return self.packer.make_can_msg_safety("BodyInfo", SUBARU_MAIN_BUS, values)

  def test_light_touch_counts_as_braking(self):
    self.test_prev_user_brake(self._light_brake_msg, self.safety.get_brake_pressed_prev)
    self._rx(self._light_brake_msg(0))
    self.test_allow_user_brake_at_zero_speed(self._light_brake_msg, self.safety.get_brake_pressed_prev)
    self.test_not_allow_user_brake_when_moving(self._light_brake_msg, self.safety.get_brake_pressed_prev)

  def test_brake_is_released_when_both_signals_are(self):
    for firm in (False, True):
      for light in (False, True):
        for msgs in ((self._user_brake_msg(firm), self._light_brake_msg(light)), (self._light_brake_msg(light), self._user_brake_msg(firm))):
          for msg in msgs:
            self._rx(msg)
          self.assertEqual(firm or light, self.safety.get_brake_pressed_prev())

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0, high_bits=1):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle, "Signal2": high_bits}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)
      for high_bits in range(8):
        self.assertEqual(cancel and high_bits == 1, self._tx(self._cancel_msg(cancel, self.INACTIVE_GAS, high_bits)))


class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)


class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)


class TestSubaruGen1LongitudinalSafety(TestSubaruTorqueSafetyBase, common.LongitudinalGasBrakeSafetyTest):
  SAFETY_PARAM = SubaruSafetyFlags.LONG

  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_Brake, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_Distance),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                            SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment],
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}

  PEDAL_HISTORY = 10

  MIN_GAS = 808
  MAX_GAS = 2600  # at a standstill, where the generic gas test runs
  MAX_GAS_LOOKUP = [0., 2.8, 7.], [2600, 2800, 3400]
  MAX_POSSIBLE_GAS = 2**13 - 1

  MAX_BRAKE = 600
  MAX_POSSIBLE_BRAKE = 2**16 - 1

  MIN_RPM = 0
  MAX_RPM = 3600
  MAX_POSSIBLE_RPM = 2**13 - 1

  def setUp(self):
    super().setUp()
    self.copy_packer = common.CANPackerSafety(self.DBC)  # its own counters, the copies are not the car's messages
    self.eyesight_packer = common.CANPackerSafety(self.DBC)

  def _send_gas_msg(self, gas, high_bits=1):
    return self.packer.make_can_msg_safety("ES_Distance", SUBARU_MAIN_BUS, {"Cruise_Throttle": gas, "Signal2": high_bits})

  def _send_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("ES_Brake", SUBARU_MAIN_BUS, {"Brake_Pressure": brake})

  def _send_rpm_msg(self, rpm):
    return self.packer.make_can_msg_safety("ES_Status", SUBARU_MAIN_BUS, {"Cruise_RPM": rpm})

  def _set_speed(self, speed):
    for _ in range(common.MAX_SAMPLE_VALS):
      self._rx(self._speed_msg(speed))

  def test_gas_limit_follows_speed(self):
    self.safety.set_controls_allowed(True)
    # both ways, the limit has to come back down when slowing
    for speed in [*np.arange(0, 40, 0.5), *np.arange(40, 0, -0.5)]:
      self._set_speed(speed)
      max_gas = np.interp(speed, *self.MAX_GAS_LOOKUP)
      # the wheel speed's resolution is worth up to 3 counts
      self.assertTrue(self._tx(self._send_gas_msg(int(max_gas) - 3)), speed)
      self.assertFalse(self._tx(self._send_gas_msg(int(max_gas) + 4)), speed)

  def test_gas_limit_needs_controls_at_any_speed(self):
    for speed in (0, 5, 30):
      self._set_speed(speed)
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))
      self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS)))

  def test_no_gas_through_the_high_bits(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for gas in (self.MIN_GAS, self.INACTIVE_GAS, self.MAX_GAS):
        allowed = controls_allowed or gas == self.INACTIVE_GAS
        for high_bits in range(8):
          self.assertEqual(allowed and high_bits == 1, self._tx(self._send_gas_msg(gas, high_bits)), (gas, high_bits))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, self.MIN_RPM, self.MAX_RPM, 0, self.MAX_POSSIBLE_RPM, 1)

  def test_no_parking_brake(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for epb in (0, 1):
        msg = self.packer.make_can_msg_safety("ES_Distance", SUBARU_MAIN_BUS, {"Cruise_Throttle": self.INACTIVE_GAS, "Signal2": 1, "Cruise_EPB": epb})
        self.assertEqual(not epb, self._tx(msg))

  def _brake_copy_msg(self, brake, es_brake):
    return self.copy_packer.make_can_msg_safety("Brake_Status", SUBARU_CAM_BUS, {"Brake": brake, "ES_Brake": es_brake})

  def _throttle_copy_msg(self, pedal, throttle_cruise=0):
    return self.copy_packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS,
                                           {"Throttle_Pedal": pedal, "Throttle_Cruise": throttle_cruise})

  def test_brake_copy_keeps_the_real_pedal(self):
    for controls_allowed in (True, False):
      for pedal in (0, 1):
        for _ in range(self.PEDAL_HISTORY):
          self._rx(self._user_brake_msg(pedal))
        self.safety.set_controls_allowed(controls_allowed)
        for es_brake in (0, 1):
          self.assertTrue(self._tx(self._brake_copy_msg(pedal, es_brake)))
          self.assertFalse(self._tx(self._brake_copy_msg(1 - pedal, es_brake)))

  def test_brake_copy_ignores_a_light_touch(self):
    # Brake_Status doesn't report it, so its copy can't either
    for _ in range(self.PEDAL_HISTORY):
      self._rx(self._user_brake_msg(0))
      self._rx(self._light_brake_msg(1))
    self.assertTrue(self._tx(self._brake_copy_msg(0, 0)))
    self.assertFalse(self._tx(self._brake_copy_msg(1, 0)))

  def test_throttle_copy_keeps_the_real_pedal(self):
    for speed, controls_allowed in ((0, True), (0, False), (10, True), (10, False)):
      self._set_speed(speed)
      for pedal in (0, 30, 255):
        for _ in range(self.PEDAL_HISTORY):
          self._rx(self._user_gas_msg(pedal))
        self.safety.set_controls_allowed(controls_allowed)
        for sent in range(256):
          self.assertEqual(sent == pedal, self._tx(self._throttle_copy_msg(sent, 40)), (sent, pedal))

  def test_copies_can_be_a_few_messages_behind(self):
    self._set_speed(10)
    for _ in range(self.PEDAL_HISTORY):
      self._rx(self._user_gas_msg(0))
      self._rx(self._user_brake_msg(0))
    self._rx(self._user_brake_msg(1))
    for i in range(1, self.PEDAL_HISTORY):
      self._rx(self._user_gas_msg(10 * i))
      self._rx(self._user_brake_msg(1))
      if i < self.PEDAL_HISTORY - 1:
        self.assertTrue(self._tx(self._brake_copy_msg(0, 0)), i)
      self.assertTrue(self._tx(self._throttle_copy_msg(0)), i)
    self.assertFalse(self._tx(self._brake_copy_msg(0, 0)))
    self._rx(self._user_gas_msg(100))
    self.assertFalse(self._tx(self._throttle_copy_msg(0)))
    self.assertTrue(self._tx(self._throttle_copy_msg(10)))

  def _eyesight(self, brake=0, aeb_status=0, alert=None, alert_msg=0, cruise=None):
    """One group of EyeSight's messages, in its order. Returns which ones reached the car: like panda, forward first, then read."""
    if cruise is not None:
      self._rx(self._pcm_status_msg(cruise))
    if alert is not None:
      self.assertTrue(self._rx(self.eyesight_packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS,
                                                                       {"LKAS_Alert": alert, "LKAS_Alert_Msg": alert_msg})))
    forwarded = []
    for name, values in (("ES_Brake", {"Brake_Pressure": brake, "AEB_Status": aeb_status}), ("ES_Distance", {}), ("ES_Status", {})):
      msg = self.eyesight_packer.make_can_msg_safety(name, SUBARU_CAM_BUS, values)
      forwarded.append(self.safety.safety_fwd_hook(SUBARU_CAM_BUS, msg.addr) == SUBARU_MAIN_BUS)
      self.assertTrue(self._rx(msg))
    self.assertEqual(1, len(set(forwarded)), "the car got a mix of EyeSight's and openpilot's")
    return forwarded[0]

  def _openpilot_allowed(self, brake=0):
    """Whether panda takes openpilot's gas, brake and rpm: always the opposite of EyeSight's going through."""
    allowed = {self._tx(self._send_brake_msg(brake)), self._tx(self._send_gas_msg(self.INACTIVE_GAS)), self._tx(self._send_rpm_msg(self.MIN_RPM))}
    self.assertEqual(1, len(allowed))
    allowed = allowed.pop()
    for addr in (SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status):
      self.assertEqual(-1 if allowed else SUBARU_MAIN_BUS, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, addr))
    return allowed

  def _engage(self, openpilot_brake=0):
    self._eyesight(alert=0, cruise=True)
    self.assertTrue(self._openpilot_allowed(openpilot_brake))

  def test_eyesight_drives_while_cruise_is_off(self):
    self._eyesight(cruise=False)
    for controls_allowed in (True, False):  # panda looks at the car's cruise, not at openpilot
      self.safety.set_controls_allowed(controls_allowed)
      for brake, aeb_status in ((0, 0), (100, 0), (65535, 8)):
        self.assertTrue(self._eyesight(brake=brake, aeb_status=aeb_status))
        self.assertFalse(self._openpilot_allowed())

  def test_openpilot_drives_while_cruise_is_on(self):
    self._eyesight(cruise=False)
    # the group on its way when cruise changes still belongs to the one who was driving
    self.assertTrue(self._eyesight(cruise=True))
    self.assertFalse(self._eyesight())
    self.assertTrue(self._openpilot_allowed())
    # also after openpilot disengages: it still has to send the cancel request
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._eyesight())
    self.assertTrue(self._openpilot_allowed())
    self.assertFalse(self._eyesight(cruise=False))
    self.assertTrue(self._eyesight())

  def test_acc_braking_is_not_an_emergency(self):
    self._engage()
    for brake in (1, 100, self.MAX_BRAKE, 65535):
      for alert in (0, 9, 25):
        self._eyesight(brake=brake, alert=alert)
        self.assertTrue(self._openpilot_allowed())

  def test_emergency(self):
    for emergency in ({"alert": 1}, {"alert": 2}, {"alert": 5}, {"alert": 0, "alert_msg": 6}, {"aeb_status": 4}, {"aeb_status": 8}, {"aeb_status": 12}):
      with self.subTest(emergency=emergency):
        self._engage(openpilot_brake=100)
        # an emergency without braking, or with less than openpilot's, changes nothing
        for brake in (0, 99):
          self._eyesight(brake=brake, **emergency)
          self.assertTrue(self._openpilot_allowed(100))

        self._eyesight(brake=100, **emergency)
        self.assertFalse(self._openpilot_allowed(100))
        # panda doesn't limit it, it's the car's own
        self.assertTrue(self._eyesight(brake=65535, **emergency))
        # no going back and forth while it lasts
        self.assertTrue(self._eyesight(brake=0, **emergency))
        self.assertFalse(self._openpilot_allowed(100))
        # nor a sudden release when it ends
        self._eyesight(brake=101, alert=0)
        self.assertFalse(self._openpilot_allowed(100))
        self._eyesight(brake=100)
        self.assertTrue(self._openpilot_allowed(100))

  def test_warning_without_braking(self):
    self._engage(openpilot_brake=0)
    self._eyesight(brake=0, alert=2)
    self.assertTrue(self._openpilot_allowed(0))
    self._eyesight(brake=1)
    self.assertFalse(self._openpilot_allowed(0))

  def test_emergency_goes_on_when_the_driver_brakes(self):
    self._engage()
    self._eyesight(brake=300, alert=2)
    self.assertTrue(self._eyesight(brake=300, cruise=False))
    self.assertTrue(self._eyesight(brake=80, aeb_status=8, alert=0))

  def test_refused_brake_does_not_hold_back_an_emergency(self):
    for controls_allowed, brake in ((True, self.MAX_BRAKE + 1), (False, 500)):
      self._engage()
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(self._send_brake_msg(brake)))
      self._eyesight(brake=50, aeb_status=8)
      self.assertTrue(self._eyesight(brake=50, aeb_status=8))
      self._eyesight()

  def test_openpilot_never_claims_an_emergency(self):
    self._engage()
    for aeb_status in range(16):
      msg = self.packer.make_can_msg_safety("ES_Brake", SUBARU_MAIN_BUS, {"Brake_Pressure": 100, "AEB_Status": aeb_status})
      self.assertEqual(aeb_status == 0, self._tx(msg))

  def test_only_gas_brake_and_rpm_go_through(self):
    self._eyesight(cruise=False)
    self._eyesight()
    for addr in (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment):
      self.assertEqual(-1, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, addr))
    for addr in (SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status):
      self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, addr))


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 40
  MAX_RATE_DOWN = 40
  MAX_TORQUE_LOOKUP = [0], [1000]


class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)


class TestSubaruGen2IgnoresLongitudinal(TestSubaruGen2TorqueStockLongitudinalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG


if __name__ == "__main__":
  unittest.main()
