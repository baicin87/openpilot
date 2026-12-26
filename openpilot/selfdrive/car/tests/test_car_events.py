from opendbc.car import DT_CTRL
from opendbc.car.structs import car
from opendbc.car.subaru.values import CAR
from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.car_events import CarEvents, SUBARU_HANDS_OFF_TORQUE

EventName = log.OnroadEvent.EventName
STEER_EVENTS = {EventName.steerPaused, EventName.steerPausedHandsOff, EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent}


class TestSubaruSteerPaused(OpenpilotTestCase):
  def setup_method(self):
    self.car_events = CarEvents(car.CarParams.new_message(brand='subaru', carFingerprint=CAR.SUBARU_IMPREZA_2020))
    self.CS_prev = car.CarState.new_message()

  def _drive(self, seconds, **fields):
    """Steering events on the last frame."""
    CS = car.CarState.new_message(vEgo=5., **fields)
    for _ in range(round(seconds / DT_CTRL)):
      events = self.car_events.update(CS, self.CS_prev, car.CarControl.new_message())
      self.CS_prev = CS
    return STEER_EVENTS & set(events.names)

  def test_hand_on_the_wheel(self):
    assert self._drive(3.0, steerPaused=True, steeringTorque=SUBARU_HANDS_OFF_TORQUE + 1) == {EventName.steerPaused}

  def test_free_wheel(self):
    assert self._drive(0.4, steerPaused=True) == {EventName.steerPaused}
    assert self._drive(0.2, steerPaused=True) == {EventName.steerPausedHandsOff}
    assert self._drive(0.1, steerPaused=True, steeringTorque=SUBARU_HANDS_OFF_TORQUE + 1) == {EventName.steerPaused}
    assert self._drive(0.1) == set()

  def test_eps_fault_keeps_the_stock_alert(self):
    self._drive(2.0)
    assert self._drive(0.1, steerFaultTemporary=True, steeringAngleDeg=100.) == {EventName.steerTempUnavailable}


class TestSubaruResumeRequired(OpenpilotTestCase):
  def _alert(self, long, standstill, wants_to_leave):
    CP = car.CarParams.new_message(brand='subaru', carFingerprint=CAR.SUBARU_IMPREZA_2020, openpilotLongitudinalControl=long)
    CS = car.CarState.new_message(standstill=True, cruiseState={'standstill': standstill})
    CC = car.CarControl.new_message(cruiseControl={'resume': wants_to_leave})
    return EventName.resumeRequired in CarEvents(CP).update(CS, CS, CC).names

  def test_only_when_openpilot_waits_for_the_driver(self):
    assert self._alert(True, True, True)
    assert not self._alert(True, True, False)
    assert not self._alert(True, False, True)
    assert not self._alert(False, True, True)  # stock ACC has its own message on the dash
