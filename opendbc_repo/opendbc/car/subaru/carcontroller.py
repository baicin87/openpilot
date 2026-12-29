import math
from collections import deque

import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.common.pid import PIDController
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN, CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import DBC, GLOBAL_ES_ADDR, LONG_TUNES, CanBus, CarControllerParams, SubaruFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState

# With no hand on the wheel, the EPS faults once the wheel turns about 20 deg within a second of unbroken steer request.
# A single message without the request restarts that second.
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_RATE_FRAMES = 14  # tx control frames needed before torque can be cut
MAX_STEER_ANGLE_CHANGE = 14  # deg, leaves room for the messages a cut has to wait
STEER_ANGLE_CHANGE_WINDOW = 1.0  # s

# Below 50 km/h, the EPS faults about 0.15 s after the wheel passes 90 deg with a light hand on it (driver torque under 72),
# and refuses to steer for several seconds. Pause steering just before that, until the wheel comes back.
# Pause once per turn: toggling the request there can cause a permanent fault.
STEER_PAUSE_ANGLE = 88  # deg
STEER_RESUME_ANGLE = 84  # deg
STEER_PAUSE_MAX_SPEED = 50  # km/h
STEER_PAUSE_MAX_DRIVER_TORQUE = 120

# openpilot's pitch reads this much more than the road's slope from GPS altitude, after calibration.
# Measured on this car (0.015 to 0.025 over 5 drives), check it again if the device is remounted.
PITCH_OFFSET = 0.02  # rad
MAX_PITCH_COMPENSATION = 1.5  # m/s^2

# EyeSight closes the throttle completely and starts braking around -0.4 m/s^2, slope included.
# Two thresholds, so that a request in between doesn't make the brakes and their lights flicker.
BRAKE_ON_ACCEL = -0.4  # m/s^2
BRAKE_OFF_ACCEL = -0.25  # m/s^2

# At a crawl the transmission pushes the car forward, so gentle requests need more brake than the tune's table.
# Not when openpilot asks to go. Again two thresholds, an undecided request must not release the brakes.
CREEP_BRAKE_ACCEL = [-1.4, -0.5]  # m/s^2, stronger requests stop the car without it
CREEP_BRAKE_ON_ACCEL = [-0.2, 0.]  # m/s^2
CREEP_BRAKE_OFF_ACCEL = [0.1, 0.3]  # m/s^2

THROTTLE_MAX_SPEED_MARGIN = 0.2  # m/s, panda reads up to 0.08 less than vEgo in the logs

# These don't have the messages, or have EyeSight turned off
NO_LONG_REQUESTS = SubaruFlags.PREGLOBAL | SubaruFlags.HYBRID | SubaruFlags.DISABLE_EYESIGHT

LONG_STEP = 5  # frames between longitudinal commands, 20 Hz like EyeSight
ACCEL_PID_UNWIND = 0.03 * DT_CTRL * LONG_STEP  # m/s^2 per command, same rate as toyota

# Like stock ACC, which goes into Hold after about 1.5 s: past that, only the driver makes the car leave, with gas or RES
STANDSTILL_HOLD_FRAMES = round(1.5 / DT_CTRL)

# Then the screen and the dash tell the driver when openpilot would leave. Not at once, the plan can change its mind.
# The dash beeps, and shows it for 1 s like EyeSight's own alert
RESUME_ALERT_START = round(0.5 / DT_CTRL)
RESUME_ALERT_END = RESUME_ALERT_START + round(1. / DT_CTRL)

# EyeSight's own ACC stays on behind openpilot longitudinal, and it faults until the next ignition once the brake module
# hasn't echoed its brake request for 0.4 s, AEB included. With stock ACC the two never differ for more than 0.1 s.
# So it gets copies of the car's messages, with the response its own commands would have had. The driver's pedals stay real.
BRAKE_STATUS_STEP = 2  # frames, 50 Hz like the car's. Throttle is sent every frame


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0

    self.cruise_button_prev = 0
    self.steer_rate_counter = 0
    self.steer_paused = False

    self.p = CarControllerParams(CP)
    self.steer_angles = deque(maxlen=round(STEER_ANGLE_CHANGE_WINDOW / (DT_CTRL * self.p.STEER_STEP)))
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

    self.long_tune = LONG_TUNES.get(CP.carFingerprint)
    self.pitch = FirstOrderFilter(PITCH_OFFSET, 0.5, DT_CTRL)
    self.a_ego = FirstOrderFilter(0., 0.25, DT_CTRL * LONG_STEP)
    # same gains as toyota TSS2
    self.long_pid = PIDController(0., ([2., 5.], [0.5, 0.25]), k_f=1., pos_limit=ACCEL_MAX, neg_limit=ACCEL_MIN,
                                  rate=1 / (DT_CTRL * LONG_STEP))
    self.braking = False
    self.cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
    self.cruise_rpm = CarControllerParams.RPM_MIN
    self.cruise_brake = CarControllerParams.BRAKE_MIN
    self.brake_lights = False
    self.limited_by_eyesight = False
    self.stopped_frames = 0
    self.standstill_hold = False
    self.resume_frames = 0
    self.resume_required = False
    self.eyesight_drives = True
    self.last_eyesight_counter = -1
    self.op_counter = 0

  def update_steer_paused(self, lat_active, CS):
    angle = abs(CS.vdc_steering_angle)
    if not lat_active or angle < STEER_RESUME_ANGLE or CS.vdc_speed_kph >= STEER_PAUSE_MAX_SPEED:
      self.steer_paused = False
    elif angle >= STEER_PAUSE_ANGLE and abs(CS.out.steeringTorque) < STEER_PAUSE_MAX_DRIVER_TORQUE:
      self.steer_paused = True

  def compute_creep_compensation(self, accel, v_ego):
    """What the brakes have to overcome on top of the request at a crawl, like ford/carcontroller.py."""
    creep_accel = np.interp(v_ego, self.long_tune.creep_speed_bp, self.long_tune.creep_accel)
    release = CREEP_BRAKE_OFF_ACCEL if self.braking else CREEP_BRAKE_ON_ACCEL
    return float(creep_accel * np.interp(accel, CREEP_BRAKE_ACCEL + release, [0., 1., 1., 0.]))

  def update_braking(self, net_accel):
    if net_accel < BRAKE_ON_ACCEL:
      self.braking = True
    elif net_accel > BRAKE_OFF_ACCEL:
      self.braking = False

  def compute_throttle(self, accel, v_ego):
    if self.braking:
      return CarControllerParams.THROTTLE_ENGINE_BRAKE

    hold = np.interp(v_ego, self.long_tune.speed_bp, self.long_tune.throttle_hold)
    gain = np.interp(v_ego, self.long_tune.speed_bp, self.long_tune.throttle_gain)
    return max(hold + gain * accel, CarControllerParams.THROTTLE_INACTIVE)

  def correct_accel(self, accel, state, CS):
    """Add what the car has been missing from the requested acceleration, like toyota/carcontroller.py."""
    # compare with where the acceleration is heading: the car answers late, and would overshoot
    a_ego_prev = self.a_ego.x
    self.a_ego.update(CS.out.aEgo)
    j_ego = (self.a_ego.x - a_ego_prev) / (DT_CTRL * LONG_STEP)
    error = accel - (CS.out.aEgo + j_ego * float(np.interp(CS.out.vEgo, [2., 5.], [0.25, 0.5])))

    if state != LongCtrlState.pid:
      # a car that isn't stopped yet still needs the brake added so far
      if CS.out.standstill:
        self.long_pid.reset()
      return accel + min(self.long_pid.i, 0.)

    # slowly forget large temporary errors
    self.long_pid.i -= ACCEL_PID_UNWIND * float(np.sign(self.long_pid.i))
    # don't ask for more of what is already at its limit
    at_limit = (error > 0 and (self.limited_by_eyesight or CS.out.stockFcw or CS.out.stockAeb or self.cruise_throttle >= self.throttle_max(CS.out.vEgo))) or \
               (error < 0 and self.cruise_brake >= CarControllerParams.BRAKE_MAX)
    return float(self.long_pid.update(error, speed=CS.out.vEgo, feedforward=accel, freeze_integrator=at_limit or CS.out.standstill))

  @staticmethod
  def throttle_max(v_ego):
    return int(np.interp(v_ego - THROTTLE_MAX_SPEED_MARGIN, CarControllerParams.THROTTLE_MAX_BP, CarControllerParams.THROTTLE_MAX_V))

  def compute_net_accel(self, accel):
    """What the engine and brakes have to provide: the request plus what gravity takes away on this slope."""
    accel_due_to_pitch = math.sin(self.pitch.x - PITCH_OFFSET) * ACCELERATION_DUE_TO_GRAVITY
    return accel + float(np.clip(accel_due_to_pitch, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))

  def compute_rpm(self, throttle, v_ego):
    tune = self.long_tune
    throttle = max(throttle, CarControllerParams.THROTTLE_INACTIVE)  # EyeSight doesn't lower it any further when braking
    return max(tune.rpm_offset + tune.rpm_per_speed * v_ego + tune.rpm_per_throttle * throttle, tune.rpm_idle)

  def combine_with_eyesight(self, CS):
    """EyeSight's own ACC is a second opinion, the more cautious of the two drives: the stronger brake and the lower throttle."""
    self.limited_by_eyesight = False
    # it also stops by itself in very tight turns, for a moment
    if not CS.es_brake_msg["Cruise_Activated"] or CS.es_distance_msg["Cruise_Soft_Disable"] or CS.es_distance_msg["Cruise_Fault"]:
      return

    eyesight_throttle = max(int(CS.es_distance_msg["Cruise_Throttle"]), CarControllerParams.THROTTLE_MIN)
    eyesight_brake = min(int(CS.es_brake_msg["Brake_Pressure"]), CarControllerParams.BRAKE_MAX) if CS.es_brake_msg["Cruise_Brake_Active"] else 0

    # from its first message: it may start again from inactive and climb, but it may also want no throttle, and the two look the same
    throttle, brake = min(self.cruise_throttle, eyesight_throttle), max(self.cruise_brake, eyesight_brake)
    if brake > 0:
      throttle = min(throttle, CarControllerParams.THROTTLE_INACTIVE)  # its throttle can take a second to come down

    self.limited_by_eyesight = throttle < self.cruise_throttle or brake > self.cruise_brake
    self.cruise_throttle, self.cruise_brake = throttle, brake

  def update_long_requests(self, CC, CS, op_throttle, op_brake):
    """What openpilot and EyeSight ask for and which of the two goes to the car, as it is: nothing here changes what is sent."""
    def gas(throttle):
      return float(np.clip((throttle - CarControllerParams.THROTTLE_INACTIVE) /
                           (CarControllerParams.THROTTLE_MAX_V[-1] - CarControllerParams.THROTTLE_INACTIVE), 0., 1.))

    requests = structs.CarOutput.LongRequests.new_message()
    requests.stockAebUnavailable = bool(CS.es_dashstatus_msg["PCB_Off"] or CS.es_dashstatus_msg["Cruise_Fault"])
    requests.openpilot.used = self.CP.openpilotLongitudinalControl
    requests.stock.used = self.combine_with_stock_acc or not self.CP.openpilotLongitudinalControl

    if self.CP.openpilotLongitudinalControl and CC.longActive:
      requests.source = "stock" if self.limited_by_eyesight else "openpilot"
      requests.openpilot.gas = gas(op_throttle)
      requests.openpilot.brake = op_brake / CarControllerParams.BRAKE_MAX
    elif not self.CP.openpilotLongitudinalControl and CS.out.cruiseState.enabled:
      requests.source = "stock"

    eyesight_brake = min(CS.es_brake_msg["Brake_Pressure"] / CarControllerParams.BRAKE_MAX, 1.)
    if (CS.out.stockAeb or CS.out.stockFcw) and eyesight_brake > 0 and CS.es_brake_msg["Brake_Pressure"] >= op_brake:
      requests.source = "stock"  # like panda, an emergency goes to the car with any settings, even with cruise off
      requests.stock.brake = eyesight_brake
    elif requests.stock.used and requests.source != "none" and CS.es_brake_msg["Cruise_Activated"]:
      requests.stock.gas = gas(CS.es_distance_msg["Cruise_Throttle"])
      requests.stock.brake = eyesight_brake if CS.es_brake_msg["Cruise_Brake_Active"] else 0.
    self.long_requests = requests

  def update_standstill_hold(self, CC, CS):
    # the driver's gas pauses openpilot longitudinal
    if not CC.longActive or CS.resume_button:
      self.stopped_frames = 0
      self.standstill_hold = False
    elif not self.standstill_hold:
      stopped = CS.out.standstill and CC.actuators.longControlState == LongCtrlState.stopping
      self.stopped_frames = self.stopped_frames + 1 if stopped else 0
      self.standstill_hold = self.stopped_frames >= STANDSTILL_HOLD_FRAMES

  def update_resume_required(self, CC, CS):
    self.resume_frames = self.resume_frames + 1 if CC.cruiseControl.resume else 0
    eyesight_would_leave = CS.es_lkas_state_msg["LKAS_Alert"] == subarucan.LEAD_DEPARTED_ALERT
    self.resume_required = self.standstill_hold and (self.resume_frames >= RESUME_ALERT_START or eyesight_would_leave)

  def update_eyesight_drives(self, CS):
    """While the car's cruise is off, panda lets EyeSight's own gas, brake and rpm through instead of openpilot's."""
    counter = int(CS.es_status_msg["COUNTER"])
    if counter == self.last_eyesight_counter:
      return
    self.last_eyesight_counter = counter

    # carry on from its counter, so that the car sees no jump when openpilot takes over, nor when EyeSight does in an emergency
    if self.eyesight_drives:
      self.op_counter = counter + 1
    # like panda, only change after the last message of EyeSight's group
    self.eyesight_drives = not CS.out.cruiseState.enabled

  def create_camera_copies(self, CS):
    can_sends = []

    if self.frame % BRAKE_STATUS_STEP == 0:
      can_sends.append(subarucan.create_brake_status_copy(self.packer, self.frame // BRAKE_STATUS_STEP, CS.brake_status_msg,
                                                           CS.es_brake_msg["Cruise_Brake_Active"]))

    throttle_cruise = int(round(np.interp(CS.es_distance_msg["Cruise_Throttle"], self.long_tune.throttle_cruise_bp, self.long_tune.throttle_cruise)))
    can_sends.append(subarucan.create_throttle_copy(self.packer, self.frame, CS.throttle_msg, throttle_cruise))
    return can_sends

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    # *** steering ***
    if (self.frame % self.p.STEER_STEP) == 0:
      apply_torque = int(round(actuators.torque * self.p.STEER_MAX))

      # limits due to driver torque

      new_torque = int(round(apply_torque))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.p)

      if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
        self.update_steer_paused(CC.latActive, CS)

      lat_active = CC.latActive and not self.steer_paused
      if not lat_active:
        apply_torque = 0

      if self.CP.flags & SubaruFlags.PREGLOBAL:
        can_sends.append(subarucan.create_preglobal_steering_control(self.packer, self.frame // self.p.STEER_STEP, apply_torque, CC.latActive))
      else:
        apply_steer_req = lat_active

        if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
          # Steering rate fault prevention
          self.steer_angles.append(CS.out.steeringAngleDeg)
          turning_too_fast = abs(CS.out.steeringRateDeg) > MAX_STEER_RATE or \
                             abs(CS.out.steeringAngleDeg - self.steer_angles[0]) > MAX_STEER_ANGLE_CHANGE
          self.steer_rate_counter, apply_steer_req = \
            common_fault_avoidance(turning_too_fast, apply_steer_req, self.steer_rate_counter, MAX_STEER_RATE_FRAMES // self.p.STEER_STEP)
          if not apply_steer_req:
            self.steer_angles.clear()

        can_sends.append(subarucan.create_steering_control(self.packer, apply_torque, apply_steer_req))

      self.apply_torque_last = apply_torque

    # *** longitudinal ***
    if len(CC.orientationNED) == 3:
      self.pitch.update(CC.orientationNED[1])

    if self.CP.openpilotLongitudinalControl:
      self.update_standstill_hold(CC, CS)
      self.update_resume_required(CC, CS)
      self.update_eyesight_drives(CS)

    op_throttle, op_brake = CarControllerParams.THROTTLE_INACTIVE, CarControllerParams.BRAKE_MIN
    if self.CP.openpilotLongitudinalControl and self.frame % LONG_STEP == 0:
      if CC.longActive:
        accel = self.correct_accel(actuators.accel, actuators.longControlState, CS)
        net_accel = self.compute_net_accel(accel)
        if actuators.longControlState == LongCtrlState.stopping:
          net_accel = min(net_accel, accel)  # an uphill doesn't take brake away from a stopped car
        net_accel -= self.compute_creep_compensation(actuators.accel, CS.out.vEgo)
        self.update_braking(net_accel)
        apply_throttle = int(round(self.compute_throttle(net_accel, CS.out.vEgo)))
        apply_brake = int(round(np.interp(net_accel, self.long_tune.brake_bp, self.long_tune.brake))) if self.braking else 0

        # limit min and max values
        self.cruise_throttle = int(np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, self.throttle_max(CS.out.vEgo)))
        self.cruise_brake = int(np.clip(apply_brake, CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX))
        op_throttle, op_brake = self.cruise_throttle, self.cruise_brake
        if self.combine_with_stock_acc:
          self.combine_with_eyesight(CS)
        apply_rpm = int(round(self.compute_rpm(self.cruise_throttle, CS.out.vEgo)))
        self.cruise_rpm = int(np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX))
      else:
        self.long_pid.reset()
        self.a_ego.x = CS.out.aEgo
        self.braking = False
        self.limited_by_eyesight = False
        self.cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
        self.cruise_rpm = CarControllerParams.RPM_MIN
        self.cruise_brake = CarControllerParams.BRAKE_MIN

      lights_threshold = CarControllerParams.BRAKE_LIGHTS_OFF if self.brake_lights else CarControllerParams.BRAKE_LIGHTS_ON
      self.brake_lights = self.cruise_brake >= lights_threshold

    if self.frame % LONG_STEP == 0 and not self.CP.flags & NO_LONG_REQUESTS:
      self.update_long_requests(CC, CS, op_throttle, op_brake)

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      if self.frame % 5 == 0:
        # 1 = main, 2 = set shallow, 3 = set deep, 4 = resume shallow, 5 = resume deep
        # disengage ACC when OP is disengaged
        if pcm_cancel_cmd:
          cruise_button = 1
        # turn main on if off and past start-up state
        elif not CS.out.cruiseState.available and CS.ready:
          cruise_button = 1
        else:
          cruise_button = CS.cruise_button

        # unstick previous mocked button press
        if cruise_button == 1 and self.cruise_button_prev == 1:
          cruise_button = 0
        self.cruise_button_prev = cruise_button

        can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg))

    else:
      if self.frame % 10 == 0:
        can_sends.append(subarucan.create_es_dashstatus(self.packer, self.frame // 10, CS.es_dashstatus_msg, CC.enabled,
                                                        self.CP.openpilotLongitudinalControl and not self.eyesight_drives, CC.longActive,
                                                        hud_control.leadVisible, CS.brake_lights))

        can_sends.append(subarucan.create_es_lkas_state(self.packer, self.frame // 10, CS.es_lkas_state_msg, CC.enabled, hud_control.visualAlert,
                                                        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                        hud_control.leftLaneDepart, hud_control.rightLaneDepart,
                                                        RESUME_ALERT_START <= self.resume_frames < RESUME_ALERT_END))

        if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
          can_sends.append(subarucan.create_es_infotainment(self.packer, self.frame // 10, CS.es_infotainment_msg, hud_control.visualAlert))

      if self.CP.openpilotLongitudinalControl:
        if self.frame % LONG_STEP == 0 and not self.eyesight_drives:
          can_sends.append(subarucan.create_es_status(self.packer, self.op_counter, CS.es_status_msg,
                                                      self.CP.openpilotLongitudinalControl, CC.longActive, self.cruise_rpm))

          can_sends.append(subarucan.create_es_brake(self.packer, self.op_counter, CS.es_brake_msg,
                                                     self.CP.openpilotLongitudinalControl, CC.longActive, self.cruise_brake, self.brake_lights))

          can_sends.append(subarucan.create_es_distance(self.packer, self.op_counter, CS.es_distance_msg, 0, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl, self.cruise_brake > 0, self.cruise_throttle))
          self.op_counter += 1

        can_sends.extend(self.create_camera_copies(CS))
      else:
        if pcm_cancel_cmd:
          if not (self.CP.flags & SubaruFlags.HYBRID):
            bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Create all of the other eyesight messages to keep the rest of the car happy when eyesight is disabled
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_highbeamassist(self.packer))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer))

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends
