#!/usr/bin/env python3
import math
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.curve_limit import get_lat_accel_limit
from openpilot.selfdrive.controls.lib.curve_warning import CurveWarning
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging


def update_curve_warning(curve_warning, CP, sm, cautious):
  lat_accel_factor = None
  if CP.lateralTuning.which() == 'torque':
    torque_params = sm['lateralTorqueParameters']
    use_live = sm.alive['lateralTorqueParameters'] and sm.valid['lateralTorqueParameters'] and torque_params.useParams
    lat_accel_factor = torque_params.latAccelFactorFiltered if use_live else CP.lateralTuning.torque.latAccelFactor

  CS, model = sm['carState'], sm['modelV2']
  roll = sm['vehicleParameters'].roll if sm.all_checks(['vehicleParameters']) else 0.0
  curve_warning.update(sm.logMonoTime['modelV2'] * 1e-9, CS.vEgo, get_lat_accel_limit(lat_accel_factor, cautious), roll,
                       CS.leftBlinker or CS.rightBlinker, CS.brakePressed, CS.steeringPressed,
                       model.orientationRate.z, model.velocity.x, model.position.x, model.position.t)


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  curve_speed_from_steering = params.get_bool("CurveSpeedFromSteering")
  curve_speed_cautious = curve_speed_from_steering and params.get_bool("CurveSpeedCautious")

  ldw = LaneDepartureWarning()
  curve_warning = CurveWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'])
  optional = ['lateralTorqueParameters']  # the plan doesn't depend on it, the curve warning falls back to the car's tune
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
                            'lateralTorqueParameters'], poll='modelV2', ignore_alive=optional, ignore_valid=optional)

  while True:
    sm.update()
    if sm.updated['modelV2']:
      # can be changed while driving
      if curve_speed_from_steering and sm['modelV2'].frameId % 40 == 1:
        curve_speed_cautious = params.get_bool("CurveSpeedCautious")

      update_curve_warning(curve_warning, CP, sm, curve_speed_cautious)

      longitudinal_planner.update(sm, curve_warning.advised_speed if curve_speed_from_steering else math.inf)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      msg.driverAssistance.curveTooFast = curve_warning.active
      msg.driverAssistance.curveSpeed = curve_warning.advised_speed if math.isfinite(curve_warning.advised_speed) else 0.0
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
