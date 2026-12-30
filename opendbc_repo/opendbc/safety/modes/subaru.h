#ifndef SAFETY_MODES_SUBARU_H
#define SAFETY_MODES_SUBARU_H

#include "opendbc/safety/declarations.h"

#define SUBARU_STEERING_LIMITS_GENERATOR(steer_max, rate_up, rate_down)               \
  {                                                                                   \
    .max_torque = (steer_max),                                                        \
    .max_rt_delta = 940,                                                              \
    .max_rate_up = (rate_up),                                                         \
    .max_rate_down = (rate_down),                                                     \
    .driver_torque_multiplier = 50,                                                   \
    .driver_torque_allowance = 60,                                                    \
    .type = TorqueDriverLimited,                                                      \
    /* the EPS will temporary fault if the steering rate is too high, so we cut the   \
       the steering torque every 7 frames for 1 frame if the steering rate is high */ \
    .min_valid_request_frames = 7,                                                    \
    .max_invalid_request_frames = 1,                                                  \
    .min_valid_request_rt_interval = 144000,  /* 10% tolerance */                     \
    .has_steer_req_tolerance = true,                                                  \
  }

#define MSG_SUBARU_Brake_Status          0x13cU
#define MSG_SUBARU_CruiseControl         0x240U
#define MSG_SUBARU_Throttle              0x40U
#define MSG_SUBARU_Steering_Torque       0x119U
#define MSG_SUBARU_Wheel_Speeds          0x13aU
#define MSG_SUBARU_BodyInfo              0x3acU

#define MSG_SUBARU_ES_LKAS               0x122U
#define MSG_SUBARU_ES_Brake              0x220U
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_Status             0x222U
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U
#define SUBARU_CAM_BUS  2U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

#define SUBARU_LONG_TX_MSGS() \
  {MSG_SUBARU_ES_Distance, SUBARU_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_ES_Brake,    SUBARU_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_ES_Status,   SUBARU_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  /* openpilot's copies for the camera, which no longer gets the car's own */ \
  {MSG_SUBARU_Brake_Status, SUBARU_CAM_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_Throttle,     SUBARU_CAM_BUS, 8, .check_relay = true}, \

#define SUBARU_COMMON_RX_CHECKS(alt_bus)                                                                                                         \
  {.msg = {{MSG_SUBARU_Throttle,        SUBARU_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Wheel_Speeds,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Brake_Status,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_CruiseControl,   (alt_bus),       8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_BodyInfo,        SUBARU_MAIN_BUS, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// Only with openpilot longitudinal: what decides when EyeSight's own commands go through, see subaru_rx_hook
#define SUBARU_EYESIGHT_RX_CHECKS()                                                                                                              \
  {.msg = {{MSG_SUBARU_ES_LKAS_State,   SUBARU_CAM_BUS,  8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_ES_Brake,        SUBARU_CAM_BUS,  8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_ES_Status,       SUBARU_CAM_BUS,  8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// The copies for the camera are built from the last message openpilot parsed, so during a quick pedal movement they are
// a few messages behind. Accept any value the car sent in the last SUBARU_PEDAL_HISTORY_LEN messages.
static bool subaru_seen_throttle_pedal(uint8_t pedal) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    if (safety.subaru_throttle_pedal[i] == pedal) {
      seen = true;
    }
  }
  return seen;
}

static bool subaru_seen_brake_pedal(bool pressed) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    if (safety.subaru_brake_pedal[i] == pressed) {
      seen = true;
    }
  }
  return seen;
}

static uint32_t subaru_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t subaru_get_counter(const CANPacket_t *msg) {
  return (uint8_t)(msg->data[1] & 0xFU);
}

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static void subaru_rx_hook(const CANPacket_t *msg) {
  const unsigned int alt_main_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_MAIN_BUS;

  if (msg_matches(msg, MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS)) {
    int torque_driver_new = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7FFU, 11);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_Wheel_Speeds, alt_main_bus)) {
    uint32_t fr = (GET_BYTES_LE(msg, 1, 3) >> 4) & 0x1FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 3, 3) >> 1) & 0x1FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 4, 3) >> 6) & 0x1FFFU;
    uint32_t fl = (GET_BYTES_LE(msg, 6, 2) >> 3) & 0x1FFFU;

    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;

    uint32_t speed = fr + rr + rl + fl;
    UPDATE_VEHICLE_SPEED((float)speed / 4.0f * 0.057f * KPH_TO_MS);
  }

  if (msg_matches(msg, MSG_SUBARU_Brake_Status, alt_main_bus)) {
    safety.subaru_brake_firm_press = GET_BIT(msg, 62U);
    safety.subaru_brake_pedal[safety.subaru_brake_pedal_idx] = safety.subaru_brake_firm_press;
    safety.subaru_brake_pedal_idx = (safety.subaru_brake_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
  }

  // Brake_Status needs a firm press. BodyInfo has it from the slightest touch, but at a lower rate
  if (msg_matches(msg, MSG_SUBARU_BodyInfo, SUBARU_MAIN_BUS)) {
    safety.subaru_brake_light_touch = GET_BIT(msg, 54U);
  }
  safety.brake_pressed = safety.subaru_brake_firm_press || safety.subaru_brake_light_touch;

  if (msg_matches(msg, MSG_SUBARU_Throttle, SUBARU_MAIN_BUS)) {
    safety.gas_pressed = msg->data[4] != 0U;
    safety.subaru_throttle_pedal[safety.subaru_throttle_pedal_idx] = msg->data[4];
    safety.subaru_throttle_pedal_idx = (safety.subaru_throttle_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
  }

  // With openpilot longitudinal, EyeSight's gas, brake and rpm still go through in place of openpilot's:
  // - always while the car's cruise is off, the car is then as stock
  // - during an emergency while it's on. EyeSight starts to brake with the collision warning, before AEB_Status is set
  if (msg_matches(msg, MSG_SUBARU_ES_LKAS_State, SUBARU_CAM_BUS)) {
    const uint8_t alert_msg = (msg->data[1] >> 4) & 0x7U;
    const uint8_t alert = msg->data[4] & 0x1FU;
    // FCW beeps, pre-collision alert and pre-collision braking
    safety.subaru_collision_warning = (alert == 1U) || (alert == 2U) || (alert == 5U) || (alert_msg == 6U);
  }

  if (msg_matches(msg, MSG_SUBARU_ES_Brake, SUBARU_CAM_BUS)) {
    const int eyesight_brake = (int)GET_BYTES_LE(msg, 2, 2);
    const bool aeb = (msg->data[4] & 0xFU) != 0U;
    const bool emergency = aeb || safety.subaru_collision_warning;
    if (safety.subaru_emergency) {
      // don't let go of the brakes as soon as the warning ends
      safety.subaru_emergency = emergency || (eyesight_brake > safety.subaru_last_op_brake);
    } else {
      safety.subaru_emergency = emergency && (eyesight_brake > 0) && (eyesight_brake >= safety.subaru_last_op_brake);
    }
  }

  // EyeSight sends ES_Brake, ES_Distance and ES_Status together, in this order and with the same counter.
  // Only change after the last one, so that the car never gets a mix of EyeSight's and openpilot's
  if (msg_matches(msg, MSG_SUBARU_ES_Status, SUBARU_CAM_BUS)) {
    safety.subaru_fwd_eyesight = !safety.cruise_engaged_prev || safety.subaru_emergency;
  }
}

static bool subaru_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_STEERING_LIMITS      = SUBARU_STEERING_LIMITS_GENERATOR(2047, 50, 70);
  const TorqueSteeringLimits SUBARU_GEN2_STEERING_LIMITS = SUBARU_STEERING_LIMITS_GENERATOR(1000, 40, 40);

  // At low speed much less throttle gives the same acceleration: 3400 is about 4 m/s^2 at 10 km/h.
  // Up to 25 km/h it allows about 2 m/s^2 on a flat road, measured on an Impreza 2020 with the 1.6 engine.
  // Above that it stays at 3400, which gives less and less acceleration as speed rises.
  const struct lookup_t SUBARU_MAX_GAS_LOOKUP = {
    {0., 2.8, 7.},
    {2600., 2800., 3400.},
  };

  const LongitudinalLimits SUBARU_LONG_LIMITS = {
    .min_gas = 808,       // appears to be engine braking
    .max_gas = (int)safety_interpolate(SUBARU_MAX_GAS_LOOKUP, vehicle_speed_ms(safety.vehicle_speed.max)),
    .inactive_gas = 1818,  // this is zero acceleration
    .max_brake = 600,     // approx -3.5 m/s^2

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
  };

  bool tx = true;
  bool violation = false;

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 29U);

    const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
  }

  // check es_brake brake_pressure limits
  if (msg->addr == MSG_SUBARU_ES_Brake) {
    const int es_brake_pressure = (int)GET_BYTES_LE(msg, 2, 2);
    const bool aeb = (msg->data[4] & 0xFU) != 0U;  // only EyeSight can ask for it
    violation = longitudinal_brake_checks(es_brake_pressure, SUBARU_LONG_LIMITS) || aeb;
    // kept up to date during an emergency too, to know when openpilot can take over again
    safety.subaru_last_op_brake = violation ? 0 : es_brake_pressure;
    violation = violation || safety.subaru_fwd_eyesight;
  }

  // check es_status transmission_rpm limits
  if (msg->addr == MSG_SUBARU_ES_Status) {
    int transmission_rpm = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    violation = longitudinal_transmission_rpm_checks(transmission_rpm, SUBARU_LONG_LIMITS) || safety.subaru_fwd_eyesight;
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    // the whole 16-bit number, 8192 is zero: reading only its lower part would let full throttle through
    const int cruise_throttle = (int)GET_BYTES_LE(msg, 2, 2) - 0x2000;
    bool cruise_cancel = GET_BIT(msg, 56U);

    if (safety_setup.subaru_longitudinal) {
      // openpilot never asks for the parking brake
      const bool cruise_epb = GET_BIT(msg, 38U);
      violation = longitudinal_gas_checks(cruise_throttle, SUBARU_LONG_LIMITS) || cruise_epb || safety.subaru_fwd_eyesight;
    } else {
      // If openpilot is not controlling long, only allow ES_Distance for cruise cancel requests,
      // (when Cruise_Cancel is true, and Cruise_Throttle is inactive)
      violation = (cruise_throttle != SUBARU_LONG_LIMITS.inactive_gas) || !cruise_cancel;
    }
  }

  // the camera's copies can report any response to ES commands, but never a pedal the driver isn't pressing
  if (msg->addr == MSG_SUBARU_Brake_Status) {
    violation = !subaru_seen_brake_pedal(GET_BIT(msg, 62U));
  }

  if (msg->addr == MSG_SUBARU_Throttle) {
    violation = !subaru_seen_throttle_pedal(msg->data[4]);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static bool subaru_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (safety_setup.subaru_longitudinal && ((unsigned int)bus_num == SUBARU_CAM_BUS)) {
    const uint32_t es_addr = (uint32_t)addr;
    const bool is_long_msg = (es_addr == MSG_SUBARU_ES_Brake) || (es_addr == MSG_SUBARU_ES_Distance) || (es_addr == MSG_SUBARU_ES_Status);
    block_msg = is_long_msg && !safety.subaru_fwd_eyesight;
  }

  return block_msg;
}

static safety_config subaru_init(uint16_t param) {
  static const CanMsg SUBARU_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_GEN1_LONG_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_LONG_TX_MSGS()
  };

  static const CanMsg SUBARU_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  const uint16_t SUBARU_PARAM_GEN2 = 1;

  safety_setup.subaru_gen2 = GET_FLAG(param, SUBARU_PARAM_GEN2);

  // Gen1 only: Gen2 needs the camera disabled, which is not supported here
  safety_setup.subaru_longitudinal = false;
#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PARAM_LONGITUDINAL = 2;
  safety_setup.subaru_longitudinal = GET_FLAG(param, SUBARU_PARAM_LONGITUDINAL) && !safety_setup.subaru_gen2;
#endif

  safety_config ret;
  if (safety_setup.subaru_gen2) {
    static const RxCheck subaru_gen2_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_TX_MSGS);
  } else {
    static const RxCheck subaru_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS)
    };
    static const RxCheck subaru_long_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS)
      SUBARU_EYESIGHT_RX_CHECKS()
    };
    ret = safety_setup.subaru_longitudinal ? BUILD_SAFETY_CFG(subaru_long_rx_checks, SUBARU_GEN1_LONG_TX_MSGS) : \
                                             BUILD_SAFETY_CFG(subaru_rx_checks, SUBARU_TX_MSGS);
  }
  return ret;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .fwd = subaru_fwd_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H
