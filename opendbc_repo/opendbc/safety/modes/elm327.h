#ifndef SAFETY_MODES_ELM327_H
#define SAFETY_MODES_ELM327_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/defaults.h"
#include "opendbc/safety/modes/gm_bcm_blinker.h"

#define GM_PARK_ASSIST_CMD 0x337U
#define GM_PARK_LKA_CMD 0x180U

// 파라미터 2(주차 조향 시험)와 3(각도 유지 시험)에서만 받는 신호. 순서는 아래 gm_park_rx_checks와 같다
#define GM_PARK_RX_COUNT 6

static bool gm_park_signals_fresh(void) {
  const uint32_t GM_PARK_RX_TIMEOUT = 300000U;  // us
  bool fresh = true;
  for (int i = 0; i < GM_PARK_RX_COUNT; i++) {
    fresh = fresh && safety.rx_status[i].msg_seen &&
            (safety_get_ts_elapsed(safety_ts, safety.rx_status[i].last_timestamp) < GM_PARK_RX_TIMEOUT);
  }
  return fresh;
}

static bool gm_park_gear_allowed(void) {
  const uint8_t GM_PARK_GEAR_P = 1U;
  const uint8_t GM_PARK_GEAR_R = 2U;
  const uint8_t GM_PARK_GEAR_D = 4U;
  const uint8_t GM_PARK_MIN_BRAKE = 20U;  // 살짝 밟은 정도는 인정하지 않는다
  const bool drive_gear = (safety.gm_park_gear == GM_PARK_GEAR_R) || (safety.gm_park_gear == GM_PARK_GEAR_D);
  return (safety.gm_park_gear == GM_PARK_GEAR_P) || (drive_gear && (safety.gm_park_brake >= GM_PARK_MIN_BRAKE));
}

// EPS가 차선유지 신호가 없다고 판단하지 않도록 토크 0인 대기 메시지(0x180) 네 가지만 허용한다
static bool gm_park_lka_idle_frame(const CANPacket_t *msg) {
  bool valid = false;
  if ((safety_setup.gm_park_steer_test || safety_setup.gm_park_hold_test) && (msg->bus == 0U) && (GET_LEN(msg) == 4U)) {
    const uint32_t counter = (msg->data[0] >> 4) & 0x3U;
    const uint32_t checksum = (0x1000U - counter) & 0xFFFU;
    valid = (msg->data[0] == (counter << 4)) && (msg->data[1] == 0U) &&
            (msg->data[2] == (checksum >> 8)) && (msg->data[3] == (checksum & 0xFFU));
  }
  return valid;
}

// 조향 명령은 P단이거나 R·D단에서 브레이크를 밟고, 정지하고, 핸들에서 손을 뗀 상태에서 시작 각도 근처로 천천히 움직이는 것만 허용한다
static bool gm_park_steer_allowed(int angle) {
  const int GM_PARK_MAX_TRAVEL = 240;  // 15도
  const int GM_PARK_MAX_STEP = 8;  // 메시지 하나에 0.5도
  const uint32_t GM_PARK_MIN_PERIOD = 5000U;  // us
  // EPS는 요청을 받으면 받아들이기 전에 핸들을 잠깐 흔들어 토크가 3 Nm 가까이 나온다
  const int GM_PARK_MAX_TORQUE_WAITING = 400;  // 4 Nm
  const int GM_PARK_MAX_TORQUE_STEERING = 250;  // 2.5 Nm
  const int GM_PARK_MAX_OFFSET_WAITING = 48;  // 3도: 받아들이기 전에는 현재 각도만 따라간다

  const bool first = !safety.gm_park_steering;
  const int start_angle = first ? safety.gm_park_angle : safety.gm_park_start_angle;
  const int last_angle = first ? safety.gm_park_angle : safety.gm_park_last_angle;
  const int max_torque = safety.gm_park_eps_steering ? GM_PARK_MAX_TORQUE_STEERING : GM_PARK_MAX_TORQUE_WAITING;
  const int max_offset = safety.gm_park_eps_steering ? GM_PARK_MAX_TRAVEL : GM_PARK_MAX_OFFSET_WAITING;

  bool allowed = safety_setup.gm_park_steer_test && gm_park_signals_fresh();
  allowed = allowed && gm_park_gear_allowed() && !safety.vehicle_moving;
  allowed = allowed && !safety_max_limit_check(safety.gm_park_torque, max_torque, -max_torque);
  allowed = allowed && !safety_max_limit_check(angle - safety.gm_park_angle, max_offset, -max_offset);
  allowed = allowed && !safety_max_limit_check(angle - start_angle, GM_PARK_MAX_TRAVEL, -GM_PARK_MAX_TRAVEL);
  allowed = allowed && !safety_max_limit_check(safety.gm_park_angle - start_angle, GM_PARK_MAX_TRAVEL, -GM_PARK_MAX_TRAVEL);
  allowed = allowed && !safety_max_limit_check(angle - last_angle, GM_PARK_MAX_STEP, -GM_PARK_MAX_STEP);
  allowed = allowed && (first || (safety_get_ts_elapsed(safety_ts, safety.gm_park_tx_us) >= GM_PARK_MIN_PERIOD));

  if (allowed) {
    safety.gm_park_steering = true;
    safety.gm_park_start_angle = start_angle;
    safety.gm_park_last_angle = angle;
    safety.gm_park_tx_us = safety_ts;
  }
  return allowed;
}

// 각도 유지 시험: R단에서 브레이크를 밟고 정지한 채 시작한다. EPS가 조향 중이면 D단으로 바꿔 저속으로 움직여도 되지만
// 명령은 항상 현재 핸들 각도 근처여야 하므로 핸들을 다른 곳으로 돌릴 수 없다
static bool gm_park_hold_allowed(int angle) {
  const uint8_t GM_PARK_GEAR_R = 2U;
  const uint8_t GM_PARK_GEAR_N = 3U;
  const uint8_t GM_PARK_GEAR_D = 4U;
  const uint8_t GM_PARK_MIN_BRAKE = 20U;
  const int GM_PARK_MAX_HOLD_SPEED = 482;  // 15 km/h (0.0311 km/h 단위)
  const int GM_PARK_MAX_HOLD_OFFSET = 48;  // 3도
  const int GM_PARK_MAX_HOLD_STEP = 24;  // 메시지 하나에 1.5도
  const int GM_PARK_MAX_HOLD_ANGLE = 1440;  // 90도
  const int GM_PARK_MAX_HOLD_TORQUE = 400;  // 4 Nm
  const uint32_t GM_PARK_MIN_PERIOD = 5000U;  // us

  const bool first = !safety.gm_park_steering;
  const int last_angle = first ? safety.gm_park_angle : safety.gm_park_last_angle;
  const bool stopped = !safety.vehicle_moving;
  const bool start_ok = (safety.gm_park_gear == GM_PARK_GEAR_R) && stopped && (safety.gm_park_brake >= GM_PARK_MIN_BRAKE);
  const bool shift_ok = (safety.gm_park_gear == GM_PARK_GEAR_N) && stopped;
  const bool drive_ok = (safety.gm_park_gear == GM_PARK_GEAR_D) && (safety.gm_park_speed <= GM_PARK_MAX_HOLD_SPEED);

  bool allowed = safety_setup.gm_park_hold_test && gm_park_signals_fresh();
  allowed = allowed && (start_ok || (!first && safety.gm_park_eps_steering && (shift_ok || drive_ok)));
  allowed = allowed && !safety_max_limit_check(safety.gm_park_torque, GM_PARK_MAX_HOLD_TORQUE, -GM_PARK_MAX_HOLD_TORQUE);
  allowed = allowed && !safety_max_limit_check(angle - safety.gm_park_angle, GM_PARK_MAX_HOLD_OFFSET, -GM_PARK_MAX_HOLD_OFFSET);
  allowed = allowed && !safety_max_limit_check(angle, GM_PARK_MAX_HOLD_ANGLE, -GM_PARK_MAX_HOLD_ANGLE);
  allowed = allowed && !safety_max_limit_check(angle - last_angle, GM_PARK_MAX_HOLD_STEP, -GM_PARK_MAX_HOLD_STEP);
  allowed = allowed && (first || (safety_get_ts_elapsed(safety_ts, safety.gm_park_tx_us) >= GM_PARK_MIN_PERIOD));

  if (allowed) {
    safety.gm_park_steering = true;
    safety.gm_park_last_angle = angle;
    safety.gm_park_tx_us = safety_ts;
  }
  return allowed;
}

// 0x337의 카운터와 체크섬이 맞는지 확인하고, 조향 요청이 있으면 위 조건까지 본다
static bool gm_park_assist_cmd_allowed(const CANPacket_t *msg) {
  bool allowed = false;
  if ((msg->bus == 2U) && (GET_LEN(msg) == 7U)) {
    const uint32_t counter = msg->data[0] & 0x3U;
    const uint32_t start = (msg->data[0] >> 3) & 0x1U;
    const uint32_t active = (msg->data[1] >> 1) & 0x1U;
    const uint32_t angle = ((uint32_t)msg->data[2] << 8) | msg->data[3];
    const uint32_t checksum = (0x80000U - ((active << 17) + angle + counter)) & 0x3FFFFU;
    const bool valid = (msg->data[0] == (counter | (start << 3) | (((8U - (counter + start)) & 0x3U) << 4))) &&
                       (msg->data[1] == (active << 1)) &&
                       (msg->data[4] == ((counter << 2) | (checksum >> 16))) &&
                       (msg->data[5] == ((checksum >> 8) & 0xFFU)) &&
                       (msg->data[6] == (checksum & 0xFFU));
    if (valid && (active == 1U)) {
      const int cmd_angle = to_signed(angle, 16);
      allowed = safety_setup.gm_park_hold_test ? gm_park_hold_allowed(cmd_angle) : gm_park_steer_allowed(cmd_angle);
    } else if (valid && (start == 0U)) {
      allowed = true;
      safety.gm_park_steering = false;
    } else {
      // 형식이 틀렸거나 작동 비트 없이 시작만 요청하면 막는다
    }
  }
  return allowed;
}

static void elm327_rx_hook(const CANPacket_t *msg) {
  if (msg->addr == 0x1E5U) {
    safety.gm_park_angle = to_signed(GET_BYTES_BE(msg, 1, 2), 16);
  }
  if (msg->addr == 0x184U) {
    safety.gm_park_torque = to_signed(GET_BYTES_BE(msg, 6, 2) & 0x7FFU, 11);
  }
  if (msg->addr == 0x1F5U) {
    safety.gm_park_gear = msg->data[3] & 0xFU;
  }
  if (msg->addr == 0x335U) {
    safety.gm_park_eps_steering = (msg->data[0] & 0x3U) == 2U;
  }
  if (msg->addr == 0xF1U) {
    safety.gm_park_brake = msg->data[1];
  }
  if (msg->addr == 0x34AU) {
    const int left = GET_BYTES_BE(msg, 0, 2);
    const int right = GET_BYTES_BE(msg, 2, 2);
    safety.gm_park_speed = (left > right) ? left : right;
    safety.vehicle_moving = safety.gm_park_speed != 0;
  }
}

static safety_config elm327_init(uint16_t param) {
  const uint16_t GM_PARK_STEER_TEST_PARAM = 2U;
  const uint16_t GM_PARK_HOLD_TEST_PARAM = 3U;

  static const RxCheck gm_park_rx_checks[GM_PARK_RX_COUNT] = {
    {.msg = {{0x1E5, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x184, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1F5, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0xF1, 0, 6, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x335, 2, 4, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x34A, 0, 5, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_config ret = nooutput_init(param);
  safety_setup.gm_park_steer_test = param == GM_PARK_STEER_TEST_PARAM;
  safety_setup.gm_park_hold_test = param == GM_PARK_HOLD_TEST_PARAM;
  if (safety_setup.gm_park_steer_test || safety_setup.gm_park_hold_test) {
    ret.rx_checks = gm_park_rx_checks;
    ret.rx_checks_len = GM_PARK_RX_COUNT;
  }
  return ret;
}

static bool elm327_tx_hook(const CANPacket_t *msg) {
  const unsigned int GM_CAMERA_DIAG_ADDR = 0x24BU;
  const unsigned int GM_PARK_ASSIST_DIAG_ADDR = 0x259U;

  bool tx = true;
  uint32_t len = GET_LEN(msg);

  // All ISO 15765-4 messages must be 8 bytes long
  if ((len != 8U) && (msg->addr != GM_PARK_ASSIST_CMD) && (msg->addr != GM_PARK_LKA_CMD)) {
    tx = false;
  }

  // Check valid 29 bit send addresses for ISO 15765-4
  // Check valid 11 bit send addresses for ISO 15765-4
  if ((msg->addr != 0x18DB33F1U) && ((msg->addr & 0x1FFF00FFU) != 0x18DA00F1U) &&
      ((msg->addr & 0x1FFFFF00U) != 0x600U) && ((msg->addr & 0x1FFFFF00U) != 0x700U) &&
      (msg->addr != GM_CAMERA_DIAG_ADDR) && (msg->addr != GM_BCM_DIAG_ADDR) &&
      (msg->addr != GM_PARK_ASSIST_DIAG_ADDR) && (msg->addr != GM_PARK_ASSIST_CMD) &&
      (msg->addr != GM_PARK_LKA_CMD)) {
    tx = false;
  }

  if ((msg->addr == GM_BCM_DIAG_ADDR) && !gm_bcm_blinker_frame(msg)) {
    tx = false;
  }

  // 주차 보조 모듈(K182): 섀시 버스에서 연결 확인(3E), 통신 중지(28), 정상 복귀(20)만 허용
  if (msg->addr == GM_PARK_ASSIST_DIAG_ADDR) {
    const uint8_t service = msg->data[1];
    bool allowed = (msg->bus == 2U) && (len == 8U) && (msg->data[0] == 0x01U) &&
                   ((service == 0x3EU) || (service == 0x28U) || (service == 0x20U));
    for (int i = 2; i < 8; i++) {
      allowed = allowed && (msg->data[i] == 0U);
    }
    if (!allowed) {
      tx = false;
    }
  }

  if ((msg->addr == GM_PARK_LKA_CMD) && !gm_park_lka_idle_frame(msg)) {
    tx = false;
  }

  if ((msg->addr == GM_PARK_ASSIST_CMD) && !gm_park_assist_cmd_allowed(msg)) {
    tx = false;
  }

  // GM camera uses non-standard diagnostic address, this has no control message address collisions
  if ((msg->addr == GM_CAMERA_DIAG_ADDR) && (len == 8U)) {
    // Only allow known frame types for ISO 15765-2
    if ((msg->data[0] >> 4) > 3U) {
      tx = false;
    }
  }

  return tx;
}

// If safety_param == 0, bus 1 is multiplexed to the OBD-II port
static const safety_hooks elm327_hooks = {
  .init = elm327_init,
  .rx = elm327_rx_hook,
  .tx = elm327_tx_hook,
};

#endif  // SAFETY_MODES_ELM327_H
