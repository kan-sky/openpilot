#ifndef SAFETY_MODES_GM_AUTO_HOLD_H
#define SAFETY_MODES_GM_AUTO_HOLD_H

#include "opendbc/safety/declarations.h"

// GM 오토홀드: 크루즈가 꺼진 정지 상태에서 마찰 브레이크(0x315) 홀드 명령만 좁게 허용한다.
// controls_allowed는 절대 부여하지 않는다.
// 소스 인덱스: 0=0xC9 메인, 1=0x1F5 기어, 2=브레이크 페달, 3=0x1C4 가스/ACC, 4=0x34A 휠속, 5=0xBD 리젠패들, 6=0x232 마찰브레이크 상태
#define GM_HOLD_SOURCES 7U
#define GM_HOLD_MIN_BRAKE 80
#define GM_HOLD_MAX_BRAKE 240

static bool gm_hold_sources_current(uint32_t now) {
  bool current = true;
  for (uint8_t i = 0U; i < GM_HOLD_SOURCES; i++) {
    if ((i != 5U) || safety_setup.gm_hold_has_regen) {
      current = current && safety.gm_hold_seen[i] && (safety_get_ts_elapsed(now, safety.gm_hold_us[i]) <= 300000U);
    }
  }
  return current;
}

static bool gm_hold_ready(uint32_t now) {
  // 리젠패들 해제 후 1초 쿨다운
  if (safety.gm_hold_regen_released && (safety_get_ts_elapsed(now, safety.gm_hold_regen_release_us) >= 1000000U)) {
    safety.gm_hold_regen_released = false;
  }
  return !safety.safety_rx_checks_invalid && !safety.relay_malfunction && gm_hold_sources_current(now) &&
         safety.gm_hold_main && safety.gm_hold_forward && !safety.gm_hold_gas && !safety.gm_hold_regen &&
         !safety.gm_hold_brake_unavailable && (safety.gm_hold_drive_us >= 3000000U) && !safety.gm_hold_regen_released;
}

static void gm_hold_rx(const CANPacket_t *msg) {
  if (safety_setup.gm_auto_hold && (msg->bus == 0U)) {
    const uint32_t now = safety_ts;
    int source = -1;
    if ((msg->addr == 0xC9U) && (GET_LEN(msg) == 8U)) {
      source = 0;
      safety.gm_hold_main = GET_BIT(msg, 29U);
    } else if ((msg->addr == 0x1F5U) && (GET_LEN(msg) == 8U)) {
      source = 1;
      const uint8_t gear = msg->data[3] & 0xFU;
      // D(4), L(6), 또는 수동모드의 전진 기어만 인정
      safety.gm_hold_forward = (gear == 4U) || (gear == 6U) || ((gear >= 4U) && (gear <= 7U) && GET_BIT(msg, 41U));
      if (!safety.gm_hold_forward) {
        safety.gm_hold_drive_us = 0U;
      }
    } else if (safety_setup.gm_hold_alt_brake && (msg->addr == 0xF1U) && (GET_LEN(msg) == 6U)) {
      // EV: EBCM 브레이크 페달 센서
      source = 2;
      safety.gm_hold_brake = msg->data[1] >= 6U;
    } else if (!safety_setup.gm_hold_alt_brake && (msg->addr == 0xBEU) &&
               ((GET_LEN(msg) == 6U) || (GET_LEN(msg) == 7U) || (GET_LEN(msg) == 8U))) {
      // 내연기관 게이트웨이: ECMAcceleratorPos 브레이크 위치
      source = 2;
      safety.gm_hold_brake = msg->data[1] >= 8U;
    } else if ((msg->addr == 0x1C4U) && (GET_LEN(msg) == 8U)) {
      source = 3;
      safety.gm_hold_gas = msg->data[5] != 0U;
      safety.gm_hold_acc = msg->data[1] >> 5;
    } else if ((msg->addr == 0x34AU) && (GET_LEN(msg) == 5U)) {
      source = 4;
      const uint16_t left = ((uint16_t)msg->data[0] << 8) | msg->data[1];
      const uint16_t right = ((uint16_t)msg->data[2] << 8) | msg->data[3];
      safety.gm_hold_stopped = (left <= 10U) && (right <= 10U);
      safety.gm_hold_moving = (left > 0U) || (right > 0U);
      const uint32_t elapsed = safety_get_ts_elapsed(now, safety.gm_hold_us[4]);
      // 휠속 원시단위 0.0311 km/h, 12 이상이면 0.1 m/s 초과 → 주행시간 누적(최대 3초)
      if (gm_hold_sources_current(now) && safety.gm_hold_forward && (left >= 12U) && (right >= 12U) && (elapsed <= 300000U)) {
        const uint32_t drive_us = safety.gm_hold_drive_us + elapsed;
        safety.gm_hold_drive_us = (drive_us < 3000000U) ? drive_us : 3000000U;
      }
    } else if (safety_setup.gm_hold_has_regen && (msg->addr == 0xBDU) && (GET_LEN(msg) == 7U)) {
      source = 5;
      const bool pressed = (msg->data[0] >> 4) != 0U;
      if (safety.gm_hold_regen && !pressed) {
        safety.gm_hold_regen_release_us = now;
        safety.gm_hold_regen_released = true;
      }
      safety.gm_hold_regen = pressed;
    } else if ((msg->addr == 0x232U) && (GET_LEN(msg) == 8U)) {
      source = 6;
      safety.gm_hold_brake_unavailable = GET_BIT(msg, 46U);
    } else {
      // 무관하거나 길이가 다른 메시지는 홀드 권한을 갱신하지 않음
    }
    if (source >= 0) {
      safety.gm_hold_seen[source] = true;
      safety.gm_hold_us[source] = now;
    }
    if (!gm_hold_ready(now)) {
      safety.gm_hold_armed = false;
    } else if (safety.gm_hold_moving || safety.gm_hold_brake) {
      safety.gm_hold_armed = true;
    } else {
      // 이미 무장된 정지 홀드는 유지
    }
  }
}

// 크루즈 해제 상태의 0x315: 해제(mode 1, 0) 또는 조건을 모두 만족한 정지 홀드만 허용
static bool gm_hold_brake_tx(const CANPacket_t *msg, int brake) {
  const uint32_t now = safety_ts;
  const uint8_t mode = msg->data[0] >> 4;
  const uint8_t counter = msg->data[4] & 3U;
  const uint16_t raw_brake = ((uint16_t)(msg->data[0] & 15U) << 8) | msg->data[1];
  const uint16_t expected = (uint16_t)(0x10000U - ((uint32_t)mode << 12) - raw_brake - counter);
  const uint16_t checksum = ((uint16_t)msg->data[2] << 8) | msg->data[3];
  const bool release = (brake == 0) && (mode == 1U);
  const bool packet_valid = (msg->bus == safety_setup.gm_hold_tx_bus) && (GET_LEN(msg) == 5U) &&
                            (checksum == expected) && ((msg->data[4] & 0xFCU) == 0U) &&
                            (release || !safety.gm_hold_counter_seen || (counter == ((safety.gm_hold_counter + 1U) & 3U)));
  // ACC 상태 4(정지)면 0xD, 아니면 0xA/0xB 모드만
  const bool hold_mode = (((mode == 0xAU) || (mode == 0xBU)) && (safety.gm_hold_acc != 4U)) ||
                         ((mode == 0xDU) && (safety.gm_hold_acc == 4U));
  const bool ready = gm_hold_ready(now);
  if (!ready) {
    safety.gm_hold_armed = false;
  }
  const bool hold = safety.gm_hold_armed && ready && safety.gm_hold_stopped &&
                    (brake >= GM_HOLD_MIN_BRAKE) && (brake <= GM_HOLD_MAX_BRAKE) && hold_mode;
  const bool permitted = packet_valid && (release || hold);
  if (permitted) {
    safety.gm_hold_counter_seen = true;
    safety.gm_hold_counter = counter;
  }
  return permitted;
}

#endif  // SAFETY_MODES_GM_AUTO_HOLD_H
