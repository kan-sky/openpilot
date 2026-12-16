#ifndef SAFETY_MODES_GM_CC_LONG_H
#define SAFETY_MODES_GM_CC_LONG_H

#include "opendbc/safety/declarations.h"

// GM 순정 CC(ACC 없음) 버튼 롱: 실제 BCM 중립 버튼 프레임(0x1E1) 1개당 버튼 1회만 허용한다.
// 소스 인덱스: 0=0x3D1 크루즈, 1=0x1E1 버튼, 2=0xC9 메인, 3=0xBE 브레이크, 4=0x1F5 기어, 5=0x1C4 가스, 6=리젠(미사용), 7=0x34A 휠속
#define GM_CC_SOURCES 8U

static bool gm_cc_sources_current(uint32_t now) {
  const uint32_t limits[GM_CC_SOURCES] = {300000U, 100000U, 100000U, 100000U, 300000U, 100000U, 100000U, 150000U};
  bool current = true;
  for (uint8_t i = 0U; i < GM_CC_SOURCES; i++) {
    if (i != 6U) {
      current = current && safety.gm_cc_seen[i] && (safety_get_ts_elapsed(now, safety.gm_cc_us[i]) <= limits[i]);
    }
  }
  return current;
}

static bool gm_cc_current(uint32_t now) {
  return gm_cc_sources_current(now) && safety.gm_cc_main && safety.gm_cc_active && safety.gm_cc_forward && safety.gm_cc_speed &&
         !safety.brake_pressed && !safety.gas_pressed && !safety.regen_braking;
}

static void gm_cc_rx(const CANPacket_t *msg) {
  if (safety_setup.gm_cc_long && (msg->bus == 0U)) {
    const uint32_t now = safety_ts;
    int source = -1;
    if ((msg->addr == 0x3D1U) && (GET_LEN(msg) == 8U)) {
      source = 0;
      safety.gm_cc_active = GET_BIT(msg, 39U);
      safety.gm_cc_stock_speed = (((uint32_t)msg->data[2] & 0xFU) << 8) | msg->data[3];
      pcm_cruise_check(safety.gm_cc_active && safety.gm_cc_main);
    } else if ((msg->addr == 0x1E1U) && (GET_LEN(msg) == 7U)) {
      source = 1;
      const uint8_t counter = msg->data[4] & 0x3U;
      const uint16_t checksum = 0xFFU + (counter * 0x4EFU);
      safety.gm_cc_neutral = (msg->data[0] == 0U) && (msg->data[1] == 0U) && (msg->data[2] == 0U) &&
                             (msg->data[3] == 1U) && (msg->data[4] == counter) &&
                             (msg->data[5] == (0x10U | (checksum >> 8))) && (msg->data[6] == (uint8_t)checksum);
      const bool first = !safety.gm_cc_seen[1];
      const bool timely = safety.gm_cc_seen[1] && (safety_get_ts_elapsed(now, safety.gm_cc_us[1]) <= 100000U);
      const bool forward = counter == ((safety.gm_cc_counter + 1U) % 4U);
      const bool duplicate = counter == safety.gm_cc_counter;
      if (safety.gm_cc_neutral && (first || (timely && forward))) {
        safety.gm_cc_credit = true;
      } else if (!safety.gm_cc_neutral || !timely || !duplicate) {
        safety.gm_cc_credit = false;
      } else {
        // 같은 카운터가 반복되면 이미 쓴 크레딧을 다시 채우지 않는다
      }
      safety.gm_cc_counter = counter;
    } else if ((msg->addr == 0xC9U) && (GET_LEN(msg) == 8U)) {
      source = 2;
      safety.gm_cc_main = GET_BIT(msg, 29U);
    } else if ((msg->addr == 0xBEU) && (GET_LEN(msg) == 6U)) {
      source = 3;
    } else if ((msg->addr == 0x1F5U) && (GET_LEN(msg) == 8U)) {
      source = 4;
      const uint8_t gear = msg->data[3] & 0xFU;
      // D(4), L(6)이고 수동모드가 아닐 때만 전진
      safety.gm_cc_forward = ((gear == 4U) || (gear == 6U)) && !GET_BIT(msg, 41U);
    } else if ((msg->addr == 0x1C4U) && (GET_LEN(msg) == 8U)) {
      source = 5;
    } else if ((msg->addr == 0x34AU) && (GET_LEN(msg) == 5U)) {
      source = 7;
      const uint32_t left = ((uint32_t)msg->data[0] << 8) | msg->data[1];
      const uint32_t right = ((uint32_t)msg->data[2] << 8) | msg->data[3];
      safety.gm_cc_wheel_sum = left + right;
      // 양쪽 후륜 38.6 km/h(24 mph) 이상, 두 바퀴 모두 전진 방향
      safety.gm_cc_speed = (left >= 1242U) && (right >= 1242U) &&
                           (((msg->data[4] >> 3) & 0x7U) == 1U) && ((msg->data[4] & 0x7U) == 1U);
    } else {
      // 다른 메시지는 소스를 갱신하지 않는다
    }
    if (source >= 0) {
      safety.gm_cc_seen[source] = true;
      safety.gm_cc_us[source] = now;
    }
    if (!safety.gm_cc_main || !safety.gm_cc_active) {
      exit_controls();
      safety.gm_cc_credit = false;
    }
  }
}

// 0x1E1 버튼: 방향(SET/RES)은 순정 CC 활성 + 롱 권한(또는 가스 중 SET), CANCEL은 순정 CC 활성일 때만
static bool gm_cc_button_tx(const CANPacket_t *msg) {
  const uint32_t now = safety_ts;
  const uint8_t button = (msg->data[5] >> 4) & 0x7U;
  const uint8_t counter = (safety.gm_cc_counter + 1U) % 4U;
  const uint32_t button_offset = (button > 0U) ? ((uint32_t)button - 1U) : 0U;
  const uint16_t checksum = (uint16_t)(0xFFU + ((uint32_t)counter * 0x4EFU) - (button_offset << 4));
  const bool direction = (button == (uint8_t)GM_BTN_SET) || (button == (uint8_t)GM_BTN_RESUME);
  const bool cancel = button == (uint8_t)GM_BTN_CANCEL;
  // 순정 설정속도 단위 0.0625 km/h, 후륜 휠속 단위 0.0311 km/h: 설정속도 < 두 바퀴 평균
  const bool gas_set = (button == (uint8_t)GM_BTN_SET) && safety.gas_pressed && safety.controls_allowed &&
                       gm_cc_sources_current(now) && safety.gm_cc_main && safety.gm_cc_active &&
                       safety.gm_cc_forward && safety.gm_cc_speed && !safety.brake_pressed && !safety.regen_braking &&
                       ((safety.gm_cc_stock_speed * 1250U) < (safety.gm_cc_wheel_sum * 311U)) &&
                       (!safety.gm_cc_gas_set_seen || (safety_get_ts_elapsed(now, safety.gm_cc_gas_set_us) >= 520000U));
  const bool allowed = safety.gm_cc_neutral && safety.gm_cc_credit &&
                       ((direction && ((gm_cc_current(now) && get_longitudinal_allowed()) || gas_set)) ||
                        (cancel && gm_cc_sources_current(now) && safety.gm_cc_main && safety.gm_cc_active));
  bool tx = allowed && (msg->data[0] == 0U) && (msg->data[1] == 0U) && (msg->data[2] == 0U) &&
            (msg->data[3] == 1U) && (msg->data[4] == counter) &&
            (msg->data[5] == ((button << 4) | (checksum >> 8))) && (msg->data[6] == (uint8_t)checksum) &&
            ((cancel && (!safety.gm_cc_cancel_seen || (safety_get_ts_elapsed(now, safety.gm_cc_cancel_us) > 20000U))) ||
             (direction && (!safety.gm_cc_tx_seen || (safety_get_ts_elapsed(now, safety.gm_cc_tx_us) > 20000U))));
  if (tx) {
    safety.gm_cc_credit = false;
    if (gas_set) {
      safety.gm_cc_gas_set_seen = true;
      safety.gm_cc_gas_set_us = now;
    }
    if (cancel) {
      safety.gm_cc_cancel_seen = true;
      safety.gm_cc_cancel_us = now;
    } else {
      safety.gm_cc_tx_seen = true;
      safety.gm_cc_tx_us = now;
    }
  }
  return tx;
}

// 0x180 조향: 토크가 있으면 소스 최신 + 메인 ON + 전진 기어 (AOL이라 순정 CC 활성은 요구하지 않음)
static bool gm_cc_steer_allowed(int desired_torque) {
  return (desired_torque == 0) || (gm_cc_sources_current(safety_ts) && safety.gm_cc_main && safety.gm_cc_forward);
}

#endif  // SAFETY_MODES_GM_CC_LONG_H
