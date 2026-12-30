#ifndef SAFETY_MODES_ELM327_H
#define SAFETY_MODES_ELM327_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/defaults.h"
#include "opendbc/safety/modes/gm_bcm_blinker.h"

#define GM_PARK_ASSIST_CMD 0x337U

// 주차 보조 모듈이 평소에 보내는 0x337과 같은 형식인지 확인한다. 조향 요청과 작동 비트가 켜진 메시지는 막는다
static bool gm_park_assist_idle_frame(const CANPacket_t *msg) {
  bool valid = false;
  if ((msg->bus == 2U) && (GET_LEN(msg) == 7U)) {
    const uint32_t counter = msg->data[0] & 0x3U;
    const uint32_t angle = ((uint32_t)msg->data[2] << 8) | msg->data[3];
    const uint32_t checksum = (0x40000U - (angle + counter)) & 0x3FFFFU;
    valid = (msg->data[0] == (counter | (((4U - counter) & 0x3U) << 4))) &&
            (msg->data[1] == 0U) &&
            (msg->data[4] == ((counter << 2) | (checksum >> 16))) &&
            (msg->data[5] == ((checksum >> 8) & 0xFFU)) &&
            (msg->data[6] == (checksum & 0xFFU));
  }
  return valid;
}

static bool elm327_tx_hook(const CANPacket_t *msg) {
  const unsigned int GM_CAMERA_DIAG_ADDR = 0x24BU;
  const unsigned int GM_PARK_ASSIST_DIAG_ADDR = 0x259U;

  bool tx = true;
  uint32_t len = GET_LEN(msg);

  // All ISO 15765-4 messages must be 8 bytes long
  if ((len != 8U) && (msg->addr != GM_PARK_ASSIST_CMD)) {
    tx = false;
  }

  // Check valid 29 bit send addresses for ISO 15765-4
  // Check valid 11 bit send addresses for ISO 15765-4
  if ((msg->addr != 0x18DB33F1U) && ((msg->addr & 0x1FFF00FFU) != 0x18DA00F1U) &&
      ((msg->addr & 0x1FFFFF00U) != 0x600U) && ((msg->addr & 0x1FFFFF00U) != 0x700U) &&
      (msg->addr != GM_CAMERA_DIAG_ADDR) && (msg->addr != GM_BCM_DIAG_ADDR) &&
      (msg->addr != GM_PARK_ASSIST_DIAG_ADDR) && (msg->addr != GM_PARK_ASSIST_CMD)) {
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

  if ((msg->addr == GM_PARK_ASSIST_CMD) && !gm_park_assist_idle_frame(msg)) {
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
  .init = nooutput_init,
  .tx = elm327_tx_hook,
};

#endif  // SAFETY_MODES_ELM327_H
