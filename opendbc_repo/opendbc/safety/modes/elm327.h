#ifndef SAFETY_MODES_ELM327_H
#define SAFETY_MODES_ELM327_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/defaults.h"
#include "opendbc/safety/modes/gm_bcm_blinker.h"

static bool elm327_tx_hook(const CANPacket_t *msg) {
  const unsigned int GM_CAMERA_DIAG_ADDR = 0x24BU;
  const unsigned int GM_PARK_ASSIST_DIAG_ADDR = 0x259U;

  bool tx = true;
  uint32_t len = GET_LEN(msg);

  // All ISO 15765-4 messages must be 8 bytes long
  if (len != 8U) {
    tx = false;
  }

  // Check valid 29 bit send addresses for ISO 15765-4
  // Check valid 11 bit send addresses for ISO 15765-4
  if ((msg->addr != 0x18DB33F1U) && ((msg->addr & 0x1FFF00FFU) != 0x18DA00F1U) &&
      ((msg->addr & 0x1FFFFF00U) != 0x600U) && ((msg->addr & 0x1FFFFF00U) != 0x700U) &&
      (msg->addr != GM_CAMERA_DIAG_ADDR) && (msg->addr != GM_BCM_DIAG_ADDR) &&
      (msg->addr != GM_PARK_ASSIST_DIAG_ADDR)) {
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
