#ifndef SAFETY_MODES_ELM327_H
#define SAFETY_MODES_ELM327_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/defaults.h"

// GM BCM(0x241) 진단은 깜빡이에 필요한 프레임만 바이트까지 똑같을 때 허용한다.
// 창문, 와이퍼, 운송 모드처럼 위험한 제어가 같은 주소를 쓰기 때문이다
static bool gm_bcm_blinker_frame(const CANPacket_t *msg) {
  bool valid = false;
  if ((msg->bus == 0U) && (GET_LEN(msg) == 8U)) {
    // 바이트 5~7은 세 프레임 모두 0이다
    const bool tail_zero = (msg->data[5] == 0U) && (msg->data[6] == 0U) && (msg->data[7] == 0U);
    const bool mid_zero = (msg->data[3] == 0U) && (msg->data[4] == 0U);
    // 연결 유지: 01 3E
    const bool keep_alive = (msg->data[0] == 0x01U) && (msg->data[1] == 0x3EU) && (msg->data[2] == 0U) && mid_zero;
    // 제어 모두 놓기: 02 AE 00
    const bool release = (msg->data[0] == 0x02U) && (msg->data[1] == 0xAEU) && (msg->data[2] == 0U) && mid_zero;
    // 깜빡이: 07 AE 02 등 등, 등 = 왼쪽 0x30, 오른쪽 0xC0, 끄기 0
    const uint8_t lamp = msg->data[3];
    const bool lamp_valid = (lamp == 0x30U) || (lamp == 0xC0U) || (lamp == 0U);
    const bool blinker = (msg->data[0] == 0x07U) && (msg->data[1] == 0xAEU) && (msg->data[2] == 0x02U) &&
                         lamp_valid && (msg->data[4] == lamp);
    valid = tail_zero && (keep_alive || release || blinker);
  }
  return valid;
}

static bool elm327_tx_hook(const CANPacket_t *msg) {
  const unsigned int GM_CAMERA_DIAG_ADDR = 0x24BU;
  const unsigned int GM_BCM_DIAG_ADDR = 0x241U;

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
      (msg->addr != GM_CAMERA_DIAG_ADDR) && (msg->addr != GM_BCM_DIAG_ADDR)) {
    tx = false;
  }

  if ((msg->addr == GM_BCM_DIAG_ADDR) && !gm_bcm_blinker_frame(msg)) {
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
