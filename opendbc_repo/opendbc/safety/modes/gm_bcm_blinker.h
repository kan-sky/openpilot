#ifndef SAFETY_MODES_GM_BCM_BLINKER_H
#define SAFETY_MODES_GM_BCM_BLINKER_H

#include "opendbc/safety/declarations.h"

#define GM_BCM_DIAG_ADDR 0x241U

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

#endif  // SAFETY_MODES_GM_BCM_BLINKER_H
