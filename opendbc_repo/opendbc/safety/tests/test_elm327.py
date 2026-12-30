#!/usr/bin/env python3
import unittest

import opendbc.safety.tests.common as common
from opendbc.car.structs import CarParams
from opendbc.safety import DLC_TO_LEN
from opendbc.safety.tests.test_defaults import TestDefaultRxHookBase

GM_CAMERA_DIAG_ADDR = 0x24B
GM_BCM_DIAG_ADDR = 0x241
GM_PARK_ASSIST_DIAG_ADDR = 0x259
GM_PARK_ASSIST_CMD = 0x337


class TestElm327(TestDefaultRxHookBase):
  SAFETY_MODEL = CarParams.SafetyModel.elm327

  TX_MSGS = [[addr, bus] for addr in [GM_CAMERA_DIAG_ADDR, *range(0x600, 0x800),
                                      *range(0x18DA00F1, 0x18DB00F1, 0x100),  # 29-bit UDS physical addressing
                                      0x18DB33F1,  # 29-bit UDS functional address
                                      ] for bus in range(4)]

  def test_tx_hook(self):
    # ensure we can transmit arbitrary data on allowed addresses
    for bus in range(4):
      for addr in self.SCANNED_ADDRS:
        should_tx = [addr, bus] in self.TX_MSGS
        self.assertEqual(should_tx, self._tx(common.make_msg(bus, addr, 8)))

    # ELM only allows 8 byte UDS/KWP messages under ISO 15765-4
    for msg_len in DLC_TO_LEN:
      should_tx = msg_len == 8
      self.assertEqual(should_tx, self._tx(common.make_msg(0, 0x700, msg_len)))

    # TODO: perform this check for all addresses
    # 4 to 15 are reserved ISO-TP frame types (https://en.wikipedia.org/wiki/ISO_15765-2)
    for byte in range(0x100):
      should_tx = (byte >> 4) <= 3
      self.assertEqual(should_tx, self._tx(common.make_msg(0, GM_CAMERA_DIAG_ADDR, dat=bytes([byte]) + bytes(7))))

    # test GM camera diagnostic address with malformed length
    self.assertEqual(False, self._tx(common.make_msg(0, GM_CAMERA_DIAG_ADDR, dat=bytes([0x00] * 7))))

  def test_gm_bcm_blinker_only(self):
    allowed = {bytes.fromhex(d) for d in ("013E000000000000", "02AE000000000000", "07AE023030000000",
                                          "07AE02C0C0000000", "07AE020000000000")}
    for dat in allowed:
      for bus in range(4):
        self.assertEqual(bus == 0, self._tx(common.make_msg(bus, GM_BCM_DIAG_ADDR, dat=dat)))
      self.assertFalse(self._tx(common.make_msg(0, GM_BCM_DIAG_ADDR, dat=dat[:7])))
      # 한 바이트만 달라도 막혀야 한다
      for i in range(8):
        for v in range(0x100):
          changed = dat[:i] + bytes([v]) + dat[i + 1:]
          self.assertEqual(changed in allowed, self._tx(common.make_msg(0, GM_BCM_DIAG_ADDR, dat=changed)))

    # 등 바이트 두 칸의 모든 조합
    for mask in range(0x100):
      for on in range(0x100):
        dat = bytes([0x07, 0xAE, 0x02, mask, on, 0, 0, 0])
        self.assertEqual(dat in allowed, self._tx(common.make_msg(0, GM_BCM_DIAG_ADDR, dat=dat)))

    # 다른 제어 번호는 전부 차단
    for cpid in range(0x100):
      if cpid != 0x02:
        for fill in (0x00, 0x30, 0xC0, 0xFF):
          dat = bytes([0x07, 0xAE, cpid]) + bytes([fill] * 5)
          self.assertFalse(self._tx(common.make_msg(0, GM_BCM_DIAG_ADDR, dat=dat)))

  def test_gm_park_assist_services_only(self):
    # 연결 확인, 통신 중지, 정상 복귀
    allowed = {bytes.fromhex(d) for d in ("013E000000000000", "0128000000000000", "0120000000000000")}
    for dat in allowed:
      for bus in range(4):
        self.assertEqual(bus == 2, self._tx(common.make_msg(bus, GM_PARK_ASSIST_DIAG_ADDR, dat=dat)))
      for length in range(8):
        self.assertFalse(self._tx(common.make_msg(2, GM_PARK_ASSIST_DIAG_ADDR, dat=dat[:length])))
      # 한 바이트만 달라도 막혀야 한다
      for i in range(8):
        for v in range(0x100):
          changed = dat[:i] + bytes([v]) + dat[i + 1:]
          self.assertEqual(changed in allowed, self._tx(common.make_msg(2, GM_PARK_ASSIST_DIAG_ADDR, dat=changed)))
    # 프로그래밍(A5), 장치 제어(AE) 등 다른 서비스는 전부 차단
    for length in range(0x100):
      for service in range(0x100):
        dat = bytes([length, service]) + bytes(6)
        self.assertEqual(dat in allowed, self._tx(common.make_msg(2, GM_PARK_ASSIST_DIAG_ADDR, dat=dat)))

  @staticmethod
  def _park_assist_cmd(angle, counter, start=0, active=0):
    checksum = -(active * 0x20000 + (angle & 0xFFFF) + counter) & 0x3FFFF
    return bytes([counter | (start << 3) | ((-(counter + start) & 0x3) << 4), active << 1]) + \
      (angle & 0xFFFF).to_bytes(2, "big") + bytes([(counter << 2) | (checksum >> 16), (checksum >> 8) & 0xFF, checksum & 0xFF])

  def test_gm_park_assist_cmd_idle_only(self):
    for angle in (-8000, -115, -8, -1, 0, 1, 689, 4619, 8000):
      for counter in range(4):
        dat = self._park_assist_cmd(angle, counter)
        for bus in range(4):
          self.assertEqual(bus == 2, self._tx(common.make_msg(bus, GM_PARK_ASSIST_CMD, dat=dat)))
        self.assertFalse(self._tx(common.make_msg(2, GM_PARK_ASSIST_CMD, dat=dat + b"\x00")))
        self.assertFalse(self._tx(common.make_msg(2, GM_PARK_ASSIST_CMD, dat=dat[:6])))
        # 체크섬이 맞아도 조향 요청이나 작동 비트가 있으면 막혀야 한다
        for start, active in ((1, 0), (0, 1), (1, 1)):
          self.assertFalse(self._tx(common.make_msg(2, GM_PARK_ASSIST_CMD, dat=self._park_assist_cmd(angle, counter, start, active))))
        # 한 바이트만 달라도 막혀야 한다
        for i in range(7):
          for v in range(0x100):
            changed = dat[:i] + bytes([v]) + dat[i + 1:]
            self.assertEqual(changed == dat, self._tx(common.make_msg(2, GM_PARK_ASSIST_CMD, dat=changed)))

  def test_tx_hook_on_wrong_safety_mode(self):
    # No point, since we allow many diagnostic addresses
    pass


if __name__ == "__main__":
  unittest.main()
