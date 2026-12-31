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


class TestElm327GmParkSteer(TestElm327):
  """파라미터 2: P단이나 R·D단 정지 상태에서 핸들을 조금 돌려 보는 주차 시험"""
  START = -115

  def setUp(self):
    super().setUp()
    self.safety.set_safety_hooks(CarParams.SafetyModel.elm327, 2)
    self.safety.init_tests()
    self.now = 1000000
    self.angle, self.torque, self.gear, self.wheel, self.brake = self.START, 0, 1, 0, 0
    self.eps = 2

  def test_rx_hook(self):
    pass  # 이 파라미터는 길이가 맞는 GM 신호만 받는다

  def _signals(self, skip=None):
    self.safety.set_timer(self.now)
    msgs = {
      0x1E5: b"\x5c" + (self.angle & 0xFFFF).to_bytes(2, "big") + bytes(5),
      0x184: bytes(6) + (self.torque & 0x7FF).to_bytes(2, "big"),
      0x1F5: bytes([0, 0, 0, self.gear, 0, 0, 0, 0]),
      0xF1: bytes([0, self.brake, 0, 0, 0, 0]),
      0x335: bytes([self.eps, 0, 0, 0]),
      0x34A: bytes(2) + self.wheel.to_bytes(2, "big") + bytes(1),
    }
    for addr, dat in msgs.items():
      if addr != skip:
        self._rx(common.make_msg(2 if addr == 0x335 else 0, addr, dat=dat))

  def _steer(self, angle, start=0, active=1, dt=20000, skip=None):
    self.now += dt
    self._signals(skip)
    return self._tx(common.make_msg(2, GM_PARK_ASSIST_CMD, dat=self._park_assist_cmd(angle, 0, start, active)))

  def _idle(self):
    self.assertTrue(self._steer(self.angle, active=0))

  # 조향 요청이 이 파라미터에서는 허용되므로 형식 검사만 다시 한다
  def test_gm_park_assist_cmd_idle_only(self):
    # 시작 표시는 있어도 없어도 된다
    allowed = [self._park_assist_cmd(self.START, 1, start, 1) for start in (0, 1)]
    for dat in allowed:
      for i in range(7):
        for v in range(0x100):
          changed = dat[:i] + bytes([v]) + dat[i + 1:]
          self._idle()
          self.now += 20000
          self._signals()
          self.assertEqual(changed in allowed, self._tx(common.make_msg(2, GM_PARK_ASSIST_CMD, dat=changed)), changed.hex())
      for bus in (0, 1, 3):
        self.assertFalse(self._tx(common.make_msg(bus, GM_PARK_ASSIST_CMD, dat=dat)))
    self.assertFalse(self._steer(self.START, start=1, active=0))

  def test_only_param_2(self):
    for param in (0, 1, 4, 0xFFFF):
      self.safety.set_safety_hooks(CarParams.SafetyModel.elm327, param)
      self.assertFalse(self._steer(self.START), param)
      self.assertTrue(self._steer(self.START, active=0), param)

  def test_travel_limit(self):
    for sign in (-1, 1):
      self.angle = self.START
      self._idle()
      for d in range(0, 241, 8):
        self.angle = self.START + sign * d
        self.assertTrue(self._steer(self.START + sign * d))
      # 핸들이 따라왔어도 시작 각도 기준 15도를 넘지 못한다
      self.assertFalse(self._steer(self.START + sign * 241))
      self.assertTrue(self._steer(self.START + sign * 240))
      # 핸들이 15도 넘게 벗어나면 막는다
      self.angle = self.START + sign * 241
      self.assertFalse(self._steer(self.START + sign * 240))

  def test_step_limit(self):
    for step in range(-40, 41):
      self._idle()
      self.assertEqual(abs(step) <= 8, self._steer(self.START + step))
      self._idle()
      self.assertTrue(self._steer(self.START))
      self.assertEqual(abs(step) <= 8, self._steer(self.START + step))

  def test_min_period(self):
    self.assertTrue(self._steer(self.START))
    self.assertFalse(self._steer(self.START, dt=4999))
    self.assertTrue(self._steer(self.START, dt=1))

  def test_parked_and_hands_off(self):
    self.assertTrue(self._steer(self.START))
    for gear in range(16):
      self.gear = gear
      self.assertEqual(gear == 1, self._steer(self.START))
    # R단과 D단은 브레이크를 확실히 밟고 있을 때만
    for gear in range(16):
      self.gear = gear
      for brake in range(0x100):
        self.brake = brake
        self.assertEqual(gear == 1 or (gear in (2, 4) and brake >= 20), self._steer(self.START), (gear, brake))
    self.wheel = 1
    for self.gear, self.brake in ((2, 60), (4, 60)):
      self.assertFalse(self._steer(self.START))
    self.gear, self.brake = 1, 0
    for wheel in (1, 10, 0xFFFF):
      self.wheel = wheel
      self.assertFalse(self._steer(self.START))
    self.wheel = 0
    for self.eps, limit in ((0, 400), (1, 400), (2, 250), (3, 400)):
      for torque in range(-1024, 1024):
        self.torque = torque
        self.assertEqual(abs(torque) <= limit, self._steer(self.START))

  def test_offset_from_wheel(self):
    # EPS가 받아들이기 전에는 현재 핸들 각도에서 3도, 뒤에는 15도까지
    for self.eps, limit in ((1, 48), (2, 240)):
      for sign in (-1, 1):
        self._idle()
        for d in range(0, 241, 4):
          self.assertEqual(d <= limit, self._steer(self.START + sign * d), (self.eps, d))

  def test_lka_idle_only(self):
    allowed = {bytes.fromhex(d) for d in ("00000000", "10000FFF", "20000FFE", "30000FFD")}
    for dat in allowed:
      for bus in range(4):
        self.assertEqual(bus == 0, self._tx(common.make_msg(bus, 0x180, dat=dat)))
      self.assertFalse(self._tx(common.make_msg(0, 0x180, dat=dat + bytes(4))))
      for i in range(4):
        for v in range(0x100):
          changed = dat[:i] + bytes([v]) + dat[i + 1:]
          self.assertEqual(changed in allowed, self._tx(common.make_msg(0, 0x180, dat=changed)))
    # 조향이 켜진 메시지는 체크섬이 맞아도 막혀야 한다
    for torque in (-300, -1, 0, 1, 300):
      for counter in range(4):
        checksum = (0x1000 - 0x800 - (torque & 0x7FF) - counter) & 0xFFF
        dat = bytes([(counter << 4) | 0x8 | ((torque >> 8) & 0x7), torque & 0xFF, checksum >> 8, checksum & 0xFF])
        self.assertFalse(self._tx(common.make_msg(0, 0x180, dat=dat)))
    for param in (0, 1, 4):
      self.safety.set_safety_hooks(CarParams.SafetyModel.elm327, param)
      for dat in allowed:
        self.assertFalse(self._tx(common.make_msg(0, 0x180, dat=dat)))

  def test_stale_signals(self):
    for addr in (0x1E5, 0x184, 0x1F5, 0xF1, 0x335, 0x34A):
      self._idle()
      for i in range(1, 30):
        self.assertEqual(i * 20 < 300, self._steer(self.START, skip=addr), (hex(addr), i))


class TestElm327GmParkHold(TestElm327GmParkSteer):
  """파라미터 3: R단에서 시작해 현재 핸들 각도만 따라가며 D단 저속까지 이어지는지 보는 시험"""

  def setUp(self):
    super().setUp()
    self.safety.set_safety_hooks(CarParams.SafetyModel.elm327, 3)
    self.safety.init_tests()
    self.gear, self.brake, self.eps = 2, 60, 1

  def _start(self):
    self.gear, self.brake, self.wheel, self.torque, self.eps = 2, 60, 0, 0, 1
    self._idle()

  def test_travel_limit(self):
    # 핸들이 같이 움직이면 따라가되 가운데에서 90도까지만
    for sign in (-1, 1):
      self.angle = 0
      self._start()
      for d in range(0, 1441, 24):
        self.angle = sign * d
        self.assertTrue(self._steer(sign * d))
      self.assertFalse(self._steer(sign * 1441))

  def test_step_limit(self):
    for step in range(-40, 41):
      self._start()
      self.assertTrue(self._steer(self.START))
      self.assertEqual(abs(step) <= 24, self._steer(self.START + step))

  def test_offset_from_wheel(self):
    for self.eps in (1, 2):
      for sign in (-1, 1):
        self._idle()
        for d in range(0, 97, 4):
          self.assertEqual(d <= 48, self._steer(self.START + sign * d))

  def test_parked_and_hands_off(self):
    # 시작은 R단, 정지, 브레이크일 때만. 이어 가는 것은 EPS가 조향 중일 때만 N단 정지나 D단 저속까지
    for first in (True, False):
      for eps in range(4):
        for gear in range(16):
          for brake in (0, 19, 20, 60):
            for wheel in (0, 1, 482, 483, 0xFFFF):
              self._start()
              if not first:
                self.assertTrue(self._steer(self.START))
              self.eps, self.gear, self.brake, self.wheel = eps, gear, brake, wheel
              start = gear == 2 and wheel == 0 and brake >= 20
              keep = not first and eps == 2 and ((gear == 3 and wheel == 0) or (gear == 4 and wheel <= 482))
              self.assertEqual(start or keep, self._steer(self.START), (first, eps, gear, brake, wheel))
    self._start()
    for torque in range(-1024, 1024):
      self.torque = torque
      self.assertEqual(abs(torque) <= 400, self._steer(self.START))

  def test_no_restart_while_driving(self):
    self.assertTrue(self._steer(self.START))
    self.eps, self.gear, self.brake, self.wheel = 2, 4, 0, 300
    self.assertTrue(self._steer(self.START))
    self._idle()
    self.assertFalse(self._steer(self.START, start=1))


if __name__ == "__main__":
  unittest.main()
