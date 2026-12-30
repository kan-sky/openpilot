#!/usr/bin/env python3
"""볼트 자동주차 조향으로 핸들을 10도 돌렸다가 되돌리는 주차 시험. 핸들이 실제로 움직인다.

openpilot을 끈 상태에서 P단으로 실행하고 핸들에서 손을 뗀다. 가운데 쪽으로 초당 10도로 움직인다.
힘을 주어 핸들을 잡거나 Ctrl+C를 누르면 바로 조향을 놓는다.

  python scripts/volt_park_assist_steer_test.py
"""
import time

from volt_park_assist_takeover_test import CMD_PERIOD, EPS_READY, MAIN_BUS, StopTest, TakeoverTest, main

PSCM_STATUS = 0x184
UNIT = 0.0625  # 도
EPS_STEERING = 2
EPS_FAULT = 3

TRAVEL = 10.0  # 도
RATE = 10.0  # 도/s
MAX_OFFSET = 13.0  # 도: 시작 각도에서 핸들이 이보다 벗어나면 중단
MAX_DRIVER_TORQUE = 1.5  # Nm
REQUEST_START_COUNT = 6  # 순정은 처음 6개에만 시작 표시를 넣는다
REQUEST_TIMEOUT = 4.0  # s
HOLD_TIME = 1.0  # s
MOVED_RATIO = 0.7  # 목표의 이만큼 움직이면 성공


def steer_cmd(angle, counter, start):
  """조향을 요청하는 0x337"""
  checksum = -(0x20000 + (angle & 0xFFFF) + counter) & 0x3FFFF
  return bytes([counter | (start << 3) | ((-(counter + start) & 0x3) << 4), 0x02]) + (angle & 0xFFFF).to_bytes(2, "big") + \
    bytes([(counter << 2) | (checksum >> 16), (checksum >> 8) & 0xFF, checksum & 0xFF])


class SteerTest(TakeoverTest):
  # 2: 1과 같고, P단에서 시작 각도 15도 안의 느린 조향 명령을 추가로 허용한다
  SAFETY_PARAM = 2
  RESULTS = {None: "판단하지 못함", True: "핸들이 명령대로 움직임", False: "핸들이 움직이지 않음"}

  def __init__(self, panda):
    super().__init__(panda)
    self.steering = False
    self.steer_count = 0
    self.cmd = 0.0
    self.target = None
    self.torque = None
    self.start_angle = None
    self.max_torque = self.max_lag = 0.0

  def on_message(self, addr, dat, bus):
    if bus == MAIN_BUS and addr == PSCM_STATUS and len(dat) == 8:
      raw = int.from_bytes(dat[6:8], "big") & 0x7FF
      self.torque = (raw - 0x800 if raw & 0x400 else raw) * 0.01

  def make_cmd(self):
    if not self.steering:
      return super().make_cmd()
    # 받아들여지기 전에는 현재 핸들 각도를, 그 뒤에는 목표를 천천히 따라간다
    step = RATE * CMD_PERIOD / UNIT
    target = self.angle if self.target is None else self.target
    self.cmd += max(-step, min(step, target - self.cmd))
    self.steer_count += 1
    return steer_cmd(round(self.cmd), self.counter, int(self.steer_count <= REQUEST_START_COUNT))

  def check_parked(self):
    super().check_parked()
    if not self.steering:
      return
    if self.eps_state == EPS_FAULT:
      raise StopTest("EPS가 이상을 표시했습니다 (상태 3)")
    if self.torque is None or abs(self.torque) > MAX_DRIVER_TORQUE:
      raise StopTest(f"핸들에 힘이 감지됐습니다 ({self.torque} Nm)")
    if abs(self.angle - self.start_angle) * UNIT > MAX_OFFSET:
      raise StopTest("핸들이 시험 범위를 벗어났습니다")
    if self.target is not None:
      if self.eps_state != EPS_STEERING:
        raise StopTest(f"EPS가 조향을 놓았습니다 (상태 {self.eps_state})")
      self.max_torque = max(self.max_torque, abs(self.torque))
      self.max_lag = max(self.max_lag, abs(self.cmd - self.angle) * UNIT)

  def show(self, name):
    self.log(f"{name}: 명령 {(self.cmd - self.start_angle) * UNIT:+.1f}도, 핸들 {(self.angle - self.start_angle) * UNIT:+.1f}도, 토크 {self.torque:.2f} Nm")

  def move_to(self, target, name):
    self.target = target
    while abs(self.cmd - target) > 0.5:
      self.run_for(0.25)
      self.show(name)
    self.run_for(HOLD_TIME)
    self.show(f"{name} 끝")

  def release(self):
    if self.steering:
      self.steering = False
      self.log("조향 놓음")

  def run(self):
    """핸들이 목표의 대부분을 움직였으면 True, 아니면 False."""
    self.take_over()
    self.run_for(HOLD_TIME)
    if not self.sending or self.sent_count == 0:
      raise StopTest("0x337이 섀시 버스로 나가지 않았습니다")
    if self.eps_state != EPS_READY:
      raise StopTest(f"이어받은 뒤 EPS 상태가 1이 아닙니다 ({self.eps_state})")
    if self.torque is None or abs(self.torque) > MAX_DRIVER_TORQUE:
      raise StopTest(f"핸들에 힘이 감지됐습니다 ({self.torque} Nm). 손을 떼고 다시 실행하세요")

    self.start_angle = self.angle
    self.cmd = float(self.angle)
    self.log(f"조향 요청. 현재 핸들 {self.angle * UNIT:.1f}도")
    self.steering = True
    requested = time.monotonic()
    while self.eps_state != EPS_STEERING:
      self.run_for(0.02)
      if time.monotonic() - requested > REQUEST_TIMEOUT:
        raise StopTest("EPS가 조향 요청을 받아들이지 않았습니다. 핸들은 움직이지 않았습니다")
    self.log(f"EPS가 {time.monotonic() - requested:.2f}초 만에 받아들임")

    start = round(self.cmd)
    direction = -1 if start > 0 else 1
    self.move_to(start + direction * TRAVEL / UNIT, "돌리기")
    moved = (self.angle - self.start_angle) * UNIT * direction
    self.move_to(start, "되돌리기")
    self.release()
    self.run_for(HOLD_TIME)
    self.log(f"움직인 각도 {moved:.1f}도, 끝난 위치 {(self.angle - self.start_angle) * UNIT:+.1f}도, "
             f"가장 큰 명령과의 차이 {self.max_lag:.1f}도, 가장 큰 토크 {self.max_torque:.2f} Nm")
    return moved >= TRAVEL * MOVED_RATIO

  def restore(self):
    self.release()
    return super().restore()


if __name__ == "__main__":
  main(SteerTest)
