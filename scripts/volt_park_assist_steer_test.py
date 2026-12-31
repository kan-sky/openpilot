#!/usr/bin/env python3
"""볼트 자동주차 조향으로 핸들을 10도 돌렸다가 되돌리는 주차 시험. 핸들이 실제로 움직인다.

openpilot을 끈 상태에서 실행하고 핸들에서 손을 뗀다. 가운데 쪽으로 초당 10도로 움직인다.
힘을 주어 핸들을 잡거나 Ctrl+C를 누르면 바로 조향을 놓는다.

  python scripts/volt_park_assist_steer_test.py            P단
  python scripts/volt_park_assist_steer_test.py --reverse  R단. 끝날 때까지 브레이크를 밟고 있어야 한다
  python scripts/volt_park_assist_steer_test.py --drive    D단. 끝날 때까지 브레이크를 밟고 있어야 한다
"""
import argparse
import time

from volt_park_assist_takeover_test import CHASSIS_BUS, CMD_PERIOD, EPS_READY, MAIN_BUS, PARK_ASSIST_STATUS, StopTest, TakeoverTest, main

PSCM_STATUS = 0x184
BRAKE_PEDAL = 0xF1
LKA_CMD = 0x180
LKA_PERIOD = 0.1  # s
LKA_WAIT = 3.0  # s
MIN_BRAKE = 30
UNIT = 0.0625  # 도
EPS_STEERING = 2
EPS_FAULT = 3

TRAVEL = 10.0  # 도
RATE = 10.0  # 도/s
MAX_OFFSET = 13.0  # 도: 시작 각도에서 핸들이 이보다 벗어나면 중단
MAX_TORQUE_BEFORE = 1.5  # Nm: 요청하기 전
# EPS는 요청을 받으면 받아들이기 전에 핸들을 잠깐 흔든다. 순정 기록에서 2.8 Nm까지 나왔다
MAX_TORQUE_WAITING = 3.5  # Nm
MAX_TORQUE_STEERING = 2.0  # Nm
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
  # 2: 1과 같고, 정지 상태에서 시작 각도 15도 안의 느린 조향 명령과 토크 0인 0x180을 추가로 허용한다
  SAFETY_PARAM = 2
  RESULTS = {None: "판단하지 못함", True: "핸들이 명령대로 움직임", False: "핸들이 움직이지 않음"}

  def __init__(self, panda):
    super().__init__(panda)
    self.steering = False
    self.steer_count = 0
    self.cmd = 0.0
    self.target = None
    self.torque = None
    self.brake = None
    self.lka_status = None
    self.lka_counter = 0
    self.last_lka = 0.0
    self.driver_input = None
    self.start_angle = None
    self.max_torque = self.max_lag = self.wait_torque = 0.0

  def on_message(self, addr, dat, bus):
    if bus == MAIN_BUS and addr == PSCM_STATUS and len(dat) == 8:
      raw = int.from_bytes(dat[6:8], "big") & 0x7FF
      self.torque = (raw - 0x800 if raw & 0x400 else raw) * 0.01
      status = (dat[0] >> 3) & 0x7
      if status != self.lka_status:
        self.log(f"0x184 차선유지 상태: {self.lka_status} -> {status} (0 대기, 1 작동, 2 일시 제한, 3 고장)")
        self.lka_status = status
    elif bus == MAIN_BUS and addr == BRAKE_PEDAL and len(dat) == 6:
      self.brake = dat[1]
    elif bus == CHASSIS_BUS and addr == PARK_ASSIST_STATUS and len(dat) == 4:
      driver_input = (dat[0] >> 3) & 0x1
      if self.steering and driver_input != self.driver_input:
        self.log(f"0x335 운전자 입력 표시: {driver_input}")
      self.driver_input = driver_input

  def on_tick(self, now):
    # openpilot이 평소 보내는 것과 같은 차선유지 대기 메시지. 조향 힘은 없다
    if now - self.last_lka >= LKA_PERIOD:
      self.last_lka = now
      self.lka_counter = (self.lka_counter + 1) & 0x3
      checksum = -self.lka_counter & 0xFFF
      self.panda.can_send(LKA_CMD, bytes([self.lka_counter << 4, 0, checksum >> 8, checksum & 0xFF]), MAIN_BUS)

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
    self.wait_torque = max(self.wait_torque, abs(self.torque)) if self.target is None else self.wait_torque
    if abs(self.torque) > (MAX_TORQUE_WAITING if self.target is None else MAX_TORQUE_STEERING):
      raise StopTest(f"핸들에 힘이 감지됐습니다 ({self.torque:.2f} Nm)")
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

  def request_steering(self):
    """0x337을 이어받고 EPS가 조향을 받아들일 때까지 요청한다."""
    self.take_over()
    self.run_for(HOLD_TIME)
    if not self.sending or self.sent_count == 0:
      raise StopTest("0x337이 섀시 버스로 나가지 않았습니다")
    if self.eps_state != EPS_READY:
      raise StopTest(f"이어받은 뒤 EPS 상태가 1이 아닙니다 ({self.eps_state})")
    if self.torque is None or abs(self.torque) > MAX_TORQUE_BEFORE:
      raise StopTest(f"핸들에 힘이 감지됐습니다 ({self.torque} Nm). 손을 떼고 다시 실행하세요")

    end = time.monotonic() + LKA_WAIT
    while self.lka_status != 0 and time.monotonic() < end:
      self.run_for(0.02)
    self.log(f"요청 직전: 차선유지 상태 {self.lka_status}, 운전자 입력 표시 {self.driver_input}, 토크 {self.torque:.2f} Nm, 브레이크 {self.brake}")

    self.start_angle = self.angle
    self.cmd = float(self.angle)
    self.log(f"조향 요청. 현재 핸들 {self.angle * UNIT:.1f}도")
    self.driver_input = None
    self.steering = True
    requested = time.monotonic()
    while self.eps_state != EPS_STEERING:
      self.run_for(0.02)
      if time.monotonic() - requested > REQUEST_TIMEOUT:
        raise StopTest(f"EPS가 조향 요청을 받아들이지 않았습니다. 기다리는 동안 가장 큰 토크 {self.wait_torque:.2f} Nm")
    self.log(f"EPS가 {time.monotonic() - requested:.2f}초 만에 받아들임. 기다리는 동안 가장 큰 토크 {self.wait_torque:.2f} Nm")

  def run(self):
    """핸들이 목표의 대부분을 움직였으면 True, 아니면 False."""
    self.request_steering()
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


class BrakeHeldSteerTest(SteerTest):
  def check_parked(self):
    super().check_parked()
    if self.brake is None or self.brake < MIN_BRAKE:
      raise StopTest(f"브레이크를 충분히 밟고 있지 않습니다 ({self.brake}). 끝까지 밟고 계세요")


class ReverseSteerTest(BrakeHeldSteerTest):
  GEAR_VALUE, GEAR_NAME = 2, "R단"


class DriveSteerTest(BrakeHeldSteerTest):
  GEAR_VALUE, GEAR_NAME = 4, "D단"


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description="볼트 자동주차 조향 주차 시험")
  gear = parser.add_mutually_exclusive_group()
  gear.add_argument("--reverse", action="store_true", help="R단에서 브레이크를 밟은 채 시험")
  gear.add_argument("--drive", action="store_true", help="D단에서 브레이크를 밟은 채 시험")
  args = parser.parse_args()
  main(ReverseSteerTest if args.reverse else DriveSteerTest if args.drive else SteerTest)
