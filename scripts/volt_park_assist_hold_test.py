#!/usr/bin/env python3
"""R단에서 시작한 볼트 자동주차 조향이 D단과 10 km/h 위에서도 이어지는지 보는 시험.

openpilot을 끈 상태에서 R단, 브레이크를 밟은 채 실행하고 안내가 나오면 D단으로 바꾼다.
명령은 항상 현재 핸들 각도를 따라가므로 핸들을 스스로 돌리지 않는다. 시작할 때만 EPS가 핸들을 잠깐 흔든다.

  python scripts/volt_park_assist_hold_test.py         D단에서 브레이크를 밟고 정지한 채 5초
  python scripts/volt_park_assist_hold_test.py --roll  빈 공터에서 직접 운전해 12 km/h까지 직진. 명령은 동승자가 실행한다
"""
import argparse
import time

from volt_park_assist_steer_test import EPS_STEERING, MAX_TORQUE_WAITING, UNIT, BrakeHeldSteerTest, steer_cmd, REQUEST_START_COUNT
from volt_park_assist_takeover_test import STATE_TIMEOUT, StopTest, main

GEAR_R, GEAR_N, GEAR_D = 2, 3, 4
SPEED_UNIT = 0.0311  # km/h
MAX_STEP = 20  # 메시지 하나에 1.25도
MAX_LAG = 2.0  # 도: 핸들을 빨리 돌려 명령이 이만큼 뒤처지면 놓는다
MAX_ANGLE = 45.0  # 도
GRAB_TORQUE = 2.5  # Nm: 이만큼 힘을 준 직후 풀리면 속도 때문인지 알 수 없다
SHIFT_TIMEOUT = 20.0  # s
PARKED_HOLD_TIME = 5.0  # s
ROLL_TIMEOUT = 60.0  # s
TARGET_SPEED = 12.0  # km/h
TARGET_TIME = 1.0  # s
MAX_SPEED = 14.0  # km/h
STOP_TIMEOUT = 60.0  # s


class Dropped(Exception):
  pass


class HoldTest(BrakeHeldSteerTest):
  # 3: 0x337은 R단에서 시작해 현재 핸들 각도 3도 안, D단 15 km/h까지만 허용한다
  SAFETY_PARAM = 3
  GEAR_VALUE, GEAR_NAME = GEAR_R, "R단"
  RESULTS = {None: "판단하지 못함", True: "D단에서도 조향이 이어짐", False: "조향이 도중에 풀림"}

  def __init__(self, panda):
    super().__init__(panda)
    self.accepted = False
    self.rolling = False
    self.top_speed = 0.0
    self.torques = []

  @property
  def speed(self):
    return self.wheel * SPEED_UNIT

  def make_cmd(self):
    if not self.steering:
      return super().make_cmd()
    self.cmd += max(-MAX_STEP, min(MAX_STEP, self.angle - self.cmd))
    self.steer_count += 1
    return steer_cmd(round(self.cmd), self.counter, int(self.steer_count <= REQUEST_START_COUNT))

  def check_parked(self):
    if not self.accepted:
      super().check_parked()
      return
    now = time.monotonic()
    if now - self.gear_t > STATE_TIMEOUT or now - self.wheel_t > STATE_TIMEOUT:
      raise StopTest("기어나 휠 속도 신호가 끊겼습니다")
    if not self.steering:
      return
    self.top_speed = max(self.top_speed, self.speed)
    self.torques = [(t, tq) for t, tq in self.torques if now - t < 0.5] + [(now, abs(self.torque))]
    if self.eps_state != EPS_STEERING:
      raise Dropped
    if self.gear not in (GEAR_R, GEAR_N, GEAR_D):
      raise StopTest(f"R, N, D단이 아닙니다 (기어 값 {self.gear})")
    if not self.rolling:
      if self.wheel != 0:
        raise StopTest("바퀴가 움직이고 있습니다")
      if self.gear != GEAR_N and self.brake < 30:
        raise StopTest(f"브레이크를 충분히 밟고 있지 않습니다 ({self.brake})")
    elif self.gear != GEAR_D:
      raise StopTest(f"D단이 아닙니다 (기어 값 {self.gear})")
    if self.speed > MAX_SPEED:
      raise StopTest(f"너무 빠릅니다 ({self.speed:.1f} km/h)")
    if abs(self.torque) > MAX_TORQUE_WAITING:
      raise StopTest(f"핸들에 힘이 감지됐습니다 ({self.torque:.2f} Nm)")
    if abs(self.angle - self.cmd) * UNIT > MAX_LAG or abs(self.angle) * UNIT > MAX_ANGLE:
      raise StopTest("핸들을 너무 빨리 또는 많이 돌렸습니다")

  def status(self, name):
    self.log(f"{name}: 기어 {self.gear}, {self.speed:.1f} km/h, 핸들 {self.angle * UNIT:.1f}도, 토크 {self.torque:.2f} Nm, EPS 상태 {self.eps_state}")

  def shift_to_drive(self):
    self.log(">>> 브레이크를 밟은 채 D단으로 바꾸세요")
    end = time.monotonic() + SHIFT_TIMEOUT
    while self.gear != GEAR_D:
      self.run_for(0.02)
      if time.monotonic() > end:
        raise StopTest("20초 안에 D단으로 바꾸지 않았습니다")
    self.status("D단 확인")

  def hold(self):
    end = time.monotonic() + PARKED_HOLD_TIME
    while time.monotonic() < end:
      self.run_for(1.0)
      self.status("유지")

  def run(self):
    """끝까지 조향 중이면 True, EPS가 먼저 놓으면 False."""
    self.request_steering()
    self.accepted = True
    kept = True
    try:
      self.shift_to_drive()
      self.hold()
    except Dropped:
      torque = max(tq for _, tq in self.torques)
      self.status("EPS가 조향을 놓음")
      self.log(f"풀리기 직전 0.5초의 가장 큰 토크 {torque:.2f} Nm, 운전자 입력 표시 {self.driver_input}")
      if torque > GRAB_TORQUE:
        raise StopTest("핸들에 준 힘 때문에 풀렸을 수 있습니다") from None
      kept = False
    self.release()
    self.log(f"조향 중 최고 속도 {self.top_speed:.1f} km/h")
    return kept

  def restore(self):
    # 움직이는 동안에는 조향 요청 없이 이어받기만 계속하고, 멈춘 뒤에 순정으로 되돌린다
    self.release()
    try:
      if self.wheel:
        self.log(">>> 천천히 브레이크를 밟아 멈추세요. 멈추면 순정으로 되돌립니다")
      end = time.monotonic() + STOP_TIMEOUT
      while self.wheel and self.sending and time.monotonic() < end:
        self.run_for(0.1, checked=False)
    except Exception as e:
      self.log(f"정지 대기 오류: {e}")
    return super().restore()


class RollTest(HoldTest):
  RESULTS = {None: "판단하지 못함", True: "12 km/h에서도 조향이 이어짐", False: "조향이 도중에 풀림"}

  def hold(self):
    self.rolling = True
    self.log(">>> 직진으로 천천히 출발해 12 km/h까지 올리세요. 핸들은 가볍게 잡으세요")
    end = time.monotonic() + ROLL_TIMEOUT
    reached = None
    while reached is None or time.monotonic() - reached < TARGET_TIME:
      self.run_for(0.25)
      self.status("주행")
      if self.speed < TARGET_SPEED:
        reached = None
      elif reached is None:
        reached = time.monotonic()
      if time.monotonic() > end:
        raise StopTest("60초 안에 12 km/h에 이르지 않았습니다")


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description="볼트 자동주차 조향 유지 시험")
  parser.add_argument("--roll", action="store_true", help="빈 공터에서 12 km/h까지 직진하며 시험")
  main(RollTest if parser.parse_args().roll else HoldTest)
