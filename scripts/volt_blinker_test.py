#!/usr/bin/env python3
"""볼트 외부 깜빡이 주차 시험. openpilot을 끈 상태에서 P단으로 실행한다.

  python scripts/volt_blinker_test.py          BCM 응답만 확인 (아무것도 켜지 않음)
  python scripts/volt_blinker_test.py left     왼쪽 깜빡이 5번
  python scripts/volt_blinker_test.py right    오른쪽 깜빡이 5번
"""
import argparse
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

BCM_REQUEST = 0x241
BCM_RESPONSE = 0x641
BCM_TURN_SIGNALS = 0x140
GEAR = 0x1F5
WHEEL_REAR = 0x34A
BUS = 0

KEEP_ALIVE = bytes.fromhex("013E000000000000")
RELEASE = bytes.fromhex("02AE000000000000")
LAMP_OFF = bytes.fromhex("07AE020000000000")
LAMP_ON = {"left": bytes.fromhex("07AE023030000000"), "right": bytes.fromhex("07AE02C0C0000000")}

BLINK_COUNT = 5
BLINK_HALF_PERIOD = 0.4  # s
KEEP_ALIVE_PERIOD = 2.0  # s
STATE_TIMEOUT = 0.5  # s: 기어와 휠 속도가 이보다 오래되면 중단
GEAR_PARK = 1


class StopTest(Exception):
  pass


class BlinkerTest:
  def __init__(self, panda):
    self.panda = panda
    self.gear = self.wheel = None
    self.gear_t = self.wheel_t = 0.0
    self.turn = None
    self.responses = []
    self.last_keep_alive = 0.0
    self.lamp_sent = False
    self.t0 = time.monotonic()

  def log(self, text):
    print(f"{time.monotonic() - self.t0:6.2f}s  {text}", flush=True)

  def receive(self):
    now = time.monotonic()
    for addr, dat, bus in self.panda.can_recv():
      if bus != BUS:
        continue
      if addr == GEAR and len(dat) >= 4:
        self.gear, self.gear_t = dat[3] & 0xF, now
      elif addr == WHEEL_REAR and len(dat) >= 4:
        self.wheel, self.wheel_t = max(int.from_bytes(dat[0:2], "big"), int.from_bytes(dat[2:4], "big")), now
      elif addr == BCM_RESPONSE:
        self.responses.append(bytes(dat))
        self.log(f"BCM 응답: {bytes(dat).hex(' ')}")
      elif addr == BCM_TURN_SIGNALS and len(dat) >= 3:
        turn = (dat[2] >> 2) & 0x3
        if turn != self.turn:
          self.log(f"0x140 깜빡이 상태: {self.turn} -> {turn} (0 없음, 1 왼쪽, 2 오른쪽)")
          self.turn = turn

  def check_parked(self):
    now = time.monotonic()
    if self.gear is None or now - self.gear_t > STATE_TIMEOUT:
      raise StopTest("기어 신호가 없습니다. 차 전원을 켜고 다시 실행하세요")
    if self.gear != GEAR_PARK:
      raise StopTest(f"P단이 아닙니다 (기어 값 {self.gear})")
    if self.wheel is None or now - self.wheel_t > STATE_TIMEOUT:
      raise StopTest("휠 속도 신호가 없습니다")
    if self.wheel != 0:
      raise StopTest("바퀴가 움직이고 있습니다")

  def send(self, dat):
    self.lamp_sent |= dat in LAMP_ON.values()
    self.panda.can_send(BCM_REQUEST, dat, BUS)

  def run_for(self, seconds, checked=True):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
      self.receive()
      if checked:
        self.check_parked()
        if time.monotonic() - self.last_keep_alive >= KEEP_ALIVE_PERIOD:
          self.last_keep_alive = time.monotonic()
          self.send(KEEP_ALIVE)
      time.sleep(0.01)

  def wait_response(self, dat, positive, name):
    """요청을 보내고 (긍정 응답 첫 바이트들)이 1초 안에 오는지 본다."""
    self.responses.clear()
    blocked = self.panda.health()["safety_tx_blocked"]
    self.send(dat)
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
      self.run_for(0.02)
      for res in self.responses:
        body = res[1:1 + (res[0] & 0xF)]
        if body.startswith(positive):
          self.log(f"{name}: 받음")
          return
        if body[:2] == bytes([0x7F, dat[1]]) and body[2:3] != b"\x78":
          raise StopTest(f"{name}: BCM이 거절했습니다 ({body.hex(' ')})")
    if self.panda.health()["safety_tx_blocked"] != blocked:
      raise StopTest(f"{name}: 판다가 막았습니다. 새 코드로 빌드하고 재부팅했는지 확인하세요")
    raise StopTest(f"{name}: BCM 응답이 없습니다")

  def run(self, side):
    self.run_for(0.5, checked=False)
    self.check_parked()
    self.log("P단, 정지 확인")
    self.last_keep_alive = time.monotonic()
    self.wait_response(KEEP_ALIVE, b"\x7e", "연결 확인")
    if side is None:
      return
    self.wait_response(LAMP_ON[side], b"\xee\x02", f"{side} 켜기")
    for i in range(BLINK_COUNT):
      if i > 0:
        self.send(LAMP_ON[side])
      self.run_for(BLINK_HALF_PERIOD)
      self.send(LAMP_OFF)
      self.run_for(BLINK_HALF_PERIOD)

  def release(self):
    """켠 등을 끄고 제어를 차에 돌려준다. 한 번 놓쳐도 되도록 되풀이한다."""
    self.responses.clear()
    error = None
    for dat in (LAMP_OFF, RELEASE, RELEASE, RELEASE):
      try:
        self.send(dat)
        self.run_for(0.1, checked=False)
      except Exception as e:
        error = e
    released = any(r[1:2] == b"\xee" and (r[0] & 0xF) >= 1 for r in self.responses)
    self.log("제어를 차에 돌려줌" if released and error is None else
             f"돌려주기 응답을 확인하지 못함 ({error}). 깜빡이가 켜져 있으면 다시 실행하세요")


def main():
  parser = argparse.ArgumentParser(description="볼트 외부 깜빡이 주차 시험")
  parser.add_argument("side", nargs="?", choices=("left", "right"), help="없으면 BCM 응답만 확인")
  args = parser.parse_args()

  if subprocess.run(["pgrep", "-f", "pandad"], stdout=subprocess.DEVNULL).returncode == 0:
    sys.exit("openpilot이 켜져 있습니다. 먼저 실행하세요: tmux kill-session -t comma")

  from opendbc.car.structs import CarParams
  from panda import Panda

  # SSH가 끊기거나 중단해도 아래 finally에서 등을 끈다
  def stop(signum, frame):
    raise StopTest("중단됨")
  for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, stop)

  panda = Panda()
  test = BlinkerTest(panda)
  ok = False
  try:
    # 파라미터 1: 버스 1을 OBD로 돌리지 않음. 이 모드에서는 순정 ASCM이 그대로 연결돼 있다
    panda.set_safety_mode(CarParams.SafetyModel.elm327, 1)
    test.run(args.side)
    ok = True
  except StopTest as e:
    test.log(f"중단: {e}")
  finally:
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
      signal.signal(s, signal.SIG_IGN)
    if test.lamp_sent:
      test.release()
    panda.set_safety_mode(CarParams.SafetyModel.noOutput)
    panda.close()
  print("결과: 정상" if ok else "결과: 실패")
  sys.exit(0 if ok else 1)


if __name__ == "__main__":
  main()
