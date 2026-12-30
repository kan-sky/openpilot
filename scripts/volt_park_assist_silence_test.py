#!/usr/bin/env python3
"""볼트 주차 보조 모듈(K182)의 통신을 약 10초 멈췄다가 되돌리는 주차 시험.

openpilot을 끈 상태에서 P단으로 실행한다. 조향 명령은 보내지 않는다.

  python scripts/volt_park_assist_silence_test.py
"""
import os
import signal
import subprocess
import sys
import time
from collections import Counter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

REQUEST = 0x259
RESPONSE = 0x659
PARK_ASSIST_CMD = 0x337  # K182가 섀시 버스로 늘 보내는 메시지
PARK_ASSIST_STATUS = 0x335  # EPS의 자동주차 조향 상태
GEAR = 0x1F5
WHEEL_REAR = 0x34A
MAIN_BUS = 0
CHASSIS_BUS = 2
CAR_BUSES = 3

TESTER_PRESENT = bytes.fromhex("013E000000000000")
DISABLE_COMM = bytes.fromhex("0128000000000000")
RETURN_TO_NORMAL = bytes.fromhex("0120000000000000")

BASELINE_TIME = 5.0  # s
SILENCE_TIME = 10.0  # s
SETTLE_TIME = 0.5  # s: 응답 직후 남은 메시지는 세지 않는다
RECOVERY_TIME = 7.0  # s: 복귀 명령을 놓쳐도 모듈이 스스로 돌아오는 시간(약 5초)보다 길게
KEEP_ALIVE_PERIOD = 2.0  # s
HEARTBEAT_PERIOD = 0.5  # s: 5초 끊기면 판다가 송신을 끈다
STATE_TIMEOUT = 0.5  # s: 기어와 휠 속도가 이보다 오래되면 중단
GEAR_PARK = 1


class StopTest(Exception):
  pass


class SilenceTest:
  def __init__(self, panda):
    self.panda = panda
    self.gear = self.wheel = None
    self.gear_t = self.wheel_t = 0.0
    self.eps_state = None
    self.counts = Counter()
    self.responses = []
    self.last_heartbeat = self.last_keep_alive = 0.0
    self.keep_alive = False
    self.disable_sent = False
    self.t0 = time.monotonic()

  def log(self, text):
    print(f"{time.monotonic() - self.t0:6.2f}s  {text}", flush=True)

  def send(self, dat):
    self.panda.can_send(REQUEST, dat, CHASSIS_BUS)

  def receive(self):
    now = time.monotonic()
    if now - self.last_heartbeat >= HEARTBEAT_PERIOD:
      self.last_heartbeat = now
      self.panda.send_heartbeat(engaged=False)
    for addr, dat, bus in self.panda.can_recv():
      if bus >= CAR_BUSES:
        continue
      self.counts[(bus, addr)] += 1
      if bus == MAIN_BUS and addr == GEAR and len(dat) >= 4:
        self.gear, self.gear_t = dat[3] & 0xF, now
      elif bus == MAIN_BUS and addr == WHEEL_REAR and len(dat) >= 4:
        self.wheel, self.wheel_t = max(int.from_bytes(dat[0:2], "big"), int.from_bytes(dat[2:4], "big")), now
      elif bus == CHASSIS_BUS and addr == PARK_ASSIST_STATUS and len(dat) >= 1:
        state = dat[0] & 0x3
        if state != self.eps_state:
          self.log(f"0x335 EPS 상태: {self.eps_state} -> {state} (0 불가, 1 준비, 2 조향 중)")
          self.eps_state = state
      elif bus == CHASSIS_BUS and addr == RESPONSE:
        self.responses.append(bytes(dat))
        self.log(f"0x659 응답: {bytes(dat).hex(' ')}")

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

  def run_for(self, seconds, checked=True):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
      self.receive()
      if checked:
        self.check_parked()
      if self.keep_alive and time.monotonic() - self.last_keep_alive >= KEEP_ALIVE_PERIOD:
        self.last_keep_alive = time.monotonic()
        self.send(TESTER_PRESENT)
      time.sleep(0.01)

  def request(self, dat, name, checked=True):
    """긍정 응답이 1초 안에 오면 True, 아니면 이유를 남기고 False."""
    self.responses.clear()
    blocked = self.panda.health()["safety_tx_blocked"]
    self.log(f"{name} 보냄")
    self.send(dat)
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
      self.run_for(0.02, checked)
      for res in self.responses:
        body = res[1:1 + (res[0] & 0xF)]
        if body[:1] == bytes([dat[1] + 0x40]):
          self.log(f"{name}: 받아들임")
          return True
        if body[:2] == bytes([0x7F, dat[1]]) and body[2:3] != b"\x78":
          self.log(f"{name}: 모듈이 거절함 ({body.hex(' ')})")
          return False
    if self.panda.health()["safety_tx_blocked"] != blocked:
      self.log(f"{name}: 판다가 막았습니다. 새 코드로 빌드하고 재부팅했는지 확인하세요")
    else:
      self.log(f"{name}: 응답 없음")
    return False

  def measure(self, seconds, checked=True):
    self.counts.clear()
    self.run_for(seconds, checked)
    return Counter(self.counts)

  def run(self):
    """0x337이 멈췄으면 True, 계속 나오면 False."""
    self.run_for(1.0, checked=False)
    self.check_parked()
    self.log("P단, 정지 확인")
    before = self.measure(BASELINE_TIME)
    self.log(f"평소: 0x337 {BASELINE_TIME:.0f}초에 {before[(CHASSIS_BUS, PARK_ASSIST_CMD)]}개")
    if before[(CHASSIS_BUS, PARK_ASSIST_CMD)] == 0:
      raise StopTest("섀시 버스에 0x337이 없습니다. 주차 보조 모듈이 꺼져 있어 판단할 수 없습니다")
    if not self.request(TESTER_PRESENT, "연결 확인"):
      raise StopTest("연결 확인에 실패했습니다")

    self.disable_sent = True
    if not self.request(DISABLE_COMM, "통신 중지"):
      raise StopTest("통신 중지 명령이 확인되지 않았습니다")
    self.keep_alive = True
    self.last_keep_alive = time.monotonic()
    self.run_for(SETTLE_TIME)
    during = self.measure(SILENCE_TIME)

    count = during[(CHASSIS_BUS, PARK_ASSIST_CMD)]
    self.log(f"중지 중: 0x337 {SILENCE_TIME:.0f}초에 {count}개")
    # 평소 1초에 한 번 이상 나오던 것만 비교한다
    gone = [k for k, n in before.items() if n >= BASELINE_TIME - 1 and during[k] == 0]
    self.log("함께 사라진 메시지: " + (", ".join(f"버스 {b} {a:#x}" for b, a in sorted(gone)) or "없음"))
    return count == 0

  def restore(self):
    """통신을 되돌리고 0x337이 다시 나오는지 확인한다."""
    self.keep_alive = False
    for _ in range(3):
      try:
        if self.request(RETURN_TO_NORMAL, "정상 복귀", checked=False):
          break
      except Exception as e:
        self.log(f"정상 복귀 전송 오류: {e}")
    try:
      self.run_for(SETTLE_TIME, checked=False)
      end = time.monotonic() + RECOVERY_TIME
      while time.monotonic() < end:
        if self.measure(1.0, checked=False)[(CHASSIS_BUS, PARK_ASSIST_CMD)] > 0:
          self.log("0x337이 다시 나옵니다. 복귀 확인")
          return True
    except Exception as e:
      self.log(f"복귀 확인 오류: {e}")
    self.log("0x337이 돌아오지 않았습니다. 차 전원을 끄고 2분 뒤 다시 켜세요")
    return False


def main():
  if subprocess.run(["pgrep", "-f", "pandad"], stdout=subprocess.DEVNULL).returncode == 0:
    sys.exit("openpilot이 켜져 있습니다. 먼저 실행하세요: tmux kill-session -t comma")

  from opendbc.car.structs import CarParams
  from panda import Panda

  # SSH가 끊기거나 중단해도 아래 finally에서 통신을 되돌린다
  def stop(signum, frame):
    raise StopTest("중단됨")
  signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
  for s in signals:
    signal.signal(s, stop)

  panda = Panda()
  test = SilenceTest(panda)
  silenced = None
  restored = True
  try:
    # 파라미터 1: 버스 1을 OBD로 돌리지 않음. 이 모드에서는 순정 ASCM이 그대로 연결돼 있다
    panda.set_safety_mode(CarParams.SafetyModel.elm327, 1)
    silenced = test.run()
  except StopTest as e:
    test.log(f"중단: {e}")
  finally:
    for s in signals:
      signal.signal(s, signal.SIG_IGN)
    # 화면 출력이 끊겨도 되돌리기는 끝까지 한다
    try:
      print("", end="", flush=True)
    except OSError:
      sys.stdout = open(os.devnull, "w")
    if test.disable_sent:
      restored = test.restore()
    panda.set_safety_mode(CarParams.SafetyModel.noOutput)
    panda.close()

  result = {None: "판단하지 못함", True: "0x337이 멈춤", False: "0x337이 멈추지 않음"}[silenced]
  print(f"결과: {result}, " + ("정상 복귀됨" if restored else "복귀 확인 안 됨"))
  sys.exit(0 if silenced is not None and restored else 1)


if __name__ == "__main__":
  main()
