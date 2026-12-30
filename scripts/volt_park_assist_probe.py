#!/usr/bin/env python3
"""볼트 주차 보조 모듈(K182)이 섀시 버스에서 진단에 응답하는지 확인한다.

openpilot을 끈 상태에서 P단으로 실행한다. 연결 확인(01 3E)만 보내며 모듈의 동작은 바꾸지 않는다.

  python scripts/volt_park_assist_probe.py
"""
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

REQUEST = 0x259
RESPONSE = 0x659
PARK_ASSIST_CMD = 0x337  # K182가 섀시 버스로 늘 보내는 메시지
GEAR = 0x1F5
WHEEL_REAR = 0x34A
MAIN_BUS = 0
CHASSIS_BUS = 2
SENT_OFFSET = 128  # 판다가 실제로 보낸 메시지는 버스 번호 + 128로 돌아온다

TESTER_PRESENT = bytes.fromhex("013E000000000000")
ATTEMPTS = 3
STATE_TIMEOUT = 0.5  # s: 기어와 휠 속도가 이보다 오래되면 중단
GEAR_PARK = 1


class StopTest(Exception):
  pass


class ParkAssistProbe:
  def __init__(self, panda):
    self.panda = panda
    self.gear = self.wheel = None
    self.gear_t = self.wheel_t = 0.0
    self.cmd_count = 0
    self.sent_count = 0
    self.responses = []
    self.t0 = time.monotonic()

  def log(self, text):
    print(f"{time.monotonic() - self.t0:6.2f}s  {text}", flush=True)

  def receive(self):
    now = time.monotonic()
    for addr, dat, bus in self.panda.can_recv():
      if bus == MAIN_BUS and addr == GEAR and len(dat) >= 4:
        self.gear, self.gear_t = dat[3] & 0xF, now
      elif bus == MAIN_BUS and addr == WHEEL_REAR and len(dat) >= 4:
        self.wheel, self.wheel_t = max(int.from_bytes(dat[0:2], "big"), int.from_bytes(dat[2:4], "big")), now
      elif bus == CHASSIS_BUS and addr == PARK_ASSIST_CMD:
        self.cmd_count += 1
      elif bus == CHASSIS_BUS + SENT_OFFSET and addr == REQUEST:
        self.sent_count += 1
      elif bus < SENT_OFFSET and addr == RESPONSE:
        self.responses.append((bus, bytes(dat)))
        self.log(f"0x659 응답 (버스 {bus}): {bytes(dat).hex(' ')}")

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
      time.sleep(0.01)

  def run(self):
    """응답이 오면 True, 보냈는데 응답이 없으면 False."""
    self.run_for(1.0, checked=False)
    self.check_parked()
    self.log("P단, 정지 확인")
    if self.cmd_count == 0:
      raise StopTest("섀시 버스에 0x337이 없습니다. 주차 보조 모듈이 꺼져 있어 판단할 수 없습니다")
    self.log(f"주차 보조 모듈 켜져 있음 (0x337 1초에 {self.cmd_count}개)")

    for i in range(ATTEMPTS):
      blocked = self.panda.health()["safety_tx_blocked"]
      self.log(f"연결 확인 보냄 ({i + 1}/{ATTEMPTS})")
      self.panda.can_send(REQUEST, TESTER_PRESENT, CHASSIS_BUS)
      self.run_for(1.0)
      if self.panda.health()["safety_tx_blocked"] != blocked:
        raise StopTest("판다가 막았습니다. 새 코드로 빌드하고 재부팅했는지 확인하세요")
    if self.sent_count == 0:
      raise StopTest("메시지가 섀시 버스로 나가지 않았습니다. 응답 여부를 판단할 수 없습니다")
    return any(bus == CHASSIS_BUS for bus, _ in self.responses)


def main():
  if subprocess.run(["pgrep", "-f", "pandad"], stdout=subprocess.DEVNULL).returncode == 0:
    sys.exit("openpilot이 켜져 있습니다. 먼저 실행하세요: tmux kill-session -t comma")

  from opendbc.car.structs import CarParams
  from panda import Panda

  def stop(signum, frame):
    raise StopTest("중단됨")
  for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, stop)

  panda = Panda()
  probe = ParkAssistProbe(panda)
  answered = None
  try:
    # 파라미터 1: 버스 1을 OBD로 돌리지 않음. 이 모드에서는 순정 ASCM이 그대로 연결돼 있다
    panda.set_safety_mode(CarParams.SafetyModel.elm327, 1)
    answered = probe.run()
  except StopTest as e:
    probe.log(f"중단: {e}")
  finally:
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
      signal.signal(s, signal.SIG_IGN)
    panda.set_safety_mode(CarParams.SafetyModel.noOutput)
    panda.close()

  if answered is None:
    print("결과: 판단하지 못함")
    sys.exit(1)
  print("결과: 섀시 버스에서 응답함" if answered else "결과: 섀시 버스에서 응답 없음")


if __name__ == "__main__":
  main()
