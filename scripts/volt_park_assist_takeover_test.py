#!/usr/bin/env python3
"""볼트 주차 보조 모듈(K182)의 0x337을 약 10초 대신 보내고 되돌리는 주차 시험.

openpilot을 끈 상태에서 P단으로 실행한다. 순정이 평소에 보내는 것처럼 현재 핸들 각도만 담아
보내며 조향은 요청하지 않는다. EPS 상태(0x335)가 계속 1이면 성공이다.

  python scripts/volt_park_assist_takeover_test.py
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
STEERING_ANGLE = 0x1E5
GEAR = 0x1F5
WHEEL_REAR = 0x34A
MAIN_BUS = 0
CHASSIS_BUS = 2
CAR_BUSES = 3
SENT_OFFSET = 128  # 판다가 실제로 보낸 메시지는 버스 번호 + 128로 돌아온다
EPS_READY = 1

TESTER_PRESENT = bytes.fromhex("013E000000000000")
DISABLE_COMM = bytes.fromhex("0128000000000000")
RETURN_TO_NORMAL = bytes.fromhex("0120000000000000")

BASELINE_TIME = 5.0  # s
TAKEOVER_TIME = 10.0  # s
CMD_PERIOD = 0.02  # s
STOCK_LOST_TIME = 0.03  # s: 중지 응답을 놓쳐도 순정이 이만큼 조용하면 이어받는다
OVERLAP_TIME = 0.05  # s: 이어받은 뒤에도 순정이 계속 나오면 물러난다
SETTLE_TIME = 0.5  # s: 응답 직후 남은 메시지는 세지 않는다
RECOVERY_TIME = 7.0  # s: 복귀 명령을 놓쳐도 모듈이 스스로 돌아오는 시간(약 5초)보다 길게
KEEP_ALIVE_PERIOD = 2.0  # s
HEARTBEAT_PERIOD = 0.5  # s: 5초 끊기면 판다가 송신을 끈다
STATE_TIMEOUT = 0.5  # s: 기어와 휠 속도가 이보다 오래되면 중단


class StopTest(Exception):
  pass


def idle_cmd(angle, counter):
  """조향 요청이 없는 0x337. angle은 0x1E5와 같은 0.0625도 단위 정수"""
  checksum = -((angle & 0xFFFF) + counter) & 0x3FFFF
  return bytes([counter | ((-counter & 0x3) << 4), 0]) + (angle & 0xFFFF).to_bytes(2, "big") + \
    bytes([(counter << 2) | (checksum >> 16), (checksum >> 8) & 0xFF, checksum & 0xFF])


def check_firmware(panda):
  """이전 펌웨어는 0x337을 막으므로 순정만 멈추고 이어받지 못한다. 현재 커밋으로 빌드된 것만 통과시킨다."""
  repo = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
  commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=repo, capture_output=True, text=True).stdout.strip()[:8]
  version = panda.get_version()
  if len(commit) != 8 or commit not in version:
    raise StopTest(f"판다 펌웨어({version})가 현재 커밋({commit})과 다릅니다. 빌드하고 재부팅한 뒤 다시 실행하세요")


class TakeoverTest:
  # 1: 버스 1을 OBD로 돌리지 않음. 이 모드에서는 순정 ASCM이 그대로 연결돼 있다
  SAFETY_PARAM = 1
  GEAR_VALUE, GEAR_NAME = 1, "P단"
  RESULTS = {None: "판단하지 못함", True: "이어받는 동안 EPS 상태 1 유지", False: "이어받는 동안 EPS 상태가 바뀜"}

  def __init__(self, panda):
    self.panda = panda
    self.gear = self.wheel = None
    self.gear_t = self.wheel_t = 0.0
    self.angle = None
    self.eps_state = None
    self.eps_bad = False
    self.sending = False
    self.stop_on_stock = False
    self.counter = 0
    self.next_cmd = self.sending_t = 0.0
    self.stock_t = self.last_cmd_t = None
    self.max_gap = 0.0
    self.counts = Counter()
    self.sent_count = 0
    self.responses = []
    self.last_heartbeat = self.last_keep_alive = 0.0
    self.keep_alive = False
    self.disable_sent = False
    self.t0 = time.monotonic()

  def log(self, text):
    print(f"{time.monotonic() - self.t0:6.2f}s  {text}", flush=True)

  def send(self, dat):
    self.panda.can_send(REQUEST, dat, CHASSIS_BUS)

  def start_sending(self):
    if not self.sending and self.angle is not None and self.stock_t is not None:
      self.sending = True
      self.sending_t = time.monotonic()
      self.next_cmd = max(self.sending_t, self.stock_t + CMD_PERIOD)
      self.log("0x337 이어받기 시작")

  def stop_sending(self):
    if self.sending:
      self.sending = False
      self.log("0x337 이어받기 끝")

  def send_cmd(self):
    now = time.monotonic()
    if self.sending and now >= self.next_cmd:
      self.counter = (self.counter + 1) & 0x3
      self.panda.can_send(PARK_ASSIST_CMD, self.make_cmd(), CHASSIS_BUS)
      self.next_cmd = max(self.next_cmd + CMD_PERIOD, now + CMD_PERIOD / 2)

  def make_cmd(self):
    return idle_cmd(self.angle, self.counter)

  def on_message(self, addr, dat, bus):
    pass

  def on_tick(self, now):
    pass

  def note_cmd(self, now):
    """순정과 우리 것을 합쳐 0x337이 가장 오래 끊긴 시간을 잰다."""
    if self.last_cmd_t is not None:
      self.max_gap = max(self.max_gap, now - self.last_cmd_t)
    self.last_cmd_t = now

  def stock_cmd(self, dat, now):
    self.stock_t = now
    self.note_cmd(now)
    if not self.sending:
      self.counter = dat[0] & 0x3
    elif self.stop_on_stock:
      self.stop_sending()
    elif now - self.sending_t > OVERLAP_TIME:
      self.stop_sending()
      raise StopTest("순정 0x337이 멈추지 않아 물러납니다")

  def receive(self):
    self.send_cmd()
    now = time.monotonic()
    if now - self.last_heartbeat >= HEARTBEAT_PERIOD:
      self.last_heartbeat = now
      self.panda.send_heartbeat(engaged=False)
    self.on_tick(now)
    for addr, dat, bus in self.panda.can_recv():
      if bus == CHASSIS_BUS + SENT_OFFSET and addr == PARK_ASSIST_CMD:
        self.sent_count += 1
        self.note_cmd(now)
      if bus >= CAR_BUSES:
        continue
      self.counts[(bus, addr)] += 1
      self.on_message(addr, dat, bus)
      if bus == MAIN_BUS and addr == GEAR and len(dat) >= 4:
        self.gear, self.gear_t = dat[3] & 0xF, now
      elif bus == MAIN_BUS and addr == WHEEL_REAR and len(dat) >= 4:
        self.wheel, self.wheel_t = max(int.from_bytes(dat[0:2], "big"), int.from_bytes(dat[2:4], "big")), now
      elif bus == CHASSIS_BUS and addr == PARK_ASSIST_STATUS and len(dat) >= 1:
        state = dat[0] & 0x3
        if state != self.eps_state:
          self.log(f"0x335 EPS 상태: {self.eps_state} -> {state} (0 불가, 1 준비, 2 조향 중)")
          self.eps_state = state
          self.eps_bad |= self.disable_sent and state != EPS_READY
      elif bus == MAIN_BUS and addr == STEERING_ANGLE and len(dat) >= 3:
        self.angle = int.from_bytes(dat[1:3], "big", signed=True)
      elif bus == CHASSIS_BUS and addr == PARK_ASSIST_CMD and len(dat) == 7:
        self.stock_cmd(bytes(dat), now)
      elif bus == CHASSIS_BUS and addr == RESPONSE:
        self.responses.append(bytes(dat))
        self.log(f"0x659 응답: {bytes(dat).hex(' ')}")
        if bytes(dat[:2]) == b"\x01\x68":
          self.start_sending()
    if self.disable_sent and not self.stop_on_stock and self.stock_t is not None and now - self.stock_t > STOCK_LOST_TIME:
      self.start_sending()

  def check_parked(self):
    now = time.monotonic()
    if self.gear is None or now - self.gear_t > STATE_TIMEOUT:
      raise StopTest("기어 신호가 없습니다. 차 전원을 켜고 다시 실행하세요")
    if self.gear != self.GEAR_VALUE:
      raise StopTest(f"{self.GEAR_NAME}이 아닙니다 (기어 값 {self.gear})")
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
      time.sleep(0.001)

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

  def take_over(self):
    self.run_for(1.0, checked=False)
    self.check_parked()
    self.log(f"{self.GEAR_NAME}, 정지 확인")
    before = self.measure(BASELINE_TIME)
    self.log(f"평소: 0x337 {BASELINE_TIME:.0f}초에 {before[(CHASSIS_BUS, PARK_ASSIST_CMD)]}개")
    if before[(CHASSIS_BUS, PARK_ASSIST_CMD)] == 0:
      raise StopTest("섀시 버스에 0x337이 없습니다. 주차 보조 모듈이 꺼져 있어 판단할 수 없습니다")
    if not self.request(TESTER_PRESENT, "연결 확인"):
      raise StopTest("연결 확인에 실패했습니다")

    if self.eps_state != EPS_READY:
      raise StopTest(f"EPS 상태가 1이 아닙니다 ({self.eps_state}). 차 전원을 껐다 켠 뒤 다시 실행하세요")
    if self.angle is None:
      raise StopTest("핸들 각도 신호가 없습니다")

    self.max_gap = 0.0
    self.disable_sent = True
    if not self.request(DISABLE_COMM, "통신 중지"):
      raise StopTest("통신 중지 명령이 확인되지 않았습니다")
    self.keep_alive = True
    self.last_keep_alive = time.monotonic()
    self.sent_count = 0

  def run(self):
    """EPS 상태가 끝까지 1이면 True, 바뀌면 False."""
    self.take_over()
    during = self.measure(TAKEOVER_TIME)
    self.log(f"이어받은 동안: 우리 0x337 {TAKEOVER_TIME:.0f}초에 {self.sent_count}개, 순정 {during[(CHASSIS_BUS, PARK_ASSIST_CMD)]}개, "
             f"가장 긴 공백 {self.max_gap * 1000:.0f} ms")
    if self.sent_count == 0:
      raise StopTest("0x337이 섀시 버스로 나가지 않았습니다. 새 코드로 빌드하고 재부팅했는지 확인하세요")
    return not self.eps_bad

  def restore(self):
    """통신을 되돌리고 0x337이 다시 나오는지 확인한다."""
    self.keep_alive = False
    # 순정이 다시 나올 때까지 이어서 보내다가, 나오면 바로 멈춘다
    self.stop_on_stock = True
    self.max_gap = 0.0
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
          self.log(f"순정 0x337이 다시 나옵니다. 넘겨주는 동안 가장 긴 공백 {self.max_gap * 1000:.0f} ms, EPS 상태 {self.eps_state}")
          return True
    except Exception as e:
      self.log(f"복귀 확인 오류: {e}")
    self.stop_sending()
    self.log("0x337이 돌아오지 않았습니다. 차 전원을 끄고 2분 뒤 다시 켜세요")
    return False


def main(test_class=TakeoverTest):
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
  test = test_class(panda)
  kept = None
  restored = True
  try:
    check_firmware(panda)
    panda.set_safety_mode(CarParams.SafetyModel.elm327, test.SAFETY_PARAM)
    kept = test.run()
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

  if not test.disable_sent:
    print("결과: 판단하지 못함. 차에 통신 중지 명령을 보내지 않았습니다")
    sys.exit(1)
  print(f"결과: {test.RESULTS[kept]}, " + ("순정 복귀됨" if restored else "순정 복귀 확인 안 됨") + f", 마지막 EPS 상태 {test.eps_state}")
  if test.eps_state != EPS_READY:
    print("차 전원을 끄고 2분 뒤 다시 켠 다음 운전하세요")
  sys.exit(0 if kept is not None and restored else 1)


if __name__ == "__main__":
  main()
