from opendbc.car import DT_CTRL
from opendbc.car.gm import gmcan
from opendbc.car.gm.values import CAR, CanBus
from openpilot.common.params import Params

# Kans: GM 외부 깜빡이 모듈
# - 운전자가 레버를 쓰지 않았는데 오파가 스스로 차선을 바꾸거나 회전하면 BCM 진단 명령으로 외부 등만 깜빡인다
# - 내비 좌/우회전은 회전하기 전부터, 조향이 꺼지는 저속/정차 대기 중에도 켠다
# - BCM은 켜라고 하면 계속 켜 두므로 켜기/끄기를 번갈아 보낸다
# - 오파가 켠 등은 0x140(TurnSignals)에 나타나지 않으므로 CS의 깜빡이는 항상 운전자 레버다
# - 여기서 보내는 프레임은 safety(gm_bcm_blinker.h)가 허용하는 값과 바이트까지 같아야 한다

BLINKER_CAR = {CAR.CHEVROLET_VOLT}

KEEP_ALIVE = b"\x01\x3e\x00\x00\x00\x00\x00\x00"
RELEASE = b"\x02\xae\x00\x00\x00\x00\x00\x00"
LAMP_OFF = b"\x07\xae\x02\x00\x00\x00\x00\x00"
LAMP_LEFT = b"\x07\xae\x02\x30\x30\x00\x00\x00"
LAMP_RIGHT = b"\x07\xae\x02\xc0\xc0\x00\x00\x00"

# log.Desire: turnLeft 1, turnRight 2, laneChangeLeft 3, laneChangeRight 4
DESIRE_LAMP = {1: LAMP_LEFT, 2: LAMP_RIGHT, 3: LAMP_LEFT, 4: LAMP_RIGHT}
TURN_DESIRES = (1, 2)
NAV_TURN_LAMP = {1: LAMP_LEFT, 2: LAMP_RIGHT}  # hudControl.navTurnBlinker

BLINK_FRAMES = int(0.4 / DT_CTRL)
KEEP_ALIVE_FRAMES = int(2.0 / DT_CTRL)
SEND_GAP_FRAMES = int(0.1 / DT_CTRL)  # BCM이 응답할 시간
NO_REPLY_FRAMES = int(1.0 / DT_CTRL)  # 이만큼 BCM 응답이 없으면 화면에 실패로 알린다
TURN_CONFIRM_FRAMES = int(0.3 / DT_CTRL)  # 회전 desire가 한순간만 나왔다 사라지는 경우를 거른다


class GMAutoBlinker:
  def __init__(self, CP):
    self.supported = CP.carFingerprint in BLINKER_CAR
    self.params = Params()
    self.enabled = False
    self.driver_used = False  # 이번 차선변경/회전 중에 운전자가 레버를 씀
    self.turn_frames = 0
    self.lamp = None  # 깜빡이는 중인 쪽
    self.lamp_on = False
    self.start_frame = 0
    self.reply_frame = -1  # BCM이 깜빡이 명령을 받아들였다고 마지막으로 응답한 때
    self.blink_frame = 0
    self.keep_alive_frame = 0
    self.last_send_frame = -SEND_GAP_FRAMES
    self.ending = []  # 등을 끄고 제어를 차에 돌려주는 중에 남은 프레임

  def _wanted_lamp(self, CC, CS):
    desire = CC.hudControl.modelDesire
    self.turn_frames = self.turn_frames + 1 if desire in TURN_DESIRES else 0

    nav_lamp = NAV_TURN_LAMP.get(CC.hudControl.navTurnBlinker) if CC.enabled or CC.latActive else None

    if desire not in DESIRE_LAMP and nav_lamp is None:
      self.driver_used = False
      return None
    if CS.out.leftBlinker or CS.out.rightBlinker:
      self.driver_used = True

    if not self.enabled or self.driver_used:
      return None
    if desire not in DESIRE_LAMP or not CC.latActive:
      return nav_lamp
    if desire in TURN_DESIRES and self.turn_frames < TURN_CONFIRM_FRAMES:
      return nav_lamp
    return DESIRE_LAMP[desire]

  def _send(self, frame, dat):
    self.last_send_frame = frame
    return [gmcan.create_bcm_diag(CanBus.POWERTRAIN, dat)]

  def _status(self, frame):
    # carState.autoBlinker: 명령이 아니라 BCM 응답을 기준으로 한다
    if self.lamp is None:
      return 0
    side = 1 if self.lamp == LAMP_LEFT else 2
    if frame - max(self.start_frame, self.reply_frame) > NO_REPLY_FRAMES:
      return -side
    return side if self.lamp_on and self.reply_frame > self.blink_frame else 0

  def update(self, CC, CS, frame):
    if not self.supported:
      return []
    if CS.bcm_blinker_reply:
      self.reply_frame = frame
    can_sends = self._update_lamp(CC, CS, frame)
    CS.auto_blinker_status = self._status(frame)
    return can_sends

  def _update_lamp(self, CC, CS, frame):
    if frame % 100 == 0:
      self.enabled = self.params.get_bool("AutoBlinker")

    wanted = self._wanted_lamp(CC, CS)

    # 끝났거나 취소됐거나 방향이 바뀌면 먼저 끄고 제어를 돌려준다. 한 번 놓쳐도 되도록 되풀이한다
    if self.lamp is not None and wanted != self.lamp:
      self.lamp = None
      self.lamp_on = False
      self.ending = [LAMP_OFF, RELEASE, RELEASE, RELEASE]

    if frame - self.last_send_frame < SEND_GAP_FRAMES:
      return []

    if self.ending:
      return self._send(frame, self.ending.pop(0))

    if wanted is None:
      return []

    if self.lamp is None:
      self.lamp = wanted
      self.start_frame = frame
      self.keep_alive_frame = frame
      self.blink_frame = frame - BLINK_FRAMES  # 다음 차례에 바로 켠다
      return self._send(frame, KEEP_ALIVE)

    if frame - self.blink_frame >= BLINK_FRAMES:
      self.blink_frame = frame
      self.lamp_on = not self.lamp_on
      return self._send(frame, self.lamp if self.lamp_on else LAMP_OFF)

    # 등을 바꾸는 시점과 겹치지 않게 그 중간에 보낸다
    if frame - self.keep_alive_frame >= KEEP_ALIVE_FRAMES - BLINK_FRAMES and frame - self.blink_frame == BLINK_FRAMES // 2:
      self.keep_alive_frame = frame
      return self._send(frame, KEEP_ALIVE)
    return []
