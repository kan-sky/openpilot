import math
from dataclasses import dataclass

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.gm.values import GMFlags

FORWARD_GEARS = (structs.CarState.GearShifter.drive, structs.CarState.GearShifter.low,
                 structs.CarState.GearShifter.manumatic)
HOLD_MIN_BRAKE = 80
HOLD_SOURCE_TIMEOUT_NS = 300_000_000

# Kans: GM 오토홀드 모듈
# - update_auto_hold(): interface.apply()에서 carcontroller 전에 호출 (운전자 브레이크 정지 → 홀드 진입/해제)
# - GMAutoHold.update(): carcontroller 25Hz 블록에서 호출, 홀드 브레이크 명령 여부 반환


def update_auto_hold(CS, CP):
  CS.autoHoldActivated = False
  CS.out.autoHoldActivated = False

  if not CS.autoHold:
    CS.autoHoldActive = False
    return

  # 가스페달, 리제패들 해제
  if CS.out.gasPressed or CS.out.regenBraking:
    CS.autoHoldActive = False
    return

  # Kans: 이 포크의 AutoResume는 가속페달 없이 RES_ACCEL 버튼만으로 재출발시키므로,
  # gasPressed가 한 번도 안 걸려서 위 조건으로는 절대 안 풀림 - 차가 실제로
  # vEgoStarting을 넘어 움직이기 시작하면 페달 여부와 무관하게 해제.
  # (이게 안 풀리고 sticky로 남아있으면 auto_resume.py의 manual_auto_hold가
  # 다음 정지에서 크루즈가 잠깐이라도 꺼지는 순간 엉뚱하게 True가 되어
  # resume_frame/resume_fault_guard를 리셋시켜버릴 수 있음)
  if CS.out.vEgo > CP.vEgoStarting:
    CS.autoHoldActive = False
    return

  # 이미 AutoHold 중이면 유지
  if CS.autoHoldActive:
    CS.autoHoldActivated = True
    CS.out.autoHoldActivated = True
    return

  # 브레이크 압력 기준
  if CP.flags & GMFlags.NO_ACCELERATOR_POS_MSG.value:
    brake_hold_pressed = CS.out.brakePressed and CS.out.brake >= 0.04
  else:
    brake_hold_pressed = CS.out.brakePressed and CS.out.brake >= 8

  # 운전자 브레이크로 충분히 정지했을 때만 AutoHold 진입
  if CS.out.vEgo < 0.05 and brake_hold_pressed:
    CS.autoHoldActive = True
    CS.autoHoldActivated = True
    CS.out.autoHoldActivated = True
    return


def hold_brake(driver_brake: float, controller_brake: float, minimum: int = HOLD_MIN_BRAKE) -> int:
  # 운전자 브레이크량 8~80을 홀드 압력 80~220으로, 최종 80~240 (safety 허용 범위)
  driver_hold = float(np.interp(driver_brake, (8., 20., 40., 80.), (80., 110., 150., 220.)))
  return int(round(np.clip(max(controller_brake, driver_hold), minimum, 240)))


@dataclass
class AutoHoldBrake:
  # safety gm_auto_hold.h의 홀드 허용 조건을 파이썬에서 같게 추적 (차단될 프레임은 보내지 않음)
  drive_ns: int = 0
  wheel_ns: int = 0
  regen_release_ns: int = 0
  previous_regen: bool = False
  previous_forward: bool = False
  armed: bool = False
  engaged: bool = False
  brake: int = 0

  def reset(self):
    self.drive_ns = self.wheel_ns = 0
    self.regen_release_ns = 0
    self.previous_regen = self.armed = self.engaged = False
    self.previous_forward = False
    self.brake = 0

  def update(self, cs, *, sources_current: bool, long_active: bool, driver_brake: float, controller_brake: int,
             wheel_ns: int, now_ns: int, physical_forward: bool, moving: bool) -> int | None:
    if (not sources_current or not cs.canValid or cs.canTimeout or
        not all(math.isfinite(value) for value in (cs.vEgo, driver_brake, controller_brake))):
      self.reset()
      return None

    forward = cs.gearShifter in FORWARD_GEARS and physical_forward
    if not forward:
      self.drive_ns = 0
      self.armed = self.engaged = False
    elif self.previous_forward and moving and self.wheel_ns > 0 and 0 < wheel_ns - self.wheel_ns <= 300_000_000:
      self.drive_ns = min(self.drive_ns + wheel_ns - self.wheel_ns, 3_000_000_000)
    self.previous_forward = forward
    self.wheel_ns = wheel_ns

    # 리젠패들 해제 후 1초 쿨다운
    if self.previous_regen and not cs.regenBraking:
      self.regen_release_ns = now_ns
    self.previous_regen = cs.regenBraking
    cooldown = self.regen_release_ns > 0 and now_ns - self.regen_release_ns < 1_000_000_000

    # 메인 ON + 전진기어 + 3초 이상 주행 후에만 무장
    ready = cs.cruiseState.available and forward and self.drive_ns >= 3_000_000_000
    if not ready or cs.gasPressed:
      self.armed = False
      if cs.gasPressed:
        self.engaged = False
    elif cooldown:
      self.armed = False
    elif cs.vEgo > 0.03 or ((cs.standstill or cs.vEgo < 0.02) and cs.brakePressed):
      self.armed = True

    if cs.vEgo > 0.1 or cs.gasPressed or not forward:
      self.brake = 0
    elif cs.brakePressed or controller_brake > 0:
      self.brake = hold_brake(driver_brake, controller_brake)

    stopped = cs.standstill or cs.vEgo < .02
    active = (ready and (self.armed or self.engaged or cs.brakePressed) and not cs.gasPressed and
              stopped and not long_active and not cs.regenBraking and not cooldown)
    self.engaged = active
    if active:
      return self.brake or hold_brake(driver_brake, controller_brake)
    return None


class GMAutoHold:
  def __init__(self):
    # AutoHold post-cruise guard timestamp
    self.autoHold_cruise_cancel_frame = -1
    self.brake_state = AutoHoldBrake()
    self.hold_brake: int | None = None

  def update_brake(self, CC, CS, now_nanos, controller_brake):
    """매 프레임 호출: safety와 같은 조건으로 홀드 브레이크 값(None이면 홀드 불가) 갱신"""
    if not CS.hold_brake_supported:
      self.hold_brake = None
      return
    sources_current = (bool(CS.hold_sources) and not CS.hold_unavailable and
                       all(0 < stamp <= now_nanos and now_nanos - stamp <= HOLD_SOURCE_TIMEOUT_NS for stamp in CS.hold_sources))
    self.hold_brake = self.brake_state.update(
      CS.out, sources_current=sources_current, long_active=CC.longActive, driver_brake=CS.out.brake,
      controller_brake=controller_brake, wheel_ns=CS.hold_wheel_ns, now_ns=now_nanos,
      physical_forward=CS.hold_forward, moving=CS.hold_moving)

  def update(self, CC, CS, frame):
    """반환: auto_hold_cmd (True면 carcontroller가 홀드 브레이크 명령 송신)"""
    # Kans: 크루즈 해제 직후 AutoHold 브레이크 명령 지연(1.5s)
    if CC.enabled or CS.out.cruiseState.enabled:
      self.autoHold_cruise_cancel_frame = frame

    auto_hold_cruise_cancel_delay = (
      self.autoHold_cruise_cancel_frame >= 0 and
      (frame - self.autoHold_cruise_cancel_frame) * DT_CTRL < 1.5
    )
    # Kans: AutoHold 조건
    auto_hold_cmd = (
      not CC.longActive and
      not CC.enabled and
      not CS.out.cruiseState.enabled and
      not auto_hold_cruise_cancel_delay and
      CS.autoHold and
      CS.autoHoldActive and
      not CS.out.gasPressed and
      CS.out.gearShifter in ['drive', 'low'] and
      CS.out.vEgo < 0.05 and
      not CS.out.regenBraking
    )
    return auto_hold_cmd


def is_auto_hold(CC, CS):
  # 오토홀드: 운전자 브레이크로 정지해 크루즈가 꺼진 뒤, 브레이크에서 발을 떼도 차가 정지 유지되는 상태
  return (
    CS.autoHold and
    (CS.autoHoldActive or CS.autoHoldActivated or CS.out.autoHoldActivated) and
    not CS.out.cruiseState.enabled and
    not CC.enabled
  )
