"""순정 CC(ACC 없음) GM 차량의 버튼 롱컨: 0x1E1 버튼 결정과 송신 주기"""

from dataclasses import dataclass

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.values import CruiseButtons


def button_request(speed, stock_speed, accel, min_enable, metric):
  # 목표 속도 = 현재속도*1.01 + 3초 동안의 가속도. 순정 설정속도와 비교해 버튼 결정
  units = CV.MS_TO_KPH if metric else CV.MS_TO_MPH
  stock = int(round(stock_speed * units))
  desired = int(round((speed * 1.01 + 3 * accel) * units))
  rate = 1.0 if abs(accel) <= .15 else .2
  # 순정 CC 최저속도보다 3.25 m/s 넘게 낮춰야 하면 CC를 끈다
  if min_enable - desired / units > 3.25:
    return CruiseButtons.CANCEL, rate, 0
  if desired < stock and stock > min_enable * units + 1:
    return CruiseButtons.DECEL_SET, rate, stock - 1
  if desired > stock:
    return CruiseButtons.RES_ACCEL, rate, stock + 1
  return CruiseButtons.INIT, rate, stock


class ButtonCadence:
  # burst: 한 번에 BCM 프레임마다 최대 6회 연속 송신 (XT4)
  def __init__(self, burst):
    self.burst = burst
    self.last_frame = 0
    self.observed_counter = -1
    self.observed_frame = 0
    self.remaining = 0
    self.button = CruiseButtons.INIT
    self.last_counter = -1
    self.last_direction_frame = None
    self.last_cancel_frame = None

  def reset_burst(self):
    self.remaining = 0
    self.button = CruiseButtons.INIT
    self.last_counter = -1
    self.observed_counter = -1

  def can_send(self, frame, button):
    # 방향(SET/RES)과 CANCEL은 각각 2프레임(20ms) 넘게 간격을 둔다 (safety 간격과 같음)
    last_sent = self.last_cancel_frame if button == CruiseButtons.CANCEL else self.last_direction_frame
    return last_sent is None or frame - last_sent > 2

  def note_sent(self, frame, button):
    if button == CruiseButtons.CANCEL:
      self.last_cancel_frame = frame
    else:
      self.last_direction_frame = frame

  def ready(self, frame, counter, button, rate):
    if not self.burst:
      if button != CruiseButtons.INIT and (frame - self.last_frame) * .01 > rate and self.can_send(frame, button):
        self.last_frame = frame
        self.note_sent(frame, button)
        return True
      return False
    if self.observed_counter != counter:
      self.observed_counter = counter
      self.observed_frame = frame
    if button == CruiseButtons.INIT:
      self.remaining = 0
      self.button = CruiseButtons.INIT
      return False
    if self.remaining > 0 and self.button != button:
      self.remaining = 0
    if self.remaining == 0:
      if (frame - self.last_frame) * .01 <= rate:
        return False
      self.last_frame = frame
      self.button = button
      self.remaining = 6
      self.last_counter = -1
    if frame - self.observed_frame < 1 or self.last_counter == counter:
      return False
    # 방향/CANCEL 송신 간격은 모든 송신 경로가 공유
    if not self.can_send(frame, button):
      return False
    self.note_sent(frame, button)
    self.last_counter = counter
    self.remaining -= 1
    return True


@dataclass(frozen=True)
class PhysicalObservation:
  # safety와 같은 입력: 소스 수신시각, 중립 버튼 프레임, 후륜 전진, 버튼 크레딧(중립 0x1E1 수신시각)
  observed_ns: int
  source_ns: tuple[int, ...]
  neutral_button: bool
  forward_wheels: bool
  button_credit_ns: int

  def sources_current(self, now_ns):
    # 0x3D1 크루즈, 0x1E1 버튼, 0xC9 메인, 0xBE 브레이크, 0x1F5 기어, 0x1C4 가스
    limits = (300_000_000, 100_000_000, 100_000_000, 100_000_000, 300_000_000, 100_000_000)
    return (len(self.source_ns) == 6 and self.observed_ns > 0 and 0 <= now_ns - self.observed_ns <= 150_000_000 and
            all(source > 0 and 0 <= now_ns - source <= limit for source, limit in zip(self.source_ns, limits, strict=True)))

  def current(self, now_ns):
    return self.neutral_button and self.forward_wheels and self.sources_current(now_ns)
