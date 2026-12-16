"""GM 가속도 PID 보정 정책 (longcontrol 훅에서 호출)"""

import numpy as np

from opendbc.car import structs
from opendbc.car.gm.values import CAR, GMFlags

NetworkLocation = structs.CarParams.NetworkLocation


def _interp(value, points, values):
  return float(np.interp(value, points, values))


def _moving_stop_target_follow(output: float, target: float, should_stop: bool, cs, min_speed: float = 1.5) -> float:
  # 정지 중 아직 움직이고 있으면 출력이 목표 감속을 조금씩(0.02~0.07) 따라 내려가게 함
  if should_stop and not cs.brakePressed and cs.vEgo > min_speed and target < output - 0.25:
    step = _interp(cs.vEgo, (min_speed, 3.0, 6.0, 10.0), (0.02, 0.03, 0.05, 0.07))
    return max(target, output - step)
  return output


class GMVoltLongitudinalPolicy:
  # 게이트웨이 Volt: 리젠 응답 지연으로 남는 적분값이 정지 직전 감속/가속 반복을 만들지 않게 함
  starting_speed = 0.75

  def stopping_output(self, output: float, target: float, should_stop: bool, cs) -> float:
    return _moving_stop_target_follow(output, target, should_stop, cs, max(1.5, self.starting_speed + 1.0))

  def prepare_pid(self, pid, target: float, error: float, speed: float, *, should_stop: bool = False,
                  has_lead: bool | None = None) -> None:
    # 선행차 없음이 확인된 정속 순항에서만 음(-) 적분값을 서서히 해제 (선행차 정보가 없으면 유지)
    if (has_lead is False and not should_stop and speed >= 8.0 and
        abs(target) <= 0.12 and abs(error) <= 0.12 and pid.i < 0.0):
      pid.i *= 0.995
    # 감속 요청인데 양(+) 적분값이 남아 있으면 오차 크기만큼 덜어냄
    if pid.i > 0.0 and target < -0.05 and error < -0.25 and not (speed <= 0.35 and target > -0.40):
      pid.i *= _interp(abs(error), (0.25, 0.75, 1.5), (0.55, 0.25, 0.0))

  def shape_output(self, output: float, target: float, error: float, speed: float) -> float:
    # 감속 요청 중에는 양(+) 출력을 0~0.05로 제한
    if output > 0.0 and target < -0.10 and error < -0.35 and not (speed <= 0.35 and target > -0.40):
      return min(output, _interp(target, (-1.5, -0.6, -0.1), (0.0, 0.0, 0.05)))
    return output


class GMCcLongitudinalPolicy:
  # 순정 CC 버튼 롱: PID 출력이 버튼 목표속도(속도 + 3초 가속)로 쓰인다. 속도별 kp 사용
  def __init__(self, malibu: bool):
    self.kp = ((10.7, 10.8, 28.0), (0.0, 20.0, 20.0) if malibu else (0.0, 5.0, 2.0))

  def stopping_output(self, output: float, target: float, should_stop: bool, cs) -> float:
    return _moving_stop_target_follow(output, target, should_stop, cs)

  def prepare_pid(self, pid, target: float, error: float, speed: float, *, should_stop: bool = False,
                  has_lead: bool | None = None) -> None:
    # 감속 요청인데 양(+) 적분값이 남아 있으면 오차 크기만큼 덜어냄
    if pid.i > 0.0 and target < -0.05 and error < -0.25 and not (speed <= 0.35 and target > -0.40):
      pid.i *= _interp(abs(error), (0.25, 0.75, 1.5), (0.55, 0.25, 0.0))

  def shape_output(self, output: float, target: float, error: float, speed: float) -> float:
    # 감속 요청 중에는 양(+) 출력을 0~0.05로 제한
    if output > 0.0 and target < -0.10 and error < -0.35 and not (speed <= 0.35 and target > -0.40):
      return min(output, _interp(target, (-1.5, -0.6, -0.1), (0.0, 0.0, 0.05)))
    return output


def long_policy_for(CP):
  if (CP.brand == 'gm' and CP.carFingerprint == CAR.CHEVROLET_VOLT and CP.openpilotLongitudinalControl and
      CP.networkLocation == NetworkLocation.gateway):
    return GMVoltLongitudinalPolicy()
  if CP.brand == 'gm' and CP.openpilotLongitudinalControl and CP.flags & GMFlags.CC_LONG:
    return GMCcLongitudinalPolicy(CP.carFingerprint == CAR.CHEVROLET_MALIBU_CC)
  return None
