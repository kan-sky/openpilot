import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter

LaneChangeState = log.LaneChangeState
Desire = log.Desire

MIN_SPEED = 5.5  # m/s (20 km/h)
MAX_SPEED = 16.7  # m/s (60 km/h)
CURVATURE_BP = [0.003, 0.005]  # 1/m, 이보다 완만한 길에서는 작동하지 않음

OUTER_PROB_START = 0.4  # 커브에서 처음 작동할 때 필요한 바깥 차선 확신도
OUTER_PROB_HOLD = 0.05  # 한번 확인한 커브 안에서는 낮은 확신도의 값도 쓴다
OUTER_FALL_RATE = 0.5  # m/s, 확신도가 낮을 때 바깥 차선이 한순간에 가까워진 값은 천천히 반영
CURVE_END_TIME = 1.0  # s, 이만큼 완만하면 커브가 끝난 것으로 본다

OUTER_DIST = 2.5  # m, 바깥 차선까지 이보다 멀어지면 안쪽으로 붙은 것으로 본다
CENTER_MARGIN = 0.5  # m, 넓은 차로에서는 차로 중앙보다 이만큼 더 안쪽일 때부터
EXCESS_UNIT = 0.5  # m, 기준을 이만큼 넘을 때마다 설정값만큼 줄임
MAX_EXCESS_GAIN = 3.0
MAX_RATIO = 0.3  # 목표 곡률에서 줄일 수 있는 최대 비율
APPLY_JERK = 0.6  # m/s^3
RELEASE_JERK = 1.0  # m/s^3

PULL_TORQUE = 1.0  # Nm, 운전자가 바깥으로 당긴 것으로 보는 토크
REWIND_TIME = 2.0  # s, 손을 뗀 뒤 다시 감는 것을 제한하는 시간
REWIND_RATIO = 1.15  # 당기기 직전 목표 곡률의 몇 배까지 허용할지
REWIND_MIN_OUTER = 2.2  # m, 바깥 차선에 이보다 가까우면 제한하지 않음

WARN_EXCESS = 0.5  # m
WARN_CLEAR_EXCESS = 0.2  # m
WARN_TIME = 0.5  # s


class InnerCurveGuard:
  """급커브에서 차가 안쪽으로 붙으면 목표 곡률을 줄인다. 반대로 꺾거나 더 감지는 않는다.

  급커브에서는 모델이 안쪽 차선을 실제보다 바깥에(갓길 쪽) 보는 경우가 있어 바깥 차선까지의 거리로 판단한다.
  """
  def __init__(self, dt):
    self.dt = dt
    self.excess_filter = FirstOrderFilter(0.0, 0.3, dt)
    self.reset()

  def reset(self):
    self.excess_filter.x = 0.0
    self.reduction = 0.0  # m/s^2
    self.direction = 0.0
    self.seen = False  # 이번 커브에서 바깥 차선을 확실히 본 적이 있는지
    self.outer = 0.0
    self.excess = 0.0
    self.flat_time = 0.0
    self.ref_curvature = 0.0
    self.rewind_time = 0.0
    self.warn_time = 0.0
    self.warning = False

  def _update_outer(self, model, curvature):
    # 곡률은 우회전이 양수, 차선 y는 오른쪽이 양수
    if len(model.laneLines) < 4 or len(model.laneLineProbs) < 4:
      return
    left, right = model.laneLines[1].y, model.laneLines[2].y
    if not len(left) or not len(right):
      return
    if curvature > 0:
      outer, inner, prob = -left[0], right[0], model.laneLineProbs[1]
    else:
      outer, inner, prob = right[0], -left[0], model.laneLineProbs[2]
    if not np.isfinite(outer + inner):
      return

    if prob >= OUTER_PROB_START:
      self.seen = True
      self.outer = outer
    elif self.seen and prob >= OUTER_PROB_HOLD:
      self.outer = max(outer, self.outer - OUTER_FALL_RATE * self.dt)
    else:
      # 바깥 차선을 믿을 수 없으면 이전 판단을 서서히 푼다
      self.excess = max(0.0, self.excess - OUTER_FALL_RATE * self.dt)
      return
    self.excess = max(0.0, self.outer - max(OUTER_DIST, (self.outer + inner) / 2 + CENTER_MARGIN))

  def _get_rewind_excess(self, CS, curvature, pulled_out):
    # 안쪽으로 붙어 운전자가 바깥으로 당긴 직후, 모델이 당기기 전보다 더 감는 만큼 (1/m)
    if pulled_out and (self.rewind_time > 0.0 or self.excess_filter.x > 0.0):
      self.rewind_time = REWIND_TIME
    elif self.rewind_time > 0.0:
      self.rewind_time = max(0.0, self.rewind_time - self.dt)
    else:
      self.ref_curvature = abs(curvature)

    if self.rewind_time > 0.0 and self.outer > REWIND_MIN_OUTER:
      return max(0.0, abs(curvature) - self.ref_curvature * REWIND_RATIO)
    return 0.0

  def update(self, active, max_reduction, CS, model, curvature):
    blocked = (not MIN_SPEED < CS.vEgo < MAX_SPEED or CS.leftBlinker or CS.rightBlinker or
               model.meta.laneChangeState != LaneChangeState.off or model.meta.desire != Desire.none)
    if not active or max_reduction <= 0.0:
      self.reset()
      return curvature

    # 커브가 끝나거나 방향이 바뀌면 새로 판단
    direction = float(np.sign(curvature))
    self.flat_time = self.flat_time + self.dt if abs(curvature) < CURVATURE_BP[0] else 0.0
    if direction != self.direction or self.flat_time > CURVE_END_TIME:
      self.reset()
      self.direction = direction

    # steeringTorque는 왼쪽이 양수
    pulled_out = CS.steeringPressed and CS.steeringTorque * direction > PULL_TORQUE
    rewind = 0.0
    if blocked:
      self.seen = False
      self.excess = 0.0
      self.rewind_time = 0.0
    elif abs(curvature) >= CURVATURE_BP[0]:
      self._update_outer(model, curvature)
      rewind = self._get_rewind_excess(CS, curvature, pulled_out)
    excess = self.excess_filter.update(self.excess)

    v_sq = max(CS.vEgo, MIN_SPEED) ** 2
    target = 0.0
    if not blocked and pulled_out:
      target = self.reduction  # 운전자가 같은 방향으로 풀고 있으므로 유지
    elif not blocked and not CS.steeringPressed:
      gain = min(excess / EXCESS_UNIT, MAX_EXCESS_GAIN) * float(np.interp(abs(curvature), CURVATURE_BP, [0.0, 1.0]))
      target = max(max_reduction * gain, rewind * v_sq)
    # 최대 비율을 넘는 양은 쌓아 두지 않는다
    target = min(target, MAX_RATIO * abs(curvature) * v_sq)
    self.reduction = float(np.clip(target, self.reduction - RELEASE_JERK * self.dt, self.reduction + APPLY_JERK * self.dt))

    warn = (not blocked and not CS.steeringPressed and abs(curvature) > CURVATURE_BP[1] and
            excess > (WARN_CLEAR_EXCESS if self.warning else WARN_EXCESS))
    self.warn_time = self.warn_time + self.dt if warn else 0.0
    self.warning = self.warn_time > WARN_TIME

    reduction = min(self.reduction / v_sq, MAX_RATIO * abs(curvature))
    return float(curvature - direction * reduction)
