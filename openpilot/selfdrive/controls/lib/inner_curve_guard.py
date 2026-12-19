import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter

LaneChangeState = log.LaneChangeState
Desire = log.Desire

MIN_SPEED = 5.5  # m/s (20 km/h)
MAX_SPEED = 16.7  # m/s (60 km/h)
CURVATURE_BP = [0.003, 0.005]  # 1/m, 이보다 완만한 길에서는 작동하지 않음
MIN_OUTER_PROB = 0.4
OUTER_DIST = 2.5  # m, 바깥 차선까지 이보다 멀어지면 안쪽으로 붙은 것으로 본다
CENTER_MARGIN = 0.5  # m, 넓은 차로에서는 차로 중앙보다 이만큼 더 안쪽일 때부터
FULL_EXCESS = 0.5  # m, 기준을 이만큼 넘으면 최대로 줄임
MAX_RATIO = 0.15  # 목표 곡률에서 줄일 수 있는 최대 비율
APPLY_JERK = 0.4  # m/s^3
RELEASE_JERK = 0.8  # m/s^3


class InnerCurveGuard:
  """급커브에서 차가 안쪽으로 붙으면 목표 곡률을 조금 줄인다. 반대로 꺾거나 더 감지는 않는다.

  급커브에서는 모델이 안쪽 차선을 실제보다 바깥에(갓길 쪽) 보는 경우가 있어 바깥 차선까지의 거리로 판단한다.
  """
  def __init__(self, dt):
    self.dt = dt
    self.excess_filter = FirstOrderFilter(0.0, 0.3, dt)
    self.reduction = 0.0  # m/s^2

  def reset(self):
    self.excess_filter.x = 0.0
    self.reduction = 0.0

  def _get_excess(self, model, curvature):
    if len(model.laneLines) < 4 or len(model.laneLineProbs) < 4:
      return 0.0
    left, right = model.laneLines[1].y, model.laneLines[2].y
    if not len(left) or not len(right):
      return 0.0
    # 곡률은 우회전이 양수, 차선 y는 오른쪽이 양수
    if curvature > 0:
      outer, inner, outer_prob = -left[0], right[0], model.laneLineProbs[1]
    else:
      outer, inner, outer_prob = right[0], -left[0], model.laneLineProbs[2]
    if outer_prob < MIN_OUTER_PROB or not np.isfinite(outer + inner):
      return 0.0
    return max(0.0, outer - max(OUTER_DIST, (outer + inner) / 2 + CENTER_MARGIN))

  def update(self, active, max_reduction, CS, model, curvature):
    if not active or max_reduction <= 0.0:
      self.reset()
      return curvature

    allowed = (MIN_SPEED < CS.vEgo < MAX_SPEED and not CS.steeringPressed and
               not CS.leftBlinker and not CS.rightBlinker and
               model.meta.laneChangeState == LaneChangeState.off and model.meta.desire == Desire.none)
    excess = self.excess_filter.update(self._get_excess(model, curvature) if allowed else 0.0)

    target = 0.0
    if allowed:
      target = max_reduction * min(excess / FULL_EXCESS, 1.0) * float(np.interp(abs(curvature), CURVATURE_BP, [0.0, 1.0]))
    self.reduction = float(np.clip(target, self.reduction - RELEASE_JERK * self.dt, self.reduction + APPLY_JERK * self.dt))

    reduction = min(self.reduction / max(CS.vEgo, MIN_SPEED) ** 2, MAX_RATIO * abs(curvature))
    return float(curvature - np.sign(curvature) * reduction)
