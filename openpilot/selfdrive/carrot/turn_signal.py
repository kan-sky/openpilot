# Kans: 내비 좌/우회전을 앞두고 외부 깜빡이를 미리 켤 구간
# 내비 거리는 교차로 중앙까지이므로 정지선까지의 거리를 더한다. 멀리서 켜면 뒤차가 앞 골목으로 들어가는 줄 안다
TURN_CENTER_DIST = 20.0  # 정지선 ~ 교차로 중앙 (m)
TURN_SIGNAL_MIN_DIST = 25.0  # 정지선 앞 최소 거리 (m)
TURN_SIGNAL_SEC = 3.0  # 속도가 높으면 이 시간만큼 앞에서 켠다
TURN_SIGNAL_KEEP_DIST = 20.0  # 켠 뒤에는 감속이나 거리 보정으로 구간을 벗어나도 이만큼은 유지한다 (m)

NAV_TURN_NONE = 0
NAV_TURN_LEFT = 1
NAV_TURN_RIGHT = 2
NAV_TURN_SIDES = {"turn left": NAV_TURN_LEFT, "atc left": NAV_TURN_LEFT, "turn right": NAV_TURN_RIGHT, "atc right": NAV_TURN_RIGHT}


class NavTurnBlinker:
  def __init__(self):
    self.side = NAV_TURN_NONE

  def update(self, atc_type: str, dist_to_turn: float, v_ego: float) -> int:
    side = NAV_TURN_SIDES.get(atc_type.removesuffix(" prepare"), NAV_TURN_NONE)
    start_dist = TURN_CENTER_DIST + max(TURN_SIGNAL_MIN_DIST, v_ego * TURN_SIGNAL_SEC)
    if side != NAV_TURN_NONE and side == self.side:
      start_dist += TURN_SIGNAL_KEEP_DIST
    self.side = side if 0 < dist_to_turn <= start_dist else NAV_TURN_NONE
    return self.side
