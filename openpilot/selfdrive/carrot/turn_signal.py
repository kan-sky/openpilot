import math

from openpilot.common.realtime import DT_CTRL

# Kans: 내비 좌/우회전을 앞두고 외부 깜빡이를 미리 켜고, 돌고 나면 끈다
# 내비 거리는 교차로 중앙까지이므로 정지선까지의 거리를 더한다. 멀리서 켜면 뒤차가 앞 골목으로 들어가는 줄 안다
TURN_CENTER_DIST = 35.0  # 정지선에 섰을 때의 내비 거리 (m), 로그의 여러 교차로에서 33~38
TURN_SIGNAL_MIN_DIST = 50.0  # 정지선 앞 이 거리부터 켠다 (m)
TURN_SIGNAL_MAX_DIST = 70.0  # 속도가 높으면 여기까지 일찍 켠다 (m)
TURN_SIGNAL_SEC = 5.0  # 정지선까지 이 시간이 남았을 때
TURN_SIGNAL_KEEP_DIST = 20.0  # 켠 뒤에는 감속이나 거리 보정으로 구간을 벗어나도 이만큼은 유지한다 (m)
# 안내가 끝난 뒤에 실제로 도는 교차로가 있다. 지점 가까이에서 끝난 안내면 핸들을 돌렸다 풀 때까지 켜 둔다
PASSED_MAX_DIST = 20.0  # 이보다 멀리서 사라진 안내는 경로가 바뀐 것이다 (m)
PASSED_KEEP_DIST = 20.0  # 핸들을 돌리지 않으면 이만큼만 더 유지한다 (m)
TURN_START_ANGLE = 45.0  # (deg)
TURN_END_ANGLE = 30.0  # (deg)

NAV_TURN_NONE = 0
NAV_TURN_LEFT = 1
NAV_TURN_RIGHT = 2
NAV_TURN_SIDES = {"turn left": NAV_TURN_LEFT, "atc left": NAV_TURN_LEFT, "turn right": NAV_TURN_RIGHT, "atc right": NAV_TURN_RIGHT}
# 내비 안내 코드. 조향/속도에 쓰지 않거나 분기로 다루는 방향(2시, 10시)도 깜빡이는 켠다
TURN_TYPE_SIDES = {
  12: NAV_TURN_LEFT,  # 9시
  16: NAV_TURN_LEFT,  # 8시
  17: NAV_TURN_LEFT,  # 10시
  13: NAV_TURN_RIGHT,  # 3시
  18: NAV_TURN_RIGHT,  # 2시
  19: NAV_TURN_RIGHT,  # 4시
}


class NavTurnBlinker:
  def __init__(self):
    self.side = NAV_TURN_NONE
    self.last_dist = 0.0
    self.passed_dist = 0.0
    self.turned = False

  def update(self, atc_type: str, atc_dist: float, turn_type: int, turn_dist: float, v_ego: float, steering_angle_deg: float) -> int:
    atc_side = NAV_TURN_SIDES.get(atc_type.removesuffix(" prepare"), NAV_TURN_NONE)
    type_side = TURN_TYPE_SIDES.get(turn_type, NAV_TURN_NONE)
    for side, dist in ((type_side, turn_dist), (atc_side, atc_dist)):
      if side != NAV_TURN_NONE and self._in_range(side, dist, v_ego):
        if side != self.side:
          self.turned = False
        self.side = side
        self.last_dist = dist
        self.passed_dist = 0.0
        self.turned |= self._angle(steering_angle_deg) >= TURN_START_ANGLE
        return self.side

    if self.side != NAV_TURN_NONE and self._finished(v_ego, steering_angle_deg):
      self.side = NAV_TURN_NONE
      self.turned = False
    return self.side

  def _in_range(self, side: int, dist: float, v_ego: float) -> bool:
    start_dist = TURN_CENTER_DIST + min(max(TURN_SIGNAL_MIN_DIST, v_ego * TURN_SIGNAL_SEC), TURN_SIGNAL_MAX_DIST)
    if side == self.side:
      start_dist += TURN_SIGNAL_KEEP_DIST
    return 0 < dist <= start_dist

  def _finished(self, v_ego: float, steering_angle_deg: float) -> bool:
    if self.last_dist > PASSED_MAX_DIST:
      return True
    angle = self._angle(steering_angle_deg)
    if self.turned:
      return angle < TURN_END_ANGLE
    self.turned = angle >= TURN_START_ANGLE
    self.passed_dist += v_ego * DT_CTRL
    return not self.turned and self.passed_dist > PASSED_KEEP_DIST

  def _angle(self, steering_angle_deg: float) -> float:
    return steering_angle_deg if self.side == NAV_TURN_LEFT else -steering_angle_deg


# Kans: 회전교차로를 나갈 때 켤 오른쪽 깜빡이
# 안내 지점은 출구를 수십 m 지난 곳이고 출구마다 다르다. 왼쪽으로 도는 중에 안내 지점이 가까워지면 켜고,
# 오른쪽으로 꺾어 나온 뒤 핸들이 풀리면 끈다. 오른쪽으로 나가는 출구(2~5시)는 왼쪽으로 거의 돌지 않으므로
# 같은 거리에서 진입 전부터 켜고, 출구 방향까지 오른쪽으로 돌아 직선이 되면 끈다
ROTARY_TURN_TYPES = range(131, 143)  # 131~142 = 1~12시 출구 (6시 진입)
ROTARY_RIGHT_EXIT_CLOCKS = (2, 3, 4, 5)
ROTARY_HOLD_DIST = 200.0  # 이보다 먼 곳의 왼쪽 커브는 회전교차로로 보지 않는다 (m)
ROTARY_EXIT_DIST = 80.0  # m
ROTARY_NEW_GUIDE_JUMP = 50.0  # 남은 거리가 이만큼 늘면 다음 회전교차로다 (m)
ROTARY_INSIDE_CURVATURE = 0.020  # 왼쪽으로 도는 중 (1/m)
ROTARY_EXIT_CURVATURE = 0.010  # 오른쪽으로 나가는 중 (1/m)
ROTARY_STRAIGHT_CURVATURE = 0.004  # 다 나옴 (1/m)
ROTARY_RIGHT_EXIT_RATIO = 0.6  # 출구 방향(시 x 30도)의 이만큼을 돌았으면 나간 것으로 본다


class RotaryExitBlinker:
  def __init__(self):
    self.last_dist = 0.0
    self._reset()

  def _reset(self):
    self.inside = False
    self.signaling = False
    self.exiting = False
    self.done = False
    self.right_heading = 0.0  # 깜빡이를 켠 뒤 오른쪽으로 돈 각도 (rad)

  def update(self, turn_type: int, dist_to_turn: float, v_ego: float, curvature: float) -> int:
    # curvature: controlsState와 같은 부호 (왼쪽이 음수)
    if turn_type not in ROTARY_TURN_TYPES or dist_to_turn > self.last_dist + ROTARY_NEW_GUIDE_JUMP:
      self._reset()
    self.last_dist = dist_to_turn
    if turn_type not in ROTARY_TURN_TYPES or self.done:
      return NAV_TURN_NONE

    self.inside |= dist_to_turn <= ROTARY_HOLD_DIST and curvature <= -ROTARY_INSIDE_CURVATURE
    clock = turn_type - 130
    right_exit = clock in ROTARY_RIGHT_EXIT_CLOCKS
    self.signaling |= dist_to_turn <= ROTARY_EXIT_DIST and (self.inside or right_exit)

    if self.signaling and right_exit:
      self.right_heading += curvature * v_ego * DT_CTRL
      self.exiting |= self.right_heading >= ROTARY_RIGHT_EXIT_RATIO * math.radians(clock * 30)
    elif self.signaling:
      self.exiting |= curvature >= ROTARY_EXIT_CURVATURE
    self.done = dist_to_turn <= 0 or (self.exiting and curvature < ROTARY_STRAIGHT_CURVATURE)
    return NAV_TURN_RIGHT if self.signaling and not self.done else NAV_TURN_NONE
