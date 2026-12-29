import raylib_nb as rl

# Kans: 속도 양옆에 깜빡이 화살표를 그리는 모듈
# - 오파가 켠 외부 깜빡이는 BCM이 켰다고 응답한 동안만 초록색으로 보인다 (carState.autoBlinker)
# - 응답이 없으면 외부 등이 켜지지 않은 것이므로 빨간색으로 계속 보인다
# - 운전자가 레버로 켠 깜빡이도 같은 초록색으로 깜빡인다
CENTER_OFFSET = 320  # 화면 가운데에서 화살표까지
CENTER_Y = 180  # 속도 숫자와 같은 높이
HEAD_W, HEAD_H = 80, 130
TAIL_W, TAIL_H = 60, 60
BLINK_SEC = 0.4

GREEN = rl.Color(40, 220, 90, 255)
RED = rl.Color(230, 45, 45, 255)

LEFT, RIGHT = 1, 2


class BlinkerRenderer:
  def __init__(self):
    self.lever_start = None

  def get_arrows(self, car_state, now: float) -> dict:
    arrows = {}
    # 레버는 켜져 있는 동안 값이 그대로이므로 여기서 깜빡인다
    if car_state.leftBlinker or car_state.rightBlinker:
      if self.lever_start is None:
        self.lever_start = now
      if int((now - self.lever_start) / BLINK_SEC) % 2 == 0:
        if car_state.leftBlinker:
          arrows[LEFT] = GREEN
        if car_state.rightBlinker:
          arrows[RIGHT] = GREEN
    else:
      self.lever_start = None

    if car_state.autoBlinker != 0:
      arrows[abs(car_state.autoBlinker)] = GREEN if car_state.autoBlinker > 0 else RED
    return arrows

  def render(self, rect: rl.Rectangle, car_state):
    for side, color in self.get_arrows(car_state, rl.get_time()).items():
      self._draw_arrow(rect.x + rect.width / 2, side, color)

  @staticmethod
  def _draw_arrow(center_x: float, side: int, color: rl.Color):
    d = -1 if side == LEFT else 1
    x = center_x + d * CENTER_OFFSET
    tip = rl.Vector2(x + d * HEAD_W, CENTER_Y)
    top, bottom = rl.Vector2(x, CENTER_Y - HEAD_H / 2), rl.Vector2(x, CENTER_Y + HEAD_H / 2)
    # raylib은 꼭짓점이 반시계 방향이어야 그린다
    if side == LEFT:
      rl.draw_triangle(tip, bottom, top, color)
    else:
      rl.draw_triangle(tip, top, bottom, color)
    rl.draw_rectangle(int(x if side == LEFT else x - TAIL_W), int(CENTER_Y - TAIL_H / 2), TAIL_W, TAIL_H, color)
