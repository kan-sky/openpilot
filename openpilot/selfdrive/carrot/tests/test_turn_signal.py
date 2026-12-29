import math

import pytest

from openpilot.selfdrive.carrot.turn_signal import NavTurnBlinker, RotaryExitBlinker


@pytest.mark.parametrize("atc_type, dist, kph, expected", [
  ("turn left prepare", 86, 0, 0),
  ("turn left prepare", 84, 0, 1),
  ("atc left", 24, 0, 1),
  ("turn left", 5, 15, 1),
  ("turn left", 0, 15, 0),
  ("turn left", -3, 15, 0),
  ("turn right prepare", 106, 70, 0),
  ("turn right prepare", 104, 70, 2),  # 빠르면 일찍, 최대 35 + 70 m
  ("turn right prepare", 86, 20, 0),
  ("fork right", 20, 50, 0),
  ("none", 10, 0, 0),
])
def test_nav_turn_blinker(atc_type, dist, kph, expected):
  assert NavTurnBlinker().update(atc_type, dist, -1, 0, kph / 3.6, 0) == expected


@pytest.mark.parametrize("turn_type, expected", [(12, 1), (16, 1), (17, 1), (13, 2), (18, 2), (19, 2), (-1, 0), (11, 0), (142, 0), (117, 0)])
def test_all_turn_directions(turn_type, expected):
  assert NavTurnBlinker().update("none", -250, turn_type, 40, 5.0, 0) == expected
  assert NavTurnBlinker().update("none", -250, turn_type, 120, 5.0, 0) == 0


def test_no_flicker_at_start():
  blinker = NavTurnBlinker()
  # 감속하면서 시작 거리가 줄고 내비 거리가 되돌아가도 유지한다
  assert [blinker.update("none", 0, 13, d, v / 3.6, 0) for d, v in ((90, 45), (90, 25), (93, 20), (30, 20))] == [2, 2, 2, 2]
  assert blinker.update("none", 0, 12, 100, 20 / 3.6, 0) == 0  # 먼 곳에서 다음 안내로 바뀌면 끈다
  assert blinker.update("none", 0, 12, 90, 0, 0) == 0


def test_keep_until_turned():
  blinker = NavTurnBlinker()
  assert blinker.update("none", 0, 13, 3, 3.0, 0) == 2
  assert [blinker.update("none", 0, 12, 900, 3.0, -a) for a in (0, 20, 100, 300, 40)] == [2] * 5  # 안내가 끝난 뒤 돈다
  assert blinker.update("none", 0, 12, 900, 3.0, -20) == 0
  assert blinker.update("none", 0, 12, 900, 3.0, -60) == 0  # 끝난 뒤의 다른 커브


def test_off_when_not_turned():
  blinker = NavTurnBlinker()
  blinker.update("none", 0, 13, 3, 5.0, 0)
  out = [blinker.update("none", 0, -1, 0, 5.0, 0) for _ in range(450)]  # 22 m
  assert out[300] == 2 and out[-1] == 0


def test_rotary_exit():
  blinker = RotaryExitBlinker()
  steps = [(110, 0.005, 0), (100, -0.05, 0), (75, -0.06, 2), (55, -0.01, 2), (40, 0.02, 2), (25, 0.012, 2), (15, 0.001, 0), (5, 0.012, 0)]
  assert [blinker.update(142, d, 7.0, c) for d, c, _ in steps] == [s for _, _, s in steps]
  assert blinker.update(142, 150, 7.0, -0.03) == 0  # 다음 회전교차로
  assert blinker.update(142, 70, 7.0, -0.03) == 2


@pytest.mark.parametrize("left_curve", [0.0, -0.03])
def test_rotary_right_exit(left_curve):
  # 3시 출구: 진입 40도 우회전 -> 섬 옆 -> 출구 우회전 -> 직선. 안내 지점은 출구 40 m 뒤
  blinker = RotaryExitBlinker()
  v = 6.0
  left_deg = math.degrees(-left_curve * 15)
  path = [(40, 0.0), (20, math.radians(40) / 20), (15, left_curve), (20, math.radians(50 + left_deg) / 20), (40, 0.0)]
  dist, out = sum(length for length, _ in path), []
  for i, (length, curvature) in enumerate(path):
    for _ in range(int(length / (v * 0.01))):
      dist -= v * 0.01
      out.append((i, blinker.update(133, dist, v, curvature)))
  assert out[0][1] == 0
  assert all(side == 2 for i, side in out if i == 3)  # 나가는 동안 켜져 있다
  assert next(side for i, side in out if i == 2 and side) == 2  # 나가기 전에 켠다
  assert all(side == 0 for i, side in out if i == 4)  # 나오면 바로 끈다


def test_rotary_only():
  assert RotaryExitBlinker().update(14, 30, 5.0, -0.05) == 0  # 유턴
  assert RotaryExitBlinker().update(142, 60, 9.0, 0.0) == 0  # 진입 전
