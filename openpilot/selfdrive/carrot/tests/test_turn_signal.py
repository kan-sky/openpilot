import math

import pytest

from openpilot.selfdrive.carrot.turn_signal import NavTurnBlinker, RotaryExitBlinker


@pytest.mark.parametrize("atc_type, dist, kph, expected", [
  ("turn left prepare", 46, 0, 0),
  ("turn left prepare", 43, 0, 1),
  ("atc left", 24, 0, 1),
  ("turn left", 5, 15, 1),
  ("turn left", 0, 15, 0),
  ("turn left", -3, 15, 0),
  ("turn right prepare", 63, 50, 0),
  ("turn right prepare", 55, 50, 2),  # 빠르면 일찍: 20 + 41.7 m
  ("turn right prepare", 46, 20, 0),
  ("fork right", 20, 50, 0),
  ("none", 10, 0, 0),
])
def test_nav_turn_blinker(atc_type, dist, kph, expected):
  assert NavTurnBlinker().update(atc_type, dist, kph / 3.6) == expected


def test_no_flicker_at_start():
  blinker = NavTurnBlinker()
  # 감속하면서 시작 거리가 줄고 내비 거리가 되돌아가도 유지한다
  assert [blinker.update("turn right prepare", d, v / 3.6) for d, v in ((50, 40), (50, 25), (53, 20), (30, 20))] == [2, 2, 2, 2]
  assert blinker.update("turn left prepare", 60, 20 / 3.6) == 0  # 다음 안내로 바뀌면 끈다
  assert blinker.update("turn left prepare", 50, 0) == 0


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
