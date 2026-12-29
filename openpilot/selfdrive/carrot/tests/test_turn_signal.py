import pytest

from openpilot.selfdrive.carrot.turn_signal import NavTurnBlinker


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
