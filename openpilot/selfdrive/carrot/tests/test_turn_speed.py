from openpilot.selfdrive.carrot.turn_speed import TurnSpeedHold

SLOWING = [4.5, 3.0, 2.8, 9.0]
STOPPING = [4.5, 2.0, 0.5, 0.0]


def test_hold_speed_through_turn():
  hold = TurnSpeedHold()
  assert hold.update(2, -20, SLOWING, -0.5, False) == -0.5  # 아직 돌기 전: 모델 감속을 따른다
  assert hold.update(2, -60, SLOWING, -0.5, False) == 0.0
  assert hold.update(0, -180, SLOWING, -1.0, False) == 0.0  # 지점을 지나 다음 안내로 바뀌어도 유지
  assert hold.update(0, -180, SLOWING, 0.8, False) == 0.8  # 가속은 그대로
  assert hold.update(0, -20, SLOWING, -0.5, False) == -0.5  # 핸들이 돌아오면 끝
  assert hold.update(0, -60, SLOWING, -0.5, False) == -0.5


def test_real_braking_is_kept():
  hold = TurnSpeedHold()
  assert hold.update(1, 90, SLOWING, -0.5, False) == 0.0
  assert hold.update(1, 90, STOPPING, -0.5, False) == -0.5
  assert hold.update(1, 90, SLOWING, -0.5, True) == -0.5
  assert hold.update(1, 90, SLOWING, -1.6, False) == -1.6
  assert hold.update(1, 90, [], -0.5, False) == -0.5


def test_only_nav_turn_side():
  assert TurnSpeedHold().update(0, 90, SLOWING, -0.5, False) == -0.5
  assert TurnSpeedHold().update(2, 90, SLOWING, -0.5, False) == -0.5
