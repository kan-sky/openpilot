from openpilot.selfdrive.carrot.turn_speed import TurnSpeedHold

SLOWING = [4.5, 3.0, 2.8, 9.0]
STOPPING = [4.5, 2.0, 0.5, 0.0]


def test_hold_speed_through_turn():
  hold = TurnSpeedHold()
  assert hold.update(2, 9.0, 0.0, -20, SLOWING, -0.5, False) == -0.5  # 아직 돌기 전: 모델 감속을 따른다
  assert hold.update(2, 5.0, 0.0, -60, SLOWING, -0.5, False) == 0.0
  assert hold.update(0, 5.0, 0.0, -180, SLOWING, -1.0, False) == 0.0  # 지점을 지나 다음 안내로 바뀌어도 유지
  assert hold.update(0, 5.0, 0.0, -180, SLOWING, 0.8, False) == 0.8  # 가속은 그대로
  assert hold.update(0, 5.0, 0.0, -20, SLOWING, -0.5, False) == -0.5  # 핸들이 돌아오면 끝
  assert hold.update(0, 5.0, 0.0, -60, SLOWING, -0.5, False) == -0.5


def test_real_braking_is_kept():
  hold = TurnSpeedHold()
  assert hold.update(1, 5.0, 0.0, 90, SLOWING, -0.5, False) == 0.0
  assert hold.update(1, 5.0, 0.0, 90, STOPPING, -0.5, False) == -0.5
  assert hold.update(1, 5.0, 0.0, 90, SLOWING, -0.5, True) == -0.5
  assert hold.update(1, 5.0, 0.0, 90, SLOWING, -1.6, False) == -1.6
  assert hold.update(1, 5.0, 0.0, 90, [], -0.5, False) == -0.5


def test_only_nav_turn_side():
  assert TurnSpeedHold().update(0, 9.0, 0.0, 90, SLOWING, -0.5, False) == -0.5
  assert TurnSpeedHold().update(2, 9.0, 0.0, 90, SLOWING, -0.5, False) == -0.5


def test_right_turn_held_before_steering():
  hold = TurnSpeedHold()
  assert hold.update(2, 5.5, 0.0, -10, SLOWING, -1.0, False) == 0.0
  assert hold.update(2, 5.5, 0.0, -10, [5.0, 3.0, 2.0, 2.0], -1.0, False) == -1.0  # 정지선에 서려는 궤적
  assert TurnSpeedHold().update(1, 5.5, 0.0, 10, SLOWING, -1.0, False) == -1.0  # 좌회전은 맞은편 차를 보내야 한다


def test_right_turn_after_guide_point():
  hold = TurnSpeedHold()
  hold.update(2, 4.0, 0.0, 0, SLOWING, -0.5, False)
  assert [hold.update(0, 4.0, 0.0, 0, SLOWING, -0.5, False) for _ in range(50)][-1] == 0.0  # 10 m
  assert hold.update(0, 4.0, 0.0, -100, SLOWING, -0.5, False) == 0.0
  hold = TurnSpeedHold()
  hold.update(2, 4.0, 0.0, 0, SLOWING, -0.5, False)
  assert [hold.update(0, 4.0, 0.0, 0, SLOWING, -0.5, False) for _ in range(120)][-1] == -0.5  # 24 m: 돌지 않음


def test_too_fast_for_radius():
  hold = TurnSpeedHold()
  assert hold.update(2, 5.5, 0.12, -300, SLOWING, -0.5, False) == -0.5
  assert hold.update(2, 4.0, 0.12, -300, SLOWING, -0.5, False) == 0.0
