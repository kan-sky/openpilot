# Kans: 내비 좌/우회전 중 모델의 불필요한 감속을 막는 모듈
# 핸들을 돌린 뒤 모델이 회전 명령을 새로 받으면 10 km/h 이하까지 줄였다가 다시 가속하는 궤적을 낸다.
# 멈출 생각이 없는 감속이면 지금 속도를 유지한다. 앞차, 신호, 회전 통과속도는 MPC가 계속 맡는다
TURN_START_ANGLE = 45.0  # 핸들을 회전 쪽으로 이만큼 돌리면 회전 중으로 본다 (deg)
TURN_END_ANGLE = 30.0  # 핸들이 이만큼 돌아오면 회전 끝 (deg)
MODEL_STOP_SPEED = 1.5  # 모델 예상 속도가 이보다 낮아지면 보행자 등으로 멈추려는 것이다 (m/s)
MODEL_HARD_BRAKE = -1.5  # 이보다 강한 감속은 이유를 따지지 않고 따른다 (m/s^2)


class TurnSpeedHold:
  def __init__(self):
    self.side = 0  # 회전 방향: 0=없음 1=왼쪽 2=오른쪽

  def update(self, nav_turn_side: int, steering_angle_deg: float, model_v, a_model: float, model_should_stop: bool) -> float:
    if self.side == 0 and nav_turn_side in (1, 2) and self._angle(nav_turn_side, steering_angle_deg) >= TURN_START_ANGLE:
      self.side = nav_turn_side
    elif self.side != 0 and self._angle(self.side, steering_angle_deg) < TURN_END_ANGLE:
      self.side = 0

    model_stopping = model_should_stop or a_model < MODEL_HARD_BRAKE or len(model_v) == 0 or min(model_v) < MODEL_STOP_SPEED
    return a_model if self.side == 0 or model_stopping else max(a_model, 0.0)

  @staticmethod
  def _angle(side: int, steering_angle_deg: float) -> float:
    return steering_angle_deg if side == 1 else -steering_angle_deg
