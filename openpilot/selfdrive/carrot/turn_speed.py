# Kans: 내비 좌/우회전 중 모델의 불필요한 감속을 막는 모듈
# 우회전은 핸들을 돌리기 전부터, 좌회전은 핸들을 돌린 뒤부터 모델이 10 km/h 이하까지 줄였다가 다시 가속하는 궤적을 낸다.
# 10 km/h 아래에서는 조향도 꺼진다. 멈출 생각이 없는 감속이면 지금 속도를 유지한다. 앞차, 신호, 회전 통과속도는 MPC가 계속 맡는다
from openpilot.common.realtime import DT_MDL

NAV_RIGHT = 2
TURN_START_ANGLE = 45.0  # 핸들을 회전 쪽으로 이만큼 돌리면 회전 중으로 본다 (deg)
TURN_END_ANGLE = 30.0  # 핸들이 이만큼 돌아오면 회전 끝 (deg)
RIGHT_APPROACH_SPEED = 27.0 / 3.6  # 우회전은 교차로 앞에서 이 속도까지 줄었으면 더 줄일 필요가 없다 (m/s)
PASSED_KEEP_DIST = 20.0  # 안내 지점이 실제로 도는 곳보다 앞에 찍힌 교차로가 있어, 지난 뒤에도 이만큼은 기다린다 (m)
MAX_LAT_ACCEL = 2.5  # 유지할 속도가 회전 반경에 비해 빠르면 모델 감속을 따른다 (m/s^2)
MODEL_STOP_SPEED = 1.5  # 모델 예상 속도가 이보다 낮아지면 보행자 등으로 멈추려는 것이다 (m/s)
MODEL_GO_SPEED = 3.0  # 핸들을 돌리기 전에는 예상 궤적 끝 속도도 이보다 높아야 한다. 낮으면 정지선에 서려는 것이다 (m/s)
MODEL_HARD_BRAKE = -1.5  # 이보다 강한 감속은 이유를 따지지 않고 따른다 (m/s^2)


class TurnSpeedHold:
  def __init__(self):
    self.side = 0  # 회전 방향: 0=없음 1=왼쪽 2=오른쪽
    self.turned = False  # 핸들을 돌리기 시작함
    self.passed_dist = 0.0  # 핸들을 돌리기 전에 안내 지점을 지나온 거리 (m)

  def update(self, nav_turn_side: int, v_ego: float, curvature: float, steering_angle_deg: float,
             model_v, a_model: float, model_should_stop: bool) -> float:
    self._update_side(nav_turn_side, v_ego, steering_angle_deg)
    if self.side == 0:
      return a_model

    model_stopping = (model_should_stop or a_model < MODEL_HARD_BRAKE or len(model_v) == 0 or min(model_v) < MODEL_STOP_SPEED or
                      (not self.turned and model_v[-1] < MODEL_GO_SPEED))
    too_fast = v_ego ** 2 * abs(curvature) > MAX_LAT_ACCEL
    return a_model if model_stopping or too_fast else max(a_model, 0.0)

  def _update_side(self, nav_turn_side: int, v_ego: float, steering_angle_deg: float):
    if self.side == 0:
      if nav_turn_side not in (1, 2):
        return
      self.turned = self._angle(nav_turn_side, steering_angle_deg) >= TURN_START_ANGLE
      if self.turned or (nav_turn_side == NAV_RIGHT and v_ego <= RIGHT_APPROACH_SPEED):
        self.side = nav_turn_side
        self.passed_dist = 0.0
      return

    angle = self._angle(self.side, steering_angle_deg)
    if self.turned:
      if angle < TURN_END_ANGLE:
        self.side = 0
    elif angle >= TURN_START_ANGLE:
      self.turned = True
    elif nav_turn_side != self.side:
      self.passed_dist += v_ego * DT_MDL
      if self.passed_dist > PASSED_KEEP_DIST:
        self.side = 0

  @staticmethod
  def _angle(side: int, steering_angle_deg: float) -> float:
    return steering_angle_deg if side == 1 else -steering_angle_deg
