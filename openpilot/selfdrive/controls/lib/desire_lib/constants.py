from openpilot.cereal import log
from openpilot.common.constants import CV

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 30 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.0

# Kans: xDistToTurn이 이 거리 이내면, auto_lane_change_trigger 입장에서는
# 라이브 edge_available 값과 무관하게 "탈 곳이 있다"로 간주한다. 야간 비전
# 노이즈가 하필 last-lane이 무장되는 바로 그 프레임에 edge_available을
# 떨어뜨리면 그 fork의 자동 트리거가 영구히 막혀버리는 문제 때문. ATC가
# fork/진출을 준비하기 시작하는 지점이 대략 115m라서 그보다 넉넉하게 잡았다
# - 부족하면 315/415 등으로 더 키워볼 수 있다. `_is_last_lane`의 무장 조건
# 자체는 이 값과 무관하게 그대로 엄격하다; 실제 실행도 여전히 그 프레임의
# lane_available_trigger(옆차선이 지금 실시간으로 벌어지고 있다는 신호)가
# 있어야만 일어난다.
EDGE_AVAILABLE_MEMORY_DIST = 215.0

# Kans: 한국 차선폭(일반도로 3.0~3.5m, 고속(화)도로 3.5m)을 보수적으로 잡은 값.
# 옆 차선 바깥선에서 도로 끝까지 이 폭 이상 남으면 옆 차선이 맨 끝 차선이 아니라고 본다.
LANE_WIDTH_KR = 3.3
# Kans: 옆 차선이 맨 끝 차선이라는 판단이 이 시간 이상 유지돼야 ATC 자동 차선변경을 허용
OUTERMOST_LANE_SUSTAIN_SEC = 0.5
# Kans: 분기 준비(prepare) 중 진출 공간이 먼저 열리면 지시가 올 때는 이미 맨 끝 차선이 아니다.
# 옆 차선선이 없는 상태에서 이 시간 안에 맨 끝 차선이었으면 맨 끝 차선으로 본다
LAST_LANE_HOLD_SEC = 3.0
# Kans: 내비 좌/우회전 지시라도 이 속도 이상이면 교차로 회전이 아니라(고속도로 분기 등) 회전 desire를 주지 않고,
# 자동 차선변경도 하지 않는다 (운전자 토크로만 시작)
ATC_TURN_MAX_SPEED = 40 * CV.KPH_TO_MS
# 같은 방향 회전 안내가 이보다 멀면 깜빡이를 켜도 아직 회전으로 보지 않는다 (m)
NAV_TURN_FAR_DIST = 60.0
# 핸들을 이미 회전 쪽으로 이만큼 돌렸으면 회전 지시를 새로 주지 않는다 (deg)
TURN_LATE_ANGLE = 180.0
# 우회전은 핸들이 돌기 시작한 뒤에 지시가 들어가면 모델의 목표 곡률이 곧바로 절반 가까이 줄어 크게 돈다.
# 이미 돌고 있으면 모델이 보고 도는 대로 둔다 (deg)
RIGHT_TURN_LATE_ANGLE = 25.0
# 경계석이 바로 옆에 붙은 우회전은 회전 직전까지 오른쪽이 트여 보이지 않는다.
# 교차로 중앙까지 이 거리 안이면 트이기를 기다리지 않고 회전 지시를 준다 (m)
RIGHT_TURN_NEAR_DIST = 20.0
# Kans: 진입 램프 본선 합류 - 램프 왼쪽 벽(차선 없이 도로 끝이 가까움)을 마지막으로 본 뒤 이 시간 안에만 자동 합류
MERGE_RAMP_MEMORY_SEC = 10.0
# Kans: 본선 합류 - 목표 차로 앞쪽 차량과의 간격. BSM은 옆/뒤만 보므로 앞쪽에서 조금씩 멀어지는 차(트럭 등)는
# 전방 레이더 왼쪽 트랙으로 본다. 앞 거리가 속도 x 이 시간(최소 MERGE_FRONT_GAP_MIN)보다 가까우면 시작하지 않고 기다린다
MERGE_FRONT_GAP_SEC = 1.5
MERGE_FRONT_GAP_MIN = 10.0
# Kans: 본선 합류 - 목표 차로로 보는 왼쪽 트랙의 옆 거리 범위 (램프가 굽어 본선과 떨어져 있어 일반 측면 판단보다 넓게)
MERGE_FRONT_YREL_MIN = 1.5
MERGE_FRONT_YREL_MAX = 7.0
# Kans: 본선 합류는 운전자가 왼쪽 깜빡이를 켜야 진행한다. BSM은 바로 옆/뒤만 보므로, 깜빡이를 켠 뒤 BSM이 꺼진 채로
# 접근 속도(본선 흐름 - 내 속도)로 훑은 거리가 뒤차가 반응(REACT_SEC)하고 완만하게 감속(REAR_DECEL)해서
# 속도를 맞추는 데 필요한 거리보다 커질 때까지 기다린다. 기본 대기는 LaneChangeDelay(최소 MERGE_CLEAR_MIN_SEC)이고,
# 거리를 다 확인하지 못해도 LANE_CHANGE_EXTRA_WAIT_SEC까지만 더 기다린다
MERGE_CLEAR_MIN_SEC = 2.0
MERGE_REAR_REACT_SEC = 1.5
MERGE_REAR_DECEL = 1.5
# Kans: 본선 흐름 속도 = 제한속도(최소 MERGE_FLOW_MIN_LIMIT) + 여유. 레이더의 본선 차가 더 빠르면 그 속도(상한 있음)
MERGE_FLOW_MIN_LIMIT = 70 * CV.KPH_TO_MS
MERGE_FLOW_MARGIN = 10 * CV.KPH_TO_MS
MERGE_FLOW_MAX = 120 * CV.KPH_TO_MS
# Kans: 내비가 합류 구간을 알려주기 전이거나 알려주지 않아도(램프와 본선 제한속도가 같을 때) 이 속도 이상이고
# 제한속도가 램프(40) 또는 고속(화)도로(70 이상)면 램프 형상만으로 합류로 본다. 30/50/60 시내도로는 제외
MERGE_GEOMETRY_MIN_SPEED = 35 * CV.KPH_TO_MS
MERGE_RAMP_LIMIT_KPH = 40
MERGE_HIGHWAY_LIMIT_KPH = 70
# Kans: 깜빡이가 꺼진 뒤에도 이 시간 동안은 합류 요청으로 본다 (원터치 깜빡이)
MERGE_BLINKER_HOLD_SEC = 1.5
# Kans: 왼쪽 차선까지 이 거리(차폭의 절반)보다 가까워지면 넘어가는 중으로 보고 BSM이 켜져도 되돌리지 않는다
MERGE_CANCEL_MIN_LINE_DIST = 0.9
MERGE_LINE_CROSS_CONFIRM_SEC = 0.2
# Kans: 주행 중 깜빡이 차선변경은 BSM이 꺼진 채 LaneChangeDelay초가 지나면 바로 시작한다.
# 본선 합류만 뒤차 접근 속도로 계산한 거리를 다 확인하지 못했으면 이 시간까지 더 기다린다
LANE_CHANGE_EXTRA_WAIT_SEC = 1.0
# Kans: 우측 진출(fork right) 자동 시작에 필요한 옆 공간. 방어벽/갓길 옆에서는 옆 폭이 조금만 흔들려도(0.6 m)
# 열리는 것으로 보이므로, 차 한 대가 들어갈 폭이 실제로 열려야 시작한다 (가까운 곳 / 2초 앞)
EXIT_MIN_SPACE = 2.0
EXIT_MIN_SPACE_FAR = 1.5
EXIT_SPACE_CONFIRM_SEC = 0.15
# Kans: 벌어지는 신호는 순간적이므로, 공간이 조금 늦게 확인돼도 이 시간 동안은 유효한 것으로 본다
EXIT_TRIGGER_HOLD_SEC = 1.0
# Kans: 곧바로 이어지는 진출로(고가도로 진입 등) - 맨 끝 차선이던 내 차 옆에 한 차선이 새로 열려 앞까지 이어지면
# 이 시간만 확인하고 시작한다. 원래 있던 옆 차선은 최근에 맨 끝 차선이었던 적이 없으므로 해당하지 않는다
EXIT_LANE_CONFIRM_SEC = 1.0
EXIT_LANE_MEMORY_SEC = 10.0
EXIT_LANE_EDGE_MAX = 2.9
EXIT_LANE_EDGE_SUSTAIN_SEC = 4.0  # 그늘 등으로 잠깐 도로 끝처럼 보인 원래 옆 차선은 제외
# Kans: 새 진출로가 확인되면 준비(prepare) 구간이라도 이 시간거리(상한 있음)부터 시작한다
EXIT_LANE_EARLY_SEC = 6.0
EXIT_LANE_EARLY_MAX_DIST = 110.0

BLINKER_NONE = 0
BLINKER_LEFT = 1
BLINKER_RIGHT = 2
BLINKER_BOTH = 3

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}
