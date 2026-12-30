from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
import numpy as np
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX, ATC_TURN_MAX_SPEED, NAV_TURN_FAR_DIST, TURN_LATE_ANGLE, RIGHT_TURN_LATE_ANGLE, RIGHT_TURN_NEAR_DIST, LAST_LANE_HOLD_SEC, LANE_WIDTH_KR,
  MERGE_RAMP_MEMORY_SEC, MERGE_FRONT_GAP_SEC, MERGE_FRONT_GAP_MIN, MERGE_FRONT_YREL_MIN, MERGE_FRONT_YREL_MAX,
  MERGE_CLEAR_MIN_SEC, MERGE_REAR_REACT_SEC, MERGE_REAR_DECEL, MERGE_FLOW_MIN_LIMIT, MERGE_FLOW_MARGIN, MERGE_FLOW_MAX,
  MERGE_GEOMETRY_MIN_SPEED, MERGE_RAMP_LIMIT_KPH, MERGE_HIGHWAY_LIMIT_KPH, MERGE_BLINKER_HOLD_SEC, MERGE_CANCEL_MIN_LINE_DIST, MERGE_LINE_CROSS_CONFIRM_SEC,
  LANE_CHANGE_EXTRA_WAIT_SEC, EXIT_MIN_SPACE, EXIT_LANE_EARLY_SEC, EXIT_LANE_EARLY_MAX_DIST,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type


class DesireHelper:
  def __init__(self):
    self.params = Params()
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.prev_steering_pressed = False
    self.steering_pressed = False
    # Kans: 운전자 토크로만 시작하는 ATC 대기 중에는 modeld가 preLaneChange에서 주는 사전 차선변경 desire를 막는다
    self.atc_pre_desire_blocked = False
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0
    self.turn_late = False

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")

    # blinker/ATC state (원본 변수들 유지)
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_lane_change_count = 0
    self.carrot_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌
    self.atc_done_type = ""  # 차선변경을 마친 ATC 지시 (같은 지시가 끝날 때까지 재시도 안 함)
    self.atc_x_dist_last = 0  # 직전 프레임의 안내 지점까지 남은 거리
    self.exit_early = False  # 진출로가 먼저 열려 준비(prepare) 구간에서 우측 진출을 시작함
    # 본선 합류: 램프 왼쪽 벽을 본 뒤 남은 프레임, 지금 합류할 램프 차선에 있는지
    self.merge_ramp_frames = 0
    self.merge_left_ready = False
    self.merge_started = False
    self.merge_front_blocked = False
    self.merge_front_logged = False
    # 본선 합류 요청(왼쪽 깜빡이)과 뒤쪽 확인: BSM이 꺼진 채로 지난 시간과 접근 속도로 훑은 거리
    self.merge_request = False
    self.merge_blinker_frames = 0
    self.merge_clear_sec = 0.0
    self.merge_clear_dist = 0.0
    self.merge_rear_clear = False
    self.merge_line_crossed = False
    self.merge_line_near_frames = 0
    self.merge_blinker_used = False  # 이번 깜빡이로 이미 왼쪽 차선변경을 했거나 운전자가 취소함

    # 주행 중 깜빡이 차선변경의 옆/뒤 확인: 깜빡이 방향, BSM이 꺼진 채 지난 시간
    self.driver_wait_blinker = BLINKER_NONE
    self.driver_clear_sec = 0.0
    self.driver_rear_clear = False
    self.fork_last_lane = False  # 분기 안내 중 맨 끝 차선(진출로 바로 옆)에 있었는지
    self.driver_change_guard = False  # 확인을 거쳐 시작한 차선변경 (BSM이 켜지면 취소 대상)

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.laneChangeDelay = 0.0
    self.modelTurnSpeedFactor = 0.0
    self.model_turn_speed = 200.0

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False

  # ─────────────────────────────────────────────
  # params/model
  # ─────────────────────────────────────────────
  def _update_params_periodic(self):
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.modelTurnSpeedFactor = self.params.get_float("ModelTurnSpeedFactor") * 0.1

  def _make_model_turn_speed(self, modeldata):
    if self.modelTurnSpeedFactor > 0:
      model_turn_speed = np.interp(self.modelTurnSpeedFactor,
                                   modeldata.velocity.t,
                                   modeldata.velocity.x) * CV.MS_TO_KPH * 1.2
      self.model_turn_speed = self.model_turn_speed * 0.9 + model_turn_speed * 0.1
    else:
      self.model_turn_speed = 200.0

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  # ─────────────────────────────────────────────
  # blinkers/ATC (원본 로직 유지, side 계산은 별개)
  # ─────────────────────────────────────────────
  def _update_driver_blinker(self, carstate):
    st = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    enabled = st in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, v_ego):
    atc_type = carrotMan.atcType
    atc_blinker_state = BLINKER_NONE

    # Kans: 준비 구간이라도 새 진출로가 옆에 열려 이어지는 것이 확인되면 우측 진출을 바로 시작한다.
    # 차선을 옮기면 열린 공간이 사라지므로 이 안내 지점이 끝날 때까지 유지한다
    if atc_type != "fork right prepare" or carrotMan.xDistToTurn > self.atc_x_dist_last + 50:
      self.exit_early = False
    elif not self.exit_early and self.right.exit_lane_open and \
         0 < carrotMan.xDistToTurn <= min(v_ego * EXIT_LANE_EARLY_SEC, EXIT_LANE_EARLY_MAX_DIST):
      self.exit_early = True
      cloudlog.warning(f"[desire atc] exit lane opened early: xDistToTurn={carrotMan.xDistToTurn} vEgo={v_ego:.1f} "
                       f"distToEdge={self.right.dist_to_edge:.1f}/{self.right.dist_to_edge_far:.1f}")
    if self.exit_early:
      atc_type = "fork right"

    # 완료된 ATC 지시는 다른 지시로 바뀌면 해제 ("fork right" ↔ "fork right prepare"는 같은 지시)
    if self.atc_done_type and atc_type.replace(" prepare", "") != self.atc_done_type:
      self.atc_done_type = ""
    # 같은 방향 분기가 연달아 오면 지시 이름이 같으므로, 남은 거리가 크게 늘어나면 새 안내 지점으로 보고 해제
    x_dist = carrotMan.xDistToTurn
    if self.atc_done_type and x_dist > self.atc_x_dist_last + 50:
      cloudlog.warning(f"[desire atc] new guidance point ({self.atc_x_dist_last} -> {x_dist} m), clear done: {self.atc_done_type}")
      self.atc_done_type = ""
    self.atc_x_dist_last = x_dist

    # 유지 카운트는 DesireHelper에서 관리
    if self.carrot_lane_change_count > 0:
      atc_blinker_state = self.carrot_blinker_state
    elif carrotMan.carrotCmdIndex != self.carrot_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      if atc_type == self.atc_done_type:
        self.atc_active = 0
      elif self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    else:
      # 본선 합류(merge left)는 내비 지시만으로 움직이지 않고 운전자 깜빡이로 시작한다 (_update_merge_request)
      self.atc_active = 0

    # 충돌 시 ATC 무효
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      self.atc_active = 2

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시
    if self.atc_type != atc_type:
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  # ─────────────────────────────────────────────
  # per-side processing (핵심: 좌/우 모두 매 프레임 계산)
  # ─────────────────────────────────────────────
  def _process_sides(self, carstate, modeldata, radarState, x_dist_to_turn):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # lane line info (HUD용 raw는 기존대로 leftLaneLine/rightLaneLine)
    self.left.update_lane_line_info(carstate.leftLaneLine)
    self.right.update_lane_line_info(carstate.rightLaneLine)

    self.left.update_edge_memory(x_dist_to_turn)
    self.right.update_edge_memory(x_dist_to_turn)

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot, ignore_bsd,
                               bsd_hold_sec=2.0, radar_objects=radarState.leadsLeft)
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot, ignore_bsd,
                                bsd_hold_sec=2.0, radar_objects=radarState.leadsRight)

    # compute available (include BSD+object)
    if self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      # Hyundai lane color: 0 none, 1 white, 2 yellow, 3 blue. Only yellow blocks a lane change.
      left_line_ok = self.left.lane_line_info_raw // 10 != 2
      right_line_ok = self.right.lane_line_info_raw // 10 != 2
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)

    self.left.update_triggers()
    self.right.update_triggers()
    self.left.update_exit()
    self.right.update_exit()

    hold_frames = int(LAST_LANE_HOLD_SEC / DT_MDL)
    for s in (self.left, self.right):
      s.last_lane_hold_frames = hold_frames if self._is_last_lane(s) else max(0, s.last_lane_hold_frames - 1)

    # Kans: 진입 램프는 왼쪽이 벽(차선 없이 도로 끝이 한 차선폭 안)이고 오른쪽도 맨 끝 차선이다.
    # 벽이 끝나 본선 차선이 열린 뒤에도 잠시 기억해 두고, 오른쪽이 아직 맨 끝 차선(램프 차선)일 때만 합류한다.
    # 운전자가 먼저 본선으로 옮겼으면 오른쪽에 램프 차선이 남아 맨 끝 차선이 아니므로 다시 변경하지 않는다.
    left_ramp_wall = self.left.lane_exist_count.counter <= 0 and self.left.dist_to_edge < LANE_WIDTH_KR
    if left_ramp_wall:
      self.merge_ramp_frames = int(MERGE_RAMP_MEMORY_SEC / DT_MDL)
    elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.merge_ramp_frames = max(0, self.merge_ramp_frames - 1)
    self.merge_left_ready = self.merge_ramp_frames > 0 and self._is_last_lane(self.right)

    # Kans: 본선 합류 - 목표 차로 앞쪽에 가까운 차가 있으면 멀어질 때까지 시작하지 않는다.
    # 램프가 굽어 있으면 radard leadLeft(경로 3.5 m 이내)에서 빠지므로 왼쪽 트랙 전체를 본다
    front_gap = max(MERGE_FRONT_GAP_MIN, v_ego * MERGE_FRONT_GAP_SEC)
    blocking = [ld for ld in radarState.leadsLeft
                if MERGE_FRONT_YREL_MIN < ld.yRel < MERGE_FRONT_YREL_MAX and 0.0 < ld.dRel < front_gap]
    merge_front_blocked = len(blocking) > 0
    if not merge_front_blocked:
      self.merge_front_logged = False
    elif self.merge_request and not self.merge_started and not self.merge_front_logged:
      self.merge_front_logged = True
      ld = min(blocking, key=lambda x: x.dRel)
      cloudlog.warning(f"[desire atc] merge left waiting for front gap: dRel={ld.dRel:.1f} yRel={ld.yRel:.1f} "
                       f"vRel={ld.vRel:.1f} gap={front_gap:.1f}")
    self.merge_front_blocked = merge_front_blocked

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available

  @staticmethod
  def _rear_closing(v_ego, limit_ms, side_leads):
    # Kans: 옆 차선 흐름(제한속도 + 여유, 레이더에 잡힌 그쪽 앞차가 더 빠르면 그 속도)으로 뒤차 접근 속도를 추정하고,
    # 뒤차가 반응하고 완만하게 감속해서 내 속도에 맞추는 데 필요한 거리를 구한다
    flow = limit_ms + MERGE_FLOW_MARGIN
    for ld in side_leads:
      if MERGE_FRONT_YREL_MIN < abs(ld.yRel) < MERGE_FRONT_YREL_MAX and ld.dRel > 0.0:
        flow = max(flow, min(ld.vRel + v_ego, MERGE_FLOW_MAX))
    closing = max(0.0, flow - v_ego)
    return closing, closing * MERGE_REAR_REACT_SEC + closing ** 2 / (2 * MERGE_REAR_DECEL)

  def _update_line_crossed(self, modeldata, direction):
    # 차선변경 중 넘어갈 쪽 차선까지의 거리. 차폭 절반보다 가까운 상태가 이어지면 넘어가는 중으로 본다
    line_dist = -modeldata.laneLines[1].y[0] if direction == LaneChangeDirection.left else modeldata.laneLines[2].y[0]
    self.merge_line_near_frames = self.merge_line_near_frames + 1 if line_dist < MERGE_CANCEL_MIN_LINE_DIST else 0
    if self.merge_line_near_frames >= int(MERGE_LINE_CROSS_CONFIRM_SEC / DT_MDL):
      self.merge_line_crossed = True
    return line_dist

  def _update_driver_wait(self, carstate, modeldata, driver_blinker_state):
    # Kans: 주행 중 깜빡이 차선변경 - 깜빡이를 켠 뒤 그쪽 BSM이 꺼진 채로 기다린 시간을 잰다. 켜지면 처음부터 다시 잰다
    v_ego = carstate.vEgo
    if driver_blinker_state != self.driver_wait_blinker or driver_blinker_state not in (BLINKER_LEFT, BLINKER_RIGHT):
      self.driver_wait_blinker = driver_blinker_state
      self.driver_clear_sec = 0.0
    self.driver_rear_clear = False
    if driver_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT):
      side = self._get_selected_side(driver_blinker_state)
      if side.bsd_detected_now and self.laneChangeBsd >= 0:
        self.driver_clear_sec = 0.0
      else:
        self.driver_clear_sec += DT_MDL
      # 설정한 시간이 지나면 바로 시작한다 (반올림 오차로 한 프레임 늦지 않게 반 프레임 여유)
      self.driver_rear_clear = self.driver_clear_sec >= self.laneChangeDelay - DT_MDL / 2

    # 차선을 넘기 전에 BSM이 켜지면 취소한다. 깜빡이가 켜져 있으면 다시 확인하며 기다린다
    if self.lane_change_state != LaneChangeState.laneChangeStarting:
      self.driver_change_guard = False
    elif self.driver_change_guard:
      line_dist = self._update_line_crossed(modeldata, self.lane_change_direction)
      side = self.left if self.lane_change_direction == LaneChangeDirection.left else self.right
      if side.bsd_detected_now and self.laneChangeBsd >= 0 and not self.merge_line_crossed:
        self.driver_change_guard = False
        self.lane_change_state = LaneChangeState.preLaneChange
        cloudlog.warning(f"[desire] lane change canceled by BSM: side={side.name} vEgo={v_ego:.1f} lineDist={line_dist:.2f}")

  def _update_merge_request(self, carstate, modeldata, carrotMan, radarState, driver_blinker_state, lateral_active):
    # Kans: 본선 합류 - 운전자가 왼쪽 깜빡이를 켜면 합류 요청으로 보고, 그때부터 뒤쪽을 확인한다
    v_ego = carstate.vEgo
    if driver_blinker_state == BLINKER_LEFT:
      self.merge_blinker_frames = int(MERGE_BLINKER_HOLD_SEC / DT_MDL)
    elif driver_blinker_state == BLINKER_NONE:
      self.merge_blinker_frames = max(0, self.merge_blinker_frames - 1)
    else:
      self.merge_blinker_frames = 0

    # 깜빡이를 껐다가 다시 켜야 다음 합류를 요청할 수 있다 (한 번에 두 차선을 넘지 않게)
    if self.merge_blinker_frames == 0:
      self.merge_blinker_used = False

    if self.merge_blinker_frames == 0 or not lateral_active:
      self.merge_request = False
    elif not self.merge_request and driver_blinker_state == BLINKER_LEFT and self.merge_left_ready and not self.merge_blinker_used and \
         self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      limit = carrotMan.nRoadLimitSpeed
      merge_zone = carrotMan.atcType == "merge left" or \
                   (v_ego >= MERGE_GEOMETRY_MIN_SPEED and
                    (limit == MERGE_RAMP_LIMIT_KPH or limit >= MERGE_HIGHWAY_LIMIT_KPH) and carrotMan.atcType.replace(" prepare", "") not in
                    ("turn left", "atc left", "fork left"))
      if merge_zone:
        self.merge_request = True
        cloudlog.warning(f"[desire atc] merge left requested by blinker: atcType={carrotMan.atcType} vEgo={v_ego:.1f} "
                         f"clearSec={self.merge_clear_sec:.1f} clearDist={self.merge_clear_dist:.1f}")

    # 접근 속도: 본선 흐름이 내 속도보다 얼마나 빠른지
    limit_ms = max(carrotMan.nRoadLimitSpeed * CV.KPH_TO_MS, MERGE_FLOW_MIN_LIMIT)
    closing, need_dist = self._rear_closing(v_ego, limit_ms, radarState.leadsLeft)

    # 깜빡이를 켠 뒤로 BSM이 계속 꺼져 있던 시간과 그동안 훑은 거리. BSM이 켜지면 처음부터 다시 잰다
    blindspot = self.left.bsd_detected_now and self.laneChangeBsd >= 0
    if self.merge_blinker_frames == 0 or blindspot:
      self.merge_clear_sec = 0.0
      self.merge_clear_dist = 0.0
    else:
      self.merge_clear_sec += DT_MDL
      self.merge_clear_dist += closing * DT_MDL
    # 대기시간은 일반 깜빡이 차선변경과 같은 설정(LaneChangeDelay)을 쓰고, 본선 흐름보다 느려 거리가 모자라면 조금만 더 기다린다
    wait_sec = max(MERGE_CLEAR_MIN_SEC, self.laneChangeDelay)
    self.merge_rear_clear = self.merge_clear_sec >= wait_sec and (
      self.merge_clear_dist >= need_dist or self.merge_clear_sec >= wait_sec + LANE_CHANGE_EXTRA_WAIT_SEC)

    # 합류 도중 BSM이 켜지면 차선을 넘기 전에만 취소하고, 깜빡이가 켜져 있으면 다시 확인하며 기다린다
    if self.merge_started and self.lane_change_state == LaneChangeState.laneChangeStarting:
      line_dist = self._update_line_crossed(modeldata, LaneChangeDirection.left)
      if blindspot and not self.merge_line_crossed:
        self.merge_started = False
        self.lane_change_state = LaneChangeState.preLaneChange
        cloudlog.warning(f"[desire atc] merge left canceled by BSM: vEgo={v_ego:.1f} lineDist={line_dist:.2f}")

    if self.merge_request and not self.merge_started and self.frame % 10 == 0:
      cloudlog.warning(f"[desire atc] merge left checking rear: vEgo={v_ego:.1f} closing={closing:.1f} bsm={blindspot} "
                       f"clearSec={self.merge_clear_sec:.1f} clearDist={self.merge_clear_dist:.1f} needDist={need_dist:.1f} "
                       f"laneChangeAvail={self.left.lane_change_available} frontBlocked={self.merge_front_blocked}")

  def _finish_atc_lane_change(self):
    # ATC 차선변경 후 그쪽에 더 갈 차선이 없으면 같은 지시로 재시도하지 않고 종료
    # (내비는 분기점을 지날 때까지 같은 지시를 계속 보냄)
    self.atc_done_type = self.atc_type.replace(" prepare", "")
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.next_lane_change = False
    cloudlog.warning(f"[desire atc] lane change done, hold retry until atcType changes: {self.atc_done_type}")

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side: SideState) -> bool:
    # Kans: 옆 차선선이 없고 도로 끝까지가 한 차선폭(LANE_WIDTH_KR)이 안 되면 갓길로 보고 맨 끝 차선으로 친다.
    # 폭 2.5 m 정도의 넓은 갓길이 geom 가능으로 잡혀 분기 준비 내내 맨 끝 차선이 아닌 것으로 되는 것을 막는다.
    return side.lane_exist_count.counter <= 0 and \
           (not side.lane_change_available_geom or side.dist_to_edge < LANE_WIDTH_KR)

  @classmethod
  def _was_last_lane(cls, side: SideState) -> bool:
    # 옆 차선선 없이 도로 끝 쪽 공간만 열린 경우(진출로가 벌어지는 중)는 직전까지 맨 끝 차선이었으면 인정
    return cls._is_last_lane(side) or (side.lane_exist_count.counter <= 0 and side.last_lane_hold_frames > 0)

  # ─────────────────────────────────────────────
  # main update
  # ─────────────────────────────────────────────
  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState):
    self.frame += 1
    self._update_params_periodic()
    self._make_model_turn_speed(modeldata)

    # counts
    self.carrot_lane_change_count = max(0, self.carrot_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    trailer_maneuver_blocked = carstate.trailerConnected

    # per-side compute (좌/우 모두)
    self._process_sides(carstate, modeldata, radarState, carrotMan.xDistToTurn)
    if trailer_maneuver_blocked:
      self.left.lane_change_available = False
      self.right.lane_change_available = False
      self.lane_change_available_left = False
      self.lane_change_available_right = False
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      self.desireLog = "TRAILER:MANEUVER_BLOCKED"

    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)

    # blinkers
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(carstate)
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, v_ego)

    # 본선 합류 요청 중에는 깜빡이가 잠깐 꺼져도(원터치) 운전자 깜빡이가 켜진 것으로 본다
    self._update_merge_request(carstate, modeldata, carrotMan, radarState, driver_st, lateral_active)
    merge_waiting = self.merge_request and not self.merge_started
    if self.merge_request and driver_st == BLINKER_NONE and self.laneChangeNeedTorque >= 0:
      driver_st, driver_enabled = BLINKER_LEFT, True

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None

    # 주행 중 깜빡이 차선변경: 교차로 회전 직전 안내(turn/atc)와 같은 방향이면 늦어지지 않게 기다리지 않는다
    self._update_driver_wait(carstate, modeldata, driver_st)
    nav_turn_types = ("turn left", "atc left") if driver_st == BLINKER_LEFT else ("turn right", "atc right")
    # 맨 끝 차선에서 진출로로 나갈 때도 옆/뒤에서 올 차가 없으므로 기다리지 않는다 (자동 진출과 같은 조건, BSM 확인은 유지)
    # 준비(prepare) 구간의 차선변경은 진출이 아니라 일반 차선변경이므로 기다린다.
    # 진출로가 열리면 맨 끝 차선이 아닌 것으로 보이므로, 안내가 끝날 때까지 기억한다
    if self.atc_type not in ("fork left", "fork right"):
      self.fork_last_lane = False
    elif self._was_last_lane(self.left if self.atc_type == "fork left" else self.right) or \
         (self.atc_type == "fork right" and self.right.exit_lane_open):
      self.fork_last_lane = True
    exit_from_last_lane = atc_enabled and self.fork_last_lane and \
                          self.atc_type == ("fork left" if driver_st == BLINKER_LEFT else "fork right")
    # 우측 진출 중에 같은 방향 깜빡이를 켜도 자동 진출과 똑같이 진행한다
    if exit_from_last_lane and self.atc_type == "fork right" and not self.merge_request:
      driver_enabled = False
    driver_wait_mode = (driver_enabled and self.laneChangeDelay > 0 and not self.merge_request and
                        not self.merge_started and self.atc_type not in nav_turn_types and not exit_from_last_lane)

    atc_lane_change_requested = (
      atc_enabled and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    # Kans: 옆 차선이 맨 끝 차선(진출로/갓길 쪽)이 아니면, 즉 그 너머에 차선이 더 있으면
    # 짧은 구간에 연속 차선변경이 되므로 자동 차선변경은 막고 운전자 토크로만 시작한다.
    atc_not_outermost = (
      atc_enabled and
      side is not None and
      self.atc_type in ("fork right", "atc right") and
      not side.adjacent_outermost
    )
    # Kans: 고속에서 들어온 좌/우회전 지시도 자동으로 움직이지 않고 운전자 토크로만 시작
    atc_turn_high_speed = self.atc_type in ("turn left", "turn right") and v_ego >= ATC_TURN_MAX_SPEED
    atc_lane_change_manual_only = (
      atc_enabled and
      not driver_enabled and
      (self.atc_type in ("fork left", "atc left") or atc_not_outermost or atc_turn_high_speed)
    )
    # Kans: 수동 대기 중 사전 desire를 받으면 모델이 혼자 그쪽으로 꺾었다가 되돌아오거나 차선을 넘어간다.
    # 교차로 회전 준비(atc left/right)는 회전 desire와 이어져야 하므로 사전 desire를 유지한다.
    # 분기(fork)는 맨 끝 차선에서 자동 차선변경이 무장(auto_lane_change_enable)된 경우에만 사전 desire를 준다.
    atc_fork_waiting = (
      atc_enabled and not driver_enabled and
      self.atc_type in ("fork left", "fork right") and
      (atc_lane_change_manual_only or not self.auto_lane_change_enable)
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # Kans: 본선 합류를 기다리는 동안(뒤쪽 확인/측면 차량) 사전 desire를 주면 모델이 혼자 본선 쪽으로 붙으므로 막는다.
    # 주행 중 깜빡이 차선변경을 기다릴 때도 같다. 저속에서 옮겨 갈 차선이 없으면(교차로 회전) 사전 desire를 유지한다
    driver_wait_blocked = driver_wait_mode and side is not None and \
                          (v_ego >= ATC_TURN_MAX_SPEED or side.lane_change_available_geom)
    # 우측 진출: 옆도 앞도 방어벽/갓길로 막혀 있는 동안은 사전 desire로 벽 쪽에 붙지 않게 한다
    exit_wall = (atc_lane_change_only and self.atc_type == "fork right" and side is not None and
                 max(side.dist_to_edge, side.dist_to_edge_far) < EXIT_MIN_SPACE)
    self.atc_pre_desire_blocked = atc_fork_waiting or merge_waiting or driver_wait_blocked or exit_wall or (
      atc_lane_change_manual_only and (atc_not_outermost or atc_turn_high_speed)
    )
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    if desire_enabled and side is not None and not trailer_maneuver_blocked:
      # carrot_lane_change_count>0이면 강제 허용
      if self.carrot_lane_change_count > 0:
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected
        # 우측 진출은 들어갈 폭이 실제로 열려야 하고, 새 차선이 이미 열려 이어지면 벌어지는 신호가 없어도 시작한다
        if self.atc_type == "fork right":
          side_opened = side.exit_lane_open or (side.exit_space_ready and side.exit_trigger_frames > 0)
        else:
          side_opened = side.lane_available_trigger or side.lane_appeared
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          (side.edge_available or side.edge_seen_in_window) and
          side_opened and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      self.desireLog = (
        f"{side.name}:ALC={self.auto_lane_change_enable}, "
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # 인게이지 이후에 새로 시작된 핸들 입력만 토크로 인정한다 (인게이지 전부터 잡고 있던 핸들은 제외)
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # ───────────────────────── FSM ─────────────────────────
    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or trailer_maneuver_blocked:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
        )
      else:
        new_type = "none"

      # Kans: 내비 회전 안내(turn left/right) 구간에서 운전자가 같은 방향 깜빡이를 켜면 운전자 확인으로 보고 곧바로 회전한다.
      # 자동으로는 옆 공간이 4 m 넘게 열릴 때까지 기다리거나(rlog77, 17 m 앞에서 시작) 직전 atc 차선변경이
      # 끝나기를 기다려(rlog76, 5 m 앞에서 시작) 회전이 늦어진다. 깜빡이를 미리 켜는 경우를 고려해 atc left/right 구간은 제외
      nav_turn_blinker = BLINKER_LEFT if self.atc_type == "turn left" else \
                         BLINKER_RIGHT if self.atc_type == "turn right" else BLINKER_NONE
      driver_turn_confirm = (driver_enabled and blinker_state == nav_turn_blinker and
                             v_ego < ATC_TURN_MAX_SPEED and not trailer_maneuver_blocked)
      # 이미 회전을 시작했으면 남은거리가 흔들리거나 회전 준비(atc left/right) 구간에 들어가도 차선변경으로 되돌리지 않는다
      turn_hold_type = "atc left" if blinker_state == BLINKER_LEFT else "atc right"
      turn_hold = (self.maneuver_type == "turn" and new_type == "lane_change" and
                   self.atc_type == turn_hold_type and v_ego < ATC_TURN_MAX_SPEED)
      # 지시가 없으면 모델이 앞쪽 적색 신호만 보고 교차로 안에서 멈추고, 10 km/h 아래에서는 조향도 꺼져 돌지 못한다
      right_turn_near = (new_type == "none" and self.atc_type == "turn right" and blinker_state == BLINKER_RIGHT and
                         carrotMan.xDistToTurn <= RIGHT_TURN_NEAR_DIST and v_ego < ATC_TURN_MAX_SPEED)
      if right_turn_near and self.maneuver_type != "turn":
        cloudlog.warning(f"[desire atc] right turn near, curb side closed: xDistToTurn={carrotMan.xDistToTurn} "
                         f"distToEdgeFar={side.dist_to_edge_far:.1f} vEgo={v_ego:.1f}")
      if driver_turn_confirm or turn_hold or right_turn_near:
        new_type = "turn"

      # 회전 지점이 아직 먼데 저속에서 깜빡이를 켜면 회전 desire가 나가, 모델이 약 5초 동안 중앙분리대 쪽으로 꺾으며 감속한다.
      # 안내된 회전이 앞에 남아 있으므로 여기서는 회전하지 않는다
      nav_turn_far = (self.atc_type == ("turn left prepare" if blinker_state == BLINKER_LEFT else "turn right prepare") and
                      carrotMan.xDistToTurn > NAV_TURN_FAR_DIST)
      if nav_turn_far and new_type == "turn" and self.maneuver_type != "turn":
        new_type = "lane_change"

      if trailer_maneuver_blocked and new_type in ("lane_change", "turn"):
        new_type = "none"

      # switching rules
      if driver_turn_confirm and self.maneuver_type != "turn":
        cloudlog.warning(f"[desire atc] driver blinker confirmed nav turn: atcType={self.atc_type} "
                         f"xDistToTurn={carrotMan.xDistToTurn} laneChangeState={self.lane_change_state} vEgo={v_ego:.1f}")
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        # 모델은 회전 지시를 받으면 약 5초 동안 기억한다. 저속에서 꺼진 조향이 회전 막바지에 다시 켜질 때 지시를 또 주면
        # 회전을 마친 직선에서 한 번 더 돌려고 하다가 멈춘다. 이번 회전이 끝날 때까지 지시하지 않는다
        if blinker_state == BLINKER_LEFT:
          turn_desire, turn_angle, late_angle = log.Desire.turnLeft, carstate.steeringAngleDeg, TURN_LATE_ANGLE
        else:
          turn_desire, turn_angle, late_angle = log.Desire.turnRight, -carstate.steeringAngleDeg, RIGHT_TURN_LATE_ANGLE
        if self.desire != turn_desire and turn_angle >= late_angle and not self.turn_late:
          self.turn_late = True
          cloudlog.warning(f"[desire atc] turn desire skipped, already turning: angle={turn_angle:.0f} atcType={self.atc_type} "
                           f"xDistToTurn={carrotMan.xDistToTurn} vEgo={v_ego:.1f}")
        if self.turn_disable_count > 0 or self.turn_late:
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction

      # ─ Lane change FSM ─
      else:
        self.turn_late = False
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off:
          # Kans: ATC 분기/진출로는 진입 자체가 감속(15km/h 등)을 동반하므로, 30km/h
          # 최저속도(driver blinker 오작동 방지용)를 그대로 적용하면 항상 취소된다.
          # 본선 합류 요청은 30 km/h 아래에서 미리 켠 깜빡이도 속도가 오르면 이어서 받는다
          if desire_enabled and (not self.prev_desire_enabled or merge_waiting) and (not below_lane_change_speed or atc_lane_change_only) and side is not None:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            self.lane_change_delay = self.laneChangeDelay

            # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
            # (원본 유지: 차선 존재하거나 geom 가능하면 auto off, 아니면 on)
            self.auto_lane_change_enable = self._was_last_lane(side) or (self.atc_type == "fork right" and side.exit_lane_open)
            self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          elif self.next_lane_change and atc_lane_change_only and self._is_last_lane(side):
            # 운전자 깜빡이로 변경을 마친 뒤 깜빡이를 끄면 ATC 단독 대기로 남는 경우
            self._finish_atc_lane_change()
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = self.steering_pressed and torque_cond
            # 토크필요(1)로 설정하면 대기시간이 지난 뒤에도 핸들을 그쪽으로 밀어야 시작한다
            torque_confirmed = self.laneChangeNeedTorque <= 0 or torque_applied

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            # Kans: 순수 ATC(운전자 확인 없이)의 release 조건도 edge_seen_in_window에
            # 기대도 된다 - auto_lane_change_trigger 쪽의 edge 조건 참고.
            side_clear_without_line = (side.lane_available or side.edge_available or
                                       (atc_lane_change_only and side.edge_seen_in_window)) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger
            atc_line_release = (atc_driver_confirm or atc_geometry_release) and side_clear_without_line

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            # 새 진출로는 바깥 차선선까지 함께 나타나므로 맨 끝 차선이 아닌 것으로 보인다. 새로 열린 차선이면 인정한다
            if atc_lane_change_only and (self._was_last_lane(side) or (self.atc_type == "fork right" and side.exit_lane_open)):
              self.auto_lane_change_enable = True

            if not desire_enabled or (below_lane_change_speed and not atc_lane_change_only):
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            elif merge_waiting:
              # 본선 합류: 뒤쪽 확인이 끝나고 왼쪽 옆/앞이 비어야만 시작 (토크로 건너뛰지 않음)
              if self.merge_rear_clear and side.lane_change_available and not self.merge_front_blocked and torque_confirmed:
                self.lane_change_state = LaneChangeState.laneChangeStarting
            elif driver_wait_mode and not self.next_lane_change:
              # 주행 중 깜빡이 차선변경: 옆/뒤 확인이 끝나야 시작 (토크로 건너뛰지 않음)
              if self.driver_rear_clear and (side.lane_change_available or atc_line_release) and torque_confirmed:
                self.lane_change_state = LaneChangeState.laneChangeStarting
                self.driver_change_guard = True
                self.merge_line_crossed = False
                self.merge_line_near_frames = 0
                cloudlog.warning(f"[desire] lane change started: side={side.name} vEgo={v_ego:.1f} "
                                 f"clearSec={self.driver_clear_sec:.1f}")
            else:
              # 차선변경 시작 조건:
              # - side.lane_change_available는 BSD+object 포함(요구사항)
              # - 하지만 BSD 중에도 torque override 허용해야 하므로, BSD 분기를 별도로 둠(원본 동작 유지)
              # LaneLineCheck=2: 실선에서도 토크 override 허용
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # A BSD/radar release must not start pure ATC unless ATC was armed at a last lane.
              # Driver blinkers retain the existing retry behavior.
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              start_gate = (side.lane_change_available_geom and self.lane_change_delay == 0) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or atc_line_release
              if start_gate:
                if solid_line_blocked:
                  if atc_line_release or (torque_applied and not (bsd_active and block_lanechange_bsd)):
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif bsd_active:
                  if torque_applied and (not block_lanechange_bsd):
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif self.laneChangeNeedTorque > 0 or self.next_lane_change:
                  if torque_applied:
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  if side.lane_change_available or atc_line_release:
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                else:
                  if torque_applied or ((not atc_lane_change_manual_only) and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto
                  )):
                    # 여기서는 시작 직전 안전성 체크
                    if side.lane_change_available or atc_line_release:
                      self.lane_change_state = LaneChangeState.laneChangeStarting

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            self.lane_change_direction = LaneChangeDirection.none
            if desire_enabled and atc_lane_change_only and self._is_last_lane(side):
              self._finish_atc_lane_change()
            elif desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              self.next_lane_change = True
            else:
              self.lane_change_state = LaneChangeState.off

    # 본선 합류는 깜빡이 한 번에 한 번만: 차선변경이 끝나거나 취소되면 요청을 지운다
    if merge_waiting and self.lane_change_state == LaneChangeState.laneChangeStarting:
      self.merge_started = True
      self.merge_line_crossed = False
      self.merge_line_near_frames = 0
      cloudlog.warning(f"[desire atc] merge left started: vEgo={v_ego:.1f} distToEdge={self.left.dist_to_edge:.1f} "
                       f"laneExistCount={self.left.lane_exist_count.counter} bsdHold={self.left.bsd_hold_counter} "
                       f"rampFrames={self.merge_ramp_frames} clearSec={self.merge_clear_sec:.1f} clearDist={self.merge_clear_dist:.1f}")
    elif self.merge_started and self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.merge_started = False
      self.merge_request = False
    # BSM으로 취소하면 다시 기다릴 수 있도록, 차선변경이 끝까지 진행된 경우에만 사용한 것으로 표시한다
    if self.lane_change_state == LaneChangeState.laneChangeFinishing and self.lane_change_direction == LaneChangeDirection.left:
      self.merge_blinker_used = True

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled

    if self.atc_type != "none" and self.frame % 2 == 0:
      cloudlog.warning(
        f"[desire atc] atcType={self.atc_type} side={side.name if side else None} "
        f"laneChangeState={self.lane_change_state} desireEnabled={desire_enabled} "
        f"atcOnly={atc_lane_change_only} atcManualOnly={atc_lane_change_manual_only} "
        f"autoLCEnable={self.auto_lane_change_enable} autoLCTrigger={auto_lane_change_trigger} "
        f"edgeAvail={side.edge_available if side else None} "
        f"laneAvailTrigger={side.lane_available_trigger if side else None} "
        f"laneAppeared={side.lane_appeared if side else None} "
        f"laneExistCount={side.lane_exist_count.counter if side else None} "
        f"lastLaneHold={side.last_lane_hold_frames if side else None} "
        f"sideObjDetected={side.side_object_detected if side else None} "
        f"bsdHold={side.bsd_hold_counter if side else None} "
        f"laneChangeAvail={side.lane_change_available if side else None} "
        f"laneChangeAvailGeom={side.lane_change_available_geom if side else None} "
        f"maneuverType={self.maneuver_type} turnDirection={self.turn_direction} "
        f"turnDisableCount={self.turn_disable_count} turnDesireState={self.turn_desire_state} "
        f"distToEdgeFar={side.dist_to_edge_far if side else None} "
        f"distToEdge={side.dist_to_edge if side else None} "
        f"edgeBeyondAdjacent={side.edge_beyond_adjacent if side else None} "
        f"adjacentOutermost={side.adjacent_outermost if side else None} "
        f"preDesireBlocked={self.atc_pre_desire_blocked} "
        f"xDistToTurn={carrotMan.xDistToTurn} "
        f"steeringPressed={carstate.steeringPressed} steeringTorque={carstate.steeringTorque:.1f} "
        f"laneLineInfoMod={side.lane_line_info_mod if side else None} "
        f"laneLineInfoEdgeDetect={side.lane_line_info_edge_detect if side else None} "
        f"laneChangeAvailReleased={side.lane_change_available_released if side else None} "
        f"vEgo={v_ego:.1f} belowLCSpeed={below_lane_change_speed}"
      )

    # 반대 방향 토크로 cancel (기존 유지)
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and blinker_state == BLINKER_LEFT) or
      (carstate.steeringTorque > 0 and blinker_state == BLINKER_RIGHT)
    )
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True
      if self.merge_request:
        self.merge_request = False
        self.merge_started = False
        self.merge_blinker_used = True
        cloudlog.warning("[desire atc] merge left canceled by driver torque")

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    return self.desire
