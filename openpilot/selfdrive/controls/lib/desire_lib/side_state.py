from dataclasses import dataclass, field
from collections import deque

import numpy as np
from openpilot.common.realtime import DT_MDL

from .lane_math import calculate_lane_width
from .hysteresis import ExistCounter
from .constants import (
  EDGE_AVAILABLE_MEMORY_DIST, LANE_WIDTH_KR, OUTERMOST_LANE_SUSTAIN_SEC,
  EXIT_MIN_SPACE, EXIT_MIN_SPACE_FAR, EXIT_SPACE_CONFIRM_SEC, EXIT_TRIGGER_HOLD_SEC,
  EXIT_LANE_CONFIRM_SEC, EXIT_LANE_MEMORY_SEC, EXIT_LANE_EDGE_MAX, EXIT_LANE_EDGE_SUSTAIN_SEC,
)


SIDE_LEAD_CLOSE_DREL = 5.0
SIDE_LEAD_MIN_GAP_BASE = 6.0
SIDE_LEAD_MIN_GAP_TIME = 0.30
SIDE_LEAD_MIN_GAP_MAX = 12.0
SIDE_LEAD_PROJECT_SEC = 1.5
SIDE_LEAD_TTC_MIN_CLOSING = 0.5
SIDE_LEAD_TTC_NEAR_MARGIN = 6.0

# A vehicle that just left the blind spot can release the conservative BSD hold
# only when the same close side-radar track is consistently pulling away.
SIDE_BSD_RECEDING_MIN_VREL = 3.0
SIDE_BSD_RECEDING_START_MAX_DREL = 6.0
SIDE_BSD_RECEDING_CLEAR_MIN_DREL = 5.0
SIDE_BSD_RECEDING_MIN_DREL_GAIN = 1.0
SIDE_BSD_RECEDING_CONFIRM_SEC = 0.25
SIDE_BSD_RECEDING_MAX_DREL_STEP_BACK = 0.25


@dataclass
class SideState:
  name: str  # "left" / "right"

  # lane/edge distances
  lane_width: float = 0.0
  lane_width_diff: float = 0.0
  dist_to_edge: float = 0.0
  dist_to_edge_far: float = 0.0

  # current lane prob (ego lane line prob on that side)
  cur_prob: float = 1.0
  current_lane_missing: bool = False

  # counters
  lane_exist_count: ExistCounter = field(default_factory=lambda: ExistCounter(0.2))
  lane_width_count: ExistCounter = field(default_factory=lambda: ExistCounter(0.2))
  edge_count: ExistCounter = field(default_factory=lambda: ExistCounter(0.2))

  # availability
  lane_available: bool = False
  edge_available: bool = False
  edge_seen_in_window: bool = False

  # Kans: 옆 차선이 맨 끝 차선인지 (옆 차선 바깥으로 도로 끝까지 한 차선폭 미만)
  edge_beyond_adjacent: float = 0.0
  adjacent_outermost_frames: int = 0
  adjacent_outermost: bool = False
  # Kans: 마지막으로 맨 끝 차선이었던 뒤 남은 유지 프레임
  last_lane_hold_frames: int = 0

  # Kans: 진출로 판단 - 들어갈 폭이 열렸는지, 맨 끝 차선이던 내 차 옆에 새 차선이 열려 이어지는지
  exit_space_frames: int = 0
  exit_space_ready: bool = False
  exit_trigger_frames: int = 0
  exit_edge_near_frames: int = 0
  exit_memory_frames: int = 0
  exit_lane_frames: int = 0
  exit_lane_open: bool = False

  # smoothing
  lane_width_queue: deque = field(default_factory=lambda: deque(maxlen=int(1.0 / DT_MDL)))

  # lane line info
  lane_line_info_raw: int = 0
  lane_line_info_mod: int = 0
  last_lane_line_mod: int = 0
  lane_line_info_edge_detect: bool = False

  # transitions
  lane_available_last: bool = False
  edge_available_last: bool = False
  lane_available_trigger: bool = False
  lane_appeared: bool = False

  # obstacles
  object_detected_count: int = 0
  side_object_detected: bool = False

  # BSD hold (after detection)
  bsd_hold_counter: int = 0
  bsd_detected_now: bool = False
  bsd_receding_track_id: int = -1
  bsd_receding_frames: int = 0
  bsd_receding_start_d_rel: float = 0.0
  bsd_receding_last_d_rel: float = 0.0

  # computed lane change availability (includes BSD+object)
  lane_change_available_geom: bool = False
  lane_change_available: bool = False
  lane_change_available_last: bool = False
  lane_change_available_released: bool = False
  lane_width_sum: float = 0.0

  def update_lane_geometry(self,
                           lane_outer, lane_outer_prob,
                           lane_current,
                           road_edge,
                           cur_prob: float):
    lane_w, dist_edge, dist_edge_far, lane_valid = calculate_lane_width(
      lane_outer, lane_outer_prob, lane_current, road_edge
    )

    self.lane_exist_count.update(bool(lane_valid))

    # running mean (O(1))
    if len(self.lane_width_queue) == self.lane_width_queue.maxlen:
      self.lane_width_sum -= self.lane_width_queue.popleft()
    self.lane_width_queue.append(lane_w)
    self.lane_width_sum += lane_w
    self.lane_width = self.lane_width_sum / len(self.lane_width_queue)

    self.lane_width_diff = (self.lane_width_queue[-1] - self.lane_width_queue[0]) if len(self.lane_width_queue) >= 2 else 0.0

    self.dist_to_edge = float(dist_edge)
    self.dist_to_edge_far = float(dist_edge_far)

    min_lane_width = 2.5
    self.lane_width_count.update(self.lane_width > min_lane_width)
    self.edge_count.update(self.dist_to_edge > min_lane_width)

    available_count = int(0.2 / DT_MDL)
    self.lane_available = self.lane_width_count.counter > available_count
    self.edge_available = (self.edge_count.counter > available_count) and (self.dist_to_edge_far > min_lane_width)

    # Kans: 옆 차선 바깥선이 안 보이면 옆 차선 폭을 LANE_WIDTH_KR로 가정한다.
    # 바깥선 너머 도로 끝까지 한 차선폭 이상 남으면 차선이 더 있는 것이므로 맨 끝 차선이 아니다.
    adjacent_w = lane_w if lane_valid else LANE_WIDTH_KR
    self.edge_beyond_adjacent = float(dist_edge) - adjacent_w
    if self.edge_beyond_adjacent < LANE_WIDTH_KR:
      self.adjacent_outermost_frames += 1
    else:
      self.adjacent_outermost_frames = 0
    self.adjacent_outermost = self.adjacent_outermost_frames >= int(OUTERMOST_LANE_SUSTAIN_SEC / DT_MDL)

    self.cur_prob = float(cur_prob)
    self.current_lane_missing = self.cur_prob < 0.3

  def update_edge_memory(self, x_dist_to_turn):
    # Kans: 라이브 edge_available 값과 무관하게, 지금 xDistToTurn이
    # EDGE_AVAILABLE_MEMORY_DIST 이내면 "탈 곳이 있다"는 조건을 만족한 걸로
    # 본다. _is_last_lane 안전 게이트(auto_lane_change_enable 무장)는 전혀
    # 안 건드리고, 이미 무장된 뒤 auto_lane_change_trigger가 요구하는 별도의
    # edge_available 재확인만 완화한다 - 야간 비전 노이즈로 edge_available이
    # 흔들려도, 실제 실행은 여전히 그 프레임의 lane_available_trigger(옆차선이
    # 지금 실시간으로 벌어지고 있다는 신호)가 있어야만 일어난다. 매 프레임
    # xDistToTurn만으로 다시 계산되므로 별도의 리셋 로직이 필요 없다 - 다음
    # 이벤트로 넘어가면 그 프레임에 바로 False가 된다.
    self.edge_seen_in_window = x_dist_to_turn is not None and x_dist_to_turn <= EDGE_AVAILABLE_MEMORY_DIST

  def update_lane_line_info(self, lane_line_info_raw: int):
    self.lane_line_info_raw = int(lane_line_info_raw)
    mod = self.lane_line_info_raw % 10
    # edge_detect: true on the transition into an allowed 0/5 lane-line type.
    self.lane_line_info_edge_detect = (mod in (0, 5)) and (self.last_lane_line_mod not in (0, 5))
    self.last_lane_line_mod = mod
    self.lane_line_info_mod = mod

  def update_obstacles(self,
                       v_ego: float,
                       radar_obj,           # radarState.leadLeft / leadRight
                       blindspot: bool,      # carstate.leftBlindspot/rightBlindspot
                       ignore_bsd: bool,
                       bsd_hold_sec: float = 2.0,
                       radar_objects=()):
    # Kans: GM은 코너 레이더가 없어서 코너 오브젝트 폴백
    # (is_corner_track_id/is_stable_corner_track_id, 현대차 트랙ID 범위)을
    # 뺐다 - radar_objects는 API 호환성 때문에 받긴 하지만 여기서는 절대
    # 코너 레이더 오브젝트를 만들어내지 않는다(_is_corner_radar_object 참고).
    radar_objects = tuple(radar_objects)
    corner_objects = tuple(obj for obj in radar_objects if self._is_corner_radar_object(obj))
    primary_object_detected = self._side_lead_is_unsafe(v_ego, radar_obj)
    object_detected = primary_object_detected or any(
      self._side_lead_is_unsafe(v_ego, obj) for obj in corner_objects
    )
    if object_detected:
      self.object_detected_count = max(1, self.object_detected_count + 1)
    else:
      self.object_detected_count = min(-1, self.object_detected_count - 1)

    self.side_object_detected = self.object_detected_count > int(-0.3 / DT_MDL)

    # Hold BSD detection for a short period after it is observed.
    self.bsd_detected_now = bool(blindspot)
    if self.bsd_detected_now and not ignore_bsd:
      self.bsd_hold_counter = int(bsd_hold_sec / DT_MDL)
      self._reset_bsd_receding_track()
    elif not ignore_bsd:
      self.bsd_hold_counter = max(0, self.bsd_hold_counter - 1)
      if (
        self.bsd_hold_counter > 0
        and self._bsd_receding_release_ready(v_ego, corner_objects)
      ):
        self.bsd_hold_counter = 0
        # The receding-track confirmation is stronger than the ordinary
        # side-object decay. Allow the release immediately when the primary
        # object is also clear.
        if not primary_object_detected:
          self.object_detected_count = int(-0.3 / DT_MDL)
          self.side_object_detected = False
    else:
      self.bsd_hold_counter = 0
      self._reset_bsd_receding_track()

  def _reset_bsd_receding_track(self):
    self.bsd_receding_track_id = -1
    self.bsd_receding_frames = 0
    self.bsd_receding_start_d_rel = 0.0
    self.bsd_receding_last_d_rel = 0.0

  @classmethod
  def _is_corner_radar_object(cls, radar_obj) -> bool:
    # Kans: GM은 코너 레이더가 없다(현대차 전용 하드웨어) - 항상 비활성.
    return False

  def _bsd_receding_release_ready(self, v_ego: float, radar_objects) -> bool:
    candidates = []
    for radar_obj in radar_objects:
      if not bool(getattr(radar_obj, "present", False)):
        continue
      track_id = int(self._lead_float(radar_obj, "radarTrackId", -1.0))
      d_rel = self._lead_float(radar_obj, "dRel", 255.0)
      v_rel = self._lead_float(
        radar_obj,
        "vRel",
        self._lead_float(radar_obj, "vLead", v_ego) - v_ego,
      )
      continuing = track_id == self.bsd_receding_track_id
      if (
        track_id >= 0
        and v_rel >= SIDE_BSD_RECEDING_MIN_VREL
        and 0.1 < d_rel < 160.0
        and (continuing or d_rel <= SIDE_BSD_RECEDING_START_MAX_DREL)
      ):
        candidates.append((not continuing, d_rel, track_id, radar_obj))

    if not candidates:
      self._reset_bsd_receding_track()
      return False

    _, d_rel, track_id, selected = min(candidates, key=lambda candidate: candidate[:3])
    # Never use one receding vehicle to clear another unsafe side object.
    unsafe_other = any(
      int(self._lead_float(radar_obj, "radarTrackId", -1.0)) != track_id
      and self._side_lead_is_unsafe(v_ego, radar_obj)
      for radar_obj in radar_objects
    )
    distance_continuous = (
      track_id == self.bsd_receding_track_id
      and d_rel
      >= self.bsd_receding_last_d_rel
      - SIDE_BSD_RECEDING_MAX_DREL_STEP_BACK
    )
    if unsafe_other or not distance_continuous:
      self.bsd_receding_track_id = track_id
      self.bsd_receding_frames = 1
      self.bsd_receding_start_d_rel = d_rel
    else:
      self.bsd_receding_frames += 1
    self.bsd_receding_last_d_rel = d_rel

    required_frames = 1 + int(SIDE_BSD_RECEDING_CONFIRM_SEC / DT_MDL)
    return (
      not unsafe_other
      and not self._side_lead_is_unsafe(v_ego, selected)
      and self.bsd_receding_frames >= required_frames
      and d_rel >= SIDE_BSD_RECEDING_CLEAR_MIN_DREL
      and d_rel - self.bsd_receding_start_d_rel
      >= SIDE_BSD_RECEDING_MIN_DREL_GAIN
    )

  @staticmethod
  def _lead_float(radar_obj, name: str, default: float = 0.0) -> float:
    try:
      return float(getattr(radar_obj, name))
    except (AttributeError, TypeError, ValueError):
      return default

  def _side_lead_is_unsafe(self, v_ego: float, radar_obj) -> bool:
    if radar_obj is None or not radar_obj.present:
      return False

    d_rel = self._lead_float(radar_obj, "dRel", 255.0)
    if not 0.1 < d_rel < 160.0:
      return False

    v_lead = self._lead_float(radar_obj, "vLead", v_ego)
    v_rel = self._lead_float(radar_obj, "vRel", v_lead - v_ego)
    v_ego = max(0.0, float(v_ego))

    if d_rel <= SIDE_LEAD_CLOSE_DREL:
      return True

    min_gap = float(np.clip(v_ego * SIDE_LEAD_MIN_GAP_TIME,
                            SIDE_LEAD_MIN_GAP_BASE,
                            SIDE_LEAD_MIN_GAP_MAX))

    # Slower side-lane vehicles matter most when ego is closing on them.
    closing_speed = max(0.0, -v_rel)
    if closing_speed > SIDE_LEAD_TTC_MIN_CLOSING:
      ttc = d_rel / closing_speed
      ttc_limit = float(np.interp(v_ego, [0.0, 15.0, 30.0], [2.0, 3.0, 3.5]))
      near_enough = d_rel < max(min_gap + SIDE_LEAD_TTC_NEAR_MARGIN, v_ego * 1.2)
      if near_enough and ttc < ttc_limit:
        return True

      projected_gap = d_rel + v_rel * SIDE_LEAD_PROJECT_SEC
      if projected_gap < min_gap:
        return True

    # Same-speed adjacent vehicles still need a basic speed-scaled gap.
    return d_rel < min_gap and v_rel < 1.0

  def compute_lane_change_available(self, lane_line_info_lt_20: bool, ignore_bsd: bool):
    # geometric availability
    self.lane_change_available_geom = (self.lane_available or self.edge_available) and lane_line_info_lt_20

    # Include BSD/object checks in final lane-change availability.
    bsd_active = (self.bsd_hold_counter > 0) and (not ignore_bsd)
    self.lane_change_available = self.lane_change_available_geom and (not self.side_object_detected) and (not bsd_active)
    self.lane_change_available_released = self.lane_change_available and not self.lane_change_available_last

  def update_triggers(self):
    # Preserve the existing lane_available_trigger behavior.
    self.lane_available_trigger = False
    if self.lane_width_diff > 0.6 and (self.lane_width < self.dist_to_edge):
      self.lane_available_trigger = True

    # Use >= so the appeared state is not missed after the threshold.
    # Limit distant edges so intersections do not over-trigger lane_appeared.
    appeared_now = self.lane_exist_count.counter >= int(0.2 / DT_MDL)
    self.lane_appeared = (self.lane_appeared or appeared_now) and (self.dist_to_edge < 4.0)

  def update_exit(self):
    space = self.dist_to_edge >= EXIT_MIN_SPACE and self.dist_to_edge_far >= EXIT_MIN_SPACE_FAR
    self.exit_space_frames = self.exit_space_frames + 1 if space else 0
    self.exit_space_ready = self.exit_space_frames >= int(EXIT_SPACE_CONFIRM_SEC / DT_MDL)

    if self.lane_available_trigger or self.lane_appeared:
      self.exit_trigger_frames = int(EXIT_TRIGGER_HOLD_SEC / DT_MDL)
    else:
      self.exit_trigger_frames = max(0, self.exit_trigger_frames - 1)

    # 옆 차선 없이 도로 끝이 가까운 상태가 이어졌으면 맨 끝 차선이었던 것으로 기억한다
    edge_near = self.lane_exist_count.counter <= 0 and self.dist_to_edge < EXIT_LANE_EDGE_MAX
    self.exit_edge_near_frames = self.exit_edge_near_frames + 1 if edge_near else 0
    if self.exit_edge_near_frames >= int(EXIT_LANE_EDGE_SUSTAIN_SEC / DT_MDL):
      self.exit_memory_frames = int(EXIT_LANE_MEMORY_SEC / DT_MDL)
    else:
      self.exit_memory_frames = max(0, self.exit_memory_frames - 1)

    opened = self.exit_memory_frames > 0 and min(self.dist_to_edge, self.dist_to_edge_far) >= LANE_WIDTH_KR
    self.exit_lane_frames = self.exit_lane_frames + 1 if opened else 0
    self.exit_lane_open = self.exit_lane_frames >= int(EXIT_LANE_CONFIRM_SEC / DT_MDL)

  def commit_last(self):
    self.lane_available_last = self.lane_available
    self.edge_available_last = self.edge_available
    self.lane_change_available_last = self.lane_change_available
