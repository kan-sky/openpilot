import fcntl
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
import numpy as np
from datetime import datetime

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.params import Params
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.common.hardware import PC
from openpilot.selfdrive.navd.helpers import Coordinate
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.common.gps import get_gps_location_service
from openpilot.selfdrive.carrot.carrot_navi_control import CarrotNaviControl, parse_carrot_navi_control

TURN_PASS_SPEED_DIST = 15.0  # 좌/우회전 통과속도 도달 지점 (교차로 중앙 기준, m)

# Kans: 로터리 속도
# 안내 지점 = 출구. 진입점 = 출구 - 가정반경 x 회전각 (6시 진입, 반시계 회전, 안내코드 131~142 = 1~12시 출구)
# 진입점까지 ROTARY_ENTRY_SPEED_KPH로 감속, 회전 중에는 실제 주행 곡률로 소형/대형을 나눠 속도 유지
ROTARY_ASSUMED_RADIUS = 10.0  # m, 진입 전에는 반경을 알 수 없어 소형 로터리로 가정
ROTARY_ENTRY_SPEED_KPH = 40.0
ROTARY_SMALL_SPEED_KPH = 25.0
ROTARY_LARGE_SPEED_KPH = 30.0
# 주행 경로 반경이 이 값 이하면 소형 로터리 (섬 반경 10m에 차로 중심까지 여유를 더한 값)
ROTARY_SMALL_PATH_RADIUS = 15.0  # m
# 안내 지점은 실제 출구를 지나 약 10m 뒤에서 풀린다
ROTARY_NAV_PAST_EXIT = 10.0  # m
# 출구 이 거리 전부터 로터리 저속을 풀어 설정속도로 가속 (출구 뒤 저속 주행은 후속차 방해)
ROTARY_RELEASE_BEFORE_EXIT = 3.0  # m
ROTARY_HOLD_START_DIST = 200.0  # m, 안내 지점(출구 뒤쪽)까지 이 거리 안에서만 시작
ROTARY_HOLD_CURVATURE = 0.020  # 1/m
ROTARY_HOLD_CLEAR_SEC = 0.5
ROTARY_HOLD_TIMEOUT_SEC = 25.0  # 22km/h로 시작거리 전체를 지나는 시간 이상
# Kans: 고속도로를 벗어난 뒤 이 거리 안의 우측 분기는 진출 램프 안의 연속 진출로 본다
HIGHWAY_CONTEXT_DIST = 1000.0  # m
# 앞 분기점과 다음 우측 분기점 사이가 이 거리 이상이면 110 m, 미만이면 80 m 앞에서 차선변경 시작
HIGHWAY_EXIT_FORK_GAP = 150.0  # m
# Kans: 일반도로(램프)를 이 거리 이상 달린 뒤 고속도로로 바뀌면 진입 램프 합류로 본다
MERGE_RAMP_MIN_DIST = 150.0  # m
# 고속도로로 바뀐 지점부터 이 거리 동안 "merge left"를 보낸다
MERGE_LEFT_WINDOW_DIST = 400.0  # m
# 이 거리 안에 내비 안내 지점이 있으면 합류하지 않는다 (곧 다시 진출하는 경우 등)
MERGE_NAV_CLEAR_DIST = 1000.0  # m
# Kans: 고속도로 위 우측 분기(JC)를 지나 램프로 들어가면 램프 제한속도도 고속도로라 일반도로->고속도로 경계가 없다.
# 분기 안내가 끝난 지점부터 이 거리 동안 "merge left"를 보낸다 (실제 합류 시점은 desire_helper가 램프 벽/좌측 공간으로 판단)
MERGE_FORK_WINDOW_DIST = 1500.0  # m
# Kans: 진출 램프로 빠지는 분기도 통과 직후 한두 프레임은 제한속도가 고속도로 값으로 남아 있다.
# 분기를 지난 뒤 이 거리 동안 계속 고속도로일 때만 합류 구간을 연다
MERGE_FORK_CONFIRM_DIST = 50.0  # m

nav_type_mapping = {
  12: ("turn", "left", 1),
  16: ("turn", "sharp left", 1),
  1000: ("turn", "slight left", 1),
  1001: ("turn", "slight right", 2),
  1002: ("fork", "slight left", 3),
  1003: ("fork", "slight right", 4),
  1006: ("off ramp", "left", 3),
  1007: ("off ramp", "right", 4),
  13: ("turn", "right", 2),
  19: ("turn", "sharp right", 2),
  102: ("off ramp", "slight left", 3),
  105: ("off ramp", "slight left", 3),
  112: ("off ramp", "slight left", 3),
  115: ("off ramp", "slight left", 3),
  101: ("off ramp", "slight right", 4),
  104: ("off ramp", "slight right", 4),
  111: ("off ramp", "slight right", 4),
  114: ("off ramp", "slight right", 4),
  7: ("fork", "left", 3),
  44: ("fork", "left", 3),
  17: ("fork", "left", 3),
  75: ("fork", "left", 3),
  76: ("fork", "left", 3),
  118: ("fork", "left", 3),
  6: ("fork", "right", 4),
  43: ("fork", "right", 4),
  73: ("fork", "right", 4),
  74: ("fork", "right", 4),
  123: ("fork", "right", 4),
  124: ("fork", "right", 4),
  117: ("fork", "right", 4),
  131: ("rotary", "slight right", 5),
  132: ("rotary", "slight right", 5),
  140: ("rotary", "slight left", 5),
  141: ("rotary", "slight left", 5),
  133: ("rotary", "right", 5),
  134: ("rotary", "sharp right", 5),
  135: ("rotary", "sharp right", 5),
  136: ("rotary", "sharp left", 5),
  137: ("rotary", "sharp left", 5),
  138: ("rotary", "sharp left", 5),
  139: ("rotary", "left", 5),
  142: ("rotary", "straight", 5),
  14: ("turn", "uturn", 5),
  201: ("arrive", "straight", 5),
  51: ("notification", "straight", None),
  52: ("notification", "straight", None),
  53: ("notification", "straight", None),
  54: ("notification", "straight", None),
  55: ("notification", "straight", None),
  153: ("", "", 6),  #TG
  154: ("", "", 6),  #TG
  249: ("", "", 6)   #TG
}

import collections

# Kans: 카운트다운 - 남은거리가 이 값(또는 2초 주행거리) 이상 늘면 새 대상으로 보고 다시 셈
COUNTDOWN_NEW_TARGET_MIN_JUMP_M = 20.0

class CarrotServ:
  def __init__(self):
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")

    self.nRoadLimitSpeed = 30
    self.nRoadLimitSpeed_last = 30
    self.nRoadLimitSpeed_counter = 0

    self.active_carrot = 0     ## 1: CarrotMan Active, 2: sdi active , 3: speed decel active, 4: section active, 5: bump active, 6: speed limit active
    self.active_count = 0
    self.active_sdi_count = 0
    self.active_sdi_count_max = 200 # 20 sec

    self.active_kisa_count = 0

    self.nSdiType = -1
    self.nSdiSpeedLimit = 0
    self.nSdiSection = 0
    self.nSdiDist = 0
    self.nSdiBlockType = -1
    self.nSdiBlockSpeed = 0
    self.nSdiBlockDist = 0

    self.nTBTDist = 0
    self.nTBTTurnType = -1
    self.szTBTMainText = ""
    self.szNearDirName = ""
    self.szFarDirName = ""
    self.nTBTNextRoadWidth = 0

    self.nTBTDistNext = 0
    self.nTBTTurnTypeNext = -1
    self.szTBTMainTextNext = ""

    self.nGoPosDist = 0
    self.nGoPosTime = 0
    self.szPosRoadName = ""
    self.nSdiPlusType = -1
    self.nSdiPlusSpeedLimit = 0
    self.nSdiPlusDist = 0
    self.nSdiPlusBlockType = -1
    self.nSdiPlusBlockSpeed = 0
    self.nSdiPlusBlockDist = 0

    self.goalPosX = 0.0
    self.goalPosY = 0.0
    self.szGoalName = ""
    self.vpPosPointLatNavi = 0.0
    self.vpPosPointLonNavi = 0.0
    self.vpPosPointLat = 0.0
    self.vpPosPointLon = 0.0
    self.roadcate = 8
    # Kans: 고속도로/고속화도로(내비 기준)를 벗어난 뒤 주행거리 - 진출 램프의 연속 분기 판정용
    self.dist_since_highway = 1e9
    self.highway_track_time = 0.0
    # Kans: 진입 램프 본선 합류 구간의 남은 거리, 고속도로가 아닌 길을 연속으로 달린 거리 (시동 직후는 0)
    self.merge_left_remain = 0.0
    self.non_highway_dist = 0.0
    self.atcType = "none"
    self.merge_fork_pending = 0.0

    self.nPosSpeed = 0.0
    self.nPosAngle = 0.0
    self.nPosAnglePhone = 0.0

    self.diff_angle_count = 0
    self.last_calculate_gps_time = 0
    self.last_update_gps_time = 0
    self.last_update_gps_time_phone = 0
    self.last_update_gps_time_navi = 0
    self.bearing_offset = 0.0
    self.bearing_measured = 0.0
    self.bearing = 0.0
    self.gps_valid = False

    self.phone_gps_accuracy = 0.0
    self.gps_accuracy_device = 0.0
    self.phone_latitude = 0.0
    self.phone_longitude = 0.0
    self.phone_gps_frame = 0

    self.totalDistance = 0
    self.xSpdLimit = 0
    self.xSpdDist = 0
    self.xSpdType = -1

    self.xTurnInfo = -1
    self.xDistToTurn = 0
    self.xTurnInfoNext = -1
    self.xDistToTurnNext = 0

    self.navType, self.navModifier = "invalid", ""
    self.navTypeNext, self.navModifierNext = "invalid", ""

    # Kans: atc-dist 진단용 - fork/차선변경 안내가 처음 나타나는 순간
    # roadcate/nRoadLimitSpeed/is_highway_like를 엣지 트리거로 로그에 남겨서,
    # 고속화도로를 roadcate 0/1(또는 제한속도 70 이상)로 태깅하지 않는 내비가
    # 110~150m 고속도로 분기 대신 짧은 거리의 "일반 분기" 쪽으로 조용히
    # 빠지고 있는 건 아닌지 확인하기 위함.
    self._prev_atc_lane_change_info = None

    self.carrotIndex = 0
    self.carrotCmdIndex = 0
    self.carrotCmd = ""
    self.carrotArg = ""
    self.carrotCmdIndex_last = 0

    self.traffic_light_q = collections.deque(maxlen=int(2.0/0.1))  # 2 secnods
    self.traffic_light_count = -1
    self.traffic_state = 0

    self.left_spd_sec = 100
    self.left_tbt_sec = 100
    self.speed_countdown_distance_last = 0.0
    self.turn_countdown_distance_last = 0.0
    self.speed_event_gas_pressed = False
    self.external_navigation_active = False
    self.rear_camera_events = []  # Kans: 후면단속 카메라 통과 후 유지 구간 [{target, speed}]
    self.left_sec = 100
    self.max_left_sec = 100
    self.carrot_left_sec = 100
    self.sdi_inform = False


    self.atc_paused = False
    self.atc_activate_count = 0
    self.rotary_curve_seen = False
    self.rotary_passed = False
    self.rotary_clear_time = 0.0
    self.rotary_dist_last = 0.0
    self.rotary_hold_active = False
    self.rotary_hold_done = False
    self.rotary_hold_curve_seen = False
    self.rotary_hold_start_time = 0.0
    self.rotary_hold_clear_time = 0.0
    self.rotary_hold_dist_last = 0.0
    self.rotary_entered = False
    self.rotary_exit_released = False
    self.rotary_max_left_curv = 0.0
    self.route_speed_kph = 300.0
    self.gas_override_speed = 0
    self.gas_pressed_state = False
    self.source_last = "none"

    self.carrot_navi_session_id = ""
    self.carrot_navi_speed_sequence = -1
    self.carrot_navi_current_sequence = -1
    self.carrot_navi_next_sequence = -1
    self.carrot_navi_vehicle_sequence = -1
    self.carrot_navi_route_sequence = -1
    self.carrot_navi_active = False
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_traffic_active = False
    self.carrot_navi_control = None

    self.debugText = ""
    self.atcDebugText = ""

    # 默认语言，稍后在 update_params 中从 Params 读取覆盖，
    # 规则：main_ko -> 韩语；main_zh-CHS -> 中文；其他 -> 英文
    self.lang = "en"

    self.update_params()

  def update_params(self):
    self.autoNaviSpeedBumpSpeed = float(self.params.get_int("AutoNaviSpeedBumpSpeed"))
    self.autoNaviSpeedBumpTime = float(self.params.get_int("AutoNaviSpeedBumpTime"))
    self.autoNaviSpeedCtrlEnd = float(self.params.get_int("AutoNaviSpeedCtrlEnd"))
    self.autoNaviSpeedCtrlMode = self.params.get_int("AutoNaviSpeedCtrlMode")
    self.autoNaviSpeedSafetyFactor = float(self.params.get_int("AutoNaviSpeedSafetyFactor")) * 0.01
    self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    self.autoNaviCountDownMode = self.params.get_int("AutoNaviCountDownMode")
    self.autoNaviSpeedBumpEndDistance = float(min(5000, max(0, self.params.get_int("AutoNaviSpeedBumpEndDistance")))) * 0.01
    self.autoNaviRearCameraHoldDistance = float(min(300, max(0, self.params.get_int("AutoNaviRearCameraHoldDistance"))))
    self.turnSpeedControlMode= self.params.get_int("TurnSpeedControlMode")
    self.mapTurnSpeedFactor= self.params.get_float("MapTurnSpeedFactor") * 0.01

    self.autoTurnControlSpeedTurn = self.params.get_int("AutoTurnControlSpeedTurn") * 0.01
    self.autoTurnMapChange = self.params.get_int("AutoTurnMapChange")
    self.autoTurnControl = self.params.get_int("AutoTurnControl")
    self.autoTurnControlTurnEnd = self.params.get_int("AutoTurnControlTurnEnd")
    self.autoTurnDistOffset = self.params.get_int("AutoTurnDistOffset")
    # Kans: ATC 회전 준비구간(m) - atc left/right 구간 길이, 좌/우회전 별도
    self.autoTurnAtcDistLeft = max(0, self.params.get_int("AutoTurnAtcDistLeft"))
    self.autoTurnAtcDistRight = max(0, self.params.get_int("AutoTurnAtcDistRight"))
    # Kans: ATC 좌/우회전 통과속도(km/h), 0 이하면 15
    # 우회전은 반경이 작아(약 12 m) 같은 속도에서 필요한 횡가속도가 커서 따로 둔다
    self.autoTurnPassSpeed = self.params.get_int("AutoTurnPassSpeed")
    if self.autoTurnPassSpeed <= 0:
      self.autoTurnPassSpeed = 15
    self.autoTurnPassSpeedRight = self.params.get_int("AutoTurnPassSpeedRight")
    if self.autoTurnPassSpeedRight <= 0:
      self.autoTurnPassSpeedRight = 15
    #self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    self.autoCurveSpeedLowerLimit = int(self.params.get("AutoCurveSpeedLowerLimit"))
    self.is_metric = self.params.get_bool("IsMetric")
    self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")

    # 读取语言设置：优先使用 LanguageSetting，与 UI 保持一致；回退读取可能存在的 "lang"
    try:
      lang_val = self.params.get('LanguageSetting') or self.params.get('lang')
    except Exception:
      lang_val = None
    if isinstance(lang_val, bytes):
      try:
        lang_val = lang_val
      except Exception:
        lang_val = None
    if lang_val == "main_ko":
      self.lang = "ko"
    elif lang_val == "main_zh-CHS":
      self.lang = "zh"
    else:
      self.lang = "en"


  def _update_cmd(self):
    if self.carrotCmdIndex != self.carrotCmdIndex_last:
      self.carrotCmdIndex_last = self.carrotCmdIndex
      command_handlers = {
        "DETECT": self._handle_detect_command,
      }

      handler = command_handlers.get(self.carrotCmd)
      if handler:
        handler(self.carrotArg)

    self.traffic_light_q.append((-1, -1, "none", 0.0))
    self.traffic_light_count -= 1
    if self.traffic_light_count < 0:
      self.traffic_light_count = -1
      self.traffic_state = 0

  def _handle_detect_command(self, xArg):
    elements = [e.strip() for e in xArg.split(',')]
    if len(elements) >= 4:
      try:
        state = elements[0]
        value1 = float(elements[1])
        value2 = float(elements[2])
        value3 = float(elements[3])
        self.traffic_light(value1, value2, state, value3)
        self.traffic_light_count = int(0.5 / 0.1)
      except ValueError:
        pass

  def traffic_light(self, x, y, color, cnf):
    traffic_red = 0
    traffic_green = 0
    traffic_left = 0
    traffic_red_trig = 0
    traffic_green_trig = 0
    traffic_left_trig = 0
    for pdata in self.traffic_light_q:
      px, py, pcolor,pcnf = pdata
      if abs(x - px) < 0.2 and abs(y - py) < 0.2:
        if pcolor in ["Green Light", "Left turn"]:
          if color in ["Red Light", "Yellow Light"]:
            traffic_red_trig += cnf
            traffic_red += cnf
          elif color in ["Green Light", "Left turn"]:
            traffic_green += cnf
        elif pcolor in ["Red Light", "Yellow Light"]:
          if color in ["Green Light"]: #, "Left turn"]:
            traffic_green_trig += cnf
            traffic_green += cnf
          elif color in ["Left turn"]:
            traffic_left_trig += cnf
            traffic_left += cnf
          elif color in ["Red Light", "Yellow Light"]:
            traffic_red += cnf

    #print(self.traffic_light_q)
    if traffic_red_trig > 0:
      self.traffic_state = 1
      #self._add_log("Red light triggered")
      #print("Red light triggered")
    elif traffic_green_trig > 0 and traffic_green > traffic_red:  #주변에 red light의 cnf보다 더 크면 출발... 감지오류로 출발하는경우가 생김.
      self.traffic_state = 2
      #self._add_log("Green light triggered")
      #print("Green light triggered")
    elif traffic_left_trig > 0:
      self.traffic_state = 3
    elif traffic_red > 0:
      self.traffic_state = 1
      #self._add_log("Red light continued")
      #print("Red light continued")
    elif traffic_green > 0:
      self.traffic_state = 2
      #self._add_log("Green light continued")
      #print("Green light continued")
    else:
      self.traffic_state = 0
      #print("TrafficLight none")

    self.traffic_light_q.append((x,y,color,cnf))


  def calculate_current_speed(self, left_dist, safe_speed_kph, safe_time, safe_decel_rate):
    safe_speed = safe_speed_kph / 3.6
    safe_dist = safe_speed * safe_time
    decel_dist = left_dist - safe_dist

    if decel_dist <= 0:
      return safe_speed_kph

    # v_i^2 = v_f^2 + 2ad
    temp = safe_speed**2 + 2 * safe_decel_rate * decel_dist  # 공식에서 감속 적용

    if temp < 0:
      speed_mps = safe_speed
    else:
      speed_mps = math.sqrt(temp)
    return max(safe_speed_kph, min(250, speed_mps * 3.6))

  def _update_tbt(self):
    #xTurnInfo : 1: left turn, 2: right turn, 3: left lane change, 4: right lane change, 5: rotary, 6: tg, 7: arrive or uturn
    turn_type_mapping = {
      12: ("turn", "left", 1),
      16: ("turn", "sharp left", 1),
      13: ("turn", "right", 2),
      19: ("turn", "sharp right", 2),
      102: ("off ramp", "slight left", 3),
      105: ("off ramp", "slight left", 3),
      112: ("off ramp", "slight left", 3),
      115: ("off ramp", "slight left", 3),
      101: ("off ramp", "slight right", 4),
      104: ("off ramp", "slight right", 4),
      111: ("off ramp", "slight right", 4),
      114: ("off ramp", "slight right", 4),
      7: ("fork", "left", 3),
      44: ("fork", "left", 3),
      17: ("fork", "left", 3),
      75: ("fork", "left", 3),
      76: ("fork", "left", 3),
      118: ("fork", "left", 3),
      6: ("fork", "right", 4),
      43: ("fork", "right", 4),
      73: ("fork", "right", 4),
      74: ("fork", "right", 4),
      123: ("fork", "right", 4),
      124: ("fork", "right", 4),
      117: ("fork", "right", 4),
      131: ("rotary", "slight right", 5),
      132: ("rotary", "slight right", 5),
      140: ("rotary", "slight left", 5),
      141: ("rotary", "slight left", 5),
      133: ("rotary", "right", 5),
      134: ("rotary", "sharp right", 5),
      135: ("rotary", "sharp right", 5),
      136: ("rotary", "sharp left", 5),
      137: ("rotary", "sharp left", 5),
      138: ("rotary", "sharp left", 5),
      139: ("rotary", "left", 5),
      142: ("rotary", "straight", 5),
      14: ("turn", "uturn", 7),
      201: ("arrive", "straight", 8),
      51: ("notification", "straight", 0),
      52: ("notification", "straight", 0),
      53: ("notification", "straight", 0),
      54: ("notification", "straight", 0),
      55: ("notification", "straight", 0),
      153: ("", "", 6),  #TG
      154: ("", "", 6),  #TG
      249: ("", "", 6)   #TG
    }

    if self.nTBTTurnType in turn_type_mapping:
      self.navType, self.navModifier, self.xTurnInfo = turn_type_mapping[self.nTBTTurnType]
    else:
      self.navType, self.navModifier, self.xTurnInfo = "invalid", "", -1

    if self.nTBTTurnTypeNext in turn_type_mapping:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = turn_type_mapping[self.nTBTTurnTypeNext]
    else:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = "invalid", "", -1

    if self.nTBTDist > 0 and self.xTurnInfo > 0:
      self.xDistToTurn = self.nTBTDist
    if self.nTBTDistNext > 0 and self.xTurnInfoNext > 0:
      self.xDistToTurnNext = self.nTBTDistNext + self.nTBTDist

  def _get_sdi_descr(self, nSdiType):
    # 多语言映射：ko（韩语，原始），zh（简体中文），en（英文）。
    sdi_ko = {
        0: "신호과속",
        1: "과속 (고정식)",
        2: "구간단속 시작",
        3: "구간단속 끝",
        4: "구간단속중",
        5: "꼬리물기단속카메라",
        6: "신호 단속",
        7: "과속 (이동식)",
        8: "고정식 과속위험 구간(박스형)",
        9: "버스전용차로구간",
        10: "가변 차로 단속",
        11: "갓길 감시 지점",
        12: "끼어들기 금지",
        13: "교통정보 수집지점",
        14: "방범용cctv",
        15: "과적차량 위험구간",
        16: "적재 불량 단속",
        17: "주차단속 지점",
        18: "일방통행도로",
        19: "철길 건널목",
        20: "어린이 보호구역(스쿨존 시작 구간)",
        21: "어린이 보호구역(스쿨존 끝 구간)",
        22: "과속방지턱",
        23: "lpg충전소",
        24: "터널 구간",
        25: "휴게소",
        26: "톨게이트",
        27: "안개주의 지역",
        28: "유해물질 지역",
        29: "사고다발",
        30: "급커브지역",
        31: "급커브구간1",
        32: "급경사구간",
        33: "야생동물 교통사고 잦은 구간",
        34: "우측시야불량지점",
        35: "시야불량지점",
        36: "좌측시야불량지점",
        37: "신호위반다발구간",
        38: "과속운행다발구간",
        39: "교통혼잡지역",
        40: "방향별차로선택지점",
        41: "무단횡단사고다발지점",
        42: "갓길 사고 다발 지점",
        43: "과속 사발 다발 지점",
        44: "졸음 사고 다발 지점",
        45: "사고다발지점",
        46: "보행자 사고다발지점",
        47: "차량도난사고 상습발생지점",
        48: "낙석주의지역",
        49: "결빙주의지역",
        50: "병목지점",
        51: "합류 도로",
        52: "추락주의지역",
        53: "지하차도 구간",
        54: "주택밀집지역(교통진정지역)",
        55: "인터체인지",
        56: "분기점",
        57: "휴게소(lpg충전가능)",
        58: "교량",
        59: "제동장치사고다발지점",
        60: "중앙선침범사고다발지점",
        61: "통행위반사고다발지점",
        62: "목적지 건너편 안내",
        63: "졸음 쉼터 안내",
        64: "노후경유차단속",
        65: "터널내 차로변경단속",
        66: "",
    }

    sdi_en = {
        0: "Signal speed enforcement",
        1: "Speed camera (fixed)",
        2: "Section control start",
        3: "Section control end",
        4: "Under section control",
        5: "Block-the-box camera",
        6: "Signal violation enforcement",
        7: "Speed camera (mobile)",
        8: "Fixed speed camera zone (box)",
        9: "Bus-only lane zone",
        10: "Reversible/variable lane enforcement",
        11: "Shoulder surveillance point",
        12: "No cut-in",
        13: "Traffic data collection point",
        14: "Security CCTV",
        15: "Overloaded vehicle risk zone",
        16: "Improper loading enforcement",
        17: "Parking enforcement point",
        18: "One-way road",
        19: "Railroad crossing",
        20: "School zone start",
        21: "School zone end",
        22: "Speed bump",
        23: "LPG station",
        24: "Tunnel section",
        25: "Rest area",
        26: "Toll gate",
        27: "Fog caution area",
        28: "Hazardous materials area",
        29: "Accident-prone section",
        30: "Sharp curve area",
        31: "Sharp curve section 1",
        32: "Steep slope section",
        33: "Wild animal crossing area",
        34: "Poor visibility (right)",
        35: "Poor visibility",
        36: "Poor visibility (left)",
        37: "Frequent signal violations",
        38: "Frequent speeding",
        39: "Traffic congestion area",
        40: "Lane selection by direction",
        41: "Frequent jaywalking accidents",
        42: "Frequent shoulder accidents",
        43: "Frequent speeding accidents",
        44: "Frequent drowsy driving accidents",
        45: "Accident-prone spot",
        46: "Frequent pedestrian accidents",
        47: "Frequent vehicle theft",
        48: "Falling rock caution area",
        49: "Icy road caution area",
        50: "Bottleneck point",
        51: "Merging road",
        52: "Cliff/Drop caution area",
        53: "Underpass section",
        54: "Residential area (traffic calming)",
        55: "Interchange",
        56: "Junction",
        57: "Rest area (LPG available)",
        58: "Bridge",
        59: "Frequent brake failure accidents",
        60: "Center line invasion accidents",
        61: "Violation-of-passage accidents",
        62: "Destination on opposite side",
        63: "Drowsy rest area",
        64: "Old diesel control",
        65: "Lane change enforcement in tunnel",
        66: "",
    }

    sdi_zh = {
        0: "信号测速/闯灯拍照",
        1: "固定测速摄像头",
        2: "区间测速开始",
        3: "区间测速结束",
        4: "区间测速中",
        5: "路口压线摄像头",
        6: "闯红灯拍照",
        7: "流动测速摄像头",
        8: "测速拍照",
        9: "公交专用车道区间",
        10: "可变/潮汐车道拍照",
        11: "应急车道拍照",
        12: "禁止加塞",
        13: "交通信息采集点",
        14: "治安监控",
        15: "超载车辆风险区",
        16: "装载不当拍照",
        17: "违停拍照点",
        18: "单行道",
        19: "铁路道口",
        20: "学校区域开始",
        21: "学校区域结束",
        22: "减速带",
        23: "LPG加气站",
        24: "隧道区间",
        25: "服务区",
        26: "ETC计费拍照",
        27: "多雾路段",
        28: "危险品区域",
        29: "事故多发路段",
        30: "急弯路段",
        31: "急弯区段1",
        32: "陡坡路段",
        33: "野生动物出没路段",
        34: "右侧视野不良点",
        35: "视野不良点",
        36: "左侧视野不良点",
        37: "闯红灯多发",
        38: "超速多发",
        39: "交通拥堵区域",
        40: "按方向选择车道点",
        41: "行人乱穿马路多发处",
        42: "应急车道事故多发",
        43: "超速事故多发",
        44: "疲劳驾驶事故多发",
        45: "事故多发点",
        46: "行人事故多发点",
        47: "车辆盗窃多发点",
        48: "落石危险路段",
        49: "路面结冰危险",
        50: "瓶颈路段",
        51: "汇入道路",
        52: "坠落危险路段",
        53: "地下车道区间",
        54: "居民区（交通缓和）",
        55: "立交",
        56: "分岔点",
        57: "服务区（可加气）",
        58: "桥梁",
        59: "制动故障事故多发点",
        60: "越线事故多发点",
        61: "违法通行事故多发点",
        62: "目的地在对面",
        63: "瞌睡停车区",
        64: "老旧柴油车管制",
        65: "隧道内变道拍照",
        66: "",
    }

    sdi_map = sdi_en
    if self.lang == "ko":
      sdi_map = sdi_ko
    elif self.lang == "zh":
      sdi_map = sdi_zh

    return sdi_map.get(nSdiType, "")

  # Kans: 내비(Carrot Navi/앱) 연결 상태 - 연결/해제 시 후면단속·카운트다운 상태 초기화
  def _external_navigation_connected(self):
    return self.carrot_navi_active or self.active_count > 0 or self.active_kisa_count > 0

  def _update_navigation_source(self):
    external_active = self._external_navigation_connected()
    changed = external_active != self.external_navigation_active
    self.external_navigation_active = external_active
    if changed:
      self.rear_camera_events = []
      self.speed_countdown_distance_last = self.turn_countdown_distance_last = 0.0
      self.left_spd_sec = self.left_tbt_sec = 100
      self.gas_override_speed = 0
    return changed

  # Kans: 티맵 SDI 75/76(후면 과속 / 후면 신호·과속 카메라)은 카메라를 지난 뒤에도
  # AutoNaviRearCameraHoldDistance(m) 동안 제한속도 유지. 마지막 50m 접근에서 위치를 기억하고
  # 안내가 사라지거나 다음 항목으로 바뀌어도 주행거리로 추적한다.
  def _rear_camera_speed(self, CS, delta_dist):
    hold_distance = self.autoNaviRearCameraHoldDistance
    if (CS is None or delta_dist < 0 or not self.external_navigation_active or
        self.autoNaviSpeedCtrlMode <= 0 or hold_distance <= 0 or self.carrot_navi_off_route):
      self.rear_camera_events = []
      return 250.0, 0.0

    self.rear_camera_events = [event for event in self.rear_camera_events
                               if event["target"] + hold_distance > self.totalDistance]
    if (self.active_carrot > 1 and self.xSpdType in (75, 76) and
        0 < self.xSpdDist <= 50 and self.xSpdLimit > 0):
      target = self.totalDistance + self.xSpdDist
      matching = next((event for event in self.rear_camera_events if abs(event["target"] - target) <= 40), None)
      if matching is None:
        self.rear_camera_events.append({"target": target, "speed": self.xSpdLimit})
      else:
        # 같은 카메라의 반복 안내로 유지 종료 지점이 밀리지 않게 한다
        matching["speed"] = min(matching["speed"], self.xSpdLimit)

    if not self.rear_camera_events:
      return 250.0, 0.0
    event = min(self.rear_camera_events, key=lambda event: event["speed"])
    return event["speed"], max(0.0, event["target"] + hold_distance - self.totalDistance)

  # Kans: 방지턱 남은거리가 AutoNaviSpeedBumpEndDistance 이하가 되면 감속을 먼저 해제
  # (지도상 방지턱 위치가 실제보다 뒤에 있어 통과 후 속도 복원이 늦는 것 보정)
  def _speed_bump_control_active(self, distance):
    return distance > self.autoNaviSpeedBumpEndDistance

  def _speed_countdown_distance(self):
    bump_suppressed = self.xSpdType == 22 and self.autoNaviCountDownMode == 1
    if self.external_navigation_active and self.xSpdDist > 0 and not bump_suppressed:
      return self.xSpdDist
    return 0

  # Kans: 카운트다운 - 남은거리가 크게 늘면(새 카메라/새 회전) 새 대상으로 다시 센다
  @staticmethod
  def _countdown_channel(distance, previous_distance, previous_left_sec, v_ego):
    if distance <= 0:
      return 100, 0.0, False

    calculated = int(max(distance - v_ego, 1) / max(1, v_ego) + 0.5)
    new_target = (previous_distance > 0 and
                  distance - previous_distance > max(COUNTDOWN_NEW_TARGET_MIN_JUMP_M, v_ego * 2.0))
    rearmed = new_target and previous_left_sec <= 11
    left_sec = calculated if new_target else min(previous_left_sec, calculated)
    return (100 if rearmed else left_sec), float(distance), rearmed

  def _update_countdown_alert(self, left_sec, source, v_ego_kph):
    if left_sec > 11:
      self.left_sec = 100
      self.max_left_sec = 100
      self.carrot_left_sec = 100
      self.sdi_inform = False
      return

    self.sdi_inform = source in ("cam", "hda")
    self.max_left_sec = min(11, max(6, int(v_ego_kph / 10) + 1))
    if left_sec != self.left_sec:
      if left_sec == self.max_left_sec and self.sdi_inform:
        self.carrot_left_sec = 11
      elif 1 <= left_sec < self.max_left_sec:
        self.carrot_left_sec = left_sec
      elif left_sec == 0 and self.left_sec == 1:
        self.carrot_left_sec = left_sec

      self.left_sec = left_sec

  def _update_sdi(self):
    #sdiBlockType
    # 1: startOSEPS: 구간단속시작
    # 2: inOSEPS: 구간단속중
    # 3: endOSEPS: 구간단속종료
    # 0:감속안함,1:과속카메라,2:+사고방지턱,3:+이동식카메라
    if self.nSdiType in [0,1,2,3,4,7,8, 75, 76] and self.nSdiSpeedLimit > 0 and self.autoNaviSpeedCtrlMode > 0:
      self.xSpdLimit = self.nSdiSpeedLimit * self.autoNaviSpeedSafetyFactor
      self.xSpdDist = self.nSdiDist
      self.xSpdType = self.nSdiType
      if self.nSdiBlockType in [2,3]:
        self.xSpdDist = self.nSdiBlockDist
        self.xSpdType = 4
      elif self.nSdiType == 7 and self.autoNaviSpeedCtrlMode < 3: #이동식카메라
        self.xSpdLimit = self.xSpdDist = 0
    elif (self.nSdiPlusType == 22 or self.nSdiType == 22) and self.roadcate > 1 and self.autoNaviSpeedCtrlMode >= 2: # speed bump, roadcate:0,1: highway
      self.xSpdLimit = self.autoNaviSpeedBumpSpeed
      self.xSpdDist = self.nSdiPlusDist if self.nSdiPlusType == 22 else self.nSdiDist
      self.xSpdType = 22
    else:
      self.xSpdLimit = 0
      self.xSpdType = -1
      self.xSpdDist = 0

  def _reset_carrot_navi_sequences(self, session_id):
    self.rear_camera_events = []
    self.carrot_navi_session_id = session_id
    self.carrot_navi_speed_sequence = -1
    self.carrot_navi_current_sequence = -1
    self.carrot_navi_next_sequence = -1
    self.carrot_navi_vehicle_sequence = -1
    self.carrot_navi_route_sequence = -1

  def _clear_carrot_navi_traffic(self):
    if not getattr(self, "carrot_navi_traffic_active", False):
      return
    params_memory = getattr(self, "params_memory", None)
    if params_memory is not None:
      try:
        params_memory.remove("TrafficLight")
      except Exception:
        pass
    self.carrot_navi_traffic_active = False

  def _clear_carrot_navi_control(self):
    self.rear_camera_events = []
    self.active_count = 0
    self.active_sdi_count = 0
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_control = None
    self._reset_carrot_navi_sequences("")

    self.nSdiType = self.nSdiBlockType = self.nSdiPlusType = self.nSdiPlusBlockType = -1
    self.nSdiSection = -1
    self.nSdiSpeedLimit = self.nSdiDist = 0
    self.nSdiBlockSpeed = self.nSdiBlockDist = 0
    self.nSdiPlusSpeedLimit = self.nSdiPlusDist = 0
    self.nSdiPlusBlockSpeed = self.nSdiPlusBlockDist = 0
    self.xSpdType = -1
    self.xSpdLimit = self.xSpdDist = 0

    self.nTBTTurnType = self.nTBTTurnTypeNext = -1
    self.nTBTDist = self.nTBTDistNext = 0
    self.xTurnInfo = self.xTurnInfoNext = -1
    self.xDistToTurn = self.xDistToTurnNext = 0
    self.navType = self.navTypeNext = "invalid"
    self.navModifier = self.navModifierNext = ""

    self.nGoPosDist = self.nGoPosTime = 0
    self.last_update_gps_time_navi = 0
    self.szPosRoadName = ""
    self._clear_carrot_navi_traffic()

  def _apply_carrot_navi_speed(self, navi: CarrotNaviControl):
    speed = navi.speed
    self.carrot_navi_road_limit_valid = speed.road_limit_kph is not None
    if speed.road_limit_kph is not None:
      self.nRoadLimitSpeed = speed.road_limit_kph

    if speed.section_active:
      self.nSdiType = 4
      self.nSdiSpeedLimit = speed.section_speed_limit_kph
      self.nSdiDist = speed.section_remaining_distance_m
      self.nSdiSection = 1
      self.nSdiBlockType = 2
      self.nSdiBlockSpeed = speed.section_speed_limit_kph
      self.nSdiBlockDist = speed.section_remaining_distance_m
    elif speed.sdi_present:
      self.nSdiType = speed.sdi_type
      self.nSdiSpeedLimit = speed.sdi_speed_limit_kph
      self.nSdiDist = speed.sdi_distance_m
      self.nSdiSection = speed.sdi_section_type
      self.nSdiBlockType = speed.sdi_block_type
      self.nSdiBlockSpeed = speed.sdi_block_speed_kph
      self.nSdiBlockDist = speed.sdi_block_distance_m
    else:
      self.nSdiType = -1
      self.nSdiSpeedLimit = 0
      self.nSdiDist = 0
      self.nSdiSection = -1
      self.nSdiBlockType = -1
      self.nSdiBlockSpeed = 0
      self.nSdiBlockDist = 0

    if speed.secondary_sdi_present:
      self.nSdiPlusType = speed.secondary_sdi_type
      self.nSdiPlusSpeedLimit = speed.secondary_sdi_speed_limit_kph
      self.nSdiPlusDist = speed.secondary_sdi_distance_m
      self.nSdiPlusBlockType = speed.secondary_sdi_block_type
      self.nSdiPlusBlockSpeed = speed.secondary_sdi_block_speed_kph
      self.nSdiPlusBlockDist = speed.secondary_sdi_block_distance_m
    else:
      self.nSdiPlusType = -1
      self.nSdiPlusSpeedLimit = 0
      self.nSdiPlusDist = 0
      self.nSdiPlusBlockType = -1
      self.nSdiPlusBlockSpeed = 0
      self.nSdiPlusBlockDist = 0
    self._update_sdi()

  def _apply_carrot_navi_vehicle(self, navi: CarrotNaviControl):
    vehicle = navi.vehicle
    if not vehicle.present:
      self.last_update_gps_time_navi = 0
      self.szPosRoadName = ""
      return

    # Kans: 2Hz 하트비트로 같은 위치(sequence 동일)가 재발행되면 무시
    # (매번 적용하면 추정위치가 0.5초마다 이전 GPS 위치로 되돌아가 route 커브속도가 흔들림)
    if vehicle.sequence == self.carrot_navi_vehicle_sequence:
      return
    now = time.monotonic()
    # 실제 수신 시각 기준으로 위치 추정 (수신 메타가 없으면 처음 본 시각)
    received = vehicle.received_mono_time_ns / 1e9 if vehicle.received_mono_time_ns else now
    if received > now:
      return
    self.carrot_navi_vehicle_sequence = vehicle.sequence
    self.vpPosPointLatNavi = vehicle.latitude
    self.vpPosPointLonNavi = vehicle.longitude
    self.nPosAngle = vehicle.heading_deg
    self.nPosSpeed = vehicle.speed_kph
    self.szPosRoadName = vehicle.road_name
    self.last_update_gps_time_navi = self.last_calculate_gps_time = received

  def _apply_carrot_navi_route(self, navi: CarrotNaviControl):
    route = navi.route
    self.carrot_navi_route_sequence = route.sequence
    self.nGoPosDist = route.remaining_distance_m if route.present else 0
    self.nGoPosTime = route.remaining_time_sec if route.present else 0

  def _apply_carrot_navi_traffic(self, navi: CarrotNaviControl):
    traffic = navi.traffic
    if not traffic.present or not traffic.visible or not traffic.lamp or traffic.remain_sec <= 0:
      self._clear_carrot_navi_traffic()
      return

    params_memory = getattr(self, "params_memory", None)
    if params_memory is None:
      return
    value = {
      "distance": traffic.distance_m,
      "lamp": traffic.lamp,
      "remain": traffic.remain_sec,
      "source": traffic.source,
      "ts": time.monotonic(),
    }
    try:
      params_memory.put_nonblocking("TrafficLight", json.dumps(value))
      self.carrot_navi_traffic_active = True
    except Exception:
      pass

  def _apply_carrot_navi_guidance(self, navi: CarrotNaviControl, force=False):
    current = navi.current
    current_changed = force or current.sequence != self.carrot_navi_current_sequence
    next_guidance = navi.next
    next_changed = force or next_guidance.sequence != self.carrot_navi_next_sequence

    if current.present:
      cloudlog.warning(
        f"[carrot turn-dist] seq={current.sequence} changed={current_changed} "
        f"navDistM={current.distance_m} deadReckonXDist={self.xDistToTurn:.1f} "
        f"diff={current.distance_m - self.xDistToTurn:.1f} turnType={current.turn_type} "
        f"totalDistance={self.totalDistance:.1f}"
      )

    if not current_changed and not next_changed:
      return

    old_current_dist = self.xDistToTurn
    old_next_dist = self.xDistToTurnNext
    if current_changed:
      self.carrot_navi_current_sequence = current.sequence
      self.nTBTDist = current.distance_m if current.present else 0
      self.nTBTTurnType = current.turn_type if current.present else -1
      self.szTBTMainText = current.main_text if current.present else ""
      self.szNearDirName = current.near_direction if current.present else ""
      self.szFarDirName = current.far_direction if current.present else ""

    if next_changed:
      self.carrot_navi_next_sequence = next_guidance.sequence
      self.nTBTDistNext = next_guidance.distance_m if next_guidance.present else 0
      self.nTBTTurnTypeNext = next_guidance.turn_type if next_guidance.present else -1
      self.szTBTMainTextNext = next_guidance.main_text if next_guidance.present else ""

    self._update_tbt()
    if not current_changed:
      self.xDistToTurn = old_current_dist
    if not next_changed:
      self.xDistToTurnNext = old_next_dist

  def _update_carrot_navi(self, sm):
    service_active = sm.alive['carrotNavi'] and sm.valid['carrotNavi']
    if service_active and not sm.updated['carrotNavi']:
      if self.carrot_navi_active and self.carrot_navi_has_control:
        self.active_count = 80
        self.active_sdi_count = self.active_sdi_count_max
      return self.carrot_navi_active and self.carrot_navi_has_control

    navi = parse_carrot_navi_control(sm['carrotNavi']) if service_active else None
    was_active = self.carrot_navi_active
    self.carrot_navi_active = navi is not None
    if navi is None:
      if was_active:
        self._clear_carrot_navi_control()
      return False

    self.carrot_navi_control = navi
    new_session = navi.session_id != self.carrot_navi_session_id
    if navi.session_id != self.carrot_navi_session_id:
      self._reset_carrot_navi_sequences(navi.session_id)
    off_route_changed = navi.off_route != self.carrot_navi_off_route
    self.carrot_navi_off_route = navi.off_route
    self.carrot_navi_road_limit_valid = navi.speed.road_limit_kph is not None
    self.carrot_navi_has_control = (
      navi.speed.present or navi.current.present or navi.next.present
      or navi.guidance_active or navi.route.present
    )

    if new_session or off_route_changed or navi.speed.sequence != self.carrot_navi_speed_sequence:
      self.carrot_navi_speed_sequence = navi.speed.sequence
      self._apply_carrot_navi_speed(navi)

    # 신호등 Params는 하트비트로 갱신, GPS는 새 위치만 적용
    self._apply_carrot_navi_vehicle(navi)
    self._apply_carrot_navi_traffic(navi)
    if new_session or navi.route.sequence != self.carrot_navi_route_sequence:
      self._apply_carrot_navi_route(navi)

    if navi.road_category is not None:
      self.roadcate = navi.road_category
    self._apply_carrot_navi_guidance(navi, force=new_session or off_route_changed)
    if self.carrot_navi_has_control:
      self.active_count = 80
      self.active_sdi_count = self.active_sdi_count_max
    return self.carrot_navi_has_control

  def _update_gps(self, v_ego, sm, gps_service):
    gps = sm[gps_service]
    #print(f"location = {sm.valid[llk]}, {sm.updated[llk]}, {sm.recv_frame[llk]}, {sm.recv_time[llk]}")
    if not sm.updated['carState'] or not sm.updated['carControl']: # or not sm.updated[llk]:
      return self.nPosAngle
    CS = sm['carState']
    CC = sm['carControl']
    self.gps_valid = sm.updated[gps_service] and gps.hasFix

    now = time.monotonic()
    gps_updated_phone = (now - self.last_update_gps_time_phone) < 3
    gps_updated_navi = (now - self.last_update_gps_time_navi) < 3

    bearing = self.nPosAngle
    if gps_updated_navi:
      bearing = self.nPosAngle
    elif gps_updated_phone:
      bearing = self.nPosAnglePhone
    elif self.gps_valid:
      bearing = self.nPosAngle = gps.bearingDeg

    self.bearing_offset = 0.0
    # TODO:  여기서 bearing 보정로직 추가 필요함. CC.orientationNED[2]를 이용하여.

    #print(f"bearing = {bearing:.1f}, posA=={self.nPosAngle:.1f}, posP=={self.nPosAnglePhone:.1f}, offset={self.bearing_offset:.1f}, {gps_updated_phone}, {gps_updated_navi}")
    gpsDelayTimeAdjust = 0.0
    if gps_updated_navi:
      gpsDelayTimeAdjust = 0 #1.0

    external_gps_update_timedout = not (gps_updated_phone or gps_updated_navi)
    #print(f"gps_valid = {self.gps_valid}, bearing = {bearing:.1f}, pos = {location.positionGeodetic.value[0]:.6f}, {location.positionGeodetic.value[1]:.6f}")
    if self.gps_valid and external_gps_update_timedout:    # 내부GPS가 작동하고 carrotman으로부터 gps신호가 없는경우
      self.vpPosPointLatNavi = gps.latitude
      self.vpPosPointLonNavi = gps.longitude
      self.last_calculate_gps_time = now #sm.recv_time[llk]
    elif gps_updated_navi:  # carrot navi로부터 gps신호가 수신되는 경우..
      if abs(self.bearing_measured - bearing) < 0.1:
          self.diff_angle_count += 1
      else:
          self.diff_angle_count = 0
      self.bearing_measured = bearing

      if self.diff_angle_count > 5: # 조향각도변화가 거의 없을때만 업데이트
        diff_angle = (self.nPosAngle - bearing) % 360
        if diff_angle > 180:
          diff_angle -= 360
        self.bearing_offset = self.bearing_offset * 0.9 + diff_angle * 0.1

    bearing_calculated = (bearing + self.bearing_offset) % 360

    dt = now - self.last_calculate_gps_time
    #print(f"dt = {dt:.1f}, {self.vpPosPointLatNavi}, {self.vpPosPointLonNavi}")
    if dt > 5.0:
      self.vpPosPointLat, self.vpPosPointLon = 0.0, 0.0
    elif dt == 0:
      self.vpPosPointLat, self.vpPosPointLon = self.vpPosPointLatNavi, self.vpPosPointLonNavi
    else:
      self.vpPosPointLat, self.vpPosPointLon = self.estimate_position(float(self.vpPosPointLatNavi), float(self.vpPosPointLonNavi), v_ego, bearing_calculated, dt + gpsDelayTimeAdjust)

    #self.debugText = " {} {:.1f},{:.1f}={:.1f}+{:.1f}".format(self.active_sdi_count, self.nPosAngle, bearing_calculated, bearing, self.bearing_offset)
    #print("nPosAngle = {:.1f},{:.1f} = {:.1f}+{:.1f}".format(self.nPosAngle, bearing_calculated, bearing, self.bearing_offset))

    return float(bearing_calculated)


  def estimate_position(self, lat, lon, speed, angle, dt):
    R = 6371000
    angle_rad = math.radians(angle)
    delta_d = speed * dt
    delta_lat = delta_d * math.cos(angle_rad) / R
    new_lat = lat + math.degrees(delta_lat)
    delta_lon = delta_d * math.sin(angle_rad) / (R * math.cos(math.radians(lat)))
    new_lon = lon + math.degrees(delta_lon)

    return new_lat, new_lon

  def _update_rotary_passed(self, sm, x_turn_info, x_dist_to_turn):
    # Kans: 로터리/루프 안내 지점은 실제 출구보다 뒤에 있고 ATC 속도는 현재속도 비율이라,
    # 급커브를 지난 뒤 직선에서도 가속이 막힌다. 곡률이 풀렸으면 같은 안내가 끝날 때까지 ATC 속도를 해제
    if x_turn_info != 5 or x_dist_to_turn > self.rotary_dist_last + 50:
      self.rotary_curve_seen = False
      self.rotary_passed = False
      self.rotary_clear_time = 0.0
    self.rotary_dist_last = x_dist_to_turn
    if x_turn_info != 5 or self.rotary_passed:
      return self.rotary_passed

    curvature = abs(sm["controlsState"].curvature)
    if curvature >= 0.020:
      self.rotary_curve_seen = True
      self.rotary_clear_time = 0.0
    elif self.rotary_curve_seen and curvature < 0.003:
      now = time.monotonic()
      if self.rotary_clear_time <= 0.0:
        self.rotary_clear_time = now
      elif now - self.rotary_clear_time >= 1.0:
        self.rotary_passed = True
        cloudlog.warning(f"[atc] rotary passed, release atc speed: dist={x_dist_to_turn}")
    else:
      self.rotary_clear_time = 0.0
    return self.rotary_passed

  def _update_rotary_hold(self, sm, x_turn_info, x_dist_to_turn):
    # Kans: 로터리 진입 순간에는 경로 곡률이 먼저 끝나고 모델도 커브를 놓쳐 vturn/route 제한이 함께 풀린다.
    # 경로가 하한 속도까지 내려갔거나 좌회전 곡률이 잡히면 곡선을 빠져나갈 때까지 저속을 유지한다.
    if x_turn_info != 5 or x_dist_to_turn > self.rotary_hold_dist_last + 50:
      self.rotary_hold_active = False
      self.rotary_hold_done = False
      self.rotary_hold_curve_seen = False
      self.rotary_hold_clear_time = 0.0
      self.rotary_entered = False
      self.rotary_exit_released = False
      self.rotary_max_left_curv = 0.0
    self.rotary_hold_dist_last = x_dist_to_turn
    if x_turn_info != 5 or self.rotary_hold_done:
      return False

    # 로그의 곡률은 좌회전이 음수. 진입부 우측 곡선이나 출구 우측 곡선은 로터리 곡선으로 보지 않는다.
    left_curvature = -sm["controlsState"].curvature
    now = time.monotonic()
    if not self.rotary_hold_active:
      route_at_floor = self.route_speed_kph <= self.autoCurveSpeedLowerLimit
      if 0 < x_dist_to_turn <= ROTARY_HOLD_START_DIST and (route_at_floor or left_curvature >= ROTARY_HOLD_CURVATURE):
        self.rotary_hold_active = True
        self.rotary_hold_start_time = now
      else:
        return False

    if left_curvature >= ROTARY_HOLD_CURVATURE:
      self.rotary_hold_curve_seen = True
      self.rotary_hold_clear_time = 0.0
    elif self.rotary_hold_curve_seen:
      if self.rotary_hold_clear_time <= 0.0:
        self.rotary_hold_clear_time = now
      elif now - self.rotary_hold_clear_time >= ROTARY_HOLD_CLEAR_SEC:
        self.rotary_hold_done = True
    elif now - self.rotary_hold_start_time >= ROTARY_HOLD_TIMEOUT_SEC:
      # 곡선이 끝내 안 나오면 일반 커브였던 것으로 보고 해제
      self.rotary_hold_done = True

    if self.rotary_hold_done:
      self.rotary_hold_active = False
      # 로터리 곡선을 지나 곡률이 풀렸으면 출구를 나온 것으로 보고 바로 해제
      # (안내 지점이 출구보다 수십 m 뒤에 있는 로터리도 있어 거리만으로는 출구를 알 수 없음)
      if self.rotary_hold_curve_seen:
        self.rotary_exit_released = True
      cloudlog.warning(f"[atc] rotary hold end: dist={x_dist_to_turn} curveSeen={self.rotary_hold_curve_seen}")
    return self.rotary_hold_active

  @staticmethod
  def _rotary_entry_dist(turn_type, exit_dist):
    # 6시 진입 기준 반시계로 출구 시각까지 도는 각도 (6시 출구 = 유턴 360도), 알 수 없는 코드는 12시로 본다
    clock = turn_type - 130 if 131 <= turn_type <= 142 else 12
    arc_deg = ((6 - clock) % 12) * 30
    if arc_deg == 0:
      arc_deg = 360
    return exit_dist - ROTARY_ASSUMED_RADIUS * math.radians(arc_deg)

  def _rotary_inside_speed(self, sm, check_steer):
    # 회전 중 측정한 최대 좌회전 곡률로 소형/대형 구분 (곡률 로그는 좌회전이 음수)
    if check_steer:
      self.rotary_max_left_curv = max(self.rotary_max_left_curv, -sm["controlsState"].curvature)
    small = self.rotary_max_left_curv >= 1.0 / ROTARY_SMALL_PATH_RADIUS
    return ROTARY_SMALL_SPEED_KPH if small else ROTARY_LARGE_SPEED_KPH

  def update_auto_turn(self, v_ego_kph, sm, x_turn_info, x_dist_to_turn, check_steer=False):
    turn_speed = v_ego_kph  # self.autoTurnControlSpeedTurn
    fork_speed = self.nRoadLimitSpeed
    # Kans: 네비 주행안내 카테고리
    is_turn = x_turn_info in [1, 2]  # 일반 좌/우회전
    is_lane_change = x_turn_info in [3, 4]  # 포크/분기/차선변경
    is_rotary = x_turn_info == 5
    is_tg = x_turn_info == 6
    is_highway_like = self.roadcate in [0, 1] or self.nRoadLimitSpeed >= 70
    # Kans: 고속도로에서 진출한 직후의 램프는 내비가 제한속도 40, 일반도로(roadcate 2)로 알려주므로
    # 램프 안의 다음 우측 분기(연속 진출)가 일반분기 거리로 늦게 시작한다 (rlog74/78).
    # 좌측 분기(고속도로 아래 굴다리 등)는 반대편 차량이 있을 수 있어 서행해야 하므로 일반분기로 둔다.
    # 속도로는 판단하지 않는다(정체 시 저속 진출)
    is_highway_exit_fork = (x_turn_info == 4 and not is_highway_like and
                            self.dist_since_highway < HIGHWAY_CONTEXT_DIST)

    # Kans: 네비 좌/우회전 지점은 교차로 중앙이 아니라 회전 후 도로 시작점이다.
    # 좌/우회전은 AutoTurnDistOffset만큼 앞당긴 거리(교차로 중앙 기준)로 감속/회전 시점을 판단한다.
    x_dist_raw = x_dist_to_turn
    if is_turn:
      x_dist_to_turn = x_dist_to_turn - self.autoTurnDistOffset

    if self.autoTurnControlSpeedTurn > 0:
      turn_ratio = max(0.90, self.autoTurnControlSpeedTurn)
      apply_speed = v_ego_kph * turn_ratio
      fork_speed = turn_speed

      if is_turn:
        # 일반 좌/우회전: 통과속도(좌 AutoTurnPassSpeed, 우 AutoTurnPassSpeedRight)까지 한 번에 감속한다.
        # 현재속도 비율을 목표로 쓰면 속도가 줄수록 목표도 내려가 멀리서부터 느리게 간다
        turn_speed = float(self.autoTurnPassSpeedRight if x_turn_info == 2 else self.autoTurnPassSpeed)

      elif is_rotary:
        # 로터리: 너무 느리면 후속차 방해
        turn_speed = min(37.0, apply_speed)
 
      elif is_lane_change:
        # 포크/분기/램프: 현재속도 기반 감속
        turn_speed = max(30.0, apply_speed)

    stop_speed = 1
    turn_dist_for_speed = self.autoTurnControlTurnEnd * turn_speed / 3.6 # 5
    fork_dist_for_speed = self.autoTurnControlTurnEnd * fork_speed / 3.6 # 5
    stop_dist_for_speed = 5
    # Kans: 시작거리 기본값
    # start_fork_dist: fork/차선변경 prepare 해제 거리
    # start_turn_dist: 일반 좌/우회전에서 atc left/right 유지 경계
    # 핸들이 늦게 꺾이면 start_fork_dist를 키우고, “턴” 시점이 늦으면 start_turn_dist를 키운다.
    start_fork_dist = 50.0
    start_turn_dist = 37.0
    atc_debug = "Df"

    if is_turn:
      # 감속 완료 지점: 교차로 중앙 TURN_PASS_SPEED_DIST 전 (시간거리 AutoTurnControlTurnEnd는 분기/램프에만 적용)
      if self.autoTurnControlSpeedTurn > 0:
        turn_dist_for_speed = TURN_PASS_SPEED_DIST
      # Kans: 일반 좌/우회전/교차로
      # 조향변경이 늦으니 멀리서부터 미리 준비하게 한다.
      road_dist = np.interp(self.nTBTNextRoadWidth, [5, 10], [30, 45])
      speed_dist = np.interp(v_ego_kph, [20, 30, 50], [10, 20, 30])
      start_turn_dist = min(road_dist, speed_dist)
      # Kans: atc left/right 구간 길이(= 회전 desire 전 사전 차선변경 desire 구간)를 좌/우회전 따로 설정
      # 좌회전은 주로 사거리, 우회전은 진행차선 오른쪽 끝/골목 진입이라 맞는 값이 다름 (기존 고정 15m는 너무 일찍 꺾음)
      atc_dist = self.autoTurnAtcDistLeft if x_turn_info == 1 else self.autoTurnAtcDistRight
      start_fork_dist = start_turn_dist + atc_dist
      atc_debug = "Trn"

    elif is_rotary:
      # Kans: 로터리는 조향 개입보다 속도만 짧게 제어
      start_turn_dist = 5.0
      turn_dist_for_speed = 5.0
      atc_debug = "Rty"

    elif is_lane_change:
      # Kans: 포크/분기/차선변경
      if self.navType == "off ramp":
        start_fork_dist = 90.0
        atc_debug = "Rmp"

      elif is_highway_like:
        # Kans: 100m 고정은 고속 접근 시 후방차엔 늦게 변경하는 것처럼 보일 수 있어
        # 속도가 빠를수록 더 멀리서 시작하도록 보간(하한 110m).
        start_fork_dist = float(np.interp(v_ego_kph, [70, 90, 110], [110, 130, 150]))
        atc_debug = "Hwy"

      elif is_highway_exit_fork:
        # 앞 분기점(고속도로를 벗어난 지점)부터 다음 분기점까지의 간격
        fork_gap = self.dist_since_highway + max(x_dist_to_turn, 0.0)
        start_fork_dist = 110.0 if fork_gap >= HIGHWAY_EXIT_FORK_GAP else 80.0
        atc_debug = "HwX"

      else:
        # Kans: 일반 분기
        # 저속에서는 짧게, 60~70km/h에서는 더 일찍 차선변경
        start_fork_dist = float(np.interp(v_ego_kph, [35, 55, 75], [27, 50, 70]))
        atc_debug = "Fok"

    elif is_tg:
      # Kans: TG는 짧게
      start_fork_dist = 15.0
      atc_debug = "TG"


    if check_steer:
      self.atcDebugText = (
        f"ATC:{atc_debug} "
        f"TYP:{self.navType} "
        f"TI:{x_turn_info} "
        f"D:{x_dist_to_turn:.0f}({x_dist_raw:.0f}) "
        f"FD:{start_fork_dist:.0f} "
        f"TD:{start_turn_dist:.0f}"
      )

      lane_change_info = x_turn_info if is_lane_change else None
      if lane_change_info is not None and lane_change_info != self._prev_atc_lane_change_info:
        cloudlog.warning(f"[carrot atc-dist] fork/lane-change maneuver appeared: turnInfo={x_turn_info} "
                          f"navType={self.navType} roadcate={self.roadcate} nRoadLimitSpeed={self.nRoadLimitSpeed:.0f} "
                          f"isHighwayLike={is_highway_like} highwayExitFork={is_highway_exit_fork} distSinceHighway={min(self.dist_since_highway, 99999):.0f} startForkDist={start_fork_dist:.1f} "
                          f"xDistToTurn={x_dist_to_turn:.0f} vEgoKph={v_ego_kph:.1f} atcDebug={atc_debug}")
      self._prev_atc_lane_change_info = lane_change_info

    turn_info_mapping = {
        1: {"type": "turn left", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
        2: {"type": "turn right", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
        5: {"type": "straight", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_turn_dist},
        3: {"type": "fork left", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        4: {"type": "fork right", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        6: {"type": "straight", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        7: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
        8: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
    }

    default_mapping = {"type": "none", "speed": 0, "dist": 0, "start": 1000}

    mapping = turn_info_mapping.get(x_turn_info, default_mapping)

    atc_type = mapping["type"]
    atc_speed = mapping["speed"]
    atc_dist = mapping["dist"]
    atc_start_dist = mapping["start"]

    # Kans: 상태 전환
    # x_dist_to_turn: 네비가 주는 턴 지점. 대체로 교차로 중앙. 준비거리(start_dist)를 길게 주어야 함.
    if x_dist_to_turn > atc_start_dist:
      # 아직 active 시작 전
      atc_type += " prepare"
      if check_steer:
        self.atc_activate_count = min(0, self.atc_activate_count - 1)

    else:
      # active 진입
      if check_steer:
        self.atc_activate_count = max(0, self.atc_activate_count + 1)
      if atc_type in ["turn left", "turn right"] and x_dist_to_turn > start_turn_dist:
        atc_type = "atc left" if atc_type == "turn left" else "atc right"

    if self.autoTurnMapChange > 0 and check_steer:
      #print(f"x_dist_to_turn: {x_dist_to_turn}, atc_start_dist: {atc_start_dist}")
      #print(f"atc_activate_count: {self.atc_activate_count}")
      if self.atc_activate_count == 2:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY";
        self.carrotArg = "MAP";
      elif self.atc_activate_count == -50:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY";
        self.carrotArg = "ROAD";

    if check_steer:
      if 0 <= x_dist_to_turn < atc_start_dist and atc_type in ["fork left", "fork right"]:
        if not self.atc_paused:
          steering_pressed = sm["carState"].steeringPressed
          steering_torque = sm["carState"].steeringTorque
          if steering_pressed and steering_torque < 0 and atc_type in ["fork left", "atc left"]:
            self.atc_paused = True
          elif steering_pressed and steering_torque > 0 and atc_type in ["fork right", "atc right"]:
            self.atc_paused = True
      else:
        self.atc_paused = False

      if self.atc_paused:
        atc_type += " canceled"

    atc_desired = 250
    rotary_inside_speed = ROTARY_SMALL_SPEED_KPH
    if atc_speed > 0 and x_dist_raw > 0:
      decel = self.autoNaviSpeedDecelRate
      safe_sec = 2.0
      if is_rotary:
        # Kans: 진입점까지 진입속도로 감속, 진입 후 출구까지는 회전속도
        turn_type = self.nTBTTurnType if check_steer else self.nTBTTurnTypeNext
        exit_dist = x_dist_raw - ROTARY_NAV_PAST_EXIT
        entry_dist = self._rotary_entry_dist(turn_type, exit_dist)
        if check_steer and entry_dist <= 0:
          self.rotary_entered = True
        if check_steer and exit_dist <= ROTARY_RELEASE_BEFORE_EXIT:
          self.rotary_exit_released = True
        rotary_inside_speed = self._rotary_inside_speed(sm, check_steer and self.rotary_entered)
        # 출구 직전(exit_dist <= ROTARY_RELEASE_BEFORE_EXIT) 또는 곡선을 빠져나온 뒤에는 ATC 속도 제한 없음
        if check_steer and self.rotary_exit_released:
          pass
        elif entry_dist > 0:
          atc_desired = min(atc_desired, self.calculate_current_speed(entry_dist, ROTARY_ENTRY_SPEED_KPH, safe_sec, decel))
        elif exit_dist > ROTARY_RELEASE_BEFORE_EXIT:
          atc_desired = min(atc_desired, rotary_inside_speed)
      else:
        atc_desired = min(atc_desired, self.calculate_current_speed(x_dist_to_turn - atc_dist, atc_speed, safe_sec, decel))

    if check_steer and self._update_rotary_passed(sm, x_turn_info, x_dist_raw):
      atc_desired = 250

    # Kans: 로터리 저속 유지는 진입 후(또는 로터리 곡선이 잡힌 뒤)에만 적용해 진입 전 진입속도를 막지 않는다
    # 출구 직전 해제 후에는 곡률이 남아 있어도 저속 유지를 다시 걸지 않는다
    if check_steer and self._update_rotary_hold(sm, x_turn_info, x_dist_raw) and \
       (self.rotary_entered or self.rotary_hold_curve_seen) and not self.rotary_exit_released:
      if not self.rotary_entered:
        rotary_inside_speed = self._rotary_inside_speed(sm, True)
      atc_desired = min(atc_desired, rotary_inside_speed)

    return atc_desired, atc_type, atc_speed, atc_dist

  def update_nav_instruction(self, sm):
    if sm.alive['navInstruction'] and sm.valid['navInstruction']:
      msg_nav = sm['navInstruction']

      self.nGoPosDist = int(msg_nav.distanceRemaining)
      self.nGoPosTime = int(msg_nav.timeRemaining)
      if self.active_kisa_count <= 0 and msg_nav.speedLimit > 0:
        self.nRoadLimitSpeed = max(30, round(msg_nav.speedLimit * CV.MS_TO_KPH))
      self.xDistToTurn = int(msg_nav.maneuverDistance)
      self.szTBTMainText = msg_nav.maneuverPrimaryText
      self.xTurnInfo = -1
      for key, value in nav_type_mapping.items():
        if value[0] == msg_nav.maneuverType and value[1] == msg_nav.maneuverModifier:
          self.xTurnInfo = value[2]
          break

      self.debugText = f"{self.nRoadLimitSpeed if self.is_metric else self.nRoadLimitSpeed * CV.KPH_TO_MPH:.0f},{msg_nav.maneuverType},{msg_nav.maneuverModifier} "
      #print(msg_nav)
      #print(f"navInstruction: {self.xTurnInfo}, {self.xDistToTurn}, {self.szTBTMainText}")

  def update_kisa(self, data):
    self.active_kisa_count = 100
    if "kisawazecurrentspd" in data:
      pass
    if "kisawazeroadspdlimit" in data:
      road_limit_speed = data["kisawazeroadspdlimit"]
      if road_limit_speed > 0:
        print(f"kisawazeroadspdlimit: {road_limit_speed} km/h")
        if not self.is_metric:
          road_limit_speed *= CV.MPH_TO_KPH
        self.nRoadLimitSpeed = road_limit_speed
    if "kisawazealert" in data:
      pass
    if "kisawazeendalert" in data:
      pass
    if "kisawazeroadname" in data:
      print(f"kisawazeroadname: {data['kisawazeroadname']}")
      self.szPosRoadName = data["kisawazeroadname"]
    if "kisawazereportid" in data and "kisawazealertdist" in data:
      id_str = data["kisawazereportid"]
      dist_str = data["kisawazealertdist"].lower()
      import re
      match = re.search(r'(\d+)', dist_str)
      distance = int(match.group(1)) if match else 0
      if not self.is_metric:
        distance = int(distance * 0.3048)
      print(f"{id_str}: {distance} m")
      xSpdType = -1
      if 'camera' in id_str:
        xSpdType = 101    # 101: waze speed cam, 100: police
      elif 'police' in id_str:
        xSpdType = 100

      if xSpdType >= 0:
        self.xSpdLimit = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor if self.nRoadLimitSpeed > 0 else 0
        self.xSpdDist = distance
        self.xSpdType = xSpdType

  def update_navi(self, remote_ip, sm, pm, vturn_speed, coords, distances, route_speed, gps_service):

    self.debugText = ""
    self.update_params()
    carrot_navi_active = self._update_carrot_navi(sm)
    if sm.alive['carState'] and sm.alive['selfdriveState']:
      CS = sm['carState']
      v_ego = CS.vEgo
      v_ego_kph = v_ego * 3.6
      distanceTraveled = sm['selfdriveState'].distanceTraveled
      # Kans: selfdrived 재시작(onroad 전환)으로 누적거리가 0부터 다시 시작하면 음수가 되므로 무시
      delta_dist = max(0., distanceTraveled - self.totalDistance)
      self.totalDistance = distanceTraveled
      if CS.speedLimit > 0 and self.active_carrot <= 1:
        self.nRoadLimitSpeed = CS.speedLimit
    else:
      v_ego = v_ego_kph = 0
      delta_dist = 0
      CS = None

    road_speed_limit_changed = True if self.nRoadLimitSpeed != self.nRoadLimitSpeed_last else False
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    #self.bearing = self.nPosAngle #self._update_gps(v_ego, sm)
    self.bearing = self._update_gps(v_ego, sm, gps_service)

    self.xSpdDist = max(self.xSpdDist - delta_dist, -1000)
    self.xDistToTurn = self.xDistToTurn - delta_dist
    self.xDistToTurnNext = self.xDistToTurnNext - delta_dist
    self.active_count = max(self.active_count - 1, 0)
    self.active_sdi_count = max(self.active_sdi_count - 1, 0)
    self.active_kisa_count = max(self.active_kisa_count - 1, 0)
    navigation_source_changed = self._update_navigation_source()
    if self.active_kisa_count > 0:
      self.active_carrot = 2

    elif self.active_count > 0:
      self.active_carrot = 2 if self.active_sdi_count > 0 else 1
    else:
      self.active_carrot = 0

    limit_speed = 200
    if self.autoRoadSpeedLimitOffset >= 0 and self.active_carrot>=2:
      if self.nRoadLimitSpeed >= 30:
        road_speed_limit_offset = self.autoRoadSpeedLimitOffset
        if not self.is_metric:
          road_speed_limit_offset *= CV.KPH_TO_MPH
        limit_speed = self.nRoadLimitSpeed + road_speed_limit_offset

    if self.active_carrot <= 1:
      self.xSpdType = self.navType = self.xTurnInfo = self.xTurnInfoNext = -1
      self.nSdiType = self.nSdiBlockType = self.nSdiPlusBlockType = -1
      self.nTBTTurnType = self.nTBTTurnTypeNext = -1
      self.roadcate = 8
      self.nGoPosDist = 0
    if self.active_carrot <= 1 or self.active_kisa_count > 0:
      self.update_nav_instruction(sm)

    rear_camera_speed, _ = self._rear_camera_speed(CS, delta_dist)
    if self.xSpdType < 0 or (self.xSpdType not in [100,101] and self.xSpdDist <= 0) or (self.xSpdType in [100,101] and self.xSpdDist < -250):
      self.xSpdType = -1
      self.xSpdDist = self.xSpdLimit = 0
    if self.xTurnInfo < 0 or self.xDistToTurn < -50:
      if self.xDistToTurn > 0:
        self.xDistToTurn = 0
      self.xTurnInfo = -1
      self.xDistToTurnNext = 0
      self.xTurnInfoNext = -1

    sdi_speed = 250
    hda_active = False
    ### 과속카메라, 사고방지턱
    if (self.xSpdLimit > 0 and (self.xSpdDist > 0 or self.xSpdType in [100, 101]) and self.active_carrot > 0 and
        (self.xSpdType != 22 or self._speed_bump_control_active(self.xSpdDist))):
      safe_sec = self.autoNaviSpeedBumpTime if self.xSpdType == 22 else self.autoNaviSpeedCtrlEnd
      decel = self.autoNaviSpeedDecelRate
      sdi_speed = min(sdi_speed, self.calculate_current_speed(self.xSpdDist, self.xSpdLimit, safe_sec, decel))
      self.active_carrot = 5 if self.xSpdType == 22 else 3
      if self.xSpdType == 4 or (self.xSpdType in [100, 101] and self.xSpdDist <= 0):
        sdi_speed = self.xSpdLimit
        self.active_carrot = 4
    elif CS is not None and CS.speedLimit > 0 and CS.speedLimitDistance > 0:
      sdi_speed = min(sdi_speed,
                      self.calculate_current_speed(CS.speedLimitDistance,
                                                   CS.speedLimit * self.autoNaviSpeedSafetyFactor,
                                                   self.autoNaviSpeedCtrlEnd,
                                                   self.autoNaviSpeedDecelRate))
      #self.active_carrot = 6
      hda_active = True

    #print(f"sdi_speed: {sdi_speed}, hda_active: {hda_active}, xSpdType: {self.xSpdType}, xSpdDist: {self.xSpdDist}, active_carrot: {self.active_carrot}, v_ego_kph: {v_ego_kph}, nRoadLimitSpeed: {self.nRoadLimitSpeed}")
    ### TBT 속도제어
    self.route_speed_kph = route_speed * self.mapTurnSpeedFactor
    # Kans: 고속도로를 벗어난 뒤 주행거리 누적 (고속도로 위에서는 0)
    now = time.monotonic()
    dt = min(max(now - self.highway_track_time, 0.0), 1.0) if self.highway_track_time > 0 else 0.0
    self.highway_track_time = now
    if self.roadcate in [0, 1] or self.nRoadLimitSpeed >= 70:
      # Kans: 내비는 본선 합류를 안내하지 않으므로, 일반도로(램프)에서 고속도로로 바뀌는 순간을 합류 구간 시작으로 본다.
      # 실제로 램프 차선에 있는지와 왼쪽이 비었는지(BSM/레이더)는 desire_helper가 판단한다.
      if self.non_highway_dist >= MERGE_RAMP_MIN_DIST:
        self.merge_left_remain = MERGE_LEFT_WINDOW_DIST
        cloudlog.warning(f"[carrot merge] highway entered: roadcate={self.roadcate} nRoadLimitSpeed={self.nRoadLimitSpeed:.0f} "
                         f"nonHighwayDist={self.non_highway_dist:.0f} xTurnInfo={self.xTurnInfo} xDistToTurn={self.xDistToTurn}")
      self.dist_since_highway = 0.0
      self.non_highway_dist = 0.0
    else:
      self.dist_since_highway += v_ego * dt
      self.non_highway_dist += v_ego * dt
      self.merge_left_remain = 0.0
    self.merge_left_remain = max(0.0, self.merge_left_remain - v_ego * dt)
    prev_atc_type = self.atcType
    atc_desired, atc_type, self.atcSpeed, self.atcDist = self.update_auto_turn(v_ego * 3.6, sm, self.xTurnInfo, self.xDistToTurn, True)
    # Kans: 분기후 이어지는 차선변경안내(atc_type_next) 추가
    atc_desired_next, atc_type_next, _, _ = self.update_auto_turn(v_ego * 3.6, sm, self.xTurnInfoNext, self.xDistToTurnNext, False)

    self.atcType = atc_type

    # Kans: 현재 안내가 없거나/지났거나/아직 prepare 상태이면, 가까운 다음 안내를 조향 타입으로 사용
    use_next_atc = (self.atcType == "none" or self.atcType.endswith(" prepare") or self.xDistToTurn < 0)
    next_ready = (0 < self.xDistToTurnNext < 250 and atc_type_next != "none" and not atc_type_next.endswith(" prepare"))

    if use_next_atc and next_ready:
      if 0 < self.xDistToTurnNext < 250 and not atc_type_next.endswith(" prepare"):
        self.atcType = atc_type_next

    # Kans: 고속도로에서 우측 분기 안내가 끝나면(통과/취소 후 통과) JC 램프로 들어간 것으로 보고 램프 끝 합류 구간을 연다
    on_highway = self.roadcate in [0, 1] or self.nRoadLimitSpeed >= 70
    fork_right_passed = (prev_atc_type.startswith("fork right") and not prev_atc_type.endswith(" prepare")
                         and not self.atcType.startswith("fork right"))
    if on_highway and fork_right_passed:
      self.merge_fork_pending = MERGE_FORK_CONFIRM_DIST
    elif self.merge_fork_pending > 0:
      if not on_highway:
        self.merge_fork_pending = 0.0
        cloudlog.warning(f"[carrot merge] fork right was highway exit: roadcate={self.roadcate} nRoadLimitSpeed={self.nRoadLimitSpeed:.0f}")
      else:
        self.merge_fork_pending -= v_ego * dt
        if self.merge_fork_pending <= 0:
          self.merge_fork_pending = 0.0
          self.merge_left_remain = MERGE_FORK_WINDOW_DIST - MERGE_FORK_CONFIRM_DIST
          cloudlog.warning(f"[carrot merge] highway fork right passed: roadcate={self.roadcate} "
                           f"nRoadLimitSpeed={self.nRoadLimitSpeed:.0f} xTurnInfo={self.xTurnInfo} xDistToTurn={self.xDistToTurn}")

    if self.nSdiType  >= 0: # or self.active_carrot > 0:
      pass
      # self.debugText = (
      #   f"Atc:{atc_desired:.1f}," +
      #   f"{self.xTurnInfo}:{self.xDistToTurn:.1f}, " +
      #   f"I({self.nTBTNextRoadWidth},{self.roadcate}) " +
      #   f"Atc2:{atc_desired_next:.1f}," +
      #   f"{self.xTurnInfoNext},{self.xDistToTurnNext:.1f}"
      # )
      #self.debugText = "" #f" {self.nSdiType}/{self.nSdiSpeedLimit}/{self.nSdiDist},BLOCK:{self.nSdiBlockType}/{self.nSdiBlockSpeed}/{self.nSdiBlockDist}, PLUS:{self.nSdiPlusType}/{self.nSdiPlusSpeedLimit}/{self.nSdiPlusDist}"
    #elif self.nGoPosDist > 0 and self.active_carrot > 1:
    #  self.debugText = " 목적지:{:.1f}km/{:.1f}분 남음".format(self.nGoPosDist/1000., self.nGoPosTime / 60)
    else:
      #self.debugText = ""
      pass

    if self.autoTurnControl not in [2, 3]:    # auto turn speed control
      atc_desired = atc_desired_next = 250

    if self.autoTurnControl not in [1,2]:    # auto turn control
      self.atcType = "none"
    elif self.merge_left_remain > 0:
      nav_near = self.xTurnInfo >= 0 and 0 < self.xDistToTurn < MERGE_NAV_CLEAR_DIST
      if not nav_near and (self.atcType == "none" or self.atcType.endswith(" prepare")):
        self.atcType = "merge left"


    rear_camera_holding = rear_camera_speed < 250 and rear_camera_speed <= sdi_speed
    sdi_speed = min(sdi_speed, rear_camera_speed)
    if rear_camera_holding:
      self.active_carrot = 3
    sdi_source = ("cam" if rear_camera_holding else "hda" if hda_active else "bump" if self.xSpdType == 22 else
                  "section" if self.xSpdType == 4 else "police" if self.xSpdType == 100 else
                  "waze" if self.xSpdType == 101 else "cam")
    speed_n_sources = [
      (atc_desired, "atc"),
      (atc_desired_next, "atc2"),
      (sdi_speed, sdi_source),
      (limit_speed, "road"),
    ]
    # Kans: 모드 3도 비전(vturn) 포함 - 3: 비전 + 경로(항상)
    # (경로만 쓰면 회전안내 없는 램프 등에서 지도 곡률이 진입 직전 실제 곡률보다 완만해 진입속도가 높아짐, rlog18)
    if self.turnSpeedControlMode in [1,2,3]:
      speed_n_sources.append((max(abs(vturn_speed), self.autoCurveSpeedLowerLimit), "vturn"))

    route_speed = max(route_speed * self.mapTurnSpeedFactor, self.autoCurveSpeedLowerLimit)
    if self.turnSpeedControlMode == 2:
      if -500 < self.xDistToTurn < 500:
        speed_n_sources.append((route_speed, "route"))
    elif self.turnSpeedControlMode == 3:
      # Kans: 회전안내(TBT)와 무관하게 경로 곡률 속도를 항상 반영 (vturn과 함께 낮은 쪽을 따름)
      speed_n_sources.append((route_speed, "route"))
      #speed_n_sources.append((self.calculate_current_speed(dist, speed * self.mapTurnSpeedFactor, 0, 1.2), "route"))

    model_turn_speed = max(sm['modelV2'].meta.modelTurnSpeed, self.autoCurveSpeedLowerLimit)
    # Kans: 모델 속도는 현재속도를 크게 넘지 않으므로 커브가 없으면 적용하지 않음 (직선에서 가속이 약 0.65m/s^2로 묶임)
    if model_turn_speed < 200 and abs(vturn_speed) < min(120, v_ego_kph + 20):
      speed_n_sources.append((model_turn_speed, "model"))

    desired_speed, source = min(speed_n_sources, key=lambda x: x[0])

    if CS is not None:
      speed_event_gas_rising = CS.gasPressed and not self.speed_event_gas_pressed
      self.speed_event_gas_pressed = CS.gasPressed
      if source != self.source_last:
        self.gas_override_speed = 0
        self.gas_pressed_state = CS.gasPressed
      if CS.vEgo < 0.1 or desired_speed > 150 or source in ["cam", "section", "police"] or CS.brakePressed or road_speed_limit_changed:
        self.gas_override_speed = 0
      elif source == "bump":
        # Kans: 방지턱 - 감속 중 새로 가스를 밟으면 그 속도부터, 밟는 동안 최고속도를 유지
        if self.gas_override_speed <= 0:
          if speed_event_gas_rising and desired_speed < v_ego_kph:
            self.gas_override_speed = v_ego_kph
        elif CS.gasPressed:
          self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
      elif CS.gasPressed and not self.gas_pressed_state:
        self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
      else:
        self.gas_pressed_state = False
      self.source_last = source

      if desired_speed < self.gas_override_speed:
        source = "gas"
        desired_speed = self.gas_override_speed
      self.debugText = f"{self.atcDebugText}"

    left_spd_sec = 100
    left_tbt_sec = 100
    speed_countdown_rearmed = False
    turn_countdown_rearmed = False
    if self.autoNaviCountDownMode > 0:
      left_spd_sec, self.speed_countdown_distance_last, speed_countdown_rearmed = self._countdown_channel(
        self._speed_countdown_distance(), self.speed_countdown_distance_last, self.left_spd_sec, v_ego,
      )
      left_tbt_sec, self.turn_countdown_distance_last, turn_countdown_rearmed = self._countdown_channel(
        self.xDistToTurn, self.turn_countdown_distance_last, self.left_tbt_sec, v_ego,
      )
    else:
      self.speed_countdown_distance_last = 0.0
      self.turn_countdown_distance_last = 0.0

    self.left_spd_sec = left_spd_sec
    self.left_tbt_sec = left_tbt_sec

    rearmed = navigation_source_changed or speed_countdown_rearmed or turn_countdown_rearmed
    left_sec = 100 if rearmed else min(left_spd_sec, left_tbt_sec)
    self._update_countdown_alert(left_sec, source, v_ego_kph)


    self._update_cmd()
    msg = messaging.new_message('carrotMan')
    msg.valid = True
    msg.carrotMan.activeCarrot = self.active_carrot
    msg.carrotMan.nRoadLimitSpeed = int(self.nRoadLimitSpeed)
    msg.carrotMan.remote = remote_ip
    msg.carrotMan.xSpdType = int(self.xSpdType)
    msg.carrotMan.xSpdLimit = int(self.xSpdLimit)
    msg.carrotMan.xSpdDist = int(self.xSpdDist)
    msg.carrotMan.xSpdCountDown = int(left_spd_sec)
    msg.carrotMan.xTurnInfo = int(self.xTurnInfo)
    msg.carrotMan.xDistToTurn = int(self.xDistToTurn)
    msg.carrotMan.xTurnCountDown = int(left_tbt_sec)
    msg.carrotMan.atcType = self.atcType
    msg.carrotMan.vTurnSpeed = int(vturn_speed)
    msg.carrotMan.szPosRoadName = self.debugText #self.szPosRoadName + self.debugText
    msg.carrotMan.szTBTMainText = self.szTBTMainText
    msg.carrotMan.desiredSpeed = int(desired_speed)
    msg.carrotMan.desiredSource = source
    msg.carrotMan.carrotCmdIndex = int(self.carrotCmdIndex)
    msg.carrotMan.carrotCmd = self.carrotCmd
    msg.carrotMan.carrotArg = self.carrotArg
    msg.carrotMan.trafficState = self.traffic_state

    msg.carrotMan.xPosSpeed = float(v_ego_kph) #float(self.nPosSpeed)
    msg.carrotMan.xPosAngle = float(self.bearing)
    msg.carrotMan.xPosLat = float(self.vpPosPointLat)
    msg.carrotMan.xPosLon = float(self.vpPosPointLon)

    msg.carrotMan.nGoPosDist = self.nGoPosDist
    msg.carrotMan.nGoPosTime = self.nGoPosTime
    msg.carrotMan.szSdiDescr = self._get_sdi_descr(-1 if self.nSdiType == 0 and self.nSdiDist == 0 else self.nSdiType)

    #coords_str = ";".join([f"{x},{y}" for x, y in coords])
    coords_str = ";".join([f"{x:.2f},{y:.2f},{d:.2f}" for (x, y), d in zip(coords, distances, strict=False)])
    msg.carrotMan.naviPaths = coords_str

    msg.carrotMan.leftSec = int(self.carrot_left_sec)
    pm.send('carrotMan', msg)

    inst = messaging.new_message('navInstructionCarrot')
    if self.active_carrot > 1 and self.active_kisa_count <= 0:
      inst.valid = True

      instruction = inst.navInstructionCarrot
      instruction.distanceRemaining = self.nGoPosDist
      instruction.timeRemaining = self.nGoPosTime
      instruction.speedLimit = self.nRoadLimitSpeed / 3.6 if self.nRoadLimitSpeed > 0 else 0
      instruction.maneuverDistance = float(self.nTBTDist)
      instruction.maneuverSecondaryText = self.szNearDirName
      if self.szFarDirName and len(self.szFarDirName):
        instruction.maneuverSecondaryText += "[{}]".format(self.szFarDirName)
      instruction.maneuverPrimaryText = self.szTBTMainText
      instruction.timeRemainingTypical = self.nGoPosTime

      navType, navModifier, xTurnInfo1 = "invalid", "", -1
      if self.nTBTTurnType in nav_type_mapping:
        navType, navModifier, xTurnInfo1 = nav_type_mapping[self.nTBTTurnType]
      navTypeNext, navModifierNext, xTurnInfoNext = "invalid", "", -1
      if self.nTBTTurnTypeNext in nav_type_mapping:
        navTypeNext, navModifierNext, xTurnInfoNext = nav_type_mapping[self.nTBTTurnTypeNext]

      instruction.maneuverType = navType
      instruction.maneuverModifier = navModifier

      maneuvers = []
      if self.nTBTTurnType >= 0:
        maneuver = {}
        maneuver['distance'] = float(self.xDistToTurn)
        maneuver['type'] = navType
        maneuver['modifier'] = navModifier
        maneuvers.append(maneuver)
        if self.nTBTDistNext >= self.nTBTDist:
          maneuver = {}
          maneuver['distance'] = float(self.nTBTDistNext)
          maneuver['type'] = navTypeNext
          maneuver['modifier'] = navModifierNext
          maneuvers.append(maneuver)

      instruction.allManeuvers = maneuvers
    elif sm.alive['navInstruction'] and sm.valid['navInstruction']:
      inst.navInstructionCarrot = sm['navInstruction']

    pm.send('navInstructionCarrot', inst)

  def _update_system_time(self, epoch_time_remote, timezone_remote):
    epoch_time = int(time.time())
    if epoch_time_remote > 0:
      epoch_time_offset = epoch_time_remote - epoch_time
      print(f"epoch_time_offset = {epoch_time_offset}")
      if abs(epoch_time_offset) > 60:
        os.system(f"sudo timedatectl set-timezone {timezone_remote}")
        formatted_time = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(epoch_time_remote))
        print(f"Setting system time to: {formatted_time}")
        os.system(f'sudo date -s "{formatted_time}"')

  def set_time(self, epoch_time, timezone):
    import datetime
    new_time = datetime.datetime.utcfromtimestamp(epoch_time)
    localtime_path = "/data/etc/localtime"

    no_timezone = False
    try:
      if os.path.getsize(localtime_path) == 0:
        no_timezone = True
    except (FileNotFoundError, OSError):
      no_timezone = True

    diff = datetime.datetime.utcnow() - new_time
    if abs(diff) < datetime.timedelta(seconds=10) and not no_timezone:
      #print(f"Time diff too small: {diff}")
      return

    print(f"Setting time to {new_time}, diff={diff}")
    zoneinfo_path = f"/usr/share/zoneinfo/{timezone}"
    if os.path.exists(localtime_path) or os.path.islink(localtime_path):
        try:
            subprocess.run(["sudo", "rm", "-f", localtime_path], check=True)
            print(f"Removed existing file or link: {localtime_path}")
        except subprocess.CalledProcessError as e:
            print(f"Error removing {localtime_path}: {e}")
            return
    try:
        subprocess.run(["sudo", "ln", "-s", zoneinfo_path, localtime_path], check=True)
        print(f"Timezone successfully set to: {timezone}")
        # 앱이 보낸 타임존은 최고 우선순위로 기록 -> timed.py의 wifi/gps 추정이 덮어쓰지 않음
        self.params.put("TimezoneName", timezone)
        self.params.put("TimezoneSource", "app")
    except subprocess.CalledProcessError as e:
        print(f"Failed to set timezone to {timezone}: {e}")


    try:
      subprocess.run(f"TZ=UTC date -s '{new_time}'", shell=True, check=True)
      #subprocess.run()
    except subprocess.CalledProcessError:
      print("timed.failed_setting_time")

  def update(self, json):
    def _i(v, default=0):
      return default if v is None else int(v)
    def _f(v, default=0.0):
      return default if v is None else float(v)  
    def _s(v, default=""):
      return default if v is None else str(v)  
    if json is None:
      return
    if "carrotIndex" in json:
      self.carrotIndex = int(json.get("carrotIndex") or self.carrotIndex + 1)

    #print(json)
    if self.carrotIndex % 60 == 0 and "epochTime" in json:
      epoch = json.get("epochTime")
      if epoch is not None:
        # op는 ntp를 사용하기때문에... 필요없는 루틴으로 보임.
        timezone_remote = json.get("timezone", "Asia/Seoul")

        if not PC:
          self.set_time(int(epoch), timezone_remote)

      #self._update_system_time(int(json.get("epochTime")), timezone_remote)

    if "carrotCmd" in json:
      #print(json.get("carrotCmd"), json.get("carrotArg"))
      self.carrotCmdIndex = self.carrotIndex
      self.carrotCmd = json.get("carrotCmd")
      self.carrotArg = json.get("carrotArg")
      print(f"carrotCmd = {self.carrotCmd}, {self.carrotArg}")

    self.active_count = 80
    now = time.monotonic()

    if "goalPosX" in json:
      gx = json.get("goalPosX")
      gy = json.get("goalPosY")
      if gx is not None and gy is not None:
        self.goalPosX = float(json.get("goalPosX", self.goalPosX))
        self.goalPosY = float(json.get("goalPosY", self.goalPosY))
        self.szGoalName = json.get("szGoalName", self.szGoalName)

    if "nRoadLimitSpeed" in json:
      #print(json)
      self.active_sdi_count = self.active_sdi_count_max
      ### roadLimitSpeed
      nRoadLimitSpeed = int(json.get("nRoadLimitSpeed", 20))
      if nRoadLimitSpeed > 0:
        if nRoadLimitSpeed > 200:
          nRoadLimitSpeed = (nRoadLimitSpeed - 20) / 10
        elif nRoadLimitSpeed == 120:
          nRoadLimitSpeed = 115 # 120 -> 115 fix bug
      else:
        nRoadLimitSpeed = 30
      #self.nRoadLimitSpeed = nRoadLimitSpeed
      if self.nRoadLimitSpeed != nRoadLimitSpeed:
        self.nRoadLimitSpeed_counter += 1
        if self.nRoadLimitSpeed_counter > 5:
          self.nRoadLimitSpeed = nRoadLimitSpeed
      else:
        self.nRoadLimitSpeed_counter = 0

      ### SDI
      self.nSdiType = _i(json.get("nSdiType"), -1)
      self.nSdiSpeedLimit = _i(json.get("nSdiSpeedLimit"), 0)
      self.nSdiSection = _i(json.get("nSdiSection"), -1)
      self.nSdiDist = _i(json.get("nSdiDist"), -1)
      self.nSdiBlockType = _i(json.get("nSdiBlockType"), -1)
      self.nSdiBlockSpeed = _i(json.get("nSdiBlockSpeed"), 0)
      self.nSdiBlockDist = _i(json.get("nSdiBlockDist"), 0)

      self.nSdiPlusType = _i(json.get("nSdiPlusType"), -1)
      self.nSdiPlusSpeedLimit = _i(json.get("nSdiPlusSpeedLimit"), 0)
      self.nSdiPlusDist = _i(json.get("nSdiPlusDist"), 0)
      self.nSdiPlusBlockType = _i(json.get("nSdiPlusBlockType"), -1)
      self.nSdiPlusBlockSpeed = _i(json.get("nSdiPlusBlockSpeed"), 0)
      self.nSdiPlusBlockDist = _i(json.get("nSdiPlusBlockDist"), 0)
      self.roadcate = _i(json.get("roadcate"), 0)

      ## GuidePoint
      self.nTBTDist = int(json.get("nTBTDist", 0))
      self.nTBTTurnType = int(json.get("nTBTTurnType", -1))
      self.szTBTMainText = _s(json.get("szTBTMainText"))
      self.szNearDirName = _s(json.get("szNearDirName"))
      self.szFarDirName = _s(json.get("szFarDirName"))

      self.nTBTNextRoadWidth = int(json.get("nTBTNextRoadWidth", 0))
      self.nTBTDistNext = int(json.get("nTBTDistNext", 0))
      self.nTBTTurnTypeNext = int(json.get("nTBTTurnTypeNext", -1))
      self.szTBTMainTextNext = json.get("szTBTMainText", "")

      self.nGoPosDist = int(json.get("nGoPosDist", 0))
      self.nGoPosTime = int(json.get("nGoPosTime", 0))
      self.szPosRoadName = _s(json.get("szPosRoadName"))
      if self.szPosRoadName == "null":
        self.szPosRoadName = ""

      self.vpPosPointLatNavi = float(json.get("vpPosPointLat", 0.0))
      self.vpPosPointLonNavi = float(json.get("vpPosPointLon", 0.0))
      if self.vpPosPointLatNavi != 0.0:
        self.last_update_gps_time_navi = self.last_calculate_gps_time = now
        self.nPosAngle = float(json.get("nPosAngle", self.nPosAngle))

      self.nPosSpeed = float(json.get("nPosSpeed", self.nPosSpeed))
      self._update_tbt()
      self._update_sdi()
      print(
        f"sdi = {self.nSdiType}, {self.nSdiSpeedLimit}, {self.nSdiPlusType}, " +
        f"tbt = {self.nTBTTurnType}, {self.nTBTDist}, " +
        f"next = {self.nTBTTurnTypeNext}, {self.nTBTDistNext}"
      )
      #print(json)
    else:
      #print(json)
      pass

    # 3초간 navi 데이터가 없으면, phone gps로 업데이트
    if "latitude" in json:
      self.nPosAnglePhone = _f(json.get("heading"), self.nPosAngle)
      self.phone_latitude = _f(json.get("latitude"), self.vpPosPointLatNavi)
      self.phone_longitude = _f(json.get("longitude"), self.vpPosPointLonNavi)
      self.phone_gps_accuracy = _f(json.get("accuracy"), 0)
      if self.phone_gps_accuracy < 15.0:
        self.phone_gps_frame += 1
      if (now - self.last_update_gps_time_navi) > 3.0:
        self.vpPosPointLatNavi = self.phone_latitude
        self.vpPosPointLonNavi = self.phone_longitude

        self.nPosAngle = self.nPosAnglePhone
        # self.nPosSpeed = self.ve # TODO speed from v_ego
        self.last_update_gps_time_phone = self.last_calculate_gps_time = now        
        self.nPosSpeed = float(json.get("gps_speed", 0))
        print(f"phone gps: {self.vpPosPointLatNavi}, {self.vpPosPointLonNavi}, {self.phone_gps_accuracy}, {self.nPosSpeed}")


import traceback

def main():
  print("CarrotManager Started")
  #print("Carrot GitBranch = {}, {}".format(Params().get("GitBranch"), Params().get("GitCommitDate")))
  # 延迟导入，避免与 carrot_man 中导入 CarrotServ 的循环依赖
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan
  carrot_man = CarrotMan()

  print(f"CarrotMan {carrot_man}")
  threading.Thread(target=carrot_man.kisa_app_thread).start()
  while True:
    try:
      carrot_man.carrot_man_thread()
    except Exception as e:
      print(f"carrot_man error...: {e}")
      traceback.print_exc()
      time.sleep(10)


if __name__ == "__main__":
  main()
