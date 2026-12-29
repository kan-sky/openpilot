import time
from enum import Enum

from openpilot.cereal import log
from openpilot.common.params import Params
import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.common.constants import CV
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.selfdrive.carrot.traffic_stop import TrafficStopModelLeadMatcher, is_model_slowing_to_stop, is_traffic_stop_entry_allowed
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.common.swaglog import cloudlog

EventName = log.OnroadEvent.EventName

class XState(Enum):
  lead = 0
  cruise = 1
  e2eCruise = 2
  e2eStop = 3
  e2ePrepare = 4
  e2eStopped = 5

  def __str__(self):
    return self.name

class DrivingMode(Enum):
  Eco = 1
  Safe = 2
  Normal = 3
  High = 4

  def __str__(self):
    return self.name

class TrafficState(Enum):
  off = 0
  red = 1
  green = 2

  def __str__(self):
    return self.name

A_CRUISE_MAX_BP_CARROT = [0., 10 * CV.KPH_TO_MS, 40 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 80 * CV.KPH_TO_MS, 110 * CV.KPH_TO_MS, 140 * CV.KPH_TO_MS]

DRIVER_START_TIME = 3.0  # s
NAV_TURN_AT_DIST = 30.0  # m: 이 안에서 핸들을 돌리면 안내된 좌/우회전을 하는 중이다
NAV_TURN_NEAR_DIST = 100.0  # m: 이 안에 좌/우회전 안내가 있으면 회전 감속을 정지로 보지 않는다


class CarrotPlanner:
  def __init__(self):
    self.params = Params()
    self.params_count = 0
    self.frame = 0

    #self.log = ""

    #self.aChangeCost = 200
    #self.aChangeCostStart = 40
    #self.tFollowSpeedAdd = 0.0
    #self.tFollowSpeedAddM = 0.0
    #self.tFollowLeadCarSpeed = 0.0
    #self.tFollowLeadCarAccel = 0.0
    #self.lo_timer = 0
    #self.v_ego_prev = 0.0

    self.trafficState = TrafficState.off
    self.xStopFilter = MyMovingAverage(3)
    self.xStopFilter2 = MyMovingAverage(15)
    self.vFilter = MyMovingAverage(10)
    #self.t_follow_prev = self.get_T_FOLLOW()
    self.stop_distance = 6.0
    self.fakeCruiseDistance = 0.0
    self.xState = XState.cruise
    self.nav_turn_near = False
    self.nav_turn_side = 0
    self.xStop = 0.0
    self.actual_stop_distance = 0.0
    #self.debugLongText = ""
    self.stopping_count = 0
    self.traffic_starting_count = 0
    self.user_stop_distance = -1

    self.startSignCount = 0
    self.stopSignCount = 0

    self.stop_distance = 6.0
    self.trafficStopDistanceAdjust = 0.0  # real value loaded in _params_update() once params_count==40
    self.comfortBrake = 2.4
    self.comfort_brake = self.comfortBrake

    self.soft_hold_active = 0
    self.events = Events()
    self.myDrivingMode = DrivingMode(self.params.get_int("MyDrivingMode"))
    self.myDrivingMode_last = self.myDrivingMode
    self.myDrivingMode_disable_auto = False
    self.myEcoModeFactor = 0.9
    self.mySafeModeFactor = 0.8
    self.myHighModeFactor = 1.2
    self.drivingModeDetector = DrivingModeDetector()
    self.mySafeFactor = 1.0

    self.tFollowGap1 = 1.1
    self.tFollowGap2 = 1.3
    self.tFollowGap3 = 1.45
    self.tFollowGap4 = 1.6

    self.personality = 1

    self.cruiseMaxVals0 = 1.6
    self.cruiseMaxVals1 = 1.6
    self.cruiseMaxVals2 = 1.2
    self.cruiseMaxVals3 = 1.0
    self.cruiseMaxVals4 = 0.8
    self.cruiseMaxVals5 = 0.7
    self.cruiseMaxVals6 = 0.6

    self.aChangeCostStarting = 10.0

    self.trafficLightDetectMode = 2 # 0: None, 1:Stop, 2:Stop&Go
    self.trafficState_carrot = 0
    self.carrot_stay_stop = False
    self.left_turn_hold = False  # 좌회전 차로 신호정지: 운전자가 RES나 가속페달로 출발시킬 때까지 정지 유지
    self.driver_start_count = 0  # RES 출발 직후 모델의 정지 판단보다 운전자 지시를 우선하는 남은 프레임

    self.eco_over_speed = 2
    self.eco_target_speed = 0
    
    self.autoNaviSpeedDecelRate = 1.5

    self.jerk_factor = 1.0
    self.jerk_factor_apply = 1.0

    self.j_lead_factor = 0.0

    self.activeCarrot = 0
    self.xDistToTurn = 0
    self.atcType = ""
    self.atc_active = False

    # Kans: 디버그용 - carrot_man.desiredSpeed 깜빡임 조사(정지 중 v_cruise가
    # 불안정한 현상, GM ACC 오류 트리거로 의심)
    self.carrotManDesiredSpeed = 250
    self.carrotManDesiredSource = "none"
    self.carrotManAlive = False

    self._stop_x_rl = None
    self._traffic_stop_model_lead_matcher = TrafficStopModelLeadMatcher()
    self.trafficStopModelLeadOffset = 0.0
    self.last_event_time = 0.0

  def _params_update(self):
    self.frame += 1
    self.params_count += 1
    if self.params_count % 10 == 0:
      myDrivingMode = DrivingMode(self.params.get_int("MyDrivingMode"))
      if myDrivingMode != self.myDrivingMode_last:
        self.myDrivingMode_disable_auto = True
      self.myDrivingMode_last = myDrivingMode
      
      self.myDrivingModeAuto = self.params.get_int("MyDrivingModeAuto")
      if self.myDrivingModeAuto > 0 and not self.myDrivingMode_disable_auto:
        self.myDrivingMode = self.drivingModeDetector.get_mode()
      else:
        self.myDrivingMode = myDrivingMode

    if self.params_count == 10:
      self.myHighModeFactor = 1.2 #float(self.params.get_int("MyHighModeFactor")) / 100.
      self.trafficLightDetectMode = self.params.get_int("TrafficLightDetectMode") # 0: None, 1:Stop, 2:Stop&Go
    elif self.params_count == 20:
      self.tFollowGap1 = self.params.get_float("TFollowGap1") / 100.
      self.tFollowGap2 = self.params.get_float("TFollowGap2") / 100.
      self.tFollowGap3 = self.params.get_float("TFollowGap3") / 100.
      self.tFollowGap4 = self.params.get_float("TFollowGap4") / 100.
    elif self.params_count == 30:
      self.cruiseMaxVals0 = self.params.get_float("CruiseMaxVals0") / 100.
      self.cruiseMaxVals1 = self.params.get_float("CruiseMaxVals1") / 100.
      self.cruiseMaxVals2 = self.params.get_float("CruiseMaxVals2") / 100.
      self.cruiseMaxVals3 = self.params.get_float("CruiseMaxVals3") / 100.
      self.cruiseMaxVals4 = self.params.get_float("CruiseMaxVals4") / 100.
      self.cruiseMaxVals5 = self.params.get_float("CruiseMaxVals5") / 100.
      self.cruiseMaxVals6 = self.params.get_float("CruiseMaxVals6") / 100.
    elif self.params_count == 40:
      self.stop_distance = self.params.get_float("StopDistanceCarrot") / 100.
      self.j_lead_factor = self.params.get_float("JLeadFactor3") / 100.
      self.eco_over_speed = self.params.get_int("CruiseEcoControl")
      self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
      self.aChangeCostStarting = self.params.get_float("AChangeCostStarting")
      self.trafficStopDistanceAdjust = self.params.get_float("TrafficStopDistanceAdjust") / 100.
    elif self.params_count >= 100:

      self.params_count = 0

  def get_carrot_accel(self, v_ego):
    cruiseMaxVals = [self.cruiseMaxVals0, self.cruiseMaxVals1, self.cruiseMaxVals2, self.cruiseMaxVals3, self.cruiseMaxVals4, self.cruiseMaxVals5, self.cruiseMaxVals6]
    factor = self.myHighModeFactor if self.myDrivingMode == DrivingMode.High else self.mySafeFactor
    return np.interp(v_ego, A_CRUISE_MAX_BP_CARROT, cruiseMaxVals) * factor

  # Kans: 그냥 personality->tFollowGap 조회로 단순화했다. 원래는 carrot 고유의
  # 동적 추종 설계 철학을 물려받아 다단계 파이프라인(속도 기반 breakpoint 보간,
  # 저속 거리 축소, 감속 유지(sticky decel-hold) + 부스트, mySafeFactor 스케일,
  # 그다음 상승 전용 램프)을 거쳤는데 - 여기선 tFollowGap1-4만 실제로 쓰이고
  # 원하는 값이라 사용자 요청으로 제거했고, 그 sticky decel-hold 상태가 정지
  # 직전 finalObstacleDist가 간헐적으로 튀는 원인일 걸로 의심되기도 했다.
  # dynamic_t_follow()/apply_t_follow()(차선변경/lead-jerk 기반 추가 조정과
  # 램프)도 같은 이유로 제거됐다 - long_mpc.py는 이제 get_T_FOLLOW 이후에
  # dynamic_t_follow를 호출하지 않는다.
  def get_T_FOLLOW(self, personality=log.LongitudinalPersonality.standard, v_ego=0.0, a_ego=0.0):
    if personality == log.LongitudinalPersonality.moreRelaxed:
      self.jerk_factor = 1.0
      tf_base = self.tFollowGap4
    elif personality == log.LongitudinalPersonality.relaxed:
      self.jerk_factor = 1.0
      tf_base = self.tFollowGap3
    elif personality == log.LongitudinalPersonality.standard:
      self.jerk_factor = 1.0 if self.myDrivingMode == DrivingMode.Safe else 0.7
      tf_base = self.tFollowGap2
    elif personality == log.LongitudinalPersonality.aggressive:
      self.jerk_factor = 1.0 if self.myDrivingMode == DrivingMode.Safe else 0.5
      tf_base = self.tFollowGap1
    else:
      raise NotImplementedError("Longitudinal personality not supported")

    self.jerk_factor_apply = self.jerk_factor
    return float(tf_base)

  def update_stop_dist(self, stop_x):
    stop_x = self.xStopFilter.process(stop_x, median = True)
    stop_x = self.xStopFilter2.process(stop_x)
    return stop_x

  def check_model_stopping(self, v_cruise, v, v_ego, a_ego, model_x, y, d_rel):
    v_ego_kph = v_ego * CV.MS_TO_KPH
    model_v = self.vFilter.process(v[-1])
    startSign = model_v > 5.0 or model_v > (v[0] + 2)

    if v_ego_kph < 1.0:
      # 거의 정지 상태: 교차로 부근에서 신호가 30m 안에 있고
      # 모델이 좌우 +-5미터내에서 속도가 조금 있어도 적신호로 본다.
      stopSign = model_x < 30.0 and model_v < 10.0 and (abs(y[-1]) < 5.0)
    elif v_ego_kph < 82.0:
      # 속도에 따른 정지선탐지 거리(120~160m)
      stopSign = (model_x < d_rel - 2.5 and
                  model_x < np.interp(v[0] * 3.6, [30, 60, 80], [90, 120.0, 140]) and
                  is_model_slowing_to_stop(model_v, v[0], self.nav_turn_near) and
                  abs(y[-1]) < 5.0)
      # 정상 주행 중 감속하는 경우(카메라 감속 등)에는 오감지가 많음.
      # 회생 감속으로 v_cruise가 0인 경우에는 신호를 감지하도록 함.
      if v_cruise != 0 and (self.xState == XState.e2eCruise and a_ego < -1.0):
        stopSign = False
    else:
      stopSign = False

    # self.stopSignCount = (
    #   self.stopSignCount + 1
    #   if (
    #     stopSign
    #     and (
    #       model_x > get_safe_obstacle_distance(
    #         v_ego,
    #         t_follow=0,
    #         comfort_brake=COMFORT_BRAKE,
    #         stop_distance=-1.0,
    #       )
    #     )
    #   )
    #   else 0
    # )
    self.stopSignCount = self.stopSignCount + 1 if stopSign else 0
    self.startSignCount = self.startSignCount + 1 if startSign and not stopSign else 0

    if self.stopSignCount * DT_MDL > 0.0:
      self.trafficState = TrafficState.red
    elif self.startSignCount * DT_MDL > 0.2:
      self.trafficState = TrafficState.green
    else:
      self.trafficState = TrafficState.off

  def _update_carrot_man(self, sm, v_ego_kph, v_cruise_kph):
    atc_active = False
    self.nav_turn_near = False
    self.nav_turn_side = 0
    self.carrotManAlive = sm.alive['carrotMan']
    if sm.alive['carrotMan']:
      carrot_man = sm['carrotMan']
      self.carrotManDesiredSpeed = carrot_man.desiredSpeed
      self.carrotManDesiredSource = str(carrot_man.desiredSource)
      atc_turn_left = carrot_man.atcType in ["turn left", "atc left"]
      trigger_start = self.carrot_stay_stop = False
      if atc_turn_left or sm['carState'].leftBlinker:
        if self.trafficState_carrot == 1 and carrot_man.trafficState == 3: # red -> left triggered
          trigger_start = True
        elif carrot_man.trafficState in [1, 2]:
          self.carrot_stay_stop = True
      elif self.trafficState_carrot == 1 and carrot_man.trafficState == 2:  # red -> green triggered
        trigger_start = True
      else:
        trigger_start = False
      self.trafficState_carrot = carrot_man.trafficState

      if trigger_start:
        if self.soft_hold_active > 0:
          self.add_event(EventName.trafficSignChanged)
        elif self.xState in [XState.e2eStop, XState.e2eStopped]:
          self.xState = XState.e2eCruise
          self.traffic_starting_count = 10.0 / DT_MDL

      self.activeCarrot = carrot_man.activeCarrot
      self.xDistToTurn = carrot_man.xDistToTurn
      atc_active = self.activeCarrot > 1 and 0 < self.xDistToTurn < 100
      self.nav_turn_near = self.activeCarrot > 1 and carrot_man.xTurnInfo in (1, 2) and 0 < self.xDistToTurn < NAV_TURN_NEAR_DIST
      self.nav_turn_side = carrot_man.xTurnInfo if self.nav_turn_near and self.xDistToTurn < NAV_TURN_AT_DIST else 0
      self.atcType = carrot_man.atcType

      v_cruise_kph = min(v_cruise_kph, carrot_man.desiredSpeed)

    return v_cruise_kph, atc_active

  def cruise_eco_control(self, v_ego_kph, v_cruise_kph):
    v_cruise_kph_apply = v_cruise_kph
    if self.eco_over_speed > 0:
      if self.eco_target_speed > 0:
        if self.eco_target_speed < v_cruise_kph:
          self.eco_target_speed = v_cruise_kph
        elif self.eco_target_speed > v_cruise_kph:
          self.eco_target_speed = 0
      elif self.eco_target_speed == 0 and v_ego_kph + 3 < v_cruise_kph and v_cruise_kph > 20.0:  # 주행중 속도가 떨어지면 다시 크루즈연비제어 시작.
        self.eco_target_speed = v_cruise_kph

      if self.eco_target_speed != 0:  ## 크루즈 연비 제어모드 작동중일때: 연비제어 종료지점
        if v_ego_kph > self.eco_target_speed: # 설정속도를 초과하면..
          self.eco_target_speed = 0
        else:
          v_cruise_kph_apply = self.eco_target_speed + self.eco_over_speed  # + 설정 속도로 설정함.
    else:
      self.eco_target_speed = 0

    return v_cruise_kph_apply

  @property
  def waiting_driver_start(self):
    return self.left_turn_hold and self.xState == XState.e2eStopped

  def add_event(self, event_name):
    now = time.time()
    if now - self.last_event_time > 5.0:
      self.events.add(event_name)
      self.last_event_time = now

  def update(self, sm, v_cruise_kph, mode):
    self._params_update()

    self.events = Events()
    carstate = sm['carState']
    vCluRatio = carstate.vCluRatio
    #controlsState = sm['controlsState']
    radarstate = sm['radarState']
    model = sm['modelV2']

    self.soft_hold_active = sm['carState'].softHoldActive

    self.comfort_brake = self.comfortBrake

    v_ego = carstate.vEgo
    a_ego = carstate.aEgo
    v_ego_kph = v_ego * CV.MS_TO_KPH
    v_ego_cluster = carstate.vEgoCluster
    v_ego_cluster_kph = v_ego_cluster * CV.MS_TO_KPH

    leadOne = radarstate.leadOne
    self.mySafeFactor = 1.0
    if self.myDrivingMode == DrivingMode.Eco: # eco
      self.mySafeFactor = self.myEcoModeFactor
    elif self.myDrivingMode == DrivingMode.Safe: #safe
      self.mySafeFactor = self.mySafeModeFactor


    self.drivingModeDetector.update_data(carstate, leadOne)

    v_cruise_kph = self.cruise_eco_control(v_ego_cluster_kph, v_cruise_kph)
    v_cruise_kph, atc_active = self._update_carrot_man(sm, v_ego_kph, v_cruise_kph)
    
    #if atc_active and not self.atc_active and self.xState not in [XState.e2eStop, XState.e2eStopped, XState.lead]:
    #  if self.atcType in ["turn left", "turn right", "atc left", "atc right"]:
    #    self.xState = XState.e2ePrepare
    self.atc_active = atc_active

    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if vCluRatio > 0.5:
      v_cruise *= vCluRatio

    x = model.position.x
    y = model.position.y
    v = model.velocity.x

    self.fakeCruiseDistance = 0.0
    lead_detected = radarstate.leadOne.present # & radarstate.leadOne.radar

    self.xStop = self.update_stop_dist(x[31])
    stop_model_x_raw = self.xStop
    if self._stop_x_rl is None:
      self._stop_x_rl = stop_model_x_raw
    else:
      max_close = v_ego * DT_MDL + 0.5
      if stop_model_x_raw > self._stop_x_rl:
        self._stop_x_rl = stop_model_x_raw
      else:
        self._stop_x_rl = max(self._stop_x_rl - max_close, stop_model_x_raw)

    stop_model_x = self._stop_x_rl
    stop_model_x_rl = self._stop_x_rl

    trafficState_last = self.trafficState
    #self.check_model_stopping(v, v_ego, self.xStop, y)
    self.check_model_stopping(v_cruise, v, v_ego, a_ego, x[-1], y, radarstate.leadOne.dRel if lead_detected else 1000)

    if self.myDrivingMode == DrivingMode.High or self.trafficLightDetectMode == 0:
      self.trafficState = TrafficState.off

    #self.update_user_control()
    if carstate.gasPressed or carstate.brakePressed:
      self.user_stop_distance = -1

    # Kans: 신호정지 접근/정지 중 왼쪽 깜빡이가 한 번이라도 켜지면 좌회전 대기로 본다. 모델은 직진 신호와 좌회전 신호를
    # 구분하지 못하므로, 깜빡이가 꺼져도 정지 상태를 벗어날 때까지 기억해 파란불 자동출발을 막는다
    if self.xState in [XState.e2eStop, XState.e2eStopped]:
      self.left_turn_hold = self.left_turn_hold or carstate.leftBlinker
    else:
      self.left_turn_hold = False
    self.driver_start_count = 0 if carstate.brakePressed else max(0, self.driver_start_count - 1)

    if self.soft_hold_active > 0:
      self.xState = XState.e2eStopped
      if trafficState_last in [TrafficState.off, TrafficState.red] and self.trafficState == TrafficState.green:
        self.add_event(EventName.trafficSignChanged)
    elif self.xState == XState.e2eStopped:  #Kans: 정지차 뒤(혹은, 빨간불에) 완전 정지중
      if carstate.gasPressed:
        self.xState = XState.e2eCruise #XState.e2ePrepare
      elif self.left_turn_hold and carstate.resumeRequested:
        self.xState = XState.e2eCruise
        self.traffic_starting_count = 10.0 / DT_MDL
        self.driver_start_count = int(DRIVER_START_TIME / DT_MDL)
      # 좌회전 대기 중에는 교차로를 지나는 차를 앞차로 잡아 출발하지 않게 한다
      elif not self.left_turn_hold and lead_detected and (radarstate.leadOne.dRel - stop_model_x_raw) < 2.0:
        self.xState = XState.lead
      elif self.stopping_count == 0:
        if self.trafficState == TrafficState.green and not self.carrot_stay_stop and not self.left_turn_hold and self.trafficLightDetectMode != 1:
          #self.xState = XState.e2ePrepare
          self.xState = XState.e2eCruise  # 실험모드를 거치지 않고 바로 출발.
          self.add_event(EventName.trafficSignGreen)
      self.stopping_count = max(0, self.stopping_count - 1)
      v_cruise = 0
    elif self.xState == XState.e2eStop:  # Kans: 빨간불에 신호정지에 들어갈 때.
      self.stopping_count = 0
      if carstate.gasPressed:  # Stop detecting traffic signal for 10 seconds
        #self.xState = XState.e2ePrepare
        self.xState = XState.e2eCruise
        self.traffic_starting_count = 10.0 / DT_MDL
      elif lead_detected and (radarstate.leadOne.dRel - stop_model_x_raw) < 2.0:
        self.xState = XState.lead
      else:
        if self.trafficState == TrafficState.green:
          self.add_event(EventName.trafficSignGreen)
          self.xState = XState.e2eCruise
        else:
          self.comfort_brake = self.comfortBrake
          #self.comfort_brake = COMFORT_BRAKE
          self.trafficStopAdjustRatio = np.interp(v_ego_kph, [0, 100], [1.0, 0.7])
          # 속도가 높을수록 먼 정지거리 추정값을 줄여 보정함.
          stop_dist = stop_model_x_rl * np.interp(stop_model_x_rl, [0, 50], [1.0, self.trafficStopAdjustRatio])
          # Kans: trafficStopDistanceAdjust는 여기서 더 이상 빼지 않는다 - long_mpc.py
          # 한 곳에서만 (get_traffic_stop_distance_adjust로) 적용하도록 통일했다.
          # 신호정지 목표거리 항상 갱신
          if stop_dist > 10.0:
            self.actual_stop_distance = stop_dist
          stop_model_x = 0
          self.fakeCruiseDistance = 0 if self.actual_stop_distance > 10.0 else 10.0
          if v_ego < 0.3:
            self.stopping_count = 0.5 / DT_MDL
            self.xState = XState.e2eStopped
            # Kans: 진단용 - "정지거리가 주행마다 달라진다"는 보고는 이 값들이
            # 어떤 capnp 필드에도 발행되지 않아서 swaglog/rlog만으로는 근본원인을
            # 찾을 수 없다. 목표가 확정(lock-in)되는 이 순간 한 번 로그로 남겨서,
            # 나중에 캡처했을 때 _stop_x_rl이 stale/튄 raw 추정치에 그대로
            # 눌러앉은 건 아닌지 볼 수 있게 한다(stop_model_x_rl 몇 줄 위의
            # 비대칭적인 급상승/서서히-감소 업데이트 참고).
            cloudlog.warning(
              f"[carrot stop-dist] LOCKED stopModelXRaw={stop_model_x_raw:.2f} "
              f"stopModelXRl={stop_model_x_rl:.2f} trafficStopAdjustRatio={self.trafficStopAdjustRatio:.2f} "
              f"trafficStopDistanceAdjust={self.trafficStopDistanceAdjust:.2f} "
              f"actualStopDistance={self.actual_stop_distance:.2f} vEgo={v_ego:.2f}"
            )
    elif self.xState == XState.e2ePrepare:
      if lead_detected:
        self.xState = XState.lead
      elif self.atc_active:
        if carstate.gasPressed:
          self.xState = XState.e2eCruise
      elif v_ego_kph < 5.0 and self.trafficState != TrafficState.green:
        self.xState = XState.e2eStop
        # Kans: 실제 신호정지거리 (trafficStopDistanceAdjust는 long_mpc.py에서만 적용)
        self.actual_stop_distance = 5.0
      elif v_ego_kph > 5.0:
        self.xState = XState.e2eCruise
    else: #XState.lead, XState.cruise, XState.e2eCruise
      self.traffic_starting_count = max(0, self.traffic_starting_count - 1)
      if lead_detected:
        self.xState = XState.lead
      # Kans: 신호를 보고 xState를 바꿈. 빨간불이면 e2eStop으로(정지상태로 전이)
      elif self.trafficState == TrafficState.red and is_traffic_stop_entry_allowed(carstate.steeringAngleDeg) and self.traffic_starting_count == 0:
        self.add_event(EventName.trafficStopping)
        self.xState = XState.e2eStop
        # Kans: 실제 빨간불 정지거리 (trafficStopDistanceAdjust는 long_mpc.py에서만 적용)
        self.actual_stop_distance = stop_model_x_rl
        # Kans: 진단용 - XState.e2eStopped로 들어갈 때 찍히는 LOCKED 로그와 짝을
        # 이룬다; ENTER와 LOCKED를 비교하면 접근하는 동안 stop_model_x_rl이
        # 얼마나 움직였는지(급상승 vs 서서히-감소) 알 수 있다.
        cloudlog.warning(
          f"[carrot stop-dist] ENTER stopModelXRl={stop_model_x_rl:.2f} "
          f"trafficStopDistanceAdjust={self.trafficStopDistanceAdjust:.2f} "
          f"actualStopDistance={self.actual_stop_distance:.2f} vEgo={v_ego:.2f}"
        )
      else:
        self.xState = XState.e2eCruise

    if self.trafficState in [TrafficState.off, TrafficState.green] or self.xState not in [XState.e2eStop, XState.e2eStopped]:
      stop_model_x = 1000.0

    if self.user_stop_distance >= 0:
      self.user_stop_distance = max(0, self.user_stop_distance - v_ego * DT_MDL)
      self.actual_stop_distance = self.user_stop_distance
      self.xState = XState.e2eStop if self.user_stop_distance > 0 else XState.e2eStopped

    if mode == 'acc':
      mode = 'blended' if self.xState in [XState.e2ePrepare] else 'acc'

    self.comfort_brake *= self.mySafeFactor
    self.actual_stop_distance = max(0, self.actual_stop_distance - (v_ego * DT_MDL))

    if stop_model_x == 1000.0:  # e2eCruise 또는 lead 상태
      self.actual_stop_distance = 0.0
    elif self.actual_stop_distance > 0:  # e2eStop 또는 e2eStopped 상태
      stop_model_x = 0.0

    stopping_active = self.xState not in [XState.e2eStop, XState.e2eStopped]
    if not stopping_active:
      self._stop_x_rl = stop_model_x_raw

    # self.debugLongText = (
    #   f"XState({str(self.xState)})," +
    #   f"stop_x={stop_x:.1f}," +
    #   f"stopDist={self.actual_stop_distance:.1f}," +
    #   f"Traffic={str(self.trafficState)}"
    # )
    stop_dist =  stop_model_x + self.actual_stop_distance
    stop_dist = max(stop_dist, 0.0)

    stopping_active = (self.xState in [XState.e2eStop, XState.e2eStopped])

    # Kans: 레이더 lead가 없을 때, 모델이 영상만으로 인식하는
    # lead(model.leadsV3[0])가 정지 지점 바로 앞(0~3m)에 안정적으로 서 있으면
    # "진짜 대기 차량"으로 확정한다. stop_model_x_rl(모델 자체 정지선 추정치)이
    # 그날그날 크게 틀어져도, 확정되면 그 실제 차량 뒤 2m를 기준으로 정지거리를
    # 다시 잡아준다(적용은 long_mpc.py의 get_traffic_stop_distance_adjust에서).
    model_lead = model.leadsV3[0] if stopping_active and not lead_detected and len(model.leadsV3) > 0 else None
    model_lead_x = float(model_lead.x[0]) - RADAR_TO_CAMERA if model_lead is not None and len(model_lead.x) > 0 else np.nan
    model_lead_v = float(model_lead.v[0]) if model_lead is not None and len(model_lead.v) > 0 else np.nan
    model_lead_x_std = float(model_lead.xStd[0]) if model_lead is not None and len(model_lead.xStd) > 0 else np.nan
    model_lead_y_std = float(model_lead.yStd[0]) if model_lead is not None and len(model_lead.yStd) > 0 else np.nan
    model_lead_v_std = float(model_lead.vStd[0]) if model_lead is not None and len(model_lead.vStd) > 0 else np.nan
    self.trafficStopModelLeadOffset = self._traffic_stop_model_lead_matcher.update(
      stop_active=stopping_active and stop_dist < 300.0,
      allow_confirmation=self.trafficState == TrafficState.red and v_ego > 0.3,
      active_lead=lead_detected,
      stop_distance=stop_dist,
      lead_probability=float(model_lead.prob) if model_lead is not None else np.nan,
      lead_distance=model_lead_x,
      lead_velocity=model_lead_v,
      lead_x_std=model_lead_x_std,
      lead_y_std=model_lead_y_std,
      lead_v_std=model_lead_v_std,
    )

    if stopping_active and stop_dist < 300.0:
      stop_dist_soft = max(stop_dist - 1.0, 0.0)
      v_soft = float(np.sqrt(max(0.0, 2.0 * self.comfort_brake * stop_dist_soft)))
      v_cruise = min(v_cruise, v_soft)

    self.v_cruise = v_cruise
    self.stop_dist = stop_dist
    self.mode = mode
    #return v_cruise, stop_dist, mode

    return v_cruise_kph

class DrivingModeDetector:
    def __init__(self):
        self.congested = False

        self.counter = 0
        self.enter_needed = 5
        self.exit_needed = 5

        self.distance_threshold = 12
        self.speed_threshold = 2
        self.accel_threshold = 1.5
        self.lead_speed_exit_threshold = 35

    def update_data(self, carstate, leadOne):
      my_speed = carstate.vEgo * CV.MS_TO_KPH
      my_accel = carstate.aEgo
      lead_speed = 0
      lead_accel = 0
      distance = 200
      if leadOne.present:
        lead_speed = leadOne.vLead * CV.MS_TO_KPH
        lead_accel = leadOne.aLead
        distance = leadOne.dRel

      # ---- 진입 조건(OR로 묶기) ----
      enter = (
          (distance <= self.distance_threshold and lead_speed <= self.speed_threshold) or
          (lead_speed < 5 and lead_accel < 0.2 and my_speed > 1.0 and distance < 200)
      )

      # ---- 탈출 조건(더 보수적으로) ----
      exit_ = (
          (lead_accel > self.accel_threshold) or
          (my_speed > self.lead_speed_exit_threshold) or
          (distance >= 200)
      )

      # ---- 디바운스 로직 ----
      if enter:
        self.counter += 1  
      elif exit_:
        self.counter -= 1

      if self.counter >= self.enter_needed:
        self.congested = True
        self.counter = self.enter_needed
      elif self.counter <= - self.exit_needed:
        self.congested = False
        self.counter = - self.exit_needed

    def get_mode(self):
        return DrivingMode.Safe if self.congested else DrivingMode.Normal
