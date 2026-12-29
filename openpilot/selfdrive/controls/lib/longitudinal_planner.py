#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.carrot.turn_speed import TurnSpeedHold
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, N
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params


LON_MPC_STEP = 0.2  # first step is 0.2s
A_CRUISE_MIN = -2.0 #-1.2
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.5
MIN_ALLOW_THROTTLE_SPEED = 2.5
RESET_DECEL_RAMP_TIME = 2.0
TURN_CURVATURE_LOOKAHEAD = 1.0
TURN_CURVATURE_MIN_SPEED = 3.0
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
# Kans: 모델 정지 판정이 잠깐 깜빡이면 출발 직후 stopping으로 되돌아가 ECM Cruise Fault가 날 수 있어 유지 시간을 확인한다
E2E_STOP_CONFIRM_TIME = 0.5  # s
E2E_GO_CONFIRM_TIME = 0.2  # s
DRIVER_START_MAX_SPEED = 2.0  # m/s
A_FORCE_DECEL_MIN = -1.2  # 운전자 무응답, 소프트 해제


def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py


def get_future_curvature(model_msg, fallback_curvature, lookahead=TURN_CURVATURE_LOOKAHEAD):
  if (len(model_msg.orientationRate.z) != ModelConstants.IDX_N or
      len(model_msg.velocity.x) != ModelConstants.IDX_N):
    return fallback_curvature

  yaw_rate_future = float(np.interp(lookahead, ModelConstants.T_IDXS, model_msg.orientationRate.z))
  velocity_future = float(np.interp(lookahead, ModelConstants.T_IDXS, model_msg.velocity.x))
  if not (np.isfinite(yaw_rate_future) and np.isfinite(velocity_future)):
    return fallback_curvature

  return yaw_rate_future / max(abs(velocity_future), TURN_CURVATURE_MIN_SPEED)

def limit_accel_in_turns(v_ego, curvature, a_target, a_lat_max, safety_ratio=0.70, min_v=0.1):
  # 아주 저속이면 굳이 제한 안 걸어도 됨
  if v_ego < min_v or a_lat_max <= 0.0:
    return a_target

  a_lat_eff = abs(a_lat_max) * float(safety_ratio)

  # 횡가속
  a_y_abs = abs((v_ego * v_ego) * curvature)

  # 남은 종가속 여유 (원형 경계)
  if a_y_abs >= a_lat_eff:
    a_x_allowed = 0.0
  else:
    a_x_allowed = math.sqrt(a_lat_eff * a_lat_eff - a_y_abs * a_y_abs)

  # a_target = [min, max] 중 max만 제한
  return [a_target[0], min(a_target[1], a_x_allowed)]

def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  return float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self.output_v_target_now = 0.0
    self.output_j_target_now = 0.0
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.solverExecutionTime = 0.0

    self.vCluRatio = 1.0
    self.reset_decel_timer = 0
    self.reset_decel_start_a = 0.0

    self.v_cruise_kph = 0.0

    self.params = Params()

    # Kans: AutoSpeed - 모델 가감속(신호정지/커브/주변 흐름)을 후보에 넣어 가장 낮은 가속도를 쓴다. 설정속도는 상한이 된다
    self.auto_speed = self.params.get_bool("AutoSpeed")
    self.params_frame = 0
    self.accel_boost = AccelBoost(dt)
    self.curve_speed = CurveSpeed(dt)
    self.turn_speed_hold = TurnSpeedHold()
    self.e2e_stop = False
    self.e2e_stop_change_frames = 0
    self.a_force_decel = init_a
    self.plan_source = self.mpc.source

    # Kans: 디버그용 - "잠깐 움찔하다 곧바로 다시 멈추고, 수동 RESUME 전까지
    # 안 움직이는" 버그를 쫓기 위해 다시 추가함. 정지를 향한 감속이 시작되면
    # 로깅을 시작하고, 정지와 재출발 시도 내내 매 프레임 로깅하다가, v_ego가
    # 한동안 확실히 움직이면 멈춘다(또는 멈춰있는 세션이 영원히 로그를
    # 남기지 않도록 타임아웃 후에도 멈춤).
    self.debug_stop = False
    self.debug_stop_moving_frames = 0
    self.debug_stop_frame_count = 0

  def update_e2e_stop(self, stop, reset):
    if reset or stop == self.e2e_stop:
      self.e2e_stop = stop
      self.e2e_stop_change_frames = 0
    else:
      self.e2e_stop_change_frames += 1
      if self.e2e_stop_change_frames * self.dt >= (E2E_STOP_CONFIRM_TIME if stop else E2E_GO_CONFIRM_TIME) - 1e-6:
        self.e2e_stop = stop
        self.e2e_stop_change_frames = 0
    return self.e2e_stop

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def update(self, sm, carrot):
    self.mpc.mode = 'acc'

    if self.params_frame % int(1. / self.dt) == 0:
      self.auto_speed = self.params.get_bool("AutoSpeed")
    self.params_frame += 1

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)

    self.v_cruise_kph = carrot.update(sm, v_cruise_kph, self.mpc.mode)
    self.mpc.mode = carrot.mode
    v_cruise = self.v_cruise_kph * CV.KPH_TO_MS

    vCluRatio = sm['carState'].vCluRatio
    if vCluRatio > 0.5:
      self.vCluRatio = vCluRatio
      v_cruise *= vCluRatio

    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized or carrot.soft_hold_active

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    if self.mpc.mode == 'acc':
      accel_limits = [A_CRUISE_MIN, carrot.get_carrot_accel(v_ego)]
      curvature_future = get_future_curvature(sm['modelV2'], sm['controlsState'].desiredCurvature)
      a_lat_max = 3.0
      accel_limits_turns = limit_accel_in_turns(v_ego, curvature_future, accel_limits, a_lat_max)
    else:
      accel_limits = [ACCEL_MIN, ACCEL_MAX]
      accel_limits_turns = [ACCEL_MIN, ACCEL_MAX]

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_limits[0], accel_limits[1])

      self.mpc.prev_a = np.full(N+1, self.a_desired)

      self.reset_decel_timer = int(RESET_DECEL_RAMP_TIME / self.dt)
      self.reset_decel_start_a = self.a_desired

      self.accel_boost.reset()
      self.curve_speed.reset()
      self.output_a_target = self.a_desired

    elif self.reset_decel_timer > 0:
      ramp_steps = max(1, int(RESET_DECEL_RAMP_TIME / self.dt))
      t = float(np.clip(self.reset_decel_timer / ramp_steps, 0.0, 1.0))
      self.reset_decel_timer -= 1

      # 2초 동안 감속 하한을 현재 가속도 근처에서 원래 limit으로 천천히 복귀
      soft_min_accel = min(0.0, self.reset_decel_start_a - 0.05)
      ramped_min_accel = soft_min_accel * t + accel_limits_turns[0] * (1.0 - t)

      accel_limits_turns[0] = max(
        accel_limits_turns[0],
        min(0.0, ramped_min_accel)
      )

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    x, v, a, j, throttle_prob = self.parse_model(sm['modelV2'])
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = True

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_limits_turns[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_limits_turns[1], clipped_accel_coast])
      accel_limits_turns[1] = min(accel_limits_turns[1], clipped_accel_coast_interp)

    if force_slow_decel:
      v_cruise = 0.0
    # clip limits, cannot init MPC outside of bounds
    accel_limits_turns[0] = min(accel_limits_turns[0], self.a_desired + 0.05)
    accel_limits_turns[1] = max(accel_limits_turns[1], self.a_desired - 0.05)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality, jerk_factor=carrot.jerk_factor_apply, a_change_cost_starting=carrot.aChangeCostStarting)
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    self.mpc.update(carrot, reset_state, sm['radarState'], v_cruise, x, v, a, j, personality=sm['selfdriveState'].personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill and not reset_state
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    longitudinalActuatorDelay = self.params.get_float("LongActuatorDelay")*0.01
    v_ego_stopping = self.params.get_float("VEgoStopping") * 0.01
    if v_ego_stopping <= 0.0:
      v_ego_stopping = 0.3
    action_t = longitudinalActuatorDelay + DT_MDL

    output_a_target_mpc, output_should_stop_mpc, output_v_target_mpc, _ = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                                                        action_t=action_t, vEgoStopping=v_ego_stopping,
                                                                        remaining_distance=self.mpc.final_obstacle_distance,
                                                                        standstill=sm['carState'].standstill)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    if self.auto_speed:
      output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e + curve_offset, curve_offset)
      output_a_target_e2e = self.turn_speed_hold.update(carrot.nav_turn_side, v_ego, sm['controlsState'].curvature,
                                                        sm['carState'].steeringAngleDeg, sm['modelV2'].velocity.x,
                                                        output_a_target_e2e, output_should_stop_e2e)
      output_should_stop_e2e = self.update_e2e_stop(output_should_stop_e2e, reset_state)
    output_v_target_now_e2e = sm['modelV2'].action.desiredVelocity

    output_a_target = output_a_target_mpc
    output_v_target_now = output_v_target_mpc
    self.output_should_stop = output_should_stop_mpc
    self.plan_source = self.mpc.source

    # 좌회전 대기 중 RES 출발: 모델이 좌회전 신호를 정지로 보면 ECM만 활성되고 롱컨은 정지에 머물러 Cruise Fault가 나므로,
    # 출발하는 짧은 구간만 모델 후보를 빼고 운전자 지시를 따른다 (앞차 대응은 MPC가 계속 한다)
    driver_start = carrot.driver_start_count > 0 and v_ego < DRIVER_START_MAX_SPEED

    if (self.auto_speed and not driver_start) or self.mpc.mode != 'acc':
      if output_a_target_e2e < output_a_target:
        output_a_target = output_a_target_e2e
        self.plan_source = 'e2e'
      output_v_target_now = min(output_v_target_mpc, output_v_target_now_e2e)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc

    # 좌회전 대기 중: 지나가는 차가 앞차로 잡히면 MPC가 남은 거리를 보고 정지를 풀 수 있어 정지를 고정한다
    if carrot.waiting_driver_start:
      output_a_target = min(output_a_target, 0.0)
      self.output_should_stop = True

    # Kans: 강제감속(운전자 무응답/소프트 해제) - 캐롯 MPC는 carrot.v_cruise를 쓰므로 별도 후보로 넣는다
    if force_slow_decel:
      self.a_force_decel = get_cruise_accel(0.0, self.v_desired_filter.x, self.a_force_decel, self.output_a_target, self.dt, A_FORCE_DECEL_MIN)
      if self.a_force_decel < output_a_target:
        output_a_target = self.a_force_decel
        self.plan_source = 'cruise'
      self.output_should_stop = self.output_should_stop or should_stop(v_ego, self.a_force_decel)
    else:
      self.a_force_decel = output_a_target

    # Kans: MPC가 아닌 후보가 선택되면 다음 MPC를 실제 출력 가속도에서 시작시켜, 후보가 바뀔 때 가속도가 튀지 않게 한다
    if output_a_target < output_a_target_mpc:
      output_a_target = float(np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX))
      self.v_desired_filter.x = max(0.0, self.v_desired_filter.x + self.dt * (output_a_target - self.a_desired) / 2.0)
      self.a_desired = output_a_target

    self.output_a_target = output_a_target
    self.output_v_target_now = output_v_target_now
    self.output_j_target_now = self.j_desired_trajectory[0]

    # Kans: 디버그용 - __init__의 주석 참고.
    if not self.debug_stop and v_ego < 5.0 and output_a_target < -0.1:
      self.debug_stop = True
      self.debug_stop_moving_frames = 0
      self.debug_stop_frame_count = 0
      cloudlog.warning("[long_plan stop-debug] ========== LONG STOP DEBUG START ==========")

    if self.debug_stop:
      self.debug_stop_frame_count += 1
      # Kans: 정지 1회당 최대 20초 동안 ~20Hz로 도는 거라 - swaglog가
      # 한 번의 정지로 ~400줄씩 쏟아지지 않게 ~2Hz로 스로틀링한다.
      if self.debug_stop_frame_count % max(1, int(0.5 / self.dt)) == 0:
        cloudlog.warning(f"[long_plan stop-debug] vEgo={v_ego:.3f} aTarget={output_a_target:.3f} vTargetNow={output_v_target_now:.3f} "
              f"shouldStop={self.output_should_stop} longCtrlState={sm['controlsState'].longControlState} "
              f"mpcMode={self.mpc.mode} mpcSource={self.mpc.source} finalObstacleDist={self.mpc.final_obstacle_distance:.2f} "
              f"xState={carrot.xState} trafficState={carrot.trafficState} "
              f"stopDist={carrot.stop_dist:.1f} carrotVCruise={carrot.v_cruise:.2f} carrotMode={carrot.mode} "
              f"softHold={carrot.soft_hold_active} "
              f"rawCarStateVCruise={sm['carState'].vCruise:.2f} rawVCruiseKph={v_cruise_kph:.2f} "
              f"plannerVCruiseKph={self.v_cruise_kph:.2f} plannerVCruiseMs={v_cruise:.2f} "
              f"leadPresent={sm['radarState'].leadOne.present} leadDRel={sm['radarState'].leadOne.dRel:.1f} "
              f"leadVLead={sm['radarState'].leadOne.vLead:.2f} "
              f"carrotManAlive={carrot.carrotManAlive} carrotManDesiredSpeed={carrot.carrotManDesiredSpeed:.1f} "
              f"carrotManDesiredSource={carrot.carrotManDesiredSource}")

      if v_ego > 2.0:
        self.debug_stop_moving_frames += 1
      else:
        self.debug_stop_moving_frames = 0

      if self.debug_stop_moving_frames > int(2.0 / self.dt) or self.debug_stop_frame_count > int(20.0 / self.dt):
        cloudlog.warning("[long_plan stop-debug] ========== LONG STOP DEBUG END ==========")
        self.debug_stop = False

  def publish(self, sm, pm, carrot):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.plan_source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.vTargetNow = float(self.output_v_target_now)
    longitudinalPlan.jTargetNow = float(self.output_j_target_now)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    longitudinalPlan.xState = carrot.xState.value
    longitudinalPlan.trafficState = carrot.trafficState.value
    longitudinalPlan.cruiseTarget = self.v_cruise_kph
    longitudinalPlan.tFollow = float(self.mpc.t_follow)
    longitudinalPlan.desiredDistance = float(self.mpc.desired_distance)
    longitudinalPlan.events = carrot.events.to_msg()
    longitudinalPlan.myDrivingMode = carrot.myDrivingMode.value

    pm.send('longitudinalPlan', plan_send)
