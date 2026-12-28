import math
import numpy as np
from openpilot.common.params import Params
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs, ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.gm import gmcan
from opendbc.car.gm.auto_resume import GMAutoResume
from opendbc.car.gm.auto_hold import GMAutoHold
from opendbc.car.gm.auto_blinker import GMAutoBlinker
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.ordinary_cc import ButtonCadence, PhysicalObservation, button_request as cc_button_request
from opendbc.car.gm.values import CAR, DBC, CanBus, CarControllerParams, CruiseButtons, EV_CAR, GMFlags
from opendbc.car.interfaces import CarControllerBase

VisualAlert = structs.CarControl.HUDControl.VisualAlert
GearShifter = structs.CarState.GearShifter
NetworkLocation = structs.CarParams.NetworkLocation
LongCtrlState = structs.CarControl.Actuators.LongControlState

# Camera cancels up to 0.1s after brake is pressed, ECM allows 0.5s
CAMERA_CANCEL_DELAY_FRAMES = 10
# Enforce a minimum interval between steering messages to avoid a fault
MIN_STEER_MSG_INTERVAL_MS = 15

# Kans: 경사(피치)보상 상수
PITCH_DEADZONE = 0.01 # [radians] 0.01 ≈ 1% 경사, 이하 무시
BRAKE_PITCH_FACTOR_BP = [5., 10.] # [m/s] 저속에서는 브레이크측 경사보상을 서서히 제거 (계획 감속 그대로)
BRAKE_PITCH_FACTOR_V = [0., 1.] # [0~1 배율]; 건드리지 말 것


def apply_deadzone(error, deadzone):
  # Kans: 데드존 밖의 값만 남김 (drive_helpers.apply_deadzone와 동일)
  if error > deadzone:
    error -= deadzone
  elif error < - deadzone:
    error += deadzone
  else:
    error = 0.
  return error


# Kans: panda gm.h GM_STEERING_LIMITS의 max_rate_up/max_rate_down
PANDA_STEER_RATE_UP = 20
PANDA_STEER_RATE_DOWN = 25


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.start_time = 0.
    self.apply_torque_last = 0
    self.apply_gas = 0
    self.apply_brake = 0
    self.last_steer_frame = 0
    self.last_button_frame = 0
    self.cancel_counter = 0

    self.lka_steering_cmd_counter = 0
    self.lka_icon_status_last = (False, False)

    self.params = CarControllerParams(self.CP)
    self.params_ = Params()

    # Kans: 조향 한계 실시간 튜닝 (CustomSteerMax/DeltaUp/DeltaDown, 차선변경 중 LC값)
    self.steerMaxOrg = self.params.STEER_MAX
    self.steerDeltaUpOrg = self.steerDeltaUp = self.steerDeltaUpLC = self.params.STEER_DELTA_UP
    self.steerDeltaDownOrg = self.steerDeltaDown = self.steerDeltaDownLC = self.params.STEER_DELTA_DOWN

    # Kans: 롱피치(경사보상) / EV 리젠·브레이크 경계표 - 파라미터 LongPitch, EVTable
    self.long_pitch = self.params_.get_bool("LongPitch")
    self.use_ev_tables = self.params_.get_bool("EVTable")
    self.pitch = FirstOrderFilter(0., 0.09 * 4, DT_CTRL * 4)  # 25Hz로 갱신
    self.accel_g = 0.0

    # Kans hook: 오토리쥼 모듈
    self.auto_resume = GMAutoResume(self.CP, self.params)
    self.auto_hold = GMAutoHold()  # Kans hook: 오토홀드 모듈
    self.auto_blinker = GMAutoBlinker(self.CP)  # Kans hook: 외부 깜빡이 모듈
    self.btn_rc_pt = -1
    self.btn_rc_cam = -1

    # 순정 CC 버튼 롱 상태
    self.cc_long = bool(self.CP.flags & GMFlags.CC_LONG)
    self.cc_cadence = ButtonCadence(self.CP.carFingerprint == CAR.CADILLAC_XT4_CC)
    self.cc_metric = False
    self.cc_prev_enabled = False
    self.cc_cancel_pending = False
    self.cc_last_cancel_frame = 0
    self.cc_consumed_source_ns = 0
    self.apply_speed = 0

    self.packer_pt = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.packer_obj = CANPacker(DBC[self.CP.carFingerprint][Bus.radar])
    self.packer_ch = CANPacker(DBC[self.CP.carFingerprint][Bus.chassis])

  def update(self, CC, CS, now_nanos):
    # Kans: 0.5초마다 조향 한계 파라미터 반영 (0 이하면 기본값). STEER_MAX는 panda 한계(300)를 넘지 않게 제한
    if self.frame % 50 == 0:
      steerMax = self.params_.get_int("CustomSteerMax")
      steerDeltaUp = self.params_.get_int("CustomSteerDeltaUp")
      steerDeltaDown = self.params_.get_int("CustomSteerDeltaDown")
      steerDeltaUpLC = self.params_.get_int("CustomSteerDeltaUpLC")
      steerDeltaDownLC = self.params_.get_int("CustomSteerDeltaDownLC")

      # panda gm.h 한계(max_rate_up 20, max_rate_down 25) 안으로 제한 (이 포크 gm.h는 위반 시 차단하지 않으므로 여기서 지킴)
      self.params.STEER_MAX = min(steerMax, self.steerMaxOrg) if steerMax > 0 else self.steerMaxOrg
      self.steerDeltaUp = min(steerDeltaUp, PANDA_STEER_RATE_UP) if steerDeltaUp > 0 else self.steerDeltaUpOrg
      self.steerDeltaDown = min(steerDeltaDown, PANDA_STEER_RATE_DOWN) if steerDeltaDown > 0 else self.steerDeltaDownOrg
      self.steerDeltaUpLC = min(steerDeltaUpLC, PANDA_STEER_RATE_UP) if steerDeltaUpLC > 0 else self.steerDeltaUp
      self.steerDeltaDownLC = min(steerDeltaDownLC, PANDA_STEER_RATE_DOWN) if steerDeltaDownLC > 0 else self.steerDeltaDown

    actuators = CC.actuators
    hud_control = CC.hudControl

    # Kans: 차선변경 중(desire laneChangeLeft/Right = 3/4)에는 LC 변화율 사용
    if hud_control.modelDesire in (3, 4):
      self.params.STEER_DELTA_UP = self.steerDeltaUpLC
      self.params.STEER_DELTA_DOWN = self.steerDeltaDownLC
    else:
      self.params.STEER_DELTA_UP = self.steerDeltaUp
      self.params.STEER_DELTA_DOWN = self.steerDeltaDown
    hud_alert = hud_control.visualAlert
    hud_v_cruise = hud_control.setSpeed
    if hud_v_cruise > 70:
      hud_v_cruise = 0

    # Send CAN commands.
    can_sends = []

    # Steering (Active: 50Hz, inactive: 10Hz)
    steer_step = self.params.STEER_STEP if CC.latActive else self.params.INACTIVE_STEER_STEP

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Also send at 50Hz:
      # - on startup, first few msgs are blocked
      # - until we're in sync with camera so counters align when relay closes, preventing a fault.
      #   openpilot can subtly drift, so this is activated throughout a drive to stay synced
      out_of_sync = self.lka_steering_cmd_counter % 4 != (CS.cam_lka_steering_cmd_counter + 1) % 4
      if CS.loopback_lka_steering_cmd_ts_nanos == 0 or out_of_sync:
        steer_step = self.params.STEER_STEP

    self.lka_steering_cmd_counter += 1 if CS.loopback_lka_steering_cmd_updated else 0

    # Avoid GM EPS faults when transmitting messages too close together: skip this transmit if we
    # received the ASCMLKASteeringCmd loopback confirmation too recently
    last_lka_steer_msg_ms = (now_nanos - CS.loopback_lka_steering_cmd_ts_nanos) * 1e-6
    if (self.frame - self.last_steer_frame) >= steer_step and last_lka_steer_msg_ms > MIN_STEER_MSG_INTERVAL_MS:
      # Initialize ASCMLKASteeringCmd counter using the camera until we get a msg on the bus
      if CS.loopback_lka_steering_cmd_ts_nanos == 0:
        self.lka_steering_cmd_counter = CS.pt_lka_steering_cmd_counter + 1

      if CC.latActive:
        new_torque = int(round(actuators.torque * self.params.STEER_MAX))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)
      else:
        apply_torque = 0

      self.last_steer_frame = self.frame
      self.apply_torque_last = apply_torque
      idx = self.lka_steering_cmd_counter % 4
      can_sends.append(gmcan.create_steering_control(self.packer_pt, CanBus.POWERTRAIN, apply_torque, idx, CC.latActive))

    # Kans hook: 오파가 스스로 차선을 바꾸거나 회전할 때 외부 깜빡이 (auto_blinker.py)
    can_sends += self.auto_blinker.update(CC, CS, self.frame)

    if self.cc_long:
      # 순정 CC: 가스/브레이크 없이 0x1E1 버튼으로 순정 크루즈 설정속도를 조절
      self.update_cc_buttons(CC, CS, now_nanos, hud_v_cruise, can_sends)

    elif self.CP.openpilotLongitudinalControl:
      # Kans hook: 오토홀드 브레이크 조건은 매 프레임 추적 (리젠패들 짧은 조작도 safety와 같게 반영)
      self.auto_hold.update_brake(CC, CS, now_nanos, self.apply_brake)

      # Gas/regen, brakes, and UI commands - all at 25Hz
      if self.frame % 4 == 0:
        stopping = actuators.longControlState == LongCtrlState.stopping

        # Kans: 파라미터는 1초마다 갱신
        if self.frame % 100 == 0:
          self.long_pitch = self.params_.get_bool("LongPitch")
          self.use_ev_tables = self.params_.get_bool("EVTable")

        # Kans: 롱피치 - 오르막(+)/내리막(-) 중력성분을 가스측에 더해 PID 적분항 부담을 덜어줌
        accel = brake_accel = actuators.accel
        if self.long_pitch and len(CC.orientationNED) == 3:
          self.pitch.update(CC.orientationNED[1])
          self.accel_g = ACCELERATION_DUE_TO_GRAVITY * apply_deadzone(self.pitch.x, PITCH_DEADZONE)
          accel += self.accel_g
          brake_accel = actuators.accel + self.accel_g * np.interp(CS.out.vEgo, BRAKE_PITCH_FACTOR_BP, BRAKE_PITCH_FACTOR_V)

        if not CC.longActive:
          # ASCM sends max regen when not enabled
          self.apply_gas = self.params.INACTIVE_REGEN
          self.apply_brake = 0
        else:
          # Kans: EV는 속도별 리젠/브레이크 경계 사용
          if self.CP.carFingerprint in EV_CAR and self.use_ev_tables:
            self.params.update_ev_gas_brake_threshold(CS.out.vEgo)
            gas_bp, brake_bp = self.params.EV_GAS_LOOKUP_BP, self.params.EV_BRAKE_LOOKUP_BP
          else:
            gas_bp, brake_bp = self.params.GAS_LOOKUP_BP, self.params.BRAKE_LOOKUP_BP
          self.apply_gas = float(np.interp(accel, gas_bp, self.params.GAS_LOOKUP_V))
          self.apply_brake = int(round(np.interp(brake_accel, brake_bp, self.params.BRAKE_LOOKUP_V)))
          # Don't allow any gas above inactive regen while stopping
          # FIXME: brakes aren't applied immediately when enabling at a stop
          if stopping:
            self.apply_gas = self.params.INACTIVE_REGEN

        idx = (self.frame // 4) % 4

        at_full_stop = CC.longActive and CS.out.standstill

        near_stop = CC.longActive and (abs(CS.out.vEgo) < self.params.NEAR_STOP_BRAKE_PHASE)
        friction_brake_bus = CanBus.CHASSIS
        # GM Camera exceptions
        # TODO: can we always check the longControlState?
        if self.CP.networkLocation == NetworkLocation.fwdCamera:
          at_full_stop = at_full_stop and stopping
          friction_brake_bus = CanBus.POWERTRAIN

        # Kans hook: 오토홀드
        auto_hold_cmd = self.auto_hold.update(CC, CS, self.frame)

        # Kans hook: 오토리쥼/오토크루즈 (auto_resume.py)
        send_gas, self.apply_brake, at_full_stop, acc_engaged = self.auto_resume.update(
          CC, CS, self.frame, self.apply_gas, self.apply_brake, at_full_stop, lambda btn: self.send_btn(CS, can_sends, btn))

        # GasRegenCmdActive needs to be 1 to avoid cruise faults. It describes the ACC state, not actuation
        can_sends.append(gmcan.create_gas_regen_command(self.packer_pt, CanBus.POWERTRAIN, send_gas, idx, acc_engaged, at_full_stop))
        if auto_hold_cmd:
          # Kans hook: 오토홀드 브레이크
          # safety 홀드 조건(3초 주행 후 무장, 메인 ON, 리젠 쿨다운 등)을 못 채우면 브레이크 0(해제)으로 송신
          hold_brake = self.auto_hold.hold_brake or 0
          hold_near_stop = CS.out.vEgo < self.params.NEAR_STOP_BRAKE_PHASE
          can_sends.append(gmcan.create_friction_brake_command(self.packer_ch, friction_brake_bus, hold_brake, idx, False, hold_near_stop, False,
                                                               self.CP, auto_hold=hold_brake > 0))
          CS.autoHoldActivated = True
        else:
          can_sends.append(gmcan.create_friction_brake_command(self.packer_ch, friction_brake_bus, self.apply_brake,
                                                               idx, CC.enabled, near_stop, at_full_stop, self.CP))
          CS.autoHoldActivated = False

        # Send dashboard UI commands (ACC status)
        send_fcw = hud_alert == VisualAlert.fcw
        can_sends.append(gmcan.create_acc_dashboard_command(self.packer_pt, CanBus.POWERTRAIN, CC.enabled,
                                                            hud_v_cruise * CV.MS_TO_KPH, hud_control, send_fcw))

      # Radar needs to know current speed and yaw rate (50hz),
      # and that ADAS is alive (10hz)
      if not self.CP.radarUnavailable:
        tt = self.frame * DT_CTRL
        time_and_headlights_step = 10
        if self.frame % time_and_headlights_step == 0:
          idx = (self.frame // time_and_headlights_step) % 4
          can_sends.append(gmcan.create_adas_time_status(CanBus.OBSTACLE, int((tt - self.start_time) * 60), idx))
          can_sends.append(gmcan.create_adas_headlights_status(self.packer_obj, CanBus.OBSTACLE))

        speed_and_accelerometer_step = 2
        if self.frame % speed_and_accelerometer_step == 0:
          idx = (self.frame // speed_and_accelerometer_step) % 4
          can_sends.append(gmcan.create_adas_steering_status(CanBus.OBSTACLE, idx))
          can_sends.append(gmcan.create_adas_accelerometer_speed_status(CanBus.OBSTACLE, abs(CS.out.vEgo), idx))

      if self.CP.networkLocation == NetworkLocation.gateway and self.frame % self.params.ADAS_KEEPALIVE_STEP == 0:
        can_sends += gmcan.create_adas_keepalive(CanBus.POWERTRAIN)

    else:
      # While car is braking, cancel button causes ECM to enter a soft disable state with a fault status.
      # A delayed cancellation allows camera to cancel and avoids a fault when user depresses brake quickly
      self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

      # Kans: 오토크루즈 '진입시도'중엔 CANCEL 송신금지
      auto_cruise_trying = (CS.out.activateCruise and not CS.out.cruiseState.enabled)

      # Stock longitudinal, integrated at camera
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
        if self.cancel_counter > CAMERA_CANCEL_DELAY_FRAMES and (not auto_cruise_trying):
          self.last_button_frame = self.frame
          can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.CAMERA, CS.buttons_counter, CruiseButtons.CANCEL))

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Silence "Take Steering" alert sent by camera, forward PSCMStatus with HandsOffSWlDetectionStatus=1
      if self.frame % 10 == 0:
        can_sends.append(gmcan.create_pscm_status(self.packer_pt, CanBus.CAMERA, CS.pscm_status))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.gas = self.apply_gas
    new_actuators.brake = self.apply_brake

    self.frame += 1
    return new_actuators, can_sends

  def update_cc_buttons(self, CC, CS, now_nanos, hud_v_cruise, can_sends):
    # 버튼 1회 송신에 실제 BCM 중립 프레임 1개(크레딧)를 소모. 카운터는 관측값 + 1 (safety와 같은 규칙)
    physical = CS.cc_physical
    observed = isinstance(physical, PhysicalObservation)
    cruise = CS.out.cruiseState
    forward_gear = CS.out.gearShifter in (GearShifter.drive, GearShifter.low)
    credit_ns = physical.button_credit_ns if observed else 0
    credit_ready = credit_ns > 0 and credit_ns != self.cc_consumed_source_ns

    # 오파 해제 순간 순정 CC가 켜져 있으면 CANCEL로 같이 끈다
    if self.cc_prev_enabled and not CC.enabled and cruise.enabled:
      self.cc_cancel_pending = True
    if CC.enabled or not cruise.enabled or not cruise.available:
      self.cc_cancel_pending = False
    self.cc_prev_enabled = bool(CC.enabled)

    cancel_ready = (observed and physical.sources_current(now_nanos) and physical.neutral_button and
                    CS.out.canValid and not CS.out.canTimeout and cruise.available and cruise.enabled)
    cancel_sent = False
    if (self.cc_cancel_pending and cancel_ready and (self.frame - self.cc_last_cancel_frame) * DT_CTRL > .04 and
        credit_ready and self.cc_cadence.can_send(self.frame, CruiseButtons.CANCEL)):
      can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.CANCEL))
      self.cc_cadence.note_sent(self.frame, CruiseButtons.CANCEL)
      self.cc_last_cancel_frame = self.frame
      self.cc_consumed_source_ns = credit_ns
      self.cc_cancel_pending = False
      cancel_sent = True

    ready = (observed and physical.current(now_nanos) and CS.out.canValid and not CS.out.canTimeout and
             cruise.available and cruise.enabled and forward_gear and CS.out.vEgo >= self.CP.minEnableSpeed and
             not CS.out.brakePressed and not CS.out.gasPressed and not CS.out.regenBraking)
    # 가스로 순정 설정속도보다 빨리 달리는 중이면 SET으로 현재 속도를 새 설정속도로 (0.52초 간격)
    gas_set_ready = (observed and physical.current(now_nanos) and CS.out.canValid and not CS.out.canTimeout and
                     cruise.available and cruise.enabled and forward_gear and CS.out.vEgo >= self.CP.minEnableSpeed and
                     CC.enabled and CS.out.gasPressed and not CS.out.brakePressed and not CS.out.regenBraking and
                     self.frame % 52 == 0 and
                     all(math.isfinite(value) for value in (cruise.speed, CS.out.vEgo, hud_v_cruise)) and
                     cruise.speed < CS.out.vEgo < hud_v_cruise and credit_ready and
                     self.cc_cadence.can_send(self.frame, CruiseButtons.DECEL_SET))
    if cancel_sent:
      pass
    elif gas_set_ready:
      can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.DECEL_SET))
      self.cc_cadence.note_sent(self.frame, CruiseButtons.DECEL_SET)
      self.cc_consumed_source_ns = credit_ns
    elif not ready or not CC.longActive:
      self.cc_cadence.reset_burst()
      self.cc_cadence.last_frame = self.frame
    elif self.frame % 4 == 0 or self.CP.carFingerprint == CAR.CADILLAC_XT4_CC:
      button, rate, self.apply_speed = cc_button_request(CS.out.vEgo, cruise.speed, CC.actuators.accel,
                                                         self.CP.minEnableSpeed, self.cc_metric)
      if credit_ready and self.cc_cadence.ready(self.frame, CS.buttons_counter, button, rate):
        self.cc_consumed_source_ns = credit_ns
        can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, button))

    # ASCM 자리 keepalive (0x409/0x40A, 전부 0)
    keepalive_step = 100 if self.CP.carFingerprint == CAR.CHEVROLET_MALIBU_CC else 200
    if self.frame % keepalive_step == 0:
      can_sends += gmcan.create_adas_keepalive(CanBus.POWERTRAIN)

  # Kans: 버튼 송신 (첫 송신때만 BCM 카운터를 읽고 이후 자체 증가)
  def send_btn(self, CS, can_sends, cruise_btn, bus=None):
    if bus is None:
      bus = self.auto_resume.button_bus()

    if bus == CanBus.CAMERA:
      if self.btn_rc_cam < 0:
        self.btn_rc_cam = int(CS.buttons_counter) & 0x3
      self.btn_rc_cam = (self.btn_rc_cam + 1) & 0x3
      rc = self.btn_rc_cam
    elif bus == CanBus.POWERTRAIN:
      if self.btn_rc_pt < 0:
        self.btn_rc_pt = int(CS.buttons_counter) & 0x3
      self.btn_rc_pt = (self.btn_rc_pt + 1) & 0x3
      rc = self.btn_rc_pt
    else:
      raise ValueError(f"Unsupported bus: {bus}")
    can_sends.append(gmcan.create_buttons(self.packer_pt, bus, rc, cruise_btn))
