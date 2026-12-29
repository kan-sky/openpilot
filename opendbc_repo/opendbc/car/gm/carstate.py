import copy
import time
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gm.values import DBC, CanBus, AccState, CruiseButtons, STEER_THRESHOLD, SDGM_CAR, ALT_ACCS, GMFlags, GMSafetyFlags, EV_CAR
from opendbc.car.gm.ordinary_cc import PhysicalObservation

ButtonType = structs.CarState.ButtonEvent.Type
TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation

STANDSTILL_THRESHOLD = 10 * 0.0311
# Kans: Volt EBCM 브레이크 페달 센서(0xF1) 밟힘 임계값 - gm.h와 동일
VOLT_EBCM_BRAKE_PRESSED_THRESHOLD = 6

BUTTONS_DICT = {CruiseButtons.RES_ACCEL: ButtonType.accelCruise, CruiseButtons.DECEL_SET: ButtonType.decelCruise,
                CruiseButtons.MAIN: ButtonType.mainCruise, CruiseButtons.CANCEL: ButtonType.cancel}


BSM_BRIDGE_DBC = 'gm_global_a_lowspeed'
BSM_BRIDGE_TIMEOUT_FRAMES = 50  # 100 Hz 기준 0.5초


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["ECMPRDNL2"]["PRNDL2"]
    self.cluster_speed_hyst_gap = CV.KPH_TO_MS / 2.
    self.cluster_min_speed = CV.KPH_TO_MS / 2.

    self.loopback_lka_steering_cmd_updated = False
    self.loopback_lka_steering_cmd_ts_nanos = 0
    self.pt_lka_steering_cmd_counter = 0
    self.cam_lka_steering_cmd_counter = 0
    self.buttons_counter = 0
    self.buttons_frame_fresh = False

    # Kans: autoHold
    self.autoHold = True
    self.autoHoldActive = False
    self.autoHoldActivated = False
    # Kans: 오토홀드 브레이크용 물리 입력 (safety gm_auto_hold.h와 같은 메시지/조건)
    self.hold_brake_supported = bool(CP.safetyConfigs[0].safetyParam & GMSafetyFlags.AUTO_HOLD)
    self.hold_sources: tuple[int, ...] = ()
    self.hold_forward = False
    self.hold_moving = False
    self.hold_wheel_ns = 0
    self.hold_unavailable = True

    self.distance_button = 0
    self.lfa_button = None  # Kans: 현대 LFA 버튼과 같은 역할 (GM DBC: ASCMSteeringButton.LKAButton, 토글 상태값)

    # Kans: accFault delay
    self.startup_time = time.monotonic()
    self._acc_faulted_last = False
    # ECM이 SET 요청을 받아들였는지 (0x1C4 byte1 bit4). 오토크루즈 진입 후 0.5초 안에 안 켜지면 ECM이 FAULTED로 전환
    self.cruise_set_accepted = False

    # Kans: 외부 GMLAN 브리지가 bus 1로 10 Hz 재전송하는 사이드미러 BSM. 마지막 수신 후 지난 프레임 수
    self.bsm_bridge_age = BSM_BRIDGE_TIMEOUT_FRAMES

    # Kans: 외부 깜빡이 (auto_blinker.py가 응답을 보고 상태를 채운다)
    self.bcm_blinker_reply = False
    self.auto_blinker_status = 0

    # 순정 CC 버튼 롱: 실제 BCM 중립 버튼 프레임 1개당 버튼 1회 송신 크레딧 (safety gm_cc_credit과 같은 규칙)
    self.cc_long = bool(CP.flags & GMFlags.CC_LONG)
    self.cc_button_counter = None
    self.cc_button_source_ns = 0
    self.cc_button_credit_ns = 0
    self.cc_physical = None

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    # 순정 CC 차량은 버튼이 아니라 순정 크루즈 상태(ECMCruiseControl)로 체결
    if not self.CP.pcmCruise and not self.cc_long:
      for b in buttonEvents:
        # The ECM allows enabling on falling edge of set, but only rising edge of resume
        if (b.type == ButtonType.accelCruise and b.pressed) or \
          (b.type == ButtonType.decelCruise and not b.pressed):
          return True
    return False

  def update(self, can_parsers) -> structs.CarState:
    pt_cp = can_parsers[Bus.pt]
    cam_cp = can_parsers[Bus.cam]
    loopback_cp = can_parsers[Bus.loopback]

    ret = structs.CarState()

    prev_cruise_buttons = self.cruise_buttons
    prev_distance_button = self.distance_button
    prev_lfa_button = self.lfa_button
    self.cruise_buttons = pt_cp.vl["ASCMSteeringButton"]["ACCButtons"]
    self.distance_button = pt_cp.vl["ASCMSteeringButton"]["DistanceButton"]
    self.lfa_button = pt_cp.vl["ASCMSteeringButton"]["LKAButton"]  # Kans: LKA 버튼 → 캐럿 LFA 버튼으로 사용
    self.buttons_counter = pt_cp.vl["ASCMSteeringButton"]["RollingCounter"]
    # 이번 주기에 BCM 버튼 프레임(0x1E1, 약 30ms 주기)이 새로 들어왔는지. 직후에 보낸 버튼만 다음 BCM 프레임에 덮이지 않는다
    self.buttons_frame_fresh = len(pt_cp.vl_all["ASCMSteeringButton"]["RollingCounter"]) > 0
    self.pscm_status = copy.copy(pt_cp.vl["PSCMStatus"])

    if self.cc_long:
      self.update_cc_observation(pt_cp)

    # Variables used for avoiding LKAS faults
    self.loopback_lka_steering_cmd_updated = len(loopback_cp.vl_all["ASCMLKASteeringCmd"]["RollingCounter"]) > 0
    if self.loopback_lka_steering_cmd_updated:
      self.loopback_lka_steering_cmd_ts_nanos = loopback_cp.ts_nanos["ASCMLKASteeringCmd"]["RollingCounter"]
    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      self.pt_lka_steering_cmd_counter = pt_cp.vl["ASCMLKASteeringCmd"]["RollingCounter"]
      self.cam_lka_steering_cmd_counter = cam_cp.vl["ASCMLKASteeringCmd"]["RollingCounter"]

    # This is to avoid a fault where you engage while still moving backwards after shifting to D.
    # An Equinox has been seen with an unsupported status (3), so only check if either wheel is in reverse (2)
    left_whl_sign = -1 if pt_cp.vl["EBCMWheelSpdRear"]["RLWheelDir"] == 2 else 1
    right_whl_sign = -1 if pt_cp.vl["EBCMWheelSpdRear"]["RRWheelDir"] == 2 else 1
    self.parse_wheel_speeds(ret,
      left_whl_sign * pt_cp.vl["EBCMWheelSpdFront"]["FLWheelSpd"],
      right_whl_sign * pt_cp.vl["EBCMWheelSpdFront"]["FRWheelSpd"],
      left_whl_sign * pt_cp.vl["EBCMWheelSpdRear"]["RLWheelSpd"],
      right_whl_sign * pt_cp.vl["EBCMWheelSpdRear"]["RRWheelSpd"],
    )
    # sample rear wheel speeds to match the safety which only uses the rear CAN message
    # standstill=True if ECM allows engagement with brake
    ret.standstill = abs(pt_cp.vl["EBCMWheelSpdRear"]["RLWheelSpd"]) <= STANDSTILL_THRESHOLD and \
                     abs(pt_cp.vl["EBCMWheelSpdRear"]["RRWheelSpd"]) <= STANDSTILL_THRESHOLD

    if pt_cp.vl["ECMPRDNL2"]["ManualMode"] == 1:
      ret.gearShifter = self.parse_gear_shifter("T")
    else:
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(pt_cp.vl["ECMPRDNL2"]["PRNDL2"], None))

    # Kans: 브레이크 페달 위치
    if self.CP.flags & GMFlags.NO_ACCELERATOR_POS_MSG.value:
      ret.brake = pt_cp.vl["EBCMBrakePedalPosition"]["BrakePedalPosition"] / 0xd0
    else:
      ret.brake = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"]

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      ret.brakePressed = pt_cp.vl["ECMEngineStatus"]["BrakePressed"] != 0
    else:
      # Some Volt 2016-17 have loose brake pedal push rod retainers which causes the ECM to believe
      # that the brake is being intermittently pressed without user interaction.
      # To avoid a cruise fault we need to use a conservative brake position threshold
      # https://static.nhtsa.gov/odi/tsbs/2017/MC-10137629-9999.pdf
      if self.CP.carFingerprint in EV_CAR:
        # Kans: ASCM EV(Volt)는 EBCM 브레이크 페달 센서(0xF1)로 판정
        # safety/modes/gm.h의 (gm_hw == GM_ASCM) && gm_ev 분기(data[1] >= 6)와 반드시 일치
        ret.brakePressed = pt_cp.vl["EBCMBrakePedalPosition"]["BrakePedalPosition"] >= VOLT_EBCM_BRAKE_PRESSED_THRESHOLD
      else:
        ret.brakePressed = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"] >= 8

    # Regen braking is braking
    if self.CP.transmissionType == TransmissionType.direct:
      ret.regenBraking = pt_cp.vl["EBCMRegenPaddle"]["RegenPaddle"] != 0

    # Kans: 가스페달 위치 (캐럿 크루즈 가스톡 판정용)
    ret.gas = pt_cp.vl["AcceleratorPedal2"]["AcceleratorPedal2"] / 254.
    ret.gasPressed = ret.gas > 1e-5

    ret.steeringAngleDeg = pt_cp.vl["PSCMSteeringAngle"]["SteeringWheelAngle"]
    ret.steeringRateDeg = pt_cp.vl["PSCMSteeringAngle"]["SteeringWheelRate"]
    ret.steeringTorque = pt_cp.vl["PSCMStatus"]["LKADriverAppldTrq"]
    ret.steeringTorqueEps = pt_cp.vl["PSCMStatus"]["LKATorqueDelivered"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD

    # 0 inactive, 1 active, 2 temporarily limited, 3 failed
    self.lkas_status = pt_cp.vl["PSCMStatus"]["LKATorqueDeliveredStatus"]
    ret.steerFaultTemporary = self.lkas_status == 2
    ret.steerFaultPermanent = self.lkas_status == 3

    # 1 - open, 0 - closed
    ret.doorOpen = (pt_cp.vl["BCMDoorBeltStatus"]["FrontLeftDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["FrontRightDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["RearLeftDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["RearRightDoor"] == 1)

    # 1 - latched
    ret.seatbeltUnlatched = pt_cp.vl["BCMDoorBeltStatus"]["LeftSeatBelt"] == 0
    ret.leftBlinker = pt_cp.vl["BCMTurnSignals"]["TurnSignals"] == 1
    ret.rightBlinker = pt_cp.vl["BCMTurnSignals"]["TurnSignals"] == 2

    ret.parkingBrake = pt_cp.vl["BCMGeneralPlatformStatus"]["ParkBrakeSwActive"] == 1
    # Kans:
    ecu_cruise_main = pt_cp.vl["ECMEngineStatus"]["CruiseMainOn"] != 0
    ret.cruiseState.available = ecu_cruise_main
    self.cruiseMain_on = ret.cruiseState.available
    ret.espDisabled = pt_cp.vl["ESPStatus"]["TractionControlOn"] != 1

    # Kans: 부팅초기 레이더/ACC 웜업 중 Cruise FAULT 무시
    cruise_faulted = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.FAULTED
    friction_brake_unavailable = pt_cp.vl["EBCMFrictionBrakeStatus"]["FrictionBrakeUnavailable"] == 1
    if self.hold_brake_supported:
      # 브레이크 출처는 safety와 같게: EV=0xF1, 내연기관=0xBE
      if self.CP.carFingerprint in EV_CAR:
        hold_brake_src = ("EBCMBrakePedalPosition", "BrakePedalPosition")
      else:
        hold_brake_src = ("ECMAcceleratorPos", "BrakePedalPos")
      hold_names = (("ECMEngineStatus", "CruiseMainOn"), ("ECMPRDNL2", "PRNDL2"), hold_brake_src,
                    ("AcceleratorPedal2", "CruiseState"), ("EBCMWheelSpdRear", "RLWheelSpd"),
                    ("EBCMFrictionBrakeStatus", "FrictionBrakeUnavailable"))
      if self.CP.transmissionType == TransmissionType.direct:
        hold_names += (("EBCMRegenPaddle", "RegenPaddle"),)
      self.hold_sources = tuple(pt_cp.ts_nanos[name][signal] for name, signal in hold_names)
      gear = pt_cp.vl["ECMPRDNL2"]["PRNDL2"]
      self.hold_forward = gear in (4, 6) or (4 <= gear <= 7 and pt_cp.vl["ECMPRDNL2"]["ManualMode"] == 1)
      # 0.1 m/s 초과 (원시단위 12 이상)
      self.hold_moving = (pt_cp.vl["EBCMWheelSpdRear"]["RLWheelSpd"] >= 12 * 0.0311 and
                          pt_cp.vl["EBCMWheelSpdRear"]["RRWheelSpd"] >= 12 * 0.0311)
      self.hold_wheel_ns = pt_cp.ts_nanos["EBCMWheelSpdRear"]["RLWheelSpd"]
      self.hold_unavailable = friction_brake_unavailable
    startup_fault_ignore = (time.monotonic() - self.startup_time) < 60.0
    ret.accFaulted = ((cruise_faulted and not startup_fault_ignore) or friction_brake_unavailable)
    self._acc_faulted_last = ret.accFaulted
    self.cruise_set_accepted = pt_cp.vl["AcceleratorPedal2"]["CruiseSetAccepted"] == 1

    ret.cruiseState.enabled = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] != AccState.OFF
    ret.cruiseState.standstill = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.STANDSTILL
    if self.cc_long:
      # 순정 CC: AcceleratorPedal2 CruiseState는 ACC 상태라 쓰지 않고 ECMCruiseControl(0x3D1)을 사용
      ret.accFaulted = False
      ret.cruiseState.enabled = pt_cp.vl["ECMCruiseControl"]["CruiseActive"] != 0
      ret.cruiseState.standstill = False
      ret.cruiseState.speed = pt_cp.vl["ECMCruiseControl"]["CruiseSetSpeed"] * CV.KPH_TO_MS
      ret.cruiseState.nonAdaptive = False
    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      if self.CP.carFingerprint not in ALT_ACCS:
        ret.cruiseState.speed = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCSpeedSetpoint"] * CV.KPH_TO_MS
        # This FCW signal only works for SDGM cars. CAM cars send FCW on GMLAN but this bit is always 0 for them
        ret.stockFcw = cam_cp.vl["ASCMActiveCruiseControlStatus"]["FCWAlert"] != 0
        if self.CP.pcmCruise:
          # openpilot controls nonAdaptive when not pcmCruise
          ret.cruiseState.nonAdaptive = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCCruiseState"] not in (2, 3)
      else:
        ret.cruiseState.speed = pt_cp.vl["ECMCruiseControl"]["CruiseSetSpeed"] * CV.KPH_TO_MS

      if self.CP.carFingerprint not in SDGM_CAR:
        ret.stockAeb = cam_cp.vl["AEBCmd"]["AEBCmdActive"] != 0

    # Kans: TPMS 0x52A (계기판과 같은 kPa, 온도 보정 없음). 수신 전에는 0
    tpms = pt_cp.vl["TPMS"]
    ret.tpms.fl = tpms["PRESSURE_FL"]
    ret.tpms.fr = tpms["PRESSURE_FR"]
    ret.tpms.rl = tpms["PRESSURE_RL"]
    ret.tpms.rr = tpms["PRESSURE_RR"]

    # Kans: 외부 깜빡이 명령(0x241 AE 02)에 대한 BCM의 정상 응답은 EE 02
    reply = pt_cp.vl_all["BCMDiagReply"]
    self.bcm_blinker_reply = any(sid == 0xEE and cid == 0x02 for sid, cid in zip(reply["ServiceId"], reply["ControlId"], strict=True))
    ret.autoBlinker = self.auto_blinker_status

    if self.CP.flags & GMFlags.HAS_BSM:
      ret.leftBlindspot = pt_cp.vl["BCMBlindSpotMonitor"]["LeftBSM"] == 1
      ret.rightBlindspot = pt_cp.vl["BCMBlindSpotMonitor"]["RightBSM"] == 1
    else:
      # Kans: Volt는 BSM이 저속 GMLAN(OBD 1번)에만 있어서 외부 브리지가 LeftRadar/RightRadar를
      # bus 1로 10 Hz 재전송한다. 0.5초 넘게 끊기면(브리지 없음/고장) BSM 없음으로 본다
      bsm_cp = can_parsers[Bus.radar]
      if len(bsm_cp.vl_all["LeftRadar"]["BSM_Indicator_Light"]) or len(bsm_cp.vl_all["RightRadar"]["BSM_Indicator_Light"]):
        self.bsm_bridge_age = 0
      else:
        self.bsm_bridge_age = min(self.bsm_bridge_age + 1, BSM_BRIDGE_TIMEOUT_FRAMES)
      if self.bsm_bridge_age < BSM_BRIDGE_TIMEOUT_FRAMES:
        ret.leftBlindspot = bsm_cp.vl["LeftRadar"]["BSM_Indicator_Light"] == 1
        ret.rightBlindspot = bsm_cp.vl["RightRadar"]["BSM_Indicator_Light"] == 1

    # Don't add event if transitioning from INIT, unless it's to an actual button
    button_events = []
    if self.cruise_buttons != CruiseButtons.UNPRESS or prev_cruise_buttons != CruiseButtons.INIT:
      button_events = [
        *create_button_events(self.cruise_buttons, prev_cruise_buttons, BUTTONS_DICT,
                              unpressed_btn=CruiseButtons.UNPRESS),
        *create_button_events(self.distance_button, prev_distance_button,
                              {1: ButtonType.gapAdjustCruise}),
      ]

    # Kans: Volt LKA 버튼은 켜짐/꺼짐이 유지되는 토글 상태값(오파 연결시 기본 1) →
    # 상태가 바뀔 때마다 LFA 버튼 '눌렀다 뗌' 1회로 변환 (Toyota lkas와 같은 방식).
    # 첫 값은 기준값으로만 사용. 눌린 채로 두면 cruise.py가 다른 버튼을 모두 무시함.
    if prev_lfa_button is not None and self.lfa_button != prev_lfa_button:
      button_events += create_button_events(1, 0, {1: ButtonType.lfaButton}) + \
                       create_button_events(0, 1, {1: ButtonType.lfaButton})

    if button_events:
      ret.buttonEvents = button_events

    # Kans: 저속(minSteerSpeed 미만) 조향불가 경고 끔 - 조향 해제는 controlsd에서 그대로 처리
    #if ret.vEgo < self.CP.minSteerSpeed:
    #  ret.lowSpeedAlert = True

    # Kans: autoHold
    self.autoHold = True
    ret.autoHoldActivated = self.autoHoldActivated

    return ret

  def update_cc_observation(self, pt_cp):
    button = pt_cp.vl["ASCMSteeringButton"]
    button_ns = pt_cp.ts_nanos["ASCMSteeringButton"]["RollingCounter"]
    counter = int(button["RollingCounter"])
    neutral = bool(button["ACCButtons"] == CruiseButtons.UNPRESS and button["ACCAlwaysOne"] == 1 and
                   button["DistanceButton"] == 0 and button["LKAButton"] == 0 and button["DriveModeButton"] == 0)
    if button_ns != self.cc_button_source_ns:
      first = self.cc_button_counter is None
      timely = 0 < button_ns - self.cc_button_source_ns <= 100_000_000
      forward = not first and counter == (self.cc_button_counter + 1) % 4
      duplicate = not first and counter == self.cc_button_counter
      if neutral and (first or (timely and forward)):
        self.cc_button_credit_ns = button_ns
      elif not neutral or not timely or not duplicate:
        self.cc_button_credit_ns = 0
      # 같은 카운터가 반복되면 이미 쓴 크레딧을 다시 채우지 않는다
      self.cc_button_counter, self.cc_button_source_ns = counter, button_ns
    source_ns = (
      pt_cp.ts_nanos["ECMCruiseControl"]["CruiseActive"],
      pt_cp.ts_nanos["ASCMSteeringButton"]["RollingCounter"],
      pt_cp.ts_nanos["ECMEngineStatus"]["CruiseMainOn"],
      pt_cp.ts_nanos["ECMAcceleratorPos"]["BrakePedalPos"],
      pt_cp.ts_nanos["ECMPRDNL2"]["PRNDL2"],
      pt_cp.ts_nanos["AcceleratorPedal2"]["AcceleratorPedal2"])
    self.cc_physical = PhysicalObservation(
      pt_cp.ts_nanos["EBCMWheelSpdRear"]["RLWheelSpd"], source_ns, neutral,
      bool(pt_cp.vl["EBCMWheelSpdRear"]["RLWheelDir"] == 1 and pt_cp.vl["EBCMWheelSpdRear"]["RRWheelDir"] == 1),
      self.cc_button_credit_ns)

  @staticmethod
  def get_can_parsers(CP):
    # Kans: TPMS 는 1 Hz 이고 없는 차량도 있어서 수신 여부로 CAN 오류를 내지 않는다
    pt_messages = [
      ("TPMS", float('nan')),
      ("BCMDiagReply", float('nan')),  # 깜빡이 명령을 보냈을 때만 온다
    ]
    if CP.networkLocation == NetworkLocation.fwdCamera:
      pt_messages += [
        ("ASCMLKASteeringCmd", float('nan')),
      ]
    if CP.flags & GMFlags.CC_LONG:
      # 순정 CC 버튼 롱: 소스 수신시각을 첫 프레임부터 추적 (safety 소스와 같은 메시지)
      pt_messages += [
        ("ECMCruiseControl", 10), ("ASCMSteeringButton", 33), ("ECMAcceleratorPos", 80),
        ("ECMPRDNL2", 10), ("AcceleratorPedal2", 33), ("ECMEngineStatus", 100), ("EBCMWheelSpdRear", 20),
      ]

    loopback_messages = [
      ("ASCMLKASteeringCmd", float('nan')),
    ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
      Bus.loopback: CANParser(DBC[CP.carFingerprint][Bus.pt], loopback_messages, 128),
      # Kans: 브리지 BSM (bus 1, 확장 ID). 브리지가 없는 차량도 있어서 수신 여부로 CAN 오류를 내지 않는다
      Bus.radar: CANParser(BSM_BRIDGE_DBC, [("LeftRadar", float('nan')), ("RightRadar", float('nan'))], CanBus.OBSTACLE),
    }
