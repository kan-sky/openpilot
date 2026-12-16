from __future__ import annotations

RAW_CORE_SERVICES: tuple[str, ...] = (
  "selfdriveState",
  "carState",
  "controlsState",
  "longitudinalPlan",
  "liveCalibration",
  "modelV2",
  "roadCameraState",
  "deviceState",
)

RAW_OPTIONAL_SERVICES: tuple[str, ...] = (
  "radarState",
  "carrotMan",
  "gpsLocationExternal",
  "lateralPlan",
  "liveDelay",
  "liveTorqueParameters",
  "liveParameters",
  "navInstructionCarrot",
  "peripheralState",
  "wideRoadCameraState",
  "carControl",
)

# 웹에서 쓰는 이름 -> 실제 cereal 서비스 이름
CEREAL_SERVICE_NAMES: dict[str, str] = {
  "liveCalibration": "extrinsicsCalibration",
  "roadCameraState": "narrowRoadCameraState",
  "liveDelay": "lateralDelay",
  "liveTorqueParameters": "lateralTorqueParameters",
  "liveParameters": "vehicleParameters",
}


def cereal_service_name(service: str) -> str:
  return CEREAL_SERVICE_NAMES.get(service, service)


DEFAULT_RAW_SERVICES: tuple[str, ...] = RAW_CORE_SERVICES + RAW_OPTIONAL_SERVICES


def raw_services() -> tuple[str, ...]:
  return DEFAULT_RAW_SERVICES


def is_supported_raw_service(service: str) -> bool:
  return service in DEFAULT_RAW_SERVICES
