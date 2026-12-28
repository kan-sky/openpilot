#!/usr/bin/env python3
from collections.abc import Callable, Mapping
from typing import TYPE_CHECKING, cast
import base64
import ctypes
import gc
from functools import cached_property
import os
os.environ['GMMU'] = '0' # for chestnut fast loading, noop for qcom
os.environ.setdefault('AM_POWER_LIMIT', '100')
from tinygrad.device import Buffer, Device
from tinygrad.dtype import DType, dtypes
from tinygrad.engine.jit import CapturedJit
from tinygrad.codegen.compile import lower_and_compile
from tinygrad.tensor import Tensor
from tinygrad.helpers import round_up
from tinygrad.uop.ops import UOp
if TYPE_CHECKING:
  from tinygrad.runtime.ops_amd import AMDDevice
import math
import pickle
import threading
import time
import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.hardware.usb import cable_connected, usb_host_connected
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, should_stop, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_driving_model_data, fill_pose_msg, PublishState
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.helpers import MODELS_DIR, chestnut_present, chestnut_compiled, modeld_pkl_path, load_oob, wait_for_chestnut, NOO_PKL_PATH
from openpilot.selfdrive.navigation.map_input import MapInput

SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3
BIG_MODEL_TIMEOUT = 60

# Kans: K-model Nav 속도 기준(초). 50ms마다 카메라 프레임이 오므로 이보다 느리면 기본 모델(CD210)을 쓴다
NOO_MAX_START_TIME = 0.044
NOO_MAX_RUN_TIME = 0.047
NOO_MAX_FRAME_DROP = 0.008
NOO_BENCH_RUNS = 40


# Kans: 조향 스무딩(LatSmoothSec) - 모델 1초 뒤 횡위치 불확실성(std) 기반 동적 스무딩
# LatSmoothSec=0.08 기준: std 0.15까지 0.08 유지, 0.15~0.30에서 증가, 0.20초에서 고정
def get_lat_smooth_seconds_dynamic(model_output: dict[str, np.ndarray],
                                   base_lat_smooth_seconds: float) -> tuple[float, float, float]:
  if base_lat_smooth_seconds <= 0.0:
    return 0.0, 0.0, 0.0

  try:
    y_std_1s = float(model_output['plan_stds'][0, 10, Plan.POSITION, 1])
  except Exception:
    y_std_1s = 0.0

  max_lat_smooth_seconds = 0.20
  extra_max = max(0.0, max_lat_smooth_seconds - base_lat_smooth_seconds)

  extra_smooth_seconds = float(np.interp(y_std_1s, [0.15, 0.30], [0.0, extra_max]))
  extra_smooth_seconds = float(np.clip(extra_smooth_seconds, 0.0, extra_max))

  dynamic_lat_smooth_seconds = float(np.clip(base_lat_smooth_seconds + extra_smooth_seconds, 0.0, max_lat_smooth_seconds))

  return dynamic_lat_smooth_seconds, y_std_1s, extra_smooth_seconds


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float,
                          lat_smooth_seconds: float = LAT_SMOOTH_SECONDS) -> log.ModelDataV2.Action:
  plan = model_output['plan'][0]
  # Kans: 목표속도(desiredVelocity)는 모델 종류와 관계없이 plan에서 구한다 (플래너 blended 모드에서 사용)
  desired_accel, _, _, desired_velocity_now = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                                                  plan[:,Plan.ACCELERATION][:,0],
                                                                  ModelConstants.T_IDXS,
                                                                  action_t=long_action_t)
  if 'action' not in model_output:
    desired_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                                plan[:,Plan.ORIENTATION_RATE][:,2],
                                                ModelConstants.T_IDXS,
                                                v_ego,
                                                lat_action_t)
  else:
    desired_accel = model_output['action'][0,1]
    desired_curvature = model_output['action'][0,0] / (max(2.5, v_ego))**2
  stop = should_stop(v_ego, desired_accel)
  desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)
  desired_velocity_now = smooth_value(desired_velocity_now, prev_action.desiredVelocity, LONG_SMOOTH_SECONDS)

  applied_lat_smooth_seconds = 0.0
  if lat_smooth_seconds > 0.0:
    # Kans: 곡률별/속도별 스무딩 상한 (큰 곡률·저속일수록 짧게)
    curve_smooth_max = float(np.interp(abs(desired_curvature), [0.0005, 0.0015, 0.0040], [0.13, 0.11, 0.10]))
    speed_smooth_max = float(np.interp(v_ego, [5.0, 15.0, 30.0], [0.08, 0.10, 0.18]))
    applied_lat_smooth_seconds = float(np.clip(min(lat_smooth_seconds, curve_smooth_max, speed_smooth_max), 0.08, 0.18))

  if v_ego > MIN_LAT_CONTROL_SPEED:
    desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, applied_lat_smooth_seconds)
  else:
    desired_curvature = prev_action.desiredCurvature

  # Kans: NaN 보호
  desired_curvature = float(np.nan_to_num(desired_curvature, nan=prev_action.desiredCurvature,
                                          posinf=prev_action.desiredCurvature, neginf=prev_action.desiredCurvature))
  desired_accel = float(np.nan_to_num(desired_accel, nan=prev_action.desiredAcceleration,
                                      posinf=prev_action.desiredAcceleration, neginf=prev_action.desiredAcceleration))
  desired_velocity_now = float(np.nan_to_num(desired_velocity_now, nan=prev_action.desiredVelocity,
                                             posinf=prev_action.desiredVelocity, neginf=prev_action.desiredVelocity))

  return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                desiredAcceleration=float(desired_accel),
                                shouldStop=bool(stop),
                                desiredVelocity=float(desired_velocity_now))


class ChestnutGpuState:
  # GPU metrics require modeld's GPU context
  def __init__(self, pm: PubMaster, big: bool):
    self.pm = pm
    self.big = big
    self.valid = True
    self.sends = 0
    self.metrics = {}

  @cached_property
  def power_limit(self) -> int:
    smu = cast("AMDDevice", Device["AMD"]).iface.dev_impl.smu
    return smu._send_msg(smu.smu_mod.PPSMC_MSG_GetPptLimit, 0, read_back_arg=True, timeout=100)

  def send(self) -> None:
    msg = messaging.new_message('chestnutGpuState')
    state = msg.chestnutGpuState
    self.sends += 1
    if self.big and "AMD" in Device._opened_devices and self.sends % 100 == 1:
      try:
        smu = cast("AMDDevice", Device["AMD"]).iface.dev_impl.smu
        metrics_t = smu.smu_mod.SmuMetricsExternal_t
        smu._send_msg(smu.smu_mod.PPSMC_MSG_TransferTableSmu2Dram, smu.smu_mod.TABLE_SMU_METRICS, timeout=100)
        metrics_buf = bytearray(smu.adev.vram.view(smu.driver_table_paddr, ctypes.sizeof(metrics_t))[:])
        metrics = metrics_t.from_buffer(metrics_buf).SmuMetrics
        self.metrics = {'tempC': metrics.AvgTemperature[smu.smu_mod.TEMP_HOTSPOT],
                        'memoryTempC': metrics.AvgTemperature[smu.smu_mod.TEMP_MEM],
                        'powerDrawW': metrics.AverageSocketPower,
                        'powerLimitW': self.power_limit,
                        'gpuUsagePercent': metrics.AverageGfxActivity,
                        'gpuClockMhz': metrics.AverageGfxclkFrequencyPostDs,
                        'fanSpeedRpm': metrics.AvgFanRpm}
        self.valid = True
      except Exception:
        if self.valid:
          cloudlog.exception("chestnut state read failed")
        self.valid = False
        self.metrics.clear()
    if self.big:
      for k, v in self.metrics.items():
        setattr(state, k, v)

    msg.valid = not self.big or (self.valid and bool(self.metrics))
    self.pm.send('chestnutGpuState', msg)


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


def input_view(buffer: Buffer, shape: tuple[int, ...], dtype: DType, offset: int) -> Tensor:
  view = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view, dtype)).reshape(shape)


def compile_copy(tensor: Tensor) -> Callable[[], Tensor]:
  fn, externs = Tensor.export(tensor)
  jit = CapturedJit(tensor, Tensor.compile(fn), externs, [], [], {})
  return lambda: jit([], {})


class ModelState:
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool, pkl_path=None):
    jits = load_oob(pkl_path or modeld_pkl_path(chestnut), chestnut)
    self.model_device = jits['input_specs']['new_img'][2]
    self.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype, _) in jits['input_specs'].items()}
    self.state_pairs = {name: f'next_{name}' for name in self.input_shapes if f'next_{name}' in jits['metadata']['output_shapes']}
    self.vision_input_names = ('img', 'big_img')
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.chestnut = chestnut

    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.frame_copy_size = stride * (y_height + uv_height)
    self.pack_inputs()
    with open(MODELS_DIR / f'{"big_" if chestnut else ""}driving_warp_{cam_w}x{cam_h}_tinygrad.pkl', 'rb') as f:
      self.run_warp = pickle.load(f)['run']
    self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
    self.run_model = jits['run']
    self.run_model.captured._linear = lower_and_compile(self.run_model.captured._linear)
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in jits['output_specs'].items()}
    self.copy_outputs = compile_copy(self.outputs['outputs'].to('CPU'))
    self.parser = Parser()

  def pack_inputs(self) -> None:
    # Pack host inputs into one upload to reduce USB transfer overhead for the eGPU.
    self.input_queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
                         for name, (shape, dtype) in self.input_shapes.items() if name in self.state_pairs}
    shapes = {'tfm': (2, 3, 3)} | {name: shape for name, (shape, _) in self.input_shapes.items()
                                   if name not in self.state_pairs and name != 'new_img'}
    npy_size = sum(round_up(math.prod(shape) * 4, 128) for shape in shapes.values())
    self.packed_input = np.zeros(npy_size + 2 * self.frame_copy_size, dtype=np.uint8)
    self.input_host = Tensor(self.packed_input, device='NPY')
    self.input_device = self.input_host.to(self.model_device)
    self.copy_inputs = compile_copy(self.input_device)
    self.copy_inputs()
    self.npy = {}
    offset = 0
    for name, shape in shapes.items():
      self.npy[name] = np.ndarray(shape, dtype=np.float32, buffer=self.packed_input, offset=offset)
      self.input_queues[name] = input_view(self.input_device._buffer(), shape, dtypes.float32, offset)
      offset += round_up(self.npy[name].nbytes, 128)
    self.frames = self.packed_input[npy_size:].reshape(2, self.frame_copy_size)
    self.warp_inputs = {'input_frame': input_view(self.input_device._buffer(), self.frames.shape, dtypes.uint8, npy_size),
                        'M_inv': self.input_queues.pop('tfm')}

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    return {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}

  def run(self, bufs: Mapping[str, VisionBuf | np.ndarray], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray]:
    for i, key in enumerate(self.vision_input_names):
      np.copyto(self.frames[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size))
      self.npy['tfm'][i] = transforms[key]

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    self.npy['desire'][:] = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    self.prev_desire[:] = inputs['desire_pulse']
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['action_t']
    # Kans: 내비 입력이 없거나 끊기면 0을 넣어 이전 지도가 남지 않게 한다
    for name in ('nav_map', 'navigation'):
      if name in self.npy:
        self.npy[name][:] = inputs.get(name, 0)

    self.copy_inputs()
    self.input_queues['new_img'] = self.run_warp(**self.warp_inputs)
    self.run_model(output_buffers=self.outputs, **self.input_queues)
    if self.chestnut and (err := Device[cast(str, self.outputs['outputs'].device)].error_state.host.view(fmt='q')[0]):
      raise RuntimeError(f"chestnut failed with {err}")
    if after_enqueue is not None:
      after_enqueue()
    model_output = self.copy_outputs().numpy()[0]
    if self.chestnut and not np.all(np.isfinite(model_output)):
      raise RuntimeError("model output not finite")
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]
    outputs_dict = self.parser.parse_outputs(self.slice_outputs(model_output, self.output_slices))

    if SEND_RAW_PRED:
      outputs_dict['raw_pred'] = model_output.copy()
    return outputs_dict

  def warmup(self) -> None:
    dummy_frames = {k: np.zeros(self.frame_copy_size, dtype=np.uint8) for k in self.vision_input_names}
    eye = np.eye(3, dtype=np.float32)
    dims = {'desire_pulse': ModelConstants.DESIRE_LEN, 'traffic_convention': 2, 'action_t': 2}
    self.run(dummy_frames, dict.fromkeys(self.vision_input_names, eye), {k: np.zeros(v, dtype=np.float32) for k, v in dims.items()})
    self.packed_input[:] = 0
    for key in self.state_pairs:
      self.input_queues[key].assign(0).realize()
    self.prev_desire[:] = 0

  # Kans: 빈 화면으로 반복 실행해 걸린 시간(중간값, 초)을 재고 모델 기록을 비운다
  def benchmark(self, runs: int) -> float:
    dummy_frames = {k: np.zeros(self.frame_copy_size, dtype=np.uint8) for k in self.vision_input_names}
    transforms = dict.fromkeys(self.vision_input_names, np.eye(3, dtype=np.float32))
    dims = {'desire_pulse': ModelConstants.DESIRE_LEN, 'traffic_convention': 2, 'action_t': 2}
    times = []
    for _ in range(runs):
      st = time.perf_counter()
      output = self.run(dummy_frames, transforms, {k: np.zeros(v, dtype=np.float32) for k, v in dims.items()})
      times.append(time.perf_counter() - st)
      if not np.all(np.isfinite(output['plan'])):
        raise RuntimeError("model output not finite")
    self.packed_input[:] = 0
    for key in self.state_pairs:
      shape, dtype = self.input_shapes[key]
      self.input_queues[key] = Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
    self.prev_desire[:] = 0
    return float(np.median(times[len(times) // 4:]))


# Kans: K-model Nav를 읽고 속도를 잰다. 쓸 수 없으면 None을 돌려주고 기본 모델로 주행한다
def load_noo_model(cam_w: int, cam_h: int, params: Params) -> ModelState | None:
  if params.get_bool("NooModelLoading"):
    # 지난번에 읽다가 modeld가 통째로 죽었다. 다시 고를 때까지 쓰지 않는다
    params.remove("NooModelLoading")
    params.put_int("NooModel", 0)
    params.put("NooModelStatus", "CD210: K-model Nav crashed while loading, turned off")
    cloudlog.error("noo model crashed while loading, turned off")
    return None

  model = None
  params.put_bool("NooModelLoading", True, block=True)
  try:
    config_realtime_process(7, 54)  # 주행할 때와 같은 조건에서 속도를 잰다
    noo = ModelState(cam_w, cam_h, False, NOO_PKL_PATH)
    if noo.input_shapes['nav_map'][0] != (1, 1, 256, 256) or noo.input_shapes['navigation'][0] != (1, 47):
      raise ValueError("unexpected navigation inputs")
    run_time = noo.benchmark(NOO_BENCH_RUNS)
    if run_time <= NOO_MAX_START_TIME:
      model = noo
    status = f"{'K-model Nav' if model is not None else 'CD210: K-model Nav too slow'} {run_time * 1000:.1f}ms"
  except Exception as e:
    cloudlog.exception("noo model load failed")
    status = f"CD210: K-model Nav load failed ({type(e).__name__})"
  finally:
    params.remove("NooModelLoading")
  params.put("NooModelStatus", status)
  cloudlog.warning(f"noo model: {status}")
  return model


def main(demo=False):
  cloudlog.warning("modeld init")

  # a cable is a chestnut on its way, unless a USB host is on it
  CHESTNUT = chestnut_compiled() and (chestnut_present() or (cable_connected() and not usb_host_connected()))
  if CHESTNUT:
    from tinygrad.runtime.ops_amd import AMDDevice
    AMDDevice.wait_timeout_ms = 3000
  params = Params()
  use_noo_model = not CHESTNUT and params.get_int("NooModel") > 0
  # Kans: 모델 두 개를 읽는 동안에도 통신 오류 대신 모델 로딩 안내가 나오게 한다
  params.put_bool("ChestnutLoading", CHESTNUT or use_noo_model)
  params.remove("ChestnutActive")

  gc.disable()

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_NARROW_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_NARROW_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({cam_w} x {cam_h})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  st = time.monotonic()
  cloudlog.warning("loading model")
  model = None
  if CHESTNUT:
    big_model = None
    def load_big():
      nonlocal big_model
      try:
        wait_for_chestnut()
        m = ModelState(cam_w, cam_h, True)
        m.warmup()
        big_model = m
      except Exception:
        cloudlog.exception("big model load failed")
    loader = threading.Thread(target=load_big, daemon=True)
    loader.start()
    loader.join(BIG_MODEL_TIMEOUT)
    model = big_model
    if model is None and not params.get_bool("ChestnutRetry"):
      # a crank can cut the chestnut power during the load, retry once with an onroad cycle
      cloudlog.error("big model load failed, cycling onroad to retry")
      params.put_bool("ChestnutRetry", True)
      params.put_bool("OnroadCycleRequested", True)
    else:
      params.put_bool("ChestnutActive", model is not None)

  small_model = ModelState(cam_w, cam_h, False) if model is None or CHESTNUT else None
  if model is None:
    model = small_model
  assert model is not None
  noo_model = load_noo_model(cam_w, cam_h, params) if use_noo_model else None
  if noo_model is not None:
    model = noo_model
  params.put_bool("ChestnutLoading", False)
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pub_socks = ["modelV2", "drivingModelData", "cameraOdometry"] + (["chestnutGpuState"] if CHESTNUT else [])
  pm = PubMaster(pub_socks)
  sm = SubMaster(["deviceState", "carState", "narrowRoadCameraState", "extrinsicsCalibration", "driverMonitoringState",
                  "carControl", "controlsState", "lateralDelay", "carrotMan", "radarState",
                  "navInstructionCarrot"])

  publish_state = PublishState()
  params = Params()
  chestnut_state = ChestnutGpuState(pm, model.chestnut) if CHESTNUT else None

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_RUN_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  extrinsics_calibration_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()

  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper()
  nav_input = MapInput() if noo_model is not None else None
  noo_time_filter = FirstOrderFilter(0., 2., DT_MDL, initialized=False)

  # Kans: LatSmoothSec / SteerActuatorDelay(0.01초 단위)는 1초마다 읽음
  lat_smooth_seconds = LAT_SMOOTH_SECONDS
  custom_lat_delay = 0.0
  camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01  # Kans: 카메라 YAW 보정(0.01도 단위, +: 오른쪽)
  lat_smooth_param_frame = 0
  # Kans: 모델이 곡률을 직접 내는 경우(action 출력) 직전 프레임의 동적 스무딩 시간을 모델 입력 action_t에 더한다
  lat_smooth_seconds_dynamic = 0.0

  while True:
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                         extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    nav_inputs = nav_input.update(sm) if nav_input is not None and model is noo_model else {}
    use_nav_map = 'nav_map' in nav_inputs
    desire = DH.desire
    # Kans: DH.desire는 laneChangeStarting에서야 laneChangeLeft/Right가 되므로,
    # 차선변경 FSM이 off를 벗어나는 즉시(preLaneChange 포함) 모델에 미리 desire를 준다.
    # 교차로 회전에서는 이 사전 desire가 회전 desire와 이어져야 모델이 회전을 유지한다 (rlog20 성공 / rlog23 실패).
    # 사전 desire 시작 시점은 carrot_serv의 AutoTurnAtcDistLeft/Right(atc left/right 구간 길이)로 조정
    # 지도를 볼 때는 모델이 경로대로 도므로 사전 desire를 주지 않는다
    if not use_nav_map and DH.lane_change_state != log.LaneChangeState.off and \
       not (DH.lane_change_state == log.LaneChangeState.preLaneChange and DH.atc_pre_desire_blocked):
      if DH.lane_change_direction == log.LaneChangeDirection.left:
        desire = log.Desire.laneChangeLeft
      elif DH.lane_change_direction == log.LaneChangeDirection.right:
        desire = log.Desire.laneChangeRight
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["narrowRoadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    if lat_smooth_param_frame % int(1. / DT_MDL) == 0:
      lat_smooth_seconds = params.get_float("LatSmoothSec") * 0.01
      custom_lat_delay = params.get_float("SteerActuatorDelay") * 0.01
      camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01
    lat_smooth_param_frame += 1
    # Kans: SteerActuatorDelay가 0보다 크면 그 값, 0이면 학습된 지연(lateralDelay)
    # plan 기반 모델은 action_t에 스무딩을 넣지 않고 곡률 계산에서 보상하고,
    # action 출력 모델은 곡률 계산을 거치지 않으므로 action_t에 스무딩 시간을 더해 보상한다
    lat_delay = custom_lat_delay if custom_lat_delay > 0.0 else sm["lateralDelay"].lateralDelay
    if 'action' in model.output_slices:
      lat_delay += lat_smooth_seconds_dynamic
    if sm.updated["extrinsicsCalibration"] and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["extrinsicsCalibration"].rpyCalib, dtype=np.float32)
      # Kans: 캘리브레이션 완료 후에만 YAW 보정 적용 (기기를 좌우로 돌린 것과 같은 효과)
      calib_done = sm["extrinsicsCalibration"].calStatus == log.ExtrinsicsCalibration.Status.calibrated
      applied_yaw_trim_deg = camera_yaw_trim_deg if calib_done else 0.0
      if applied_yaw_trim_deg != 0.0:
        device_from_calib_euler[2] -= np.radians(applied_yaw_trim_deg)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]
      main_intrinsics = dc.wide_road.intrinsics if main_wide_camera else dc.narrow_road.intrinsics
      model_transform_main = get_warp_matrix(device_from_calib_euler, main_intrinsics, False).astype(np.float32)
      has_wide_camera = use_extra_client or main_wide_camera
      extra_intrinsics = dc.wide_road.intrinsics if has_wide_camera else dc.narrow_road.intrinsics
      model_transform_extra = get_warp_matrix(device_from_calib_euler, extra_intrinsics, True).astype(np.float32)
      extrinsics_calibration_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1
    if use_nav_map:
      # Kans: 회전/차로유지 desire는 지도가 대신하고 차선변경 desire만 남긴다
      vec_desire[[log.Desire.turnLeft, log.Desire.turnRight, log.Desire.keepLeft, log.Desire.keepRight]] = 0

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay
    inputs: dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'traffic_convention': traffic_convention,
      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),
    }
    inputs.update(nav_inputs)

    mt1 = time.perf_counter()
    try:
      send_chestnut = (chestnut_state is not None and
                       run_count % round(ModelConstants.MODEL_RUN_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)
      model_output = model.run(bufs, transforms, inputs, chestnut_state.send if send_chestnut else None)
    except Exception:
      if model is noo_model and small_model is not None:
        # Kans: K-model Nav 실행 오류는 기본 모델로 이어서 주행
        cloudlog.exception("noo model failed, fall back to CD210")
        params.put("NooModelStatus", "CD210: K-model Nav failed while driving")
        model = small_model
        run_count = 0
        last_vipc_frame_id = meta_main.frame_id
        continue
      if not model.chestnut:
        raise
      # fallback to small model
      cloudlog.exception("big model failed, fall back to small")
      params.put_bool("ChestnutActive", False)
      model = small_model
      assert model is not None
      if chestnut_state is not None:
        chestnut_state.big = False
      run_count = 0
      model_output = None
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      lat_smooth_seconds_dynamic, _, _ = get_lat_smooth_seconds_dynamic(model_output, lat_smooth_seconds)
      lat_action_t_smooth = lat_delay + lat_smooth_seconds_dynamic + frame_delay + action_delay
      action = get_action_from_model(model_output, prev_action, lat_action_t_smooth, long_action_t, v_ego, lat_smooth_seconds_dynamic)
      prev_action = action
      fill_model_msg(modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, extrinsics_calibration_seen)
      modelv2_send.modelV2.big = model.chestnut
      modelv2_send.modelV2.nooStatus = 0 if not use_noo_model else 3 if model is not noo_model else 2 if use_nav_map else 1

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      # Kans: 캐럿 ATC/차선변경 (carrotMan 회전정보, 측면 레이더)
      DH.update(sm['carState'], modelv2_send.modelV2, sm['carControl'].latActive, lane_change_prob, sm['carrotMan'], sm['radarState'])
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      modelv2_send.modelV2.meta.desireLog = DH.desireLog
      modelv2_send.modelV2.meta.laneWidthLeft = float(DH.left.lane_width)
      modelv2_send.modelV2.meta.laneWidthRight = float(DH.right.lane_width)
      modelv2_send.modelV2.meta.distanceToRoadEdgeLeft = float(DH.left.dist_to_edge)
      modelv2_send.modelV2.meta.distanceToRoadEdgeRight = float(DH.right.dist_to_edge)
      modelv2_send.modelV2.meta.desire = DH.desire
      modelv2_send.modelV2.meta.laneChangeProb = DH.lane_change_ll_prob
      # Kans: 모델 기반 커브 목표속도 (carrot_serv의 "model" 소스)
      modelv2_send.modelV2.meta.modelTurnSpeed = float(DH.model_turn_speed)
      modelv2_send.modelV2.meta.laneChangeAvailableLeft = DH.lane_change_available_left
      modelv2_send.modelV2.meta.laneChangeAvailableRight = DH.lane_change_available_right

      fill_driving_model_data(drivingdata_send, modelv2_send)
      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, extrinsics_calibration_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
    last_vipc_frame_id = meta_main.frame_id

    # Kans: 주행 중 K-model Nav가 계속 느리거나 프레임을 놓치면 지연 경고(1%)가 뜨기 전에 기본 모델로 돌아간다
    if model is noo_model and small_model is not None:
      noo_time = noo_time_filter.update(model_execution_time)
      if (noo_time > NOO_MAX_RUN_TIME and run_count > 60) or frame_drop_ratio > NOO_MAX_FRAME_DROP:
        status = f"CD210: K-model Nav too slow while driving {noo_time * 1000:.1f}ms drop {frame_drop_ratio * 100:.1f}%"
        cloudlog.error(f"noo model: {status}")
        params.put("NooModelStatus", status)
        model = small_model
        run_count = 0

if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
