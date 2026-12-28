"""modeld가 읽는 내비 입력(지도, 회전 안내)."""
import time

import numpy as np

from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.navigation.odin import encode_nav_instruction
from openpilot.selfdrive.navigation.renderer import SIZE

MAP_TIMEOUT = 0.5  # 초
INSTRUCTION_TIMEOUT = 2.  # 초


class MapInput:
  def __init__(self):
    self.client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    self.retry_at = 0.
    self.image = None
    self.image_time = 0.

  def update(self, sm) -> dict[str, np.ndarray]:
    """쓸 수 있는 입력만 담는다. nav_map이 있으면 모델이 지도를 보고 회전한다."""
    now = time.monotonic()
    if not self.client.is_connected() and now >= self.retry_at:
      self.client.connect(False)
      self.retry_at = now + 1.
    if self.client.is_connected():
      buf = self.client.recv(0)
      if buf is not None:
        self.image = None
        if self.client.timestamp_sof > 0 and len(buf.data) >= SIZE * SIZE:
          self.image = np.frombuffer(buf.data, dtype=np.uint8, count=SIZE * SIZE).reshape(SIZE, SIZE).copy()
          self.image_time = self.client.timestamp_sof * 1e-9

    now = time.monotonic()  # 방금 받은 지도의 시각이 미래로 보이지 않게 받은 뒤에 다시 잰다
    inputs: dict[str, np.ndarray] = {}
    if sm.valid['navInstructionCarrot'] and 0 <= now - sm.recv_time['navInstructionCarrot'] < INSTRUCTION_TIMEOUT:
      ni = sm['navInstructionCarrot']
      inputs['navigation'] = encode_nav_instruction(ni.maneuverType, ni.maneuverModifier, float(ni.maneuverDistance),
                                                    distance_mode='log1p', include_destination=True)
      if self.image is not None and 0 <= now - self.image_time < MAP_TIMEOUT:
        inputs['nav_map'] = self.image
    return inputs
