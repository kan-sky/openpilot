#!/usr/bin/env python3
"""K-model Nav가 보는 경로 지도를 그린다. 타일은 Mapbox에서만 받는다."""
import os
import time

import numpy as np

import openpilot.cereal.messaging as messaging
from msgq.visionipc import VisionIpcServer
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.mapbox_tiles import MapboxTiles
from openpilot.selfdrive.navigation.renderer import SIZE, MapRenderer
from openpilot.selfdrive.navigation.route import METERS_PER_DEGREE, RouteTracker

INSTRUCTION_TIMEOUT = 2.  # 초
MAX_ROUTE_OFFSET = 50.  # m, 경로에서 이보다 멀면 지도를 쓰지 않는다
REACQUIRE_SECONDS = 2.  # 이만큼 계속 벗어나 있으면 경로 전체에서 다시 찾는다 (긴 터널 등)
PREFETCH_DISTANCE = 3000.  # m
PREFETCH_STEP = 200.  # m


class NooMap:
  def __init__(self, tiles=None):
    self.tiles = tiles
    self.renderer = MapRenderer(tiles) if tiles is not None else None
    self.route = np.empty((0, 2))
    self.tracker = None
    self.off_route_since = None
    self.reason = ''

  def set_tiles(self, tiles) -> None:
    if self.tiles is not None:
      self.tiles.close()
    self.tiles = tiles
    self.renderer = MapRenderer(tiles) if tiles is not None else None

  def set_route(self, coordinates) -> None:
    route = np.array([(c.longitude, c.latitude) for c in coordinates], dtype=np.float64).reshape((-1, 2))
    if not np.isfinite(route).all():
      route = np.empty((0, 2))
    # 같은 경로가 다시 와도 진행 위치를 유지한다
    if not np.array_equal(route, self.route):
      self.route = route
      self.tracker = RouteTracker(route) if len(route) >= 2 else None
      self.off_route_since = None

  def _pose(self, gps, age: float) -> tuple[float, float, float] | None:
    """경로 위로 옮긴 현재 위치. GPS가 경로에서 멀면 진행 위치를 되돌리고 None."""
    previous = self.tracker.progress
    progress = self.tracker.project(gps.longitude, gps.latitude)
    lon, lat, _ = self.tracker.pose(progress)
    offset = np.hypot((lon - gps.longitude) * METERS_PER_DEGREE * np.cos(np.radians(lat)), (lat - gps.latitude) * METERS_PER_DEGREE)
    if not np.isfinite(offset) or offset > MAX_ROUTE_OFFSET:
      self.tracker.progress = previous
      now = time.monotonic()
      if self.off_route_since is None:
        self.off_route_since = now
      elif now - self.off_route_since > REACQUIRE_SECONDS:
        self.tracker.progress = -np.inf
        self.off_route_since = now
      return None
    self.off_route_since = None
    return self.tracker.pose(progress + max(gps.speed, 0.) * age)

  def _request_tiles(self, lon: float, lat: float) -> list:
    zoom = self.renderer.zoom
    view = [(zoom, x, y) for x, y in self.renderer.view_tiles(lon, lat)]
    wanted = dict.fromkeys(view)
    progress = max(self.tracker.progress, 0.)
    for distance in np.arange(progress, min(progress + PREFETCH_DISTANCE, self.tracker.distance[-1]), PREFETCH_STEP):
      ahead_lon, ahead_lat, _ = self.tracker.pose(distance)
      wanted.update(dict.fromkeys((zoom, x, y) for x, y in self.renderer.view_tiles(ahead_lon, ahead_lat)))
    self.tiles.request(list(wanted))
    return view

  def update(self, sm) -> np.ndarray | None:
    """현재 위치의 지도. 쓸 수 없으면 None이고 reason에 이유를 남긴다."""
    now = time.monotonic()
    if self.renderer is None:
      self.reason = 'token'
      return None
    if self.tracker is None:
      self.reason = 'route'
      return None
    if not sm.valid['navInstructionCarrot'] or not 0 <= now - sm.recv_time['navInstructionCarrot'] < INSTRUCTION_TIMEOUT:
      self.reason = 'instruction'
      return None
    source = latest_gps_source(sm)
    if source is None:
      self.reason = 'gps'
      return None
    pose = self._pose(sm[source], now - sm.recv_time[source])
    if pose is None:
      self.reason = 'off route'
      return None
    if not self.tiles.ready(self._request_tiles(pose[0], pose[1])):
      self.reason = f'tiles {self.tiles.error}'.strip()
      return None
    image, valid = self.renderer.render(*pose, self.route)
    self.reason = 'ok' if valid else 'no road'
    return image if valid else None


def main():
  set_core_affinity([0, 1, 2, 3])
  os.nice(15)  # 주행 프로세스를 방해하지 않는다

  params = Params()
  sm = messaging.SubMaster(['gpsLocation', 'gpsLocationExternal', 'navRoute', 'navInstructionCarrot'])
  server = VisionIpcServer('mapsd')
  server.create_buffers_with_sizes(VisionStreamType.VISION_STREAM_MAP, 4, SIZE, SIZE, SIZE * SIZE, SIZE, SIZE * SIZE)
  server.start_listener()

  noo_map = NooMap()
  black = np.zeros((SIZE, SIZE), dtype=np.uint8)
  token, token_checked = '', -np.inf
  last_reason = None
  next_render = 0.
  rk = Ratekeeper(10., print_delay_threshold=None)
  try:
    while True:
      sm.update(0)
      if sm.updated['navRoute']:
        noo_map.set_route(sm['navRoute'].coordinates)

      started = time.monotonic()
      if started - token_checked > 5.:
        token_checked = started
        new_token = (params.get('MapboxPublicKey') or '').strip()
        if new_token != token:
          token = new_token
          noo_map.set_tiles(MapboxTiles(token) if token else None)

      if started >= next_render:
        cpu_started = time.process_time()
        try:
          image = noo_map.update(sm)
        except Exception:
          cloudlog.exception('noo_mapsd.render_failed')
          noo_map.reason = 'error'
          image = None
          next_render = started + 1.
        else:
          # 작은 코어 하나의 20% 이하만 쓰되, 모델이 지도를 놓치지 않게 0.3초는 넘기지 않는다
          next_render = started + float(np.clip((time.process_time() - cpu_started) * 5, 0.1, 0.3))
        # timestamp_sof: 그리기를 시작한 시각, 쓸 수 있는 지도가 없으면 0
        timestamp = int(started * 1e9) if image is not None else 0
        server.send(VisionStreamType.VISION_STREAM_MAP, (black if image is None else image).tobytes(), rk.frame, timestamp, timestamp)
        if noo_map.reason != last_reason:
          cloudlog.warning(f'noo_mapsd: {last_reason} -> {noo_map.reason}')
          last_reason = noo_map.reason
      rk.keep_time()
  finally:
    noo_map.set_tiles(None)


if __name__ == '__main__':
  main()
