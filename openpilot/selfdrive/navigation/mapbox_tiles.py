"""Mapbox Streets v8 타일을 백그라운드에서 받아 디스크와 메모리에 보관한다."""
import gzip
import io
import os
import threading
import time
import zlib
from pathlib import Path

import requests

from openpilot.common.hardware import PC
from openpilot.common.swaglog import cloudlog

CACHE_DIR = Path('/data/media/0/carrot/map_tiles')
CACHE_MAX_AGE = 30 * 24 * 3600  # 초
CACHE_MAX_BYTES = 500 * 1024 * 1024
PRUNE_EVERY_WRITES = 200
MAX_TILE_BYTES = 1024 * 1024
MEMORY_TILES = 256
RETRY_MIN, RETRY_MAX = 2., 30.  # 초

Tile = tuple[int, int, int]  # zoom, x, y


class TileDiskCache:
  def __init__(self, root: Path):
    self.root = root
    self.writes = 0
    self.root.mkdir(parents=True, exist_ok=True)
    self.prune()

  def path(self, tile: Tile) -> Path:
    zoom, x, y = tile
    return self.root / str(zoom) / str(x) / f'{y}.mvt'

  def get(self, tile: Tile) -> bytes | None:
    path = self.path(tile)
    try:
      if time.time() - path.stat().st_mtime >= CACHE_MAX_AGE:  # noqa: TID251
        return None
      return path.read_bytes()
    except OSError:
      return None

  def put(self, tile: Tile, data: bytes) -> None:
    path = self.path(tile)
    tmp = path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    try:
      path.parent.mkdir(parents=True, exist_ok=True)
      tmp.write_bytes(data)
      os.replace(tmp, path)
    except OSError:  # 디스크가 가득 차도 메모리 보관분으로 계속 동작한다
      return
    self.writes += 1
    if self.writes % PRUNE_EVERY_WRITES == 0:
      self.prune()

  def prune(self) -> None:
    now = time.time()  # noqa: TID251
    entries = []
    for path in self.root.rglob('*.mvt'):
      try:
        st = path.stat()
        if now - st.st_mtime >= CACHE_MAX_AGE:
          path.unlink(missing_ok=True)
        else:
          entries.append((st.st_mtime, st.st_size, path))
      except OSError:
        continue
    total = sum(size for _, size, _ in entries)
    for _, size, path in sorted(entries):
      if total <= CACHE_MAX_BYTES:
        break
      try:
        path.unlink(missing_ok=True)
      except OSError:
        continue
      total -= size


class MapboxTiles:
  """지도 그리기는 이미 받은 타일만 쓰고, 내려받기는 별도 스레드가 맡아 그리기가 멈추지 않게 한다."""
  min_zoom, max_zoom = 0, 16

  def __init__(self, token: str, cache_dir: Path | None = None):
    self.token = token
    self.session = requests.Session()
    self.error = ''
    self._tiles: dict[Tile, bytes] = {}
    self._wanted: list[Tile] = []
    self._cond = threading.Condition()
    self._closed = False
    self.cache = None
    root = cache_dir if cache_dir is not None else None if PC else CACHE_DIR
    if root is not None:
      try:
        self.cache = TileDiskCache(root)
      except OSError:
        cloudlog.exception('noo_mapsd.tile_cache_unavailable')
    self._thread = threading.Thread(target=self._worker, name='map_tiles', daemon=True)
    self._thread.start()

  def get(self, zoom: int, x: int, y: int) -> bytes | None:
    return self._tiles.get((zoom, x, y))

  def request(self, tiles: list[Tile]) -> None:
    """앞에 있는 타일부터 받는다."""
    with self._cond:
      if tiles != self._wanted:
        self._wanted = tiles
        self._cond.notify()

  def ready(self, tiles: list[Tile]) -> bool:
    return all(tile in self._tiles for tile in tiles)

  def _worker(self) -> None:
    failures = 0
    while True:
      with self._cond:
        while not self._closed and all(tile in self._tiles for tile in self._wanted):
          self._cond.wait()
        if self._closed:
          return
        tile = next(tile for tile in self._wanted if tile not in self._tiles)
      try:
        data = self.cache.get(tile) if self.cache is not None else None
        if data is None:
          data = self._download(tile)
          if self.cache is not None:
            self.cache.put(tile, data)
        failures = 0
        self.error = ''
      except Exception as e:
        failures += 1
        delay = min(RETRY_MAX, RETRY_MIN * 2 ** min(4, failures - 1))
        self.error = str(e) if isinstance(e, OSError) else type(e).__name__
        cloudlog.warning(f'noo_mapsd: tile unavailable ({self.error}), retry in {delay:.0f} s')
        with self._cond:
          self._cond.wait_for(lambda: self._closed, timeout=delay)
        continue
      with self._cond:
        self._tiles[tile] = data
        if len(self._tiles) > MEMORY_TILES:
          keep = set(self._wanted)
          for old in [t for t in self._tiles if t not in keep][:len(self._tiles) - MEMORY_TILES]:
            del self._tiles[old]

  def _download(self, tile: Tile) -> bytes:
    zoom, x, y = tile
    url = f'https://api.mapbox.com/v4/mapbox.mapbox-streets-v8/{zoom}/{x}/{y}.mvt'
    started = time.monotonic()
    try:
      with self.session.get(url, params={'access_token': self.token}, timeout=(3, 5), stream=True) as response:
        if response.status_code == 404:  # 바다처럼 내용이 없는 타일
          return b''
        if response.status_code != 200:
          raise OSError(f'HTTP {response.status_code}')
        body = bytearray()
        for chunk in response.iter_content(65536):
          body.extend(chunk)
          if len(body) > MAX_TILE_BYTES or time.monotonic() - started > 8:
            raise OSError('response exceeds limits')
    except requests.RequestException:
      # requests 예외 문구에는 키가 들어간 주소가 포함되므로 남기지 않는다
      raise OSError('network') from None
    data = bytes(body)
    if data[:2] == b'\x1f\x8b':
      try:
        with gzip.GzipFile(fileobj=io.BytesIO(data)) as compressed:
          data = compressed.read(MAX_TILE_BYTES + 1)
      except (OSError, EOFError, zlib.error):
        raise OSError('corrupt tile') from None
      if len(data) > MAX_TILE_BYTES:
        raise OSError('response exceeds limits')
    return data

  def close(self) -> None:
    with self._cond:
      self._closed = True
      self._cond.notify_all()
    self.session.close()
