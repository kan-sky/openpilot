import numpy as np

# Kans: 오파가 켠 외부 깜빡이의 똑딱 소리 모듈
# - BCM이 켰다고 응답한 등(carState.autoBlinker)이 켜질 때 똑, 꺼질 때 딱 소리를 낸다. 응답이 없으면 소리도 없다
# - 레버로 켠 깜빡이는 차가 소리를 내므로 여기서 내지 않는다
CLICK_SEC = 0.05
DECAY_SEC = 0.009
VOLUME_GAIN = 2.0  # 짧은 소리는 작게 들리므로 알림음보다 키운다


def make_click(sample_rate: int, freqs: tuple[float, ...]) -> np.ndarray:
  t = np.arange(int(CLICK_SEC * sample_rate)) / sample_rate
  wave = sum(np.sin(2 * np.pi * f * t) for f in freqs) / len(freqs)
  return (wave * np.exp(-t / DECAY_SEC)).astype(np.float32)


class BlinkerSound:
  def __init__(self, sample_rate: int):
    self.on_click = make_click(sample_rate, (1900.0, 2900.0))
    self.off_click = make_click(sample_rate, (1300.0, 2100.0))
    self.lit = False
    self.pending: np.ndarray | None = None  # 메인 루프가 넣고 오디오 콜백이 꺼내 간다
    self.playing = np.zeros(0, dtype=np.float32)

  def update(self, auto_blinker: int):
    lit = auto_blinker > 0
    if lit != self.lit:
      self.lit = lit
      self.pending = self.on_click if lit else self.off_click

  def mix(self, data: np.ndarray, volume: float, muted: bool) -> np.ndarray:
    pending, self.pending = self.pending, None
    if pending is not None:
      self.playing = pending
    n = min(len(self.playing), len(data))
    if n == 0:
      return data
    chunk, self.playing = self.playing[:n], self.playing[n:]
    if muted:
      return data
    data[:n] += chunk * min(volume * VOLUME_GAIN, 1.0)
    return np.clip(data, -1.0, 1.0)
