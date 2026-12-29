import numpy as np

from openpilot.selfdrive.ui.blinker_sound import BlinkerSound

FRAMES = 4096


def play(sound, volume=0.3, muted=False):
  return sound.mix(np.zeros(FRAMES, dtype=np.float32), volume, muted)


def test_click_on_lamp_change_only():
  sound = BlinkerSound(48000)
  assert not play(sound).any()
  for status in (1, 0, 2, 0):
    sound.update(status)
    assert np.abs(play(sound)).max() > 0.2
    sound.update(status)
    assert not play(sound).any()


def test_silent_without_bcm_reply():
  sound = BlinkerSound(48000)
  for status in (-1, -2, 0):
    sound.update(status)
    assert not play(sound).any()


def test_mix_with_alert():
  sound = BlinkerSound(48000)
  sound.update(1)
  assert not play(sound, muted=True).any()
  sound.update(0)
  data = sound.mix(np.full(FRAMES, 0.9, dtype=np.float32), 1.0, False)
  assert data.dtype == np.float32 and data.shape == (FRAMES,) and np.abs(data).max() <= 1.0


def test_short_buffers():
  sound = BlinkerSound(48000)
  sound.update(1)
  out = np.concatenate([sound.mix(np.zeros(100, dtype=np.float32), 0.5, False) for _ in range(40)])
  np.testing.assert_allclose(out[:len(sound.on_click)], sound.on_click)
