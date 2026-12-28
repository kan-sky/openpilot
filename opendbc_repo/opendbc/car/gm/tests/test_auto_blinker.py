from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car.gm import auto_blinker as ab
from opendbc.car.gm.values import CAR


class Sim:
  def __init__(self, enabled=True, car=CAR.CHEVROLET_VOLT):
    with patch.object(ab, "Params") as params:
      params.return_value.get_bool.side_effect = lambda _: self.enabled
      self.blinker = ab.GMAutoBlinker(SimpleNamespace(carFingerprint=car))
    self.enabled = enabled
    self.frame = 0
    self.sent = []

  def run(self, seconds, desire=0, left=False, right=False, lat=True):
    start = len(self.sent)
    CC = SimpleNamespace(latActive=lat, hudControl=SimpleNamespace(modelDesire=desire))
    CS = SimpleNamespace(out=SimpleNamespace(leftBlinker=left, rightBlinker=right))
    for _ in range(round(seconds * 100)):
      msgs = self.blinker.update(CC, CS, self.frame)
      assert len(msgs) <= 1
      for addr, dat, bus in msgs:
        assert (addr, bus) == (0x241, 0)
        if self.sent:
          assert self.frame - self.sent[-1][0] >= 10
        self.sent.append((self.frame, dat))
      self.frame += 1
    return self.sent[start:]


ENDING = [ab.LAMP_OFF, ab.RELEASE, ab.RELEASE, ab.RELEASE]


def dats(sent):
  return [d for _, d in sent]


@pytest.mark.parametrize("desire, lamp", [(1, ab.LAMP_LEFT), (2, ab.LAMP_RIGHT), (3, ab.LAMP_LEFT), (4, ab.LAMP_RIGHT)])
def test_blink_and_release(desire, lamp):
  sim = Sim()
  assert not sim.run(1)
  sent = sim.run(6, desire)
  lamps = [(f, d) for f, d in sent if d != ab.KEEP_ALIVE]
  # 켜기와 끄기가 0.4초마다 번갈아 나온다
  assert dats(lamps) == [lamp if i % 2 == 0 else ab.LAMP_OFF for i in range(len(lamps))]
  assert all(b[0] - a[0] == 40 for a, b in zip(lamps, lamps[1:], strict=False))
  keep = [f for f, d in sent if d == ab.KEEP_ALIVE]
  assert sent[0][1] == ab.KEEP_ALIVE and all(b - a <= 200 for a, b in zip(keep, keep[1:], strict=False)) and len(keep) >= 3
  assert dats(sim.run(3)) == ENDING


def test_idle_cases():
  for desire in (0, 5, 6):  # 없음, 차로 유지
    assert not Sim().run(5, desire)
  assert not Sim(enabled=False).run(5, 4)
  assert not Sim(car=CAR.CHEVROLET_BOLT_EUV).run(5, 4)
  assert not Sim().run(5, 4, lat=False)
  assert not Sim().run(0.2, 2)  # 한순간 나온 회전 desire


def test_driver_lever():
  sim = Sim()
  assert not sim.run(3, 3, left=True)
  assert not sim.run(3, 3)  # 레버를 쓴 차선변경은 레버가 꺼져도 끝까지 순정에 맡긴다
  sim.run(0.1)
  sim.run(2, 3)
  assert dats(sim.run(2, 3, right=True)) == ENDING  # 도중에 레버를 쓰면 바로 돌려준다
  assert not sim.run(2, 3)


def test_abort():
  for kwargs in ({"lat": False}, {"desire": 0}):
    sim = Sim()
    sim.run(2, 4)
    assert dats(sim.run(2, **{"desire": 4, **kwargs})) == ENDING
  sim = Sim()
  sim.run(2, 4)
  sim.enabled = False
  assert dats(sim.run(3, 4))[-4:] == ENDING


def test_direction_change():
  sim = Sim()
  sim.run(2, 4)
  sent = dats(sim.run(2, 3))
  assert sent[:6] == ENDING + [ab.KEEP_ALIVE, ab.LAMP_LEFT] and ab.LAMP_RIGHT not in sent
