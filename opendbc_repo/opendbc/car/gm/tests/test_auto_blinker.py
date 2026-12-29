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
    self.replying = True
    self.status = []

  def run(self, seconds, desire=0, left=False, right=False, lat=True, nav=0, enabled=True):
    start = len(self.sent)
    CC = SimpleNamespace(latActive=lat, enabled=enabled, hudControl=SimpleNamespace(modelDesire=desire, navTurnBlinker=nav))
    CS = SimpleNamespace(out=SimpleNamespace(leftBlinker=left, rightBlinker=right), bcm_blinker_reply=False, auto_blinker_status=0)
    for _ in range(round(seconds * 100)):
      # 깜빡이 명령을 보내고 3프레임 뒤에 BCM이 응답한다
      CS.bcm_blinker_reply = self.replying and bool(self.sent) and self.sent[-1][1][1:3] == b"\xae\x02" and self.frame == self.sent[-1][0] + 3
      msgs = self.blinker.update(CC, CS, self.frame)
      self.status.append(CS.auto_blinker_status)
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


def test_nav_turn_before_steering():
  # 정차 대기(조향 꺼짐)부터 회전 시작, 회전 끝까지 끊기지 않고 같은 간격으로 깜빡인다
  sim = Sim()
  sent = sim.run(3, lat=False, nav=1) + sim.run(0.5, nav=1) + sim.run(3, 1, nav=1) + sim.run(1, 1)
  lamps = [(f, d) for f, d in sent if d != ab.KEEP_ALIVE]
  assert dats(lamps) == [ab.LAMP_LEFT if i % 2 == 0 else ab.LAMP_OFF for i in range(len(lamps))]
  assert all(b[0] - a[0] == 40 for a, b in zip(lamps, lamps[1:], strict=False))
  assert dats(sim.run(2)) == ENDING


def test_nav_turn_idle_cases():
  assert not Sim().run(3, lat=False, enabled=False, nav=1)  # 오파가 꺼져 있음
  assert not Sim(enabled=False).run(3, nav=2)
  sim = Sim()
  assert not sim.run(2, nav=2, right=True)  # 레버를 쓰면 꺼진 뒤에도 회전이 끝날 때까지 순정에 맡긴다
  assert not sim.run(2, 2, nav=2)


@pytest.mark.parametrize("desire, side", [(3, 1), (4, 2)])
def test_status_follows_bcm_reply(desire, side):
  sim = Sim()
  sim.run(4, desire)
  assert set(sim.status) == {0, side}
  assert sim.status.count(side) > 150  # 등이 켜진 절반 동안 표시한다
  start = len(sim.status)
  sim.run(1)
  assert set(sim.status[start:]) == {0}


def test_status_no_reply():
  # 판다가 막거나 BCM이 받지 않으면 켜졌다고 하지 않고 1초 뒤 실패로 알린다
  sim = Sim()
  sim.replying = False
  sim.run(4, 3)
  assert set(sim.status) == {0, -1}
  assert 100 <= sim.status.index(-1) <= 105
  sim.replying = True
  sim.run(2, 3)
  assert sim.status[-100:].count(-1) == 0
