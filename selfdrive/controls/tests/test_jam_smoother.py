import math
import random

import numpy as np

from openpilot.selfdrive.controls.lib.jam_smoother import JamSmoother, DIFF_V, STOP_TIME

DT = 0.05
KPH = 1 / 3.6
ECO = lambda v: float(np.interp(v, [0, 1, 3, 6, 8, 11, 16, 20], [2.0, 2.0, 1.5, .75, .60, .55, .44, .36]))


def drive(j, secs, v, d=None, v_lead=None, lead=True, cap=ECO):
  out = []
  for i in range(int(round(secs / DT))):
    ve = v(i * DT) if callable(v) else v
    vl = ve if v_lead is None else (v_lead(i * DT) if callable(v_lead) else v_lead)
    out.append(j.update(cap(ve), ve, lead, (1.35 * ve + 5) if d is None else d, vl) - cap(ve))
  return np.array(out)


class TestJamSmoother:
  def test_acts_in_a_crawl(self):
    j = JamSmoother(DT)
    drive(j, 30, lambda t: (12 + 6 * math.sin(t / 3)) * KPH)
    assert j.active
    assert j.update(2.0, 12 * KPH, True, 9.5, 12 * KPH) <= DIFF_V[0]
    # already faster than the queue: only a little more
    assert j.update(2.0, j.v_avg + 3.0, True, 1.35 * (j.v_avg + 3) + 5, 20 * KPH) <= DIFF_V[-1] + 0.01

  def test_red_light_start_is_untouched(self):
    j = JamSmoother(DT)
    drive(j, 30, 15 * KPH)
    assert j.active
    drive(j, STOP_TIME + 1, 0.0, d=5.0)
    assert not j.active
    assert (drive(j, 11, lambda t: min(1.2 * t, 14)) == 0).all()

  def test_short_stop_in_a_jam_stays_active(self):
    j = JamSmoother(DT)
    drive(j, 30, 15 * KPH)
    drive(j, 2.5, 0.0, d=5.0)
    assert j.active

  def test_free_road_and_fast_traffic_are_untouched(self):
    j = JamSmoother(DT)
    for v in (45, 70, 100):
      assert (drive(j, 60, v * KPH) == 0).all()
    assert (drive(j, 60, 15 * KPH, lead=False) == 0).all()

  def test_lets_go_when_traffic_moves_again(self):
    j = JamSmoother(DT)
    drive(j, 40, 15 * KPH)
    assert j.active
    drive(j, 0.1, 25 * KPH, v_lead=36 * KPH)
    assert not j.active

  def test_lets_go_when_far_behind(self):
    j = JamSmoother(DT)
    drive(j, 40, 15 * KPH)
    v = 15 * KPH
    near, mid, far = (j.update(1.1, v, True, 1.35 * v + 5 + e, v) for e in (0, 10, 20))
    assert near < mid < far == 1.1

  def test_lost_lead_starts_over(self):
    j = JamSmoother(DT)
    drive(j, 40, 15 * KPH)
    j.update(1.1, 4.0, False, 0.0, 0.0)
    assert not j.active and j.crawl_t == 0

  def test_never_raises_the_limit(self):
    r = random.Random(1)
    j = JamSmoother(DT)
    odd = [float('nan'), float('inf'), -float('inf'), -5.0, 0.0, 1e9]
    v = vl = 5.0
    for _ in range(300000):
      v = min(max(v + r.uniform(-.2, .2), 0), 14)
      vl = min(max(vl + r.uniform(-.25, .25), -1), 16)
      m = r.choice([2.0, 1.1, .6, .2, 0.0, -.3, -1.2])
      a = [v, r.uniform(0, 60), vl]
      if r.random() < .001:
        a[r.randrange(3)] = r.choice(odd)
      lim = j.update(m, a[0], r.random() > .0005, a[1], a[2])
      assert math.isfinite(lim) and lim <= m
      assert lim >= min(m, DIFF_V[-1])       # never holds the car back completely
