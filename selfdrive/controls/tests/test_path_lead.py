import os
from collections import deque
from types import SimpleNamespace

import pytest

from cereal import car, log
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.lib.path_lead import FAR_DIST, ON_TIME, PathLead

DT = 0.05
LEAD = (34.0, -1)          # the camera is on a car 34 m ahead, no radar point matched


def run(scene, secs, v_ego=13.5, lead=LEAD, steer=0.0, lane=False):
  """scene(t) gives the radar points [(id, distance, sideways from our path, speed)]. Returns [(t, picked id)] and the monitor"""
  m = PathLead()
  hist, out = {}, []
  for i in range(int(round(secs / DT))):
    t = i * DT
    tracks, offs = {}, {}
    for p in scene(t):
      tid, d, off, v = p[:4]
      tracks[tid] = SimpleNamespace(dRel=d, vLead=v, measured=p[4] if len(p) > 4 else True)
      offs[tid] = off
      h = hist.setdefault(tid, deque())
      h.append((t, off))
      while t - h[0][0] > 1.8:
        h.popleft()
    for tid in list(hist):
      if tid not in offs:
        del hist[tid]
    ld = lead(t) if callable(lead) else lead
    out.append((t, m.update(t, v_ego, steer, tracks, offs, hist, ld[0], ld[1], lane)))
  return out, m


def picked(out):
  return {i for _, i in out if i >= 0}


def cut_in(t):
  """2027-01-01 21:04:59: a slower car comes over from the next lane, 21 m ahead"""
  return [(7, 21.5, max(0.1, 1.7 - 0.9 * t), 12.2), (8, 35.5, 0.1, 13.5)]


class TestPathLead:
  def test_car_that_has_just_cut_in(self):
    out, m = run(cut_in, 4.0)
    first = next(t for t, i in out if i == 7)
    inside = (1.7 - 0.9) / 0.9
    assert inside + ON_TIME - DT <= first <= inside + ON_TIME + 3 * DT
    assert all(i == 7 for t, i in out if t > first) and picked(out) == {7}
    assert m.events == []                                       # still going on

  def test_hands_over_once_the_camera_has_it(self):
    out, m = run(cut_in, 6.0, lead=lambda t: (21.0, 7) if t > 3.0 else LEAD)
    assert all(i == -1 for t, i in out if t > 3.0)
    (e,) = m.events
    assert e[2:] == [21.5, 44, 49, 34.0, 1] and 1.5 < e[1] < 2.0
    # the camera has the same car, a little off in distance and without a radar match
    out, m = run(cut_in, 6.0, lead=lambda t: (22.5, -1) if t > 3.0 else LEAD)
    assert all(i == -1 for t, i in out if t > 3.0) and m.events[0][-1] == 1

  @pytest.mark.parametrize("off", [3.3, -3.3, 2.0, -2.0, 1.1])
  def test_next_lane(self, off):
    assert picked(run(lambda t: [(7, 15.0, off, 12.0)], 5.0)[0]) == set()

  @pytest.mark.parametrize("v", [0.0, 2.0, -12.0, 18.0])
  def test_standing_oncoming_and_faster_things(self, v):
    assert picked(run(lambda t: [(7, 20.0, 0.0, v)], 5.0)[0]) == set()

  def test_short_or_unmeasured_points(self):
    assert picked(run(lambda t: [(7, 20.0, 0.0, 12.0)] if t % 1.0 < 0.2 else [], 6.0)[0]) == set()
    assert picked(run(lambda t: [(7, 20.0, 0.0, 12.0, False)], 5.0)[0]) == set()
    assert picked(run(lambda t: [(7, 20.0, 0.0 if t % 0.3 < 0.15 else 1.6, 12.0)], 5.0)[0]) == set()     # jumps in and out

  def test_only_when_closer_than_the_lead(self):
    scene = lambda t: [(7, 20.0, 0.0, 12.0)]
    assert picked(run(scene, 3.0, lead=(20.0, 7))[0]) == set()
    assert picked(run(scene, 3.0, lead=(21.5, 9))[0]) == set()
    assert picked(run(scene, 3.0, lead=(15.0, -1))[0]) == set()
    assert picked(run(scene, 3.0, lead=(None, -1))[0]) == {7}
    assert picked(run(scene, 3.0, lead=(26.0, -1))[0]) == {7}

  def test_range_speed_and_turns(self):
    near = lambda t: [(7, 12.0, 0.0, 9.0)]
    assert picked(run(near, 3.0, v_ego=4.5)[0]) == set()
    assert picked(run(near, 3.0, v_ego=10.0, steer=-90.0)[0]) == set()
    assert picked(run(near, 3.0, v_ego=10.0, steer=-30.0)[0]) == {7}
    assert picked(run(lambda t: [(7, FAR_DIST + 1.0, 0.0, 24.0)], 3.0, v_ego=25.0, lead=(90.0, -1))[0]) == set()
    assert picked(run(lambda t: [(7, 30.0, 0.0, 7.0)], 3.0, v_ego=8.0, lead=(90.0, -1))[0]) == set()      # far for this speed

  def test_lets_go_when_it_leaves(self):
    for speed, latest in ((1.0, 2.5), (0.3, 6.2)):               # quickly, or so slowly that only the distance from the path tells
      out, m = run(lambda t, s=speed: [(7, 20.0, 0.0 if t < 2.0 else min(3.3, (t - 2.0) * s), 12.0)], 16.0)
      last = max(t for t, i in out if i == 7)
      assert 2.0 < last < latest
      (e,) = m.events
      assert e[-1] == 0                                           # the camera never picked it: shows up as such in the record

  def test_overtaking(self):
    # 2026-12-28 19:29: we move over to pass a slower car, the camera already looks at the next one in the new lane
    for speed, lane in ((0.3, True), (0.5, True), (0.7, True), (1.0, True), (1.5, True), (0.7, False), (1.0, False), (1.5, False)):
      scene = lambda t, s=speed: [(7, 30.0 - 2.5 * t, max(0.0, (t - 1.0) * s), 13.8), (8, 38.0, 0.0, 16.0)]
      out, _ = run(scene, 7.0, v_ego=16.3, lead=lambda t: (30.0 - 2.5 * t, 7) if t < 1.7 else (38.0, -1), lane=lane)
      assert sum(i >= 0 for _, i in out) * DT <= 0.1, (speed, lane)

  def test_cut_in_while_we_change_lanes(self):
    out, _ = run(cut_in, 4.0, lane=True)
    assert next(t for t, i in out if i == 7) < 1.4

  def test_nearest_of_two(self):
    assert picked(run(lambda t: [(7, 24.0, 0.2, 12.0), (9, 17.0, -0.3, 12.0)], 3.0)[0]) == {9}


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get_bool(self, key):
    return key in self.on

  def get(self, key, *args, **kwargs):
    return None


class SM(dict):
  def __init__(self):
    self.seen, self.logMonoTime, self.recv_frame = {"modelV2": True, "carState": True}, {"modelV2": 0, "carState": 0}, {"carState": 0}

  def all_checks(self):
    return True


def radar_run(on, scene, secs, camera, v_ego=13.5, blinker=None):
  """the real RadarD.update: camera(t) = (prob, distance from the camera, speed) of the lead"""
  rd = radard.RadarD(0.0)
  rd.params = FakeParams(on)
  rd.cut_in_recorder.q = None
  rd.cut_in_recorder._put = lambda *a: None
  sm, out = SM(), []
  xs = [float(x) for x in range(0, 120, 4)]
  for i in range(int(round(secs / DT))):
    t = i * DT
    m = log.ModelDataV2.new_message()
    m.init("leadsV3", 3)
    prob, x, v = camera(t)
    for k in range(3):
      lead = m.leadsV3[k]
      lead.prob, lead.x, lead.y, lead.v, lead.a = prob, [x] * 6, [0.0] * 6, [v] * 6, [0.0] * 6
      lead.xStd, lead.yStd, lead.vStd, lead.aStd = [1.5] * 6, [0.5] * 6, [1.0] * 6, [1.0] * 6
    m.position.x, m.position.y = xs, [0.0] * len(xs)
    sm["modelV2"] = m
    left, right = blinker(t) if blinker else (False, False)
    sm["carState"] = car.CarState.new_message(vEgo=v_ego, canValid=True, gearShifter=car.CarState.GearShifter.drive, leftBlinker=left,
                                              rightBlinker=right)
    sm.logMonoTime = {"modelV2": int((t + 10) * 1e9), "carState": int((t + 10) * 1e9)}
    sm.recv_frame = {"carState": i}
    rr = car.RadarData.new_message()
    pts = scene(t)
    rr.init("points", len(pts))
    for n, (tid, d, y, vl) in enumerate(pts):
      rr.points[n] = dict(trackId=tid, dRel=d, yRel=y, vRel=vl - v_ego, measured=True)
    rd.update(sm, rr)
    r = rd.radar_state
    out.append((t, r.leadOne.to_dict(), r.leadTwo.to_dict(), r.cutInLeft, r.cutInRight))
  return out, rd


class TestInRadard:
  ON = {"RadarPathLead", "CutInAlert"}
  camera = staticmethod(lambda t: (0.95, 36.0, 13.5))

  def test_becomes_the_second_lead(self):
    new, rd = radar_run(self.ON, cut_in, 4.0, self.camera)
    old, _ = radar_run({"CutInAlert"}, cut_in, 4.0, self.camera)
    assert rd.cut_in_radar_ok
    assert [o[1] for o in new] == [o[1] for o in old]                                    # the first lead never changes
    first = next(t for t, _, two, *_ in new if two["status"] and abs(two["dRel"] - 21.5) < 0.1)
    assert 1.0 < first < 1.5
    assert not any(two["status"] and two["dRel"] < 30 for _, _, two, *_ in old)
    assert [o[3:] for o in new] == [o[3:] for o in old]

  def test_works_without_the_red_frame(self):
    out, rd = radar_run({"RadarPathLead"}, cut_in, 4.0, self.camera)
    assert rd.cut_in_radar_ok and any(two["status"] and two["dRel"] < 22 for _, _, two, *_ in out)
    assert not any(a or b for *_, a, b in out)

  def test_off_only_records(self):
    # default: the car is not affected at all, but the record shows what the rule would have picked
    out, rd = radar_run({"CutInAlert"}, cut_in, 4.0, self.camera)
    on, rd_on = radar_run(self.ON, cut_in, 4.0, self.camera)
    assert not any(two["status"] and two["dRel"] < 30 for _, _, two, *_ in out)
    assert rd.path_lead.tid >= 0 or rd.path_lead.events
    same = lambda p: (p.tid, [e[1:] for e in p.events], p.ev is None)       # without the clock time
    assert same(rd.path_lead) == same(rd_on.path_lead)

  def test_default_is_off(self):
    import re
    keys = open(os.path.join(os.path.dirname(radard.__file__), "../../common/params_keys.h")).read()
    assert re.search(r'"RadarPathLead", \{PERSISTENT, BOOL, "0"\}', keys)

  def test_all_off(self):
    out, _ = radar_run(set(), cut_in, 4.0, self.camera)
    assert not any(two["status"] and two["dRel"] < 30 for _, _, two, *_ in out) and not any(a or b for *_, a, b in out)

  def test_own_turn_signal_to_the_other_side(self):
    # we change to the right lane, the car on the left comes over as well
    scene = lambda t: [(7, 21.5, max(0.1, 2.6 - 0.8 * max(t - 1.0, 0.0)), 12.2)]
    for blinker, lit in (((False, True), True), ((True, False), False), ((True, True), False), ((False, False), True)):
      out, _ = radar_run(self.ON, scene, 5.0, self.camera, blinker=lambda t, b=blinker: b)
      assert any(o[3] for o in out) == lit and not any(o[4] for o in out), blinker
