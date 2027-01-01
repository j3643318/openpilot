import json
import os

from openpilot.selfdrive.controls.lib.cut_in_monitor import CutInMonitor, RadarSideMonitor
from openpilot.selfdrive.controls.lib import cut_in_recorder as rec
from openpilot.selfdrive.controls.lib.cut_in_recorder import CutInRecorder, read_events

DT = 0.05
NO_LEAD = (0.0, 0.0, 0.0)
CFG = {"alert": True, "sound": False, "brake": False, "brake_kph": 60}


class Lead:
  status = False
  dRel = 0.0
  vRel = 0.0
  radar = False


class RadarLead:
  def __init__(self, track_id, d):
    self.status, self.radar, self.radarTrackId, self.dRel, self.vRel = True, True, track_id, d, 0.0


XS = [0.0, 2.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0, 90.0, 150.0]
STRAIGHT = (XS, [0.0] * len(XS))


def run_radar(path, speed=0.8, duration=14.0, v_ego=10.0, becomes_lead=True, blinker=False, threaded=False):
  """A car 18 m ahead in the left lane (radar track 7) moves over from t=2 s with the given sideways speed.
  Once it is within 0.4 m of our path the camera model recognises it and it is our lead (if becomes_lead).
  A second car keeps its lane on the right. Returns the recorded events."""
  radar, m = RadarSideMonitor(), CutInMonitor()
  r = CutInRecorder(path, threaded=threaded)
  for i in range(int(duration / DT)):
    t = i * DT
    off = max(3.3 - max(t - 2.0, 0.0) * speed, 0.0)
    if not becomes_lead and off < 1.9:
      off = min(1.9 + (t - 2.0 - 1.4 / speed) * speed, 3.3)   # gives up and goes back
    pts = [(7, 18.0, off, 0.0, 10.0, True), (8, 25.0, -3.2, 0.0, 10.0, True)]
    is_lead = becomes_lead and off < 0.4
    lead = RadarLead(7, 18.0) if is_lead else Lead()
    leads = [(0.9, 18.0 + 1.52, -off)] * 3 if is_lead else [NO_LEAD] * 3
    side = radar.update(t, v_ego, pts, STRAIGHT, lead.dRel if lead.status else None, 7 if is_lead else -1, blinker)
    m.update(t, v_ego, leads, side)
    info = {"n": len(pts), "ok": True, "path": True, "blinker": blinker, "cand": radar.cand, "hist": radar.hist,
            "pts": [(tid, d, radar.offs[tid], vl) for tid, d, _, _, vl, _ in pts]}
    r.update(t, v_ego, leads, m, lead, False, CFG, info)
  return read_events(path)


def cut_in(t, comes_in=True):
  """A car 9 m ahead in the left lane starts moving over at t=5 s. With comes_in=False it gives up half way."""
  p = min(max((t - 5.0) / 3.0, 0.0), 1.0)
  if not comes_in and t > 6.6:
    return [NO_LEAD, NO_LEAD, NO_LEAD]
  y = -(3.4 - 3.4 * p)
  prob4 = min(p * 2.2, 1.0)
  prob2 = min(max(p * 2.2 - 0.5, 0.0), 1.0)
  prob0 = min(max(p * 2.2 - 1.2, 0.0), 1.0)
  return [(prob0, 9.0, y), (prob2, 9.0, y), (prob4, 9.0, y)]


def run(scene, path, duration=14.0, v_ego=8.0):
  m = CutInMonitor()
  r = CutInRecorder(path, threaded=False)
  for i in range(int(duration / DT)):
    t = i * DT
    leads = scene(t)
    m.update(t, v_ego, leads)
    r.update(t, v_ego, leads, m, Lead(), False, CFG)
  return read_events(path)


class TestCutInRecorder:
  def test_real_cut_in_is_recorded(self, tmp_path):
    ev = run(cut_in, str(tmp_path / "log.jsonl"))
    assert len(ev) == 1
    e = ev[0]
    assert e["type"] == "cut_in" and e["side"] == "L" and e["became_lead"] is True
    assert e["kph"] == 28.8 and e["idx"] in (1, 2) and e["dur"] > 0.5 and len(e["s"]) >= 2
    assert e["cfg"] == CFG and "ts" in e

  def test_abandoned_cut_in_is_marked(self, tmp_path):
    ev = run(lambda t: cut_in(t, comes_in=False), str(tmp_path / "log.jsonl"))
    assert [e["type"] for e in ev] == ["cut_in"] and ev[0]["became_lead"] is False

  def test_nothing_recorded_without_traffic(self, tmp_path):
    path = str(tmp_path / "log.jsonl")
    assert run(lambda t: [NO_LEAD] * 3, path) == [] and not os.path.exists(path)
    lead = (0.95, 20.0, 0.1)
    assert run(lambda t: [lead] * 3, path) == []

  def test_new_closer_lead_without_alert(self, tmp_path):
    # a car suddenly is our lead, much closer than the one before, and no alert was shown
    far, near = (0.95, 40.0, 0.0), (0.95, 9.0, 0.0)
    ev = run(lambda t: [far if t < 6.0 else near] * 3, str(tmp_path / "log.jsonl"))
    assert [e["type"] for e in ev] == ["new_lead_no_alert"] and ev[0]["lead"][1] == round(9.0 - 1.52, 1)

  def test_file_is_trimmed(self, tmp_path, monkeypatch):
    monkeypatch.setattr(rec, "MAX_FILE_BYTES", 2000)
    monkeypatch.setattr(rec, "KEEP_LINES", 5)
    path = str(tmp_path / "log.jsonl")
    for i in range(200):
      rec.append_line(path, json.dumps({"n": i, "pad": "x" * 40}))
    ev = read_events(path)
    assert len(ev) <= 60 and ev[-1]["n"] == 199 and os.path.getsize(path) <= 2200

  def test_never_raises(self, tmp_path):
    r = CutInRecorder(str(tmp_path / "no" / "such" / "dir" / "log.jsonl"), threaded=False)
    m = CutInMonitor()
    for bad in (None, [], [(1, 2)], [("a", "b", "c")] * 3, [(float("nan"),) * 3] * 3):
      r.update(0.0, 8.0, bad, m, Lead(), False, CFG)
    # a path that cannot be written must not raise either
    r2 = CutInRecorder("/proc/cut_in_recorder_test/log.jsonl", threaded=False)
    for i in range(int(14.0 / DT)):
      t = i * DT
      leads = cut_in(t)
      m.update(t, 8.0, leads)
      r2.update(t, 8.0, leads, m, Lead(), False, CFG)
    assert r2.ok is False

  def test_unreadable_lines_are_skipped(self, tmp_path):
    path = tmp_path / "log.jsonl"
    path.write_text('{"type":"cut_in"}\nnot json\n\n{"type":"x"}\n', encoding="utf8")
    assert [e["type"] for e in read_events(str(path))] == ["cut_in", "x"]

  def test_radar_cut_in_is_recorded_with_the_seconds_before(self, tmp_path):
    ev = run_radar(str(tmp_path / "log.jsonl"))
    cut = [e for e in ev if e["type"] == "cut_in"]
    assert len(cut) == 1
    e = cut[0]
    assert e["src"] == "r" and e["side"] == "L" and e["idx"] == 0 and e["sub"] is False
    assert e["r"]["id"] == 7 and e["r"]["d"] == 18.0 and 2.0 < e["r"]["off"] < 3.0 and e["r"]["lv"] > 0.4 and e["r"]["mv"] >= 0.35
    # the target's own sideways readings at full rate (every 0.05 s) for the last moments before the alert
    f = e["fine"]
    assert len(f) >= 20 and f[-1][0] == 0 and abs(f[-1][0] - f[-2][0] - 0.05) < 1e-6 and f[0][1] > f[-1][1] == e["r"]["off"]
    assert e["y"] == -e["r"]["off"] and e["became_lead"] is True
    # the seconds before the alert: time, speed, the three camera predictions, the radar targets, the picked target
    h = e["hist"]
    assert len(h) >= 10 and h[0][0] < -1.5 and h[-1][0] <= 0 and h[-1][1] == 36
    assert len(h[-1][2]) == 3 and [q[0] for q in h[-1][3]] == [7, 8]
    assert h[0][3][0][2] > h[-1][3][0][2] > 1.5                        # track 7 was further out before
    # the same car is also listed as a real cut-in seen by the radar, with the alert given
    real = [e for e in ev if e["type"] == "side_lead"]
    assert len(real) == 1 and real[0]["id"] == 7 and real[0]["side"] == "L" and real[0]["alerted"] is True and "hist" not in real[0]
    assert real[0]["v"] == 10.0 and len(real[0]["fine"]) >= 20
    assert len(ev) == 2

  def test_radar_alert_for_a_car_that_goes_back(self, tmp_path):
    ev = run_radar(str(tmp_path / "log.jsonl"), becomes_lead=False)
    assert [e["type"] for e in ev] == ["cut_in"] and ev[0]["src"] == "r" and ev[0]["became_lead"] is False

  def test_real_cut_in_without_alert_is_listed(self, tmp_path):
    # too slow for the radar check to call it a cut-in, but it does end up as our lead: recorded as missed, with history
    ev = run_radar(str(tmp_path / "log.jsonl"), speed=0.3, duration=20.0)
    real = [e for e in ev if e["type"] == "side_lead"]
    assert [e["type"] for e in ev if e["type"] == "cut_in"] == []
    assert len(real) == 1 and real[0]["alerted"] is False and real[0]["blinker"] is False and len(real[0]["hist"]) >= 10
    assert real[0]["from"] >= 1.5 and 0 < real[0]["dt"] <= 5.0

  def test_own_lane_change_is_marked(self, tmp_path):
    ev = run_radar(str(tmp_path / "log.jsonl"), blinker=True)
    # no alert while our own blinker is on; what is recorded is marked, so it is not counted as a missed cut-in
    assert sorted(e["type"] for e in ev) == ["new_lead_no_alert", "side_lead"]
    assert all(e["blinker"] is True for e in ev) and all(e.get("alerted", False) is False for e in ev)

  def test_status_file(self, tmp_path):
    path = str(tmp_path / "log.jsonl")
    run_radar(path, duration=45.0)
    st = rec.read_status(path)
    assert st["radar_max"] == 2 and st["radar_now"] == 2 and st["path_pct"] == 100 and st["radar_check_ok"] is True
    assert st["alerts"] == 1 and st["radar_alerts"] == 1 and st["kph"] == 36
    assert rec.read_status(str(tmp_path / "nothing" / "log.jsonl")) == {}

  def test_same_distance_flicker_is_not_a_miss(self, tmp_path):
    # the camera's confidence for one and the same car crosses 50 % again and again: not a new lead
    def scene(t):
      return [(0.6 if int(t * 2) % 2 else 0.4, 30.0, 0.1)] * 3
    assert run(scene, str(tmp_path / "log.jsonl"), duration=30.0) == []
    # a 5 m jump of the distance to the lead we already had is not one either
    assert run(lambda t: [(0.95, 34.0 if t < 6 else 29.0, 0.1)] * 3, str(tmp_path / "log2.jsonl")) == []

  def test_threaded_writer(self, tmp_path):
    import time
    path = str(tmp_path / "log.jsonl")
    run_radar(path, duration=30.0, threaded=True)
    for _ in range(100):
      if len(read_events(path)) == 2 and rec.read_status(path):
        break
      time.sleep(0.05)
    assert sorted(e["type"] for e in read_events(path)) == ["cut_in", "side_lead"] and rec.read_status(path)["radar_max"] == 2

  def test_stopped_cars_and_second_points_are_not_listed_as_cut_ins(self, tmp_path):
    # seen in a real drive: rolling up to a queue, the radar's sideways reading of the stopped car ahead jumps around,
    # and the radar tracks two points on one car
    def drive(path, v_lead, second):
      radar, m = RadarSideMonitor(), CutInMonitor()
      r = CutInRecorder(path, threaded=False)
      for i in range(int(12.0 / DT)):
        t = i * DT
        off = 2.0 if t < 3.0 else 0.3
        pts = [(7, 18.0, off, v_lead - 10.0, v_lead, True)] + ([(9, 18.6, off + 0.2, v_lead - 10.0, v_lead, True)] if second else [])
        lead = RadarLead(7 if t < 4.5 or not second else 9, 18.0)   # a second later the lead is matched to the other point
        lead.status = t >= 3.5
        leads = [(0.9, 19.5, -0.3)] * 3
        side = radar.update(t, 10.0, pts, STRAIGHT, None, -1, False)
        m.update(t, 10.0, leads, side)
        r.update(t, 10.0, leads, m, lead, False, CFG, {"n": len(pts), "ok": True, "path": True, "blinker": False, "cand": radar.cand,
                                                       "hist": radar.hist, "pts": [(q[0], q[1], radar.offs[q[0]], q[4]) for q in pts]})
      return [e for e in read_events(path) if e["type"] == "side_lead"]
    assert drive(str(tmp_path / "a.jsonl"), 0.0, False) == []            # stopped car: nothing
    assert len(drive(str(tmp_path / "b.jsonl"), 10.0, False)) == 1       # moving car: listed
    assert len(drive(str(tmp_path / "c.jsonl"), 10.0, True)) == 1        # two points on it: listed once

  def test_creeping_and_own_lead_wobble_are_not_listed_as_cut_ins(self, tmp_path):
    # seen in a real drive: (a) rolling at walking pace, close readings jump sideways; (b) the sideways reading of the car we are
    # already following, 40-60 m ahead, wanders past 1.5 m and back. Neither is a car coming over from the next lane.
    def drive(path, v_ego, lead_from):
      radar, m = RadarSideMonitor(), CutInMonitor()
      r = CutInRecorder(path, threaded=False)
      for i in range(int(12.0 / DT)):
        t = i * DT
        off = 2.0 if 3.0 <= t < 3.6 else 0.3
        pts = [(7, 18.0, off, 0.0, v_ego, True)]
        lead = RadarLead(7, 18.0)
        lead.status = t >= lead_from
        leads = [(0.9, 19.5, -0.3)] * 3
        side = radar.update(t, v_ego, pts, STRAIGHT, None, -1, False)
        m.update(t, v_ego, leads, side)
        r.update(t, v_ego, leads, m, lead, False, CFG, {"n": 1, "ok": True, "path": True, "blinker": False, "cand": radar.cand,
                                                        "hist": radar.hist, "pts": [(7, 18.0, radar.offs[7], v_ego)]})
      return [e for e in read_events(path) if e["type"] == "side_lead"]
    assert len(drive(str(tmp_path / "a.jsonl"), 10.0, 3.7)) == 1    # was beside us, then became our lead: listed
    assert drive(str(tmp_path / "b.jsonl"), 2.0, 3.7) == []          # same thing at walking pace: not listed
    assert drive(str(tmp_path / "c.jsonl"), 10.0, 0.0) == []         # it was our lead all along: not listed

  def test_time_stamp_is_taiwan_time(self):
    from datetime import datetime, timezone
    now = datetime.now(timezone.utc)
    ts = datetime.strptime(rec.now_str(), "%Y-%m-%d %H:%M:%S")
    assert abs((ts - now.replace(tzinfo=None)).total_seconds() - 8 * 3600) < 5

  def test_stray_reading_and_second_point_on_the_same_car_are_not_cut_ins(self, tmp_path):
    # seen in a real drive at 80 km/h: (a) a new radar point on the car we already follow starts with one reading 1.6 m to the
    # side; (b) a second point on that same car (a wide vehicle) sits 1.5-2 m to the side for a second, then jumps to the middle.
    def drive(path, side_from, side_to, own_lead_point):
      radar, m = RadarSideMonitor(), CutInMonitor()
      r = CutInRecorder(path, threaded=False)
      v_ego = 22.0
      for i in range(int(10.0 / DT)):
        t = i * DT
        pts = [(9, 47.0, 1.7 if side_from <= t < side_to else 0.2, 0.0, v_ego, True)] if t >= 3.0 else []
        if own_lead_point:
          pts.append((7, 47.2, 0.1, 0.0, v_ego, True))
        lead = RadarLead(9 if t >= side_to + 0.3 else 7, 47.0)
        lead.status = own_lead_point or t >= side_to + 0.3
        leads = [(0.9, 48.5, 0.0)] * 3
        side = radar.update(t, v_ego, pts, STRAIGHT, None, -1, False)
        m.update(t, v_ego, leads, side)
        offs = [(q[0], q[1], radar.offs.get(q[0], q[2]), v_ego) for q in pts]
        r.update(t, v_ego, leads, m, lead, False, CFG, {"n": len(pts), "ok": True, "path": True, "blinker": False, "cand": radar.cand,
                                                        "hist": radar.hist, "pts": offs})
      return [e for e in read_events(path) if e["type"] == "side_lead"]
    assert len(drive(str(tmp_path / "a.jsonl"), 3.0, 4.0, False)) == 1    # beside us for a second, nothing else there: a cut-in
    assert drive(str(tmp_path / "b.jsonl"), 3.0, 3.1, False) == []        # two readings to the side only
    assert drive(str(tmp_path / "c.jsonl"), 3.0, 4.0, True) == []         # another point of the same car was in front all along


def test_record_page_keeps_the_radar_data_of_missed_cut_ins():
  from openpilot.selfdrive.controls.lib.cut_in_report import MISS_RAW, _pick_raw
  def side(i, **kw):
    return {"type": "side_lead", "n": i, "kph": 40.0, "d": 14.0, "v": 10.0, "alerted": False, "blinker": False, "hist": [i], **kw}
  ev = [side(0), side(1, blinker=True), side(2, alerted=True), side(3, v=20.0), side(4, d=90.0)]
  ev += [{"type": "cut_in", "n": 5 + i, "hist": [i]} for i in range(50)] + [{"type": "new_lead_no_alert", "n": 55, "hist": [1]}]
  got = _pick_raw(ev, 40)
  assert len(got) == 40 and [e["n"] for e in got] == sorted(e["n"] for e in got)
  assert got[0]["n"] == 0 and all("hist" in e for e in got) and sum(e["type"] == "cut_in" for e in got) == 39
  got = _pick_raw(ev, 200)
  assert len(got) == len(ev) and {e["n"] for e in got if "hist" in e} == {0, *range(5, 55)}
  assert sum("hist" in e for e in _pick_raw([side(i) for i in range(20)], 40)) == MISS_RAW
  assert _pick_raw(ev, 0) == [] and len(_pick_raw(ev, 1)) == 1


def test_record_page_lists_the_newest_raw_data_first(tmp_path):
  """手機把整頁存下來會在後面截掉: 新的一趟要排在前面"""
  from openpilot.selfdrive.controls.lib.cut_in_report import build_report
  p = tmp_path / "cutin_log.jsonl"
  p.write_text("".join(json.dumps({"type": "cut_in", "src": "r", "side": "R", "ts": f"2027-01-01 20:{i:02d}:00", "r": {"id": i}}) + "\n" for i in range(30)))
  rows = [json.loads(x) for x in build_report(str(p), raw=16).split("原始資料")[1].split("\n") if x.startswith("{")]
  assert [e["r"]["id"] for e in rows] == list(range(29, 13, -1))
