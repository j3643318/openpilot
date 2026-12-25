import json
import os

from openpilot.selfdrive.controls.lib.cut_in_monitor import CutInMonitor
from openpilot.selfdrive.controls.lib import cut_in_recorder as rec
from openpilot.selfdrive.controls.lib.cut_in_recorder import CutInRecorder, read_events

DT = 0.05
NO_LEAD = (0.0, 0.0, 0.0)
CFG = {"alert": True, "sound": False, "brake": False, "brake_kph": 60, "sound_kph": 60}


class Lead:
  status = False
  dRel = 0.0
  vRel = 0.0
  radar = False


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
