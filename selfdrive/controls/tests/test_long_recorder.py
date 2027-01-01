import json

from openpilot.selfdrive.controls.lib import long_recorder as lr
from openpilot.selfdrive.controls.lib.cut_in_recorder import read_events
from openpilot.selfdrive.controls.lib.long_recorder import BRAKE, DRIVING, GAS, RADAR, STOPPING, LongRecorder, report_lines

DT = 0.05


def new(tmp_path):
  return LongRecorder(str(tmp_path / "l.jsonl"), threaded=False)


def drive(r, secs, t0=0.0, v=13.0, a=0.0, on=True, stopping=False, gas=False, brake=False, lead=(20.0, 12.0, True)):
  f = lambda x, t: x(t) if callable(x) else x
  for i in range(int(round(secs / DT))):
    t = i * DT
    r.update(t0 + t, f(v, t), f(a, t), f(a, t) - 0.1, f(a, t) - 0.2, f(on, t), f(stopping, t), f(gas, t), f(brake, t), 50.0, f(lead, t))
  return t0 + secs


class TestLongRecorder:
  def test_brake_while_the_system_drives(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 30.0)
    drive(r, 8.0, t, a=-1.0, on=lambda t: False, brake=lambda t: t < 2)      # the system leaves in the same frame
    (e,) = read_events(r.path)
    assert e["why"] == [["brake", 0.0]] and e["set"] == 50 and -10.3 < e["t0"] <= -9.7
    assert 58 <= len(e["s"]) <= 62
    assert e["s"][0] == [46.8, 0.0, -0.1, -0.2, 20.0, 43.2, DRIVING + RADAR]
    assert e["s"][45][-1] == BRAKE + RADAR and e["s"][-1][-1] == RADAR

  def test_not_driving_is_not_recorded(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 20.0, on=False)
    t = drive(r, 5.0, t, on=False, brake=True, a=-4.0)
    t = drive(r, 5.0, t, on=False, gas=True)
    drive(r, 20.0, t, on=False, v=lambda t: max(13 - t, 0))
    assert read_events(r.path) == []

  def test_gas_and_hard_brake(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 15.0)
    t = drive(r, 20.0, t, gas=lambda t: 1 < t < 3, on=lambda t: not 1 < t < 3)
    t = drive(r, 20.0, t, a=lambda t: -3.2 if 1 < t < 3 or 3.5 < t < 4 else -2.0 if t < 4 else 0.0)      # one brake, two peaks
    a, b = read_events(r.path)
    assert [w[0] for w in a["why"]] == ["gas"] and a["s"][45][-1] == GAS + RADAR
    assert [w[0] for w in b["why"]] == ["hard"]

  def test_stop_and_roll(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 15.0, v=8.0)
    t = drive(r, 8.0, t, v=lambda t: 8.0 - t, a=-1.0, lead=lambda t: (1.7 + (8 - t) ** 2 / 2, 0.0, True))
    # stands for a second, then creeps on until the driver brakes: the evening of 2027-01-01
    t = drive(r, 6.0, t, v=lambda t: 0.0 if t < 1 else 0.05 * (t - 1) + 0.05, stopping=True, lead=(1.7, 0.0, True))
    drive(r, 10.0, t, v=0.0, on=False, brake=True, lead=(1.0, 0.0, True))
    (e,) = read_events(r.path)
    assert [w[0] for w in e["why"]] == ["stop", "brake"]
    assert 1.6 < e["gap"] < 1.8 and 0.7 < e["roll"] < 1.0
    assert any(s[-1] == DRIVING + RADAR + STOPPING for s in e["s"])

  def test_foot_on_the_brake_at_a_red_light(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 15.0, v=8.0)
    t = drive(r, 8.0, t, v=lambda t: 8.0 - t, a=-1.0)
    t = drive(r, 20.0, t, v=0.0, stopping=True)
    drive(r, 20.0, t, v=0.0, on=lambda t: t < 0.1, brake=True)
    (e,) = read_events(r.path)
    assert [w[0] for w in e["why"]] == ["stop"] and e["roll"] == 0.0

  def test_limits(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 15.0)
    for _ in range(40):
      t = drive(r, 1.0, t, brake=True, on=False)
      t = drive(r, 14.0, t)
    assert len(read_events(r.path)) == lr.MAX_PER_DRIVE["brake"]
    # braking again and again is one record, with an end
    r = LongRecorder(str(tmp_path / "m.jsonl"), threaded=False)
    t = drive(r, 15.0)
    drive(r, 60.0, t, brake=lambda t: t % 2 < 1, on=lambda t: t % 2 >= 1)
    e = read_events(r.path)[0]
    assert len(e["s"]) * lr.ROW_DT <= lr.MAX_LEN + 1 and len(e["why"]) > 3

  def test_no_lead_and_first_seconds(self, tmp_path):
    r = new(tmp_path)
    t = drive(r, 2.0, lead=None)
    drive(r, 8.0, t, lead=None, brake=True, on=False)
    (e,) = read_events(r.path)
    assert e["s"][0][4] is None and e["t0"] >= -2.1

  def test_report(self, tmp_path):
    path = str(tmp_path / "l.jsonl")
    assert len(report_lines(path)) == 1
    r = LongRecorder(path, threaded=False)
    t = drive(r, 15.0)
    for i in range(20):
      t = drive(r, 8.0, t, v=lambda t: 8.0 - t, a=-1.0)
      t = drive(r, 12.0, t, v=0.0, stopping=True)
      t = drive(r, 12.0, t, v=8.0)
      if i in (2, 5):
        t = drive(r, 1.0, t, v=8.0, brake=True, on=False)
        t = drive(r, 12.0, t, v=8.0)
    lines = report_lines(path, 12)
    ev = [json.loads(x) for x in lines[1:]]
    assert len(ev) == 14 and [e["why"][0][0] for e in ev].count("brake") == 2       # a brake is never pushed out by plain stops
    assert ev[0] == read_events(path)[-1]                                          # newest first
    assert max(len(x) for x in lines[1:]) < 3500
    with open(path, "a", encoding="utf8") as f:
      f.write("broken\n{}\n[]\n")
    assert len(report_lines(path, 12)) == 15
