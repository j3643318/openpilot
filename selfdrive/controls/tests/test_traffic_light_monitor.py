import json
import random
import re
from datetime import datetime

from openpilot.selfdrive.controls.lib import traffic_light_monitor as tl
from openpilot.selfdrive.controls.lib.traffic_light_monitor import TrafficLightMonitor, read_lights, report_lines

DT = 0.05
NAN = float("nan")


def approach(t):
  """50 km/h, braking to a stop at t=20 (from t=13)"""
  return 14.0 if t < 13 else max(14.0 - 2.0 * (t - 13.0), 0.0)


def then_go(t, at=44.0):
  return approach(t) if t < at else 3.0


class Sim:
  def __init__(self, tmp_path, name="l.jsonl"):
    self.path = str(tmp_path / name)
    self.m = TrafficLightMonitor(self.path, threaded=False)

  def run(self, secs, v, plan, lead=lambda t: None, gas=lambda t: False, brake=lambda t: False, drive=lambda t: True, turning=lambda t: False, t0=0.0):
    self.lights = []
    for i in range(int(secs / DT)):
      t = t0 + i * DT
      ln, ve, a = plan(t)
      assert self.m.update(t, v(t), v(t) < 0.05, drive(t), gas(t), brake(t), False, turning(t), lead(t), ln, ve, a) is None
      if not self.lights or self.lights[-1][1] != self.m.light:
        self.lights.append((round(t, 1), self.m.light))
    return self.log

  @property
  def log(self):
    return read_lights(self.path)


def red_then_green(green_at, seen_at=11.0):
  def plan(t):
    if t < seen_at:
      return 140.0, 14.0, 0.0
    if t < green_at:
      left = 14.0 * (13.0 - t) + 49.0 if t < 13 else max(20.0 - t, 0.0) ** 2   # what is left to the stop line
      return max(left, 1.0), 0.0, -1.5
    return 60.0, 9.0, 1.0
  return plan


class TestStops:
  def test_red_light_seen_and_green_seen(self, tmp_path):
    log = Sim(tmp_path).run(50, then_go, red_then_green(40.0))
    assert len(log) == 1
    e = log[0]
    assert e["type"] == "stop" and e["ai"]["s"] > 8 and e["ai"]["kph"] > 45 and e["ai"]["a"] == -1.5
    assert 19 < e["green"] < 22 and 23 < e["wait"] < 25 and e["lead"] is False
    # one line per second before the stop: far plan first, then the plan ends at the stop line
    assert len(e["prof"]) == tl.PROF_LEN and -0.6 < e["prof"][-1][0] <= 0.0 and e["prof"][0][0] <= -10
    assert e["prof"][0][2] == 140 and e["prof"][-1][2] <= 2 and e["prof"][-1][1] <= 3
    assert e["len"][-1][1] == 60 and e["len"][0][1] == 1

  def test_missed_red_light(self, tmp_path):
    log = Sim(tmp_path).run(50, then_go, lambda t: (90.0, 12.0, 0.0) if t < 21 else (3.0, 0.0, -1.0))
    assert len(log) == 1 and log[0]["type"] == "stop" and log[0]["ai"] is None and log[0]["green"] is None

  def test_flicker_is_not_green(self, tmp_path):
    base = red_then_green(1e9)
    log = Sim(tmp_path).run(60, then_go, lambda t: (50.0, 8.0, 0.5) if 30 < t < 30.3 else base(t))
    assert log[0]["green"] is None and log[0]["armed"]

  def test_first_green_counts(self, tmp_path):
    base = red_then_green(1e9)
    log = Sim(tmp_path).run(60, lambda t: then_go(t, 52.0), lambda t: (50.0, 8.0, 0.5) if 30 < t < 35 or 45 < t < 50 else base(t))
    assert 10 < log[0]["green"] < 11

  def test_following_a_car_is_not_a_red_light(self, tmp_path):
    s = Sim(tmp_path)
    assert s.run(60, then_go, red_then_green(40.0), lead=lambda t: max(40.0 - 2 * max(t - 5, 0), 5.0)) == []

  def test_cars_and_people_crossing_in_front_while_waiting(self, tmp_path):
    # seen in the morning video: scooters, buses and people cross right in front while we wait in the first row
    def crossing(t):
      return 8.0 if t > 19.5 and (t % 7) < 2.0 else None
    log = Sim(tmp_path).run(50, then_go, red_then_green(40.0), lead=crossing)
    assert len(log) == 1 and log[0]["lead"] is False and log[0]["ai"] is not None and log[0]["green"] is not None
    # also when the model never said it wanted to stop, and something is passing at the very moment we stop
    log = Sim(tmp_path, "b").run(50, then_go, lambda t: (90.0, 12.0, 0.0) if t < 21 else (3.0, 0.0, -1.0), lead=lambda t: 8.0 if 19 < t < 24 else None)
    assert len(log) == 1 and log[0]["ai"] is None and log[0]["lead"] is False

  def test_a_car_across_the_junction_is_not_a_lead(self, tmp_path):
    log = Sim(tmp_path).run(60, then_go, red_then_green(40.0), lead=lambda t: 45.0 if t > 22 else None)
    assert log[0]["green"] is not None and log[0]["lead"] is False

  def test_crawling_is_not_a_stop(self, tmp_path):
    assert Sim(tmp_path).run(60, lambda t: 2.0 if int(t / 5) % 2 else 0.0, lambda t: (3.0, 0.0, -0.5)) == []

  def test_parking(self, tmp_path):
    assert Sim(tmp_path).run(60, approach, red_then_green(40.0), drive=lambda t: t < 30) == []

  def test_two_long_waits_in_a_row(self, tmp_path):
    # the last junctions of the morning drive: 106 s, a short bit of driving, 88 s
    def v(t):
      if t < 126:
        return approach(t)
      return 8.0 if t < 138 else max(8.0 - 2.0 * (t - 138), 0.0) if t < 230 else 5.0

    def plan(t):
      if t < 11 or 126 <= t < 134 or t >= 229:
        return 100.0, 12.0, 0.5
      if t >= 125.5 and t < 126:
        return 80.0, 10.0, 1.0
      left = max((20.0 - t), 0) ** 2 if t < 126 else max(142.0 - t, 0.0) * 4
      return max(left, 1.0), 0.0, -1.0
    log = Sim(tmp_path).run(240, v, plan)
    assert [e["type"] for e in log] == ["stop", "stop"]
    assert 105 < log[0]["wait"] < 107 and 87 < log[1]["wait"] < 89 and all(e["ai"] for e in log)


class TestWantedToStop:
  def test_but_the_car_went_on(self, tmp_path):
    log = Sim(tmp_path).run(40, lambda t: 14.0, lambda t: (50.0, 0.0, -1.8) if 10 < t < 13 else (140.0, 14.0, 0.0), brake=lambda t: 11 < t < 11.5)
    assert [e["type"] for e in log] == ["ai_only"]
    e = log[0]
    assert 2.7 < e["s"] < 3.2 and e["a"] == -1.8 and e["brk"] and not e["gas"] and e["kph"] == 50.4
    assert e["prof"][0][0] < 0 < e["prof"][-1][0]          # before and after

  def test_short_glimpse_is_ignored(self, tmp_path):
    assert Sim(tmp_path).run(40, lambda t: 14.0, lambda t: (50.0, 0.0, -1.8) if 10 < t < 10.2 else (140.0, 14.0, 0.0)) == []

  def test_because_of_a_car(self, tmp_path):
    assert Sim(tmp_path).run(40, lambda t: 14.0, lambda t: (50.0, 0.0, -1.8) if 10 < t < 13 else (140.0, 14.0, 0.0), lead=lambda t: 45.0) == []


class TestDisplay:
  """What the small traffic light on the driving screen shows: a list of (time, light) changes."""

  def show(self, tmp_path, *args, **kw):
    s = Sim(tmp_path)
    s.run(*args, **kw)
    return s.lights

  def test_red_until_green_then_off_after_driving_away(self, tmp_path):
    got = self.show(tmp_path, 60, then_go, red_then_green(40.0))
    assert [x for _, x in got] == [tl.NONE, tl.RED, tl.GREEN, tl.NONE]
    t = [x for x, _ in got]
    assert 11 <= t[1] < 11.6 and 40.4 < t[2] < 40.7 and 46.5 < t[3] < 47.5     # drives off at 44 s

  def test_dark_behind_a_car(self, tmp_path):
    assert self.show(tmp_path, 60, then_go, red_then_green(40.0), lead=lambda t: max(40.0 - 2 * max(t - 5, 0), 5.0)) == [(0.0, tl.NONE)]
    # also when the car in front stopped a moment after us
    got = self.show(tmp_path, 40, approach, red_then_green(1e9), lead=lambda t: 6.0 if t > 25 else None)
    assert [x for _, x in got] == [tl.NONE, tl.RED, tl.NONE] and 27 < got[-1][0] < 27.3

  def test_stays_red_while_others_cross_in_front(self, tmp_path):
    got = self.show(tmp_path, 39, approach, red_then_green(40.0), lead=lambda t: 8.0 if t > 19.5 and (t % 7) < 1.8 else None)
    assert [x for _, x in got] == [tl.NONE, tl.RED]

  def test_no_flicker(self, tmp_path):
    # the model wavers while slowing down
    base = red_then_green(1e9)
    got = self.show(tmp_path, 30, approach, lambda t: (60.0, 5.0, 0.0) if 14 < t < 14.8 else base(t))
    assert [x for _, x in got] == [tl.NONE, tl.RED]
    got = self.show(tmp_path, 60, approach, lambda t: (50.0, 8.0, 0.5) if 30 < t < 30.3 else base(t))
    assert [x for _, x in got] == [tl.NONE, tl.RED]

  def test_first_in_row_after_the_car_in_front_left(self, tmp_path):
    # crawled up behind someone, he got through and we are first now: red, although this stop is not kept in the record
    s = Sim(tmp_path)
    assert s.run(40, lambda t: 1.5 if t < 5 else 0.0, lambda t: (3.0, 0.0, -0.5), lead=lambda t: 5.0 if t < 10 else None) == []
    assert [x for _, x in s.lights] == [tl.NONE, tl.RED] and 11 <= s.lights[-1][0] < 11.3

  def test_creeping_up_to_the_line_stays_red(self, tmp_path):
    got = self.show(tmp_path, 39, lambda t: 1.0 if 28 < t < 30 else approach(t), red_then_green(1e9))
    assert [x for _, x in got] == [tl.NONE, tl.RED]

  def test_green_can_turn_red_again(self, tmp_path):
    base = red_then_green(1e9)
    got = self.show(tmp_path, 60, approach, lambda t: (50.0, 8.0, 0.5) if 30 < t < 35 else base(t))
    assert [x for _, x in got] == [tl.NONE, tl.RED, tl.GREEN, tl.RED]

  def test_off_when_driving_parked_or_data_stops(self, tmp_path):
    assert self.show(tmp_path, 30, lambda t: 14.0, lambda t: (140.0, 14.0, 0.0)) == [(0.0, tl.NONE)]
    assert self.show(tmp_path, 60, approach, red_then_green(1e9), drive=lambda t: t < 30)[-1] == (30.0, tl.NONE)


class TestFile:
  def test_time_is_when_it_happened(self, tmp_path, monkeypatch):
    # the line is written when we drive off; the time in it is when we stopped, so that it can be looked up in the video
    now = {"t": 1_798_600_000.0}

    class Clock(datetime):
      @classmethod
      def now(cls, tz=None):
        return datetime.fromtimestamp(now["t"], tz)
    monkeypatch.setattr(tl, "datetime", Clock)
    s = Sim(tmp_path)
    for i in range(int(50 / DT)):
      t = i * DT
      now["t"] = 1_798_600_000.0 + t
      ln, ve, a = red_then_green(40.0)(t)
      s.m.update(t, then_go(t), then_go(t) < 0.05, True, False, False, False, False, None, ln, ve, a)
    assert s.log[0]["ts"] == datetime.fromtimestamp(1_798_600_020.0, tl.LOCAL_TZ).strftime("%Y-%m-%d %H:%M:%S")

  def test_data_gap_starts_over(self, tmp_path):
    s = Sim(tmp_path)
    s.run(30, approach, red_then_green(1e9))
    assert s.run(5, lambda t: 3.0, lambda t: (60.0, 9.0, 1.0), t0=40.0) == []

  def test_bad_numbers_are_skipped(self, tmp_path):
    base = red_then_green(40.0)
    log = Sim(tmp_path).run(50, then_go, lambda t: (NAN, NAN, NAN) if int(t / DT) % 5 == 0 else base(t))
    assert len(log) == 1 and log[0]["ai"] and log[0]["green"]

  def test_random_input_never_raises(self, tmp_path):
    rnd = random.Random(1)
    s = Sim(tmp_path)
    t = 0.0
    for _ in range(60000):
      t += rnd.choice([0.05, 0.05, 0.05, 0.0, 0.3, 2.0, -0.1]) if rnd.random() < 0.05 else 0.05
      v = rnd.choice([0.0, rnd.uniform(0, 30)]) if rnd.random() < 0.02 or _ == 0 else v
      pick = [rnd.uniform(-5, 200), rnd.uniform(-1, 30), rnd.uniform(-4, 2)]
      if rnd.random() < 0.01:
        pick[rnd.randrange(3)] = rnd.choice([NAN, float("inf"), -float("inf")])
      s.m.update(t, v, v < 0.05, rnd.random() > 0.001, rnd.random() < 0.1, rnd.random() < 0.1, True, rnd.random() < 0.1,
                 rnd.choice([None, rnd.uniform(0, 100)]), *pick)
    for e in s.log:
      json.dumps(e, allow_nan=False)

  def test_file_is_trimmed_and_page_text(self, tmp_path):
    s = Sim(tmp_path)
    assert report_lines(s.path) == ["還沒有資料"]
    for i in range(3000):
      s.m._emit({"type": "ai_only", "i": i, "pad": "x" * 60})
    assert len(read_lights(s.path, 10**6)) < 2500 and s.log[-1]["i"] == 2999 and len(s.log) == tl.MAX_LINES
    assert len(report_lines(s.path)) == 43
    with open(s.path, "a") as f:
      f.write('{"type":"stop","ts":\n')               # power cut in the middle of a line
    assert len(report_lines(s.path)) == 43

  def test_nothing_is_sent_out(self):
    # record only: the module must not know about messages, sounds or the experimental mode switch
    with open(tl.__file__, encoding="utf8") as f:
      code = f.read()
    assert not re.search(r"messaging|cereal|Params|soundd|put_bool", code)
