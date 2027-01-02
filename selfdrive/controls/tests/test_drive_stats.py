import math

from openpilot.selfdrive.controls.lib import drive_stats as ds
from openpilot.selfdrive.controls.lib.drive_stats import DriveStats, Reversals, read_drives, report_lines

DT = 0.05


def drive(st, secs, t0=0.0, v=lambda t: 20.0, a=lambda t: 0.0, steer=lambda t: 0.0, pressed=lambda t: False, gas=lambda t: False,
          brake=lambda t: False, cruise=lambda t: True, blinker=lambda t: False, lat=lambda t: True, lane=lambda t: (-1.7, 1.7, 0.9, 0.9),
          lead=lambda t: None, pers=lambda t: None):
  for i in range(int(secs / DT)):
    t = t0 + i * DT
    st.update(t, v(t), a(t), steer(t), pressed(t), gas(t), brake(t), cruise(t), blinker(t), lat(t), lane(t), lead=lead(t), pers=pers(t))
  return t0 + secs


def new(tmp_path):
  return DriveStats(str(tmp_path / "s.json"), threaded=False, steer_ratio=15.0, wheelbase=2.7, cfg={"NNFF": True})


class TestReversals:
  def test_counts_swings_bigger_than_the_gap(self):
    r = Reversals(0.5)
    n = sum(r.update(1.0 * math.sin(2 * math.pi * 0.5 * i * DT)) for i in range(int(10 / DT)))   # 5 full swings of +-1
    assert 8 <= n <= 10
    r = Reversals(0.5)
    assert sum(r.update(0.2 * math.sin(2 * math.pi * 0.5 * i * DT)) for i in range(int(10 / DT))) == 0   # +-0.2 is below the gap


class TestSteering:
  def test_wander_in_the_lane_and_steering_reversals(self, tmp_path):
    st = new(tmp_path)
    # car sways +-0.2 m in the lane every 5 s, steering wheel +-1 deg at the same pace, 72 km/h
    sway = lambda t: 0.2 * math.sin(2 * math.pi * t / 5.0)
    drive(st, 120.0, steer=lambda t: 1.0 * math.sin(2 * math.pi * t / 5.0), lane=lambda t: (-1.7 - sway(t), 1.7 - sway(t), 0.9, 0.9))
    s = st.d["lat"][2]
    assert st.d["lat"][0]["t"] == 0 and st.d["lat"][1]["t"] == 0
    assert 119 < s["t"] < 120.01 and s["st_t"] == s["t"]
    wander = math.sqrt(s["ln_dd"] / s["ln_n"])
    assert 0.10 < wander < 0.16                                 # +-0.2 m sine is 0.14 rms
    assert abs(s["ln_s"] / s["ln_n"]) < 0.02                    # centred on average
    assert 40 <= s["rev"] <= 48                                 # 2 per swing, 24 swings
    assert st.d["steer_fix"] == 0

  def test_steady_offset_is_reported_as_offset_not_wander(self, tmp_path):
    st = new(tmp_path)
    drive(st, 60.0, lane=lambda t: (-1.4, 2.0, 0.9, 0.9))       # car sits 0.3 m left of the middle
    s = st.d["lat"][2]
    assert abs(s["ln_s"] / s["ln_n"] + 0.3) < 0.01
    assert math.sqrt(s["ln_dd"] / s["ln_n"]) < 0.01 and s["rev"] == 0

  def test_driver_hands_blinker_and_curves_are_left_out(self, tmp_path):
    st = new(tmp_path)
    t = drive(st, 20.0)
    base = st.d["lat"][2]["t"]
    t = drive(st, 5.0, t, pressed=lambda t: True)               # driver corrects once
    assert st.d["steer_fix"] == 1 and st.d["lat"][2]["t"] == base
    t = drive(st, 10.0, t)
    assert abs(st.d["lat"][2]["t"] - (base + 8.0)) < 0.2        # 2 s to settle after the hands come off
    t = drive(st, 5.0, t, blinker=lambda t: True, pressed=lambda t: True)   # a lane change by the driver is not a correction
    assert st.d["steer_fix"] == 1
    t = drive(st, 10.0, t, lat=lambda t: False)                 # system not steering: nothing is counted
    before = dict(st.d["lat"][2])
    t = drive(st, 20.0, t, steer=lambda t: 12.0)                # a real curve (2.7 m/s2): counted for jerk, not as "straight"
    s = st.d["lat"][2]
    assert s["t"] > before["t"] + 15 and s["st_t"] == before["st_t"] and s["ln_n"] == before["ln_n"]

  def test_bad_lane_lines_are_ignored(self, tmp_path):
    st = new(tmp_path)
    drive(st, 30.0, lane=lambda t: (-1.7, 1.7, 0.2, 0.9))       # left line unsure
    drive(st, 30.0, 30.0, lane=lambda t: (-1.0, 1.0, 0.9, 0.9)) # 2 m wide: wrong line
    drive(st, 30.0, 60.0, lane=lambda t: None)
    assert st.d["lat"][2]["ln_n"] == 0 and st.d["lat"][2]["st_t"] > 80


class TestAccelBrake:
  def test_accel_spread_jerk_and_hard_brake(self, tmp_path):
    st = new(tmp_path)
    t = drive(st, 30.0)                                                        # steady
    t = drive(st, 4.0, t, a=lambda t: -2.5)                                    # one hard brake
    t = drive(st, 30.0, t, a=lambda t: 0.8 * math.sin(2 * math.pi * t / 4.0)) # speeding up and slowing down every 4 s
    s = st.d["long"][2]
    assert st.d["hard_brake"] == 1 and abs(st.d["a_min"] + 2.5) < 1e-6
    assert abs(s["hist"][0] - 4.0) < 0.2                                       # time below -2.0
    assert 15 <= s["rev"] <= 18                                                # 2 per swing, 7.5 swings, plus the brake going on and off
    assert 0.5 < math.sqrt(s["jk_ss"] / s["jk_n"]) < 3.0

  def test_only_counted_while_the_system_drives(self, tmp_path):
    st = new(tmp_path)
    t = drive(st, 20.0, cruise=lambda t: False, a=lambda t: -3.0)              # driver braking hard with cruise off
    assert st.d["long_t"] == 0 and st.d["hard_brake"] == 0 and st.d["brake_ovr"] == 0
    t = drive(st, 10.0, t)
    t = drive(st, 3.0, t, gas=lambda t: True)                                  # driver adds throttle
    t = drive(st, 10.0, t)
    assert st.d["gas_ovr"] == 1 and abs(st.d["long_t"] - (9.0 + 9.0)) < 0.3    # 1 s to settle each time
    t = drive(st, 0.05, t)
    drive(st, 3.0, t, brake=lambda t: True, cruise=lambda t: False)            # brake press drops out of cruise at once
    assert st.d["brake_ovr"] == 1

  def test_gas_held_time(self, tmp_path):
    st = new(tmp_path)
    t = drive(st, 10.0)
    t = drive(st, 40.0, t, gas=lambda t: True)                                 # one long press counts once, its length is kept
    t = drive(st, 5.0, t)
    t = drive(st, 3.0, t, gas=lambda t: True)
    t = drive(st, 8.0, t, gas=lambda t: True, cruise=lambda t: False)          # cruise off: not an override
    assert st.d["gas_ovr"] == 2
    assert abs(st.d["gas_t"] - 43.0) < 0.2 and abs(st.d["gas_max"] - 40.0) < 0.1

  def test_following_distance(self, tmp_path):
    st = new(tmp_path)
    kw = dict(v=lambda t: 13.0)
    t = drive(st, 30.0, lead=lambda t: (28.9, 13.2), **kw)                     # system keeps 28.9 m at 47 km/h
    t = drive(st, 20.0, t, gas=lambda t: True, lead=lambda t: (22.0, 13.0), **kw)   # driver's foot keeps 22 m
    t = drive(st, 10.0, t, lead=lambda t: (15.0, 9.0), **kw)                   # closing in fast: not steady
    t = drive(st, 10.0, t, lead=lambda t: None, **kw)
    t = drive(st, 10.0, t, cruise=lambda t: False, lead=lambda t: (20.0, 13.0), **kw)
    t = drive(st, 10.0, t, v=lambda t: 3.0, lead=lambda t: (8.0, 3.0))         # crawling
    own, gas = st.d["fol"][1], st.d["fol_gas"][1]
    assert abs(own[0] - 30.0) < 0.2 and abs(own[1] / own[0] - 28.9) < 1e-6 and abs(own[2] / own[0] - 13.0) < 1e-6
    assert abs(gas[0] - 20.0) < 0.1 and abs(gas[1] / gas[0] - 22.0) < 1e-6
    assert st.d["fol"][0] == [0.0, 0.0, 0.0] and st.d["fol"][2] == [0.0, 0.0, 0.0]

  def test_distance_setting_changes(self, tmp_path):
    st = new(tmp_path)
    t = drive(st, 60.0, pers=lambda t: 2)
    t = drive(st, 120.0, t, pers=lambda t: 1)                                  # changed on the way
    t = drive(st, 30.0, t, pers=lambda t: 1, cruise=lambda t: False)
    t = drive(st, 10.0, t, pers=lambda t: None)                               # setting could not be read
    t = drive(st, 20.0, t, pers=lambda t: 2)
    assert [x[1] for x in st.d["pers_log"]] == ["3格", "2格", "3格"]
    assert [round(x) for x in st.d["pers_t"]] == [0, 120, 80]
    drive(st, 400.0, t, pers=lambda t: int(t) % 3)                            # the list cannot grow without end
    assert len(st.d["pers_log"]) == ds.MAX_PERS_LOG

  def test_stop_records_the_last_second(self, tmp_path):
    st = new(tmp_path)
    # 10 m/s, brake at 1.0 m/s2 down to a stop, then stand still
    v = lambda t: max(10.0 - 1.0 * max(t - 5.0, 0.0), 0.0)
    drive(st, 25.0, v=v, a=lambda t: -1.0 if 5.0 < t < 15.0 else 0.0)
    assert len(st.d["stops"]) == 1
    last, peak = st.d["stops"][0]
    assert 0.85 < last < 1.05 and abs(peak - 1.0) < 0.05
    # a stop the driver made is not recorded
    st2 = DriveStats(str(tmp_path / "s2.json"), threaded=False)
    drive(st2, 25.0, v=v, brake=lambda t: 5.0 < t < 15.0, cruise=lambda t: t < 5.0)
    assert st2.d["stops"] == []


class TestFile:
  def test_saved_every_half_minute_and_kept_per_drive(self, tmp_path):
    path = str(tmp_path / "s.json")
    for k in range(ds.MAX_DRIVES + 3):
      st = DriveStats(path, threaded=False)
      st.d["id"] = f"{k:02d}"
      drive(st, 65.0)
    drives = read_drives(path)
    assert len(drives) == ds.MAX_DRIVES and drives[-1]["id"] == f"{ds.MAX_DRIVES + 2:02d}"
    assert 1100 < drives[-1]["m"] < 1300                       # saved at 60 s of the 65 s
    st = DriveStats(path, threaded=False)
    drive(st, 10.0, v=lambda t: 2.0)                           # moving the car a few metres is not a drive
    st.save()
    assert len(read_drives(path)) == ds.MAX_DRIVES and read_drives(path)[-1]["m"] > 1000

  def test_report_text(self, tmp_path):
    import json
    path = str(tmp_path / "s.json")
    assert "還沒有資料" in report_lines(path)[0]
    for k in range(8):
      st = DriveStats(path, threaded=False, cfg={"NNFF": True, "平滑煞停": False})
      st.d["id"] = f"{k:02d}"
      v = lambda t: 20.0 if t < 100 else max(20.0 - 1.0 * (t - 100.0), 0.0)
      drive(st, 130.0, v=v, a=lambda t: -1.0 if 100 < t < 120 else 0.0, steer=lambda t: math.sin(t))
      st.save()
    out = report_lines(path)
    assert "Claude" in out[0] and out[1].startswith("欄位")
    rows = [json.loads(l) for l in out[2:]]                      # one drive per line, newest first, at most 6
    assert [r["id"] for r in rows] == ["07", "06", "05", "04", "03", "02"]
    assert len(rows[0]["stops"]) == 1 and rows[0]["cfg"] == {"NNFF": True, "平滑煞停": False} and rows[0]["lat"][2]["rev"] > 0
    # a broken file must not break the page
    open(path, "w").write('{"drives":[{"start":"x"}]}')
    assert json.loads(report_lines(path)[2]) == {"start": "x"}
    open(path, "w").write('not json')
    assert "還沒有資料" in report_lines(path)[0]


class TestTracking:
  def test_ratio_of_achieved_to_asked(self, tmp_path):
    st = new(tmp_path)
    for i in range(int(60 / DT)):
      t = i * DT
      want, was = 1.0 * math.sin(t / 2), 1.0 * math.sin((t - 0.3) / 2)
      st.update(t, 22.0, 0.0, 0.0, False, False, False, True, False, True, None, (want, 0.8 * was, 0.3, t > 50))
    s = st.d["lat"][2]
    assert abs(s["tr_da"] / s["tr_dd"] - 0.8) < 0.01 and s["tr_n"] > 700 and abs(s["sat"] - 10.0) < 0.2
    n = s["tr_n"]
    for i in range(200):   # driver steering: not compared
      st.update(60 + i * DT, 22.0, 0.0, 0.0, True, False, False, True, False, True, None, (1.0, 0.2, 0.3, False))
    assert s["tr_n"] == n

  def test_two_boots_with_the_same_wrong_clock_are_two_drives(self, tmp_path, monkeypatch):
    monkeypatch.setattr(ds, "now_str", lambda: "2025-07-02 22:05:22")
    for _ in range(2):
      st = new(tmp_path)
      drive(st, 65.0)
    drives = read_drives(str(tmp_path / "s.json"))
    assert len(drives) == 2 and not drives[0]["start"].startswith("2025-07-02 22:05:22")

  def test_settings_changed_on_the_way(self, tmp_path):
    cfg = {"NNFF": True}
    st = DriveStats(str(tmp_path / "s.json"), threaded=False, cfg=cfg, cfg_fn=lambda: dict(cfg))
    cfg["NNFF"] = False
    drive(st, 65.0)
    assert read_drives(str(tmp_path / "s.json"))[-1]["cfg"] == {"NNFF": False}


class TestBrakeHold:
  @staticmethod
  def step(st, t, secs, hold=False, brake=False, gas=False, cruise=False, still=True, fault=False, v=0.0):
    for i in range(int(round(secs / DT))):
      st.update(t + i * DT, v, 0.0, 0.0, False, gas, brake, cruise, False, True, None, hold=hold, fault=fault, still=still)
    return t + secs

  def test_normal_stop(self, tmp_path):
    st = new(tmp_path)
    t = self.step(st, 0.0, 1.0, brake=True)
    t = self.step(st, t, 4.0, hold=True, brake=True)
    t = self.step(st, t, 30.0, hold=True)
    t = self.step(st, t, 1.0, gas=True, still=False, v=1.0)
    ts, secs, foot, why, fault, slope = st.d["hold"][0]
    assert len(ts) == 8 and abs(secs - 34.0) < 0.2 and abs(foot - 4.0) < 0.2 and why == "gas" and fault == 0 and slope is None

  def test_how_it_ended(self, tmp_path):
    for kw, want in ((dict(still=False, v=0.3), "roll"), (dict(cruise=True), "cc"), (dict(), "off")):
      st = new(tmp_path)
      t = self.step(st, 0.0, 10.0, hold=True)
      self.step(st, t, 1.0, **kw)
      assert st.d["hold"][0][3] == want

  def test_fault_during_or_right_after(self, tmp_path):
    st = new(tmp_path)
    t = self.step(st, 0.0, 10.0, hold=True)
    t = self.step(st, t, 2.0, still=False, v=0.3)
    self.step(st, t, 1.0, fault=True, still=False, v=0.3)
    assert st.d["hold"][0][3:] == ["roll", 1, None]
    st = new(tmp_path)
    t = self.step(st, 0.0, 10.0, hold=True)
    t = self.step(st, t, ds.HOLD_AFTER + 1.0, gas=True, still=False, v=5.0)
    t = self.step(st, t, 1.0, fault=True, still=False, v=5.0)      # much later: something else
    assert st.d["hold"][0][4] == 0
    st = new(tmp_path)
    t = self.step(st, 0.0, 10.0, hold=True, fault=True)
    self.step(st, t, 1.0, gas=True, still=False)
    assert st.d["hold"][0][4] == 1

  def test_short_ones_and_the_limit(self, tmp_path):
    st = new(tmp_path)
    t = self.step(st, 0.0, 1.0, hold=True)
    t = self.step(st, t, 1.0, gas=True, still=False)
    assert st.d["hold"] == []
    for _ in range(ds.MAX_HOLDS + 5):
      t = self.step(st, t, 2.5, hold=True)
      t = self.step(st, t, 0.2, gas=True, still=False)
    assert len(st.d["hold"]) == ds.MAX_HOLDS

  def test_saved_and_shown(self, tmp_path):
    st = new(tmp_path)
    t = self.step(st, 0.0, 10.0, hold=True)
    self.step(st, t, 60.0, gas=True, still=False, v=20.0)
    st.save()
    assert read_drives(st.path)[-1]["hold"][0][1] == 10.0
    text = "\n".join(report_lines(st.path))
    assert '"hold":[["' in text and "hold 每次自動煞停維持" in text

  def test_why_it_did_not_start(self, tmp_path):
    def stop(secs, on=True, **kw):
      st = new(tmp_path)
      st.brake_hold = on
      base = dict(gas=False, brake=True, cruise=False, hold=False)
      base.update({k: kw.pop(k) for k in list(kw) if k in base})
      for i in range(int(secs * 20)):
        st.update(i * DT, 0.0, 0.0, 0.0, False, base["gas"], base["brake"], base["cruise"], False, True, None,
                  hold=base["hold"] and i > 20, still=True, pitch=-3.46, **kw)
      st.update(secs, 1.0, 0.0, 0.0, False, True, False, False, False, True, None, still=False)
      return st.d["no_hold"]
    ((ts, secs, why, slope),) = stop(43.0, main_on=False)
    assert len(ts) == 8 and abs(secs - 43.0) < 0.2 and why == "main" and slope == -3.5
    assert stop(10.0, parked=True)[0][2] == "gear"
    assert stop(10.0, gas=True)[0][2] == "gas"
    assert stop(10.0)[0][2] == "slope"                       # everything else was fine
    assert stop(10.0, hold=True) == []                       # it did start
    assert stop(60.0, cruise=True) == []                     # cruise control was holding the car
    assert stop(2.0, main_on=False) == []                    # too short
    assert stop(43.0, on=False, main_on=False) == []         # the function is switched off in the menu

  def test_slope_is_kept_with_every_hold(self, tmp_path):
    st = new(tmp_path)
    for i in range(200):
      st.update(i * DT, 0.0, 0.0, 0.0, False, False, False, False, False, True, None, hold=True, still=True, pitch=2.04)
    st.update(10.0, 1.0, 0.0, 0.0, False, True, False, False, False, True, None, still=False)
    assert st.d["hold"][0][5] == 2.0
