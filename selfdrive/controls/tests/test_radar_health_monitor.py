import json

from cereal import car, log
from openpilot.selfdrive.controls.lib.drive_stats import DriveStats, report_lines
from openpilot.selfdrive.controls.lib.radar_health_monitor import RadarHealthMonitor, NOTICE_TIME, AGAIN_TIME, FAULT, OK
from openpilot.selfdrive.controls.radard import RadarD
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events

DT = 0.05
KPH = 1 / 3.6


class Sim:
  def __init__(self):
    self.m = RadarHealthMonitor()
    self.t = 100.0
    self.on = 0.0
    self.starts = 0
    self.prev = False

  def run(self, secs, kph, status=1, pre=0, cnt=30, seen=True):
    shown = 0.0
    for _ in range(int(round(secs / DT))):
      self.t += DT
      n = self.m.update(self.t, kph * KPH, seen, status, pre, cnt)
      shown += DT if n else 0.0
      self.starts += n and not self.prev
      self.prev = n
    return shown


class TestRadarHealth:
  def test_normal_driving_is_quiet(self):
    s = Sim()
    assert s.run(600, 60) == 0
    assert s.m.stats["mv"][1] > 599 and s.m.stats["warn"] == 0

  def test_zero_at_standstill_is_quiet(self):
    # cars outside the US can report 0 while standing still: every stop must stay silent
    s = Sim()
    for _ in range(20):
      assert s.run(30, 50) + s.run(60, 0, status=0) + s.run(3, 10, status=0) == 0
    assert s.m.stats["st"][0] > 1190

  def test_car_without_the_message(self):
    s = Sim()
    assert s.run(60, 60, seen=False) == 0
    assert not s.m.stats["seen"]

  def test_not_following_mode_is_quiet(self):
    # status 3 without a blocked view: cruise without following, not dirt
    s = Sim()
    assert s.run(60, 60, status=3, pre=0) == 0

  def test_blocked_then_fault_then_ok(self):
    s = Sim()
    s.run(20, 60)
    assert s.run(2.8, 60, pre=3, cnt=1400) == 0                       # too short
    assert abs(s.run(30, 60, pre=3, cnt=1500) - NOTICE_TIME) < 0.2     # one notice, a few seconds
    assert s.starts == 1
    assert abs(s.run(30, 60, status=3, pre=3, cnt=2700) - NOTICE_TIME) < 0.2   # got worse: once more
    assert s.starts == 2 and s.m.level == FAULT
    assert s.run(30, 60) == 0 and s.m.level == OK
    assert s.m.stats["cnt_max"] == 2700 and s.m.stats["warn"] == 2

  def test_short_glitches_are_quiet(self):
    s = Sim()
    for _ in range(100):
      assert s.run(2.0, 60, pre=3) + s.run(0.5, 60) == 0

  def test_repeats_only_every_ten_minutes(self):
    s = Sim()
    s.run(3 * AGAIN_TIME, 80, pre=3, cnt=2000)
    assert s.starts == 3

  def test_stop_keeps_the_state(self):
    s = Sim()
    s.run(20, 60, pre=3, cnt=1500)
    s.run(120, 0, status=0, pre=0)
    s.run(20, 60, pre=3, cnt=1500)
    assert s.starts == 1

  def test_time_jump(self):
    s = Sim()
    s.run(2.5, 60, pre=3)
    s.t += 50
    assert s.run(2.5, 60, pre=3) == 0
    s.t -= 120
    s.run(1, 60, pre=3)

  def test_notice_never_disengages(self):
    ev = EVENTS[log.OnroadEvent.EventName.radarBlocked]
    assert set(ev) == {ET.PERMANENT}

  def test_notice_never_covers_a_warning(self):
    # in either order: what the driver must react to stays on the screen
    name = log.OnroadEvent.EventName
    for other in (name.steerSaturated, name.laneChangeBlocked, name.ldw, name.steerTempUnavailableSilent, name.preDriverDistracted,
                  name.driverDistracted, name.fcw, name.stockAeb, name.preLaneChangeLeft, name.radarTempUnavailable, name.canError):
      for radar_first in (True, False):
        AM = AlertManager()
        for frame in range(60):
          ev = Events()
          if frame >= (20 if radar_first else 0):
            ev.add(other)
          if frame >= (0 if radar_first else 20):
            ev.add(name.radarBlocked)
          args = [car.CarParams.new_message(), car.CarState.new_message(), None, True, 100, None]
          AM.add_many(frame, ev.create_alerts([ET.PERMANENT, ET.WARNING, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE], args))
          AM.process_alerts(frame, set())
        assert not AM.current_alert.alert_type.startswith("radarBlocked"), (other, radar_first)

  def test_radard_passes_it_on(self):
    RD = RadarD()
    rr = car.RadarData.new_message()
    rr.statusSeen, rr.status, rr.preFault, rr.invalidCounter = True, 1, 3, 1500
    RD.v_ego = 20.0
    got = []
    for i in range(100):
      RD.current_time = 10 + i * DT
      RD.radar_state = log.RadarState.new_message()
      RD.update_radar_health(rr.as_reader())
      got.append(RD.radar_state.radarBlocked)
    assert not any(got[:55]) and all(got[65:])
    assert not any(RD.radar_state.radarErrors.to_dict().values())

  def test_summary_is_in_the_record(self, tmp_path):
    p = str(tmp_path / "top_drive_stats.json")
    d = DriveStats(path=p, threaded=False)
    m = RadarHealthMonitor()
    d.d["radar"] = m.stats
    for i in range(1200):
      t = i * DT
      m.update(t, 20.0, True, 1, 0, 40)
      d.update(t, 20.0, 0.0, 0.0, False, False, False, True, False, True, None)
    d.save()
    row = json.loads(report_lines(p)[2])
    assert row["radar"]["seen"] and abs(row["radar"]["mv"][1] - 60) < 0.2 and row["radar"]["cnt_max"] == 40
