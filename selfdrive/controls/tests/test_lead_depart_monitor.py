import random

from openpilot.selfdrive.controls.lib.lead_depart_monitor import LeadDepartMonitor, MIN_ALERT_INTERVAL

DT = 0.05  # radarState is 20Hz


def run(lead, duration, ego_stopped=lambda t: True, gas=lambda t: False, monitor=None, t0=0.):
  """lead(t) returns (d_rel, v_lead), or None when there is no lead. Returns the alert times."""
  m = monitor or LeadDepartMonitor()
  alerts = []
  for i in range(int(duration / DT)):
    t = i * DT
    l = lead(t)
    if m.update(t0 + t, ego_stopped(t), gas(t), l is not None, *(l or (0., 0.))):
      alerts.append(t)
  return alerts


def departing_lead(t_go, d0=4., a=1.2, v_max=12., noise=0., seed=0):
  rng = random.Random(seed)
  def f(t):
    dt = max(t - t_go, 0.)
    t_acc = v_max / a
    d = d0 + (0.5 * a * dt**2 if dt < t_acc else 0.5 * a * t_acc**2 + v_max * (dt - t_acc))
    return d + rng.gauss(0, noise), min(a * dt, v_max) + rng.gauss(0, noise)
  return f


class TestLeadDepartMonitor:
  def test_alerts_once(self):
    for a in (0.6, 1.2, 2.5):
      alerts = run(departing_lead(20., a=a), 40.)
      assert len(alerts) == 1
      assert 20.5 < alerts[0] < 23.

  def test_noisy_lead(self):
    for seed in range(200):
      alerts = run(departing_lead(60., noise=0.15, seed=seed), 80.)
      assert len(alerts) == 1
      assert 60.5 < alerts[0] < 62.5

  def test_stationary_lead_no_alert(self):
    rng = random.Random(0)
    assert run(lambda t: (5. + rng.gauss(0, 0.4), rng.gauss(0, 0.4)), 600.) == []

  def test_creeping_lead_no_alert(self):
    # lead slowly rolls 1m forward
    assert run(lambda t: (4. + min(max(t - 10., 0.) * 0.4, 1.), 0.4 if 10. < t < 12.5 else 0.), 60.) == []

  def test_ego_moving_no_alert(self):
    assert run(departing_lead(20.), 40., ego_stopped=lambda t: False) == []
    # ego starts together with the lead
    assert run(departing_lead(20.), 40., ego_stopped=lambda t: t < 20.8) == []

  def test_short_stop_no_alert(self):
    assert run(departing_lead(12.), 40., ego_stopped=lambda t: t > 10.) == []

  def test_gas_pressed_no_alert(self):
    assert run(departing_lead(20.), 40., gas=lambda t: t > 20.5) == []

  def test_no_lead_no_alert(self):
    assert run(lambda t: None, 60.) == []

  def test_crossing_objects_no_alert(self):
    # first at the light: something crosses close by, then a moving car is seen further away
    def lead(t):
      if t % 10. < 2.5:
        return 5., 0.
      return (14., 5.) if t % 10. < 5. else None
    assert run(lead, 120.) == []

  def test_short_dropout(self):
    go = departing_lead(20.)
    assert len(run(lambda t: None if 19.8 < t < 20.6 else go(t), 40.)) == 1

  def test_data_gap_resets(self):
    m = LeadDepartMonitor()
    run(lambda t: (4., 0.), 20., monitor=m)
    assert m.armed
    m.update(30., True, False, True, 8., 3.)
    assert not m.armed

  def test_queue_moves_up_then_departs(self):
    # lead moves 4m, stops again, then really leaves while we never moved
    go = departing_lead(40., d0=8.)
    def lead(t):
      if t < 20.:
        return 4., 0.
      if t < 22.:
        return 4. + 2. * (t - 20.), 2.
      return go(t)
    alerts = run(lead, 60.)
    assert len(alerts) == 2
    assert alerts[1] - alerts[0] > MIN_ALERT_INTERVAL
