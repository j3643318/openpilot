import random

from openpilot.selfdrive.controls.lib.cut_in_monitor import CutInMonitor, NONE, LEFT, RIGHT, MAX_TIME, HOLD_TIME, TURN_DEG, TURN_HOLD, max_dist

DT = 0.05
NO_LEAD = (0.0, 0.0, 0.0)


def run(scene, duration, v_ego=8.0, max_kph=None):
  """scene(t) returns the three lead predictions [(prob, x, y)] * 3. Returns [(t, side, lead_idx)] for every step.
  run.lows holds, for every step, whether the monitor also reported driving below the speed set for the early slowdown,
  run.sounds whether the sound may play (any speed)."""
  m = CutInMonitor() if max_kph is None else CutInMonitor(max_kph)
  v = v_ego if callable(v_ego) else (lambda t: v_ego)
  out = []
  lows = []
  sounds = []
  for i in range(int(duration / DT)):
    t = i * DT
    m.update(t, v(t), scene(t))
    assert not (m.low_speed and m.side == NONE)
    out.append((t, m.side, m.lead_idx))
    assert not (m.sound and m.side == NONE)
    lows.append(m.low_speed)
    sounds.append(m.sound)
  run.lows = lows
  run.sounds = sounds
  return out


def sides(out):
  return {s for _, s, _ in out}


def low(scene, duration, **kw):
  """True if the run ever reported a cut-in while below the set speed (what the sound and the early slowdown use)."""
  run(scene, duration, **kw)
  return any(run.lows)


def sound(scene, duration, **kw):
  """True if the run ever reported a cut-in while below the speed set for the sound."""
  run(scene, duration, **kw)
  return any(run.sounds)


def first_on(out):
  return next((t for t, s, _ in out if s != NONE), None)


def cut_in(t_start, side=LEFT, x=9.0, lead=NO_LEAD, noise=0.0, seed=0):
  """A car beside us starts moving into our lane at t_start and is fully in 3 s later."""
  rng = random.Random(seed)
  sign = -1.0 if side == LEFT else 1.0
  def scene(t):
    p = min(max((t - t_start) / 3.0, 0.0), 1.0)                # 0 = still in its lane, 1 = fully in ours
    y = sign * (3.4 - 3.4 * p) + rng.gauss(0, noise)
    xx = x + rng.gauss(0, noise)
    prob4 = min(max(p * 2.2, 0.0), 1.0) + rng.gauss(0, noise * 0.3)
    prob2 = min(max(p * 2.2 - 0.5, 0.0), 1.0) + rng.gauss(0, noise * 0.3)
    prob0 = min(max(p * 2.2 - 1.2, 0.0), 1.0)
    cur = (prob0, xx, y) if prob0 > lead[0] else lead
    return [cur, (prob2, xx, y), (prob4, xx, y)]
  return scene


class TestCutInMonitor:
  def test_left_and_right(self):
    for side in (LEFT, RIGHT):
      out = run(cut_in(5.0, side), 12.0)
      assert sides(out) == {NONE, side}
      assert 5.0 < first_on(out) < 6.5

  def test_alerts_before_stock_lead(self):
    # the stock code only reacts once the "now" prediction passes 0.5: we must be earlier than that
    scene = cut_in(5.0)
    t_stock = next(i * DT for i in range(400) if scene(i * DT)[0][0] > 0.5)
    assert first_on(run(scene, 12.0)) < t_stock - 0.5

  def test_ends_after_car_is_lead(self):
    out = run(cut_in(5.0), 20.0)
    last = max(t for t, s, _ in out if s != NONE)
    assert last < 5.0 + 3.0 + HOLD_TIME + 0.5

  def test_lead_idx_only_while_cutting_in(self):
    out = run(cut_in(5.0), 20.0)
    assert {i for _, s, i in out if s == NONE} == {None}
    assert {i for _, _, i in out if i is not None} <= {1, 2}
    assert any(i is not None for _, _, i in out)

  def test_noisy(self):
    for seed in range(100):
      out = run(cut_in(5.0, RIGHT, noise=0.15, seed=seed), 14.0)
      assert sides(out) == {NONE, RIGHT}
      assert 5.0 < first_on(out) < 7.0

  def test_speed_limits(self):
    # the cut-in itself (red frame) is detected at any speed, except when nearly stopped
    for kph in (5, 30, 59, 61, 90, 130):
      assert sides(run(cut_in(5.0, x=8.0), 12.0, v_ego=kph / 3.6)) == {NONE, LEFT}
    assert sides(run(cut_in(5.0), 12.0, v_ego=0.0)) == {NONE}          # stopped
    # the early slowdown only below the set speed (60 km/h unless set otherwise)
    assert not low(cut_in(5.0), 12.0, v_ego=61 / 3.6)
    assert not low(cut_in(5.0), 12.0, v_ego=0.0)
    assert low(cut_in(5.0), 12.0, v_ego=59 / 3.6)
    assert low(cut_in(5.0), 12.0, v_ego=5 / 3.6)

  def test_adjustable_speed(self):
    # the speed for the early slowdown can be set from 20 to 60 km/h in 5 km/h steps
    for kph in range(20, 65, 5):
      assert not low(cut_in(5.0), 12.0, v_ego=(kph + 1) / 3.6, max_kph=kph)
      assert low(cut_in(5.0), 12.0, v_ego=(kph - 1) / 3.6, max_kph=kph)
      assert sides(run(cut_in(5.0), 12.0, v_ego=(kph + 1) / 3.6, max_kph=kph)) == {NONE, LEFT}
    # values outside the range are pulled back into it
    assert not low(cut_in(5.0), 12.0, v_ego=80 / 3.6, max_kph=200)
    assert low(cut_in(5.0), 12.0, v_ego=15 / 3.6, max_kph=0)

  def test_sound_at_any_speed(self):
    # the sound has only an on/off switch: it follows the alert at any speed, whatever is set for the early slowdown
    for kph in (5, 30, 59, 61, 90, 150):
      for max_kph in (20, 60):
        assert sound(cut_in(5.0, x=8.0), 12.0, v_ego=kph / 3.6, max_kph=max_kph)
        assert [bool(o[1]) for o in run(cut_in(5.0, x=8.0), 12.0, v_ego=kph / 3.6, max_kph=max_kph)] == [bool(x) for x in run.sounds]
    assert not sound(cut_in(5.0, x=8.0), 12.0, v_ego=0.0)   # still nothing when stopped

  def test_set_speed_while_running(self):
    m = CutInMonitor(30)
    scene = [NO_LEAD, (0.6, 9.0, -2.0), (0.7, 9.0, -2.0)]
    for i in range(20):
      m.update(i * DT, 50 / 3.6, scene)
    assert m.side == LEFT and m.sound and not m.low_speed
    m.set_speed(60)   # changed in the settings: the alert that is already showing must not restart
    m.update(20 * DT, 50 / 3.6, scene)
    assert m.side == LEFT and m.sound and m.low_speed

  def test_speed_hysteresis(self):
    # hovering around the set speed must not make the slowdown flag flicker
    rng = random.Random(1)
    run(cut_in(5.0), 9.0, v_ego=lambda t: (51 if t > 6.0 else 49) / 3.6 + rng.gauss(0, 0.05), max_kph=50)
    for on in (run.lows, run.sounds):
      assert any(on)
      assert sum(1 for a, b in zip(on, on[1:], strict=False) if a != b) <= 2

  def test_car_staying_in_next_lane(self):
    # a car driving alongside, never predicted to become our lead
    rng = random.Random(0)
    assert sides(run(lambda t: [NO_LEAD, (0.05 + rng.random() * 0.1, 8.0, -3.4), (0.1 + rng.random() * 0.15, 8.0, -3.4)], 120.0)) == {NONE}

  def test_normal_lead_no_alert(self):
    # a car straight ahead that is already our lead
    lead = (0.95, 20.0, 0.1)
    assert sides(run(lambda t: [lead, lead, lead], 60.0)) == {NONE}
    # our lead drifting within its lane
    assert sides(run(lambda t: [(0.9, 20.0, 0.9), (0.9, 20.0, 0.9), (0.9, 20.0, 0.9)], 60.0)) == {NONE}

  def test_cut_in_between_us_and_lead(self):
    out = run(cut_in(5.0, RIGHT, x=9.0, lead=(0.95, 25.0, 0.0)), 12.0)
    assert sides(out) == {NONE, RIGHT}

  def test_cut_in_ahead_of_our_lead_ignored(self):
    assert sides(run(cut_in(5.0, x=30.0, lead=(0.95, 12.0, 0.0)), 12.0, v_ego=13.0)) == {NONE}

  def test_far_away_ignored(self):
    assert sides(run(cut_in(5.0, x=max_dist(8.0) + 5.0), 12.0)) == {NONE}

  def test_short_blip_ignored(self):
    blip = lambda t: [NO_LEAD, (0.6, 9.0, -2.0) if 5.0 <= t < 5.15 else NO_LEAD, NO_LEAD]
    assert sides(run(blip, 12.0)) == {NONE}

  def test_max_duration(self):
    # a car that keeps looking like it will cut in but never does
    out = run(lambda t: [NO_LEAD, (0.4, 9.0, -2.5), (0.5, 9.0, -2.5)], 60.0)
    on = [t for t, s, _ in out if s != NONE]
    assert on and max(on) - min(on) <= MAX_TIME + 0.1

  def test_data_gap_resets(self):
    m = CutInMonitor()
    scene = [NO_LEAD, (0.6, 9.0, -2.0), (0.7, 9.0, -2.0)]
    for i in range(20):
      m.update(i * DT, 8.0, scene)
    assert m.side == LEFT
    m.update(30.0, 8.0, scene)
    assert m.side == NONE

  def test_missing_predictions(self):
    m = CutInMonitor()
    assert m.update(0.0, 8.0, []) == NONE


def test_own_turn_does_not_look_like_a_cut_in():
  # 2026-12-31 20:09: right turn at a junction. The car straight ahead swings in from the left because our own nose is turning
  def swing(t, m, steer, radar=NONE):
    y = min(-5.0 + 3.0 * t, 0.0)
    return m.update(t, 8.0, [(0.19, 22.0, y), (0.48, 22.0, y), (0.63, 22.0, y)], radar, steer)
  ts = [i * DT for i in range(40)]
  m = CutInMonitor()
  assert {swing(t, m, 0.0) for t in ts} == {NONE, LEFT}
  m = CutInMonitor()
  assert {swing(t, m, 200.0 - 120.0 * t) for t in ts} == {NONE}                   # wheel coming back, still quiet for TURN_HOLD
  assert m.lead_idx is None and not m.low_speed
  m = CutInMonitor()
  assert {swing(t, m, -(TURN_DEG + 1.0)) for t in ts} == {NONE}                   # either direction
  m = CutInMonitor()
  assert LEFT in {swing(t, m, TURN_DEG - 5.0) for t in ts}                        # ordinary curves are not affected
  m = CutInMonitor()
  assert RIGHT in {swing(t, m, 200.0, RIGHT) for t in ts}                         # the radar version keeps working while turning

  # back to normal once the wheel has been straight for a moment
  m = CutInMonitor()
  for i in range(20):
    m.update(i * DT, 8.0, [NO_LEAD] * 3, NONE, 200.0)
  t0 = 20 * DT
  car = [(0.2, 12.0, -2.5), (0.6, 12.0, -2.5), (0.6, 12.0, -2.5)]
  on = next(i * DT for i in range(100) if m.update(t0 + i * DT, 8.0, car, NONE, 0.0) == LEFT)
  assert TURN_HOLD <= on < TURN_HOLD + 0.5
