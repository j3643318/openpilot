import math
import random

from openpilot.selfdrive.controls.lib.cut_in_monitor import (CutInMonitor, RadarSideMonitor, NONE, LEFT, RIGHT, MAX_TIME, ON_TIME, R_ON_TIME,
                                                             R_BLINKER_HOLD, RADAR_TO_CAMERA, path_lateral, sideways_move, without_hops)

DT = 0.05
XS = [0.0, 2.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0, 90.0, 150.0]
STRAIGHT = (XS, [0.0] * len(XS))
NO_LEAD = (0.0, 0.0, 0.0)


def curve(k):
  """A path that bends to the right (model y is positive to the right)."""
  return (XS, [k * x * x for x in XS])


def run(scene, duration, v_ego=10.0, path=STRAIGHT, lead=(None, -1), blinker=lambda t: False):
  """scene(t) returns the radar points [(id, dRel, yRel(left positive), vRel, vLead, measured)].
  Returns [(t, side)] of the radar check alone; run.cands holds the picked target of every step."""
  m = RadarSideMonitor()
  out, cands = [], []
  for i in range(int(duration / DT)):
    t = i * DT
    side = m.update(t, v_ego, scene(t), path(t) if callable(path) else path, lead[0], lead[1], blinker(t))
    out.append((t, side))
    cands.append(m.cand)
  run.cands = cands
  run.monitor = m
  return out


def sides(out):
  return {s for _, s in out}


def first(out):
  return next((t for t, s in out if s != NONE), None)


def mover(t, start=3.3, speed=0.8, t0=2.0, d=20.0, tid=7, v_lead=10.0, sign=1.0, stop_at=0.0):
  """A car in the next lane (left for sign=1) that starts moving over at t0 with the given sideways speed."""
  off = max(start - max(t - t0, 0.0) * speed, stop_at)
  return [(tid, d, sign * off, v_lead - 10.0, v_lead, True)]


class TestRadarSideMonitor:
  def test_lane_change_from_the_left(self):
    out = run(mover, 8.0)
    assert sides(out) == {NONE, LEFT}
    t = first(out)
    # alerted within a second of the car starting to move, while it is still mostly in its own lane
    assert t - 2.0 < 1.0 and 3.3 - (t - 2.0) * 0.8 > 2.5
    assert run.cands[int(t / DT)]["id"] == 7 and run.cands[int(t / DT)]["lv"] > 0.6

  def test_lane_change_from_the_right(self):
    out = run(lambda t: mover(t, sign=-1.0), 8.0)
    assert sides(out) == {NONE, RIGHT}

  def test_slow_squeeze_in_a_jam(self):
    # 0.5 m/s sideways at 6 m ahead while crawling
    out = run(lambda t: mover(t, start=2.6, speed=0.5, d=6.0, v_lead=3.0), 8.0, v_ego=3.0)
    assert sides(out) == {NONE, LEFT}

  def test_car_staying_in_its_lane(self):
    for off in (3.4, 2.8, 2.2, 1.6):
      assert sides(run(lambda t, off=off: [(3, 18.0, off, 0.0, 10.0, True)], 20.0)) == {NONE}

  def test_noisy_neighbour_does_not_alert(self):
    # radar sideways position is noisy: a car that keeps its lane must not trigger
    for seed in range(8):
      rnd = random.Random(seed)
      out = run(lambda t, rnd=rnd: [(3, 18.0 + rnd.gauss(0, 0.2), 2.2 + rnd.gauss(0, 0.12), 0.0, 10.0, True)], 120.0)
      assert sides(out) == {NONE}, seed

  def test_slow_drift_is_ignored(self):
    assert sides(run(lambda t: mover(t, start=2.6, speed=0.15), 12.0)) == {NONE}
    assert sides(run(lambda t: mover(t, start=3.0, speed=0.25), 12.0)) == {NONE}

  def test_small_wobble_towards_us_is_ignored(self):
    # moves 0.25 m towards us in half a second and stays there
    assert sides(run(lambda t: [(3, 12.0, 2.6 - 0.25 * min(max(t - 3.0, 0.0) / 0.5, 1.0), 0.0, 10.0, True)], 10.0)) == {NONE}

  def test_car_that_appears_already_moving_over(self):
    # an overtaking car enters the radar's view 8 m ahead while already cutting across at 2 m/s (seen in a real drive):
    # the alert must not wait a full second for history
    def scene(t):
      return [] if t < 3.0 else [(7, 8.0 + 3.0 * (t - 3.0), max(3.4 - 2.0 * (t - 3.0), 0.0), 3.0, 14.0, True)]
    t = first(run(scene, 8.0, v_ego=11.0))
    assert t is not None and t - 3.0 <= 0.55 and 3.4 - 2.0 * (t - 3.0) > 2.2

  def test_far_targets_need_a_bigger_move(self):
    # at 32 m the radar's sideways reading wanders by half a metre: not a cut-in (seen in a real drive as a false alert)
    offs = [-2.82, -2.71, -2.06, -2.4, -2.21, -2.17, -2.3, -2.2]
    def scene(t):
      k = max(t - 3.0, 0.0) / 0.2
      i = min(int(k), len(offs) - 2)
      f = min(k - i, 1.0)
      return [] if t < 3.0 else [(7, 32.4, offs[i] + (offs[i + 1] - offs[i]) * f, 0.0, 10.7, True)]
    assert sides(run(scene, 8.0, v_ego=10.6)) == {NONE}
    # the same movement at 12 m is one
    assert sides(run(lambda t: [(q[0], 12.0, *q[2:]) for q in scene(t)], 8.0, v_ego=10.6)) == {NONE, RIGHT}

  def test_far_targets_need_a_faster_move(self):
    # seen on the road at 61-66 km/h: a car keeping pace in the next lane 44 m ahead, its reading drifting 1 m in 1.5 s (0.7 m/s).
    # Three alerts in three minutes, it never came over. The sideways speed needed now grows with distance like the move does.
    def pacing(speed, d):
      return run(lambda t: [(7, d, max(3.7 - max(t - 2.0, 0.0) * speed, 2.5), 0.0, 17.5, True)], 8.0, v_ego=17.5)
    assert sides(pacing(0.7, 44.0)) == {NONE}
    assert sides(pacing(1.3, 44.0)) == {NONE, LEFT}
    # close by, the same slow move still alerts
    assert sides(pacing(0.7, 14.0)) == {NONE, LEFT}

  def test_recorded_tracks(self):
    # sideways positions of real radar tracks from the T.O.P record (seconds before the alert, metres from our path, right is negative)
    def replay(fine, d, v_ego, v_lead):
      m = RadarSideMonitor()
      return {m.update(10.0 + t, v_ego, [(5, d, off, v_lead - v_ego, v_lead, True)], STRAIGHT, None, -1, False) for t, off in fine}
    came_in_22m = [(-1.65, -2.52), (-1.6, -2.47), (-1.55, -2.48), (-1.5, -2.58), (-1.45, -2.39), (-1.4, -2.33), (-1.35, -2.35), (-1.3, -2.35),
                   (-1.25, -2.37), (-1.2, -2.4), (-1.15, -2.43), (-1.1, -2.34), (-1.05, -2.42), (-0.85, -2.42), (-0.8, -2.12), (-0.75, -2.06),
                   (-0.7, -2.13), (-0.65, -2.13), (-0.6, -2.06), (-0.55, -1.91), (-0.5, -2.01), (-0.45, -2.14), (-0.4, -2.08), (-0.35, -2.1),
                   (-0.3, -2.04), (-0.25, -2.0), (-0.2, -1.99), (-0.15, -1.67), (-0.05, -1.67), (0.0, -1.63)]
    came_in_31m = [(-1.45, -3.76), (-1.4, -3.78), (-1.35, -3.74), (-1.3, -3.74), (-1.25, -3.64), (-1.2, -3.7), (-1.15, -3.68), (-1.1, -3.79),
                   (-1.05, -3.6), (-1.0, -3.7), (-0.95, -3.73), (-0.9, -3.67), (-0.85, -3.65), (-0.79, -3.59), (-0.75, -3.56), (-0.7, -3.5),
                   (-0.65, -3.38), (-0.6, -3.36), (-0.55, -3.32), (-0.5, -3.29), (-0.45, -3.13), (-0.4, -3.15), (-0.35, -3.04), (-0.3, -3.02),
                   (-0.25, -2.93), (-0.2, -2.93), (-0.15, -2.96), (-0.1, -2.86), (-0.05, -2.79), (0.0, -2.75)]
    # passing a slower car in the next lane, 16 m ahead: the reading swings back and forth by a quarter of a metre, the car stays where it is
    stayed_16m = [(-1.45, -2.58), (-1.4, -2.69), (-1.35, -2.74), (-1.3, -2.87), (-1.25, -2.99), (-1.2, -2.77), (-1.15, -2.6), (-1.1, -2.57),
                  (-1.05, -2.53), (-1.0, -2.59), (-0.95, -2.51), (-0.9, -2.54), (-0.85, -2.48), (-0.8, -2.69), (-0.75, -2.76), (-0.7, -2.91),
                  (-0.65, -3.03), (-0.6, -2.71), (-0.55, -2.6), (-0.5, -2.58), (-0.45, -2.69), (-0.4, -2.7), (-0.35, -2.63), (-0.3, -2.62),
                  (-0.25, -2.56), (-0.2, -2.44), (-0.15, -2.39), (-0.1, -2.42), (-0.05, -2.48), (0.0, -2.4)]
    assert replay(came_in_22m, 22.1, 13.0, 15.1) == {NONE, RIGHT}
    assert replay(came_in_31m, 31.5, 10.8, 9.3) == {NONE, RIGHT}
    assert replay(stayed_16m, 16.0, 8.75, 2.8) == {NONE}

  def test_single_jump_of_the_reflection_point_is_not_a_movement(self):
    # both recorded at the same junction. 22:05: the reading jumped half a metre within 0.05 s, the car stayed in its lane
    def replay(fine, d, v_ego, v_lead):
      m = RadarSideMonitor()
      return {m.update(10.0 + t, v_ego, [(5, d, off, v_lead - v_ego, v_lead, True)], STRAIGHT, None, -1, False) for t, off in fine}
    jumped = [(-1.75, -2.57), (-1.7, -2.75), (-1.65, -2.55), (-1.6, -2.56), (-1.55, -2.55), (-1.5, -2.49), (-1.45, -2.49), (-1.4, -2.43),
              (-1.35, -2.56), (-1.3, -2.5), (-1.25, -2.43), (-1.2, -2.44), (-1.15, -2.51), (-1.1, -2.49), (-1.05, -2.5), (-1.0, -2.59),
              (-0.95, -2.57), (-0.9, -2.58), (-0.85, -2.71), (-0.8, -2.67), (-0.75, -2.76), (-0.7, -2.87), (-0.65, -2.9), (-0.6, -2.94),
              (-0.55, -2.76), (-0.5, -2.68), (-0.45, -2.62), (-0.4, -2.65), (-0.35, -2.63), (-0.3, -2.66), (-0.25, -2.67), (-0.2, -2.62),
              (-0.15, -2.13), (-0.1, -1.98), (-0.05, -1.95), (0.0, -1.89)]
    came_in = [(-1.19, -2.43), (-1.15, -2.39), (-1.1, -2.4), (-1.05, -2.44), (-1.0, -2.67), (-0.95, -2.66), (-0.9, -2.61), (-0.85, -2.64),
               (-0.8, -2.65), (-0.75, -2.66), (-0.7, -2.76), (-0.65, -2.7), (-0.6, -2.56), (-0.55, -2.51), (-0.5, -2.45), (-0.45, -2.42),
               (-0.4, -2.48), (-0.35, -2.41), (-0.3, -2.34), (-0.25, -2.27), (-0.2, -2.27), (-0.15, -2.23), (-0.1, -2.19), (-0.05, -2.24),
               (0.0, -2.14)]
    # a car that is already this close to our path: alerts even if the last bit was a jump (22:00, really came in)
    close = [(-1.75, 1.95), (-1.7, 1.91), (-1.65, 1.9), (-1.6, 1.9), (-1.55, 1.87), (-1.5, 1.88), (-1.45, 1.86), (-1.4, 1.83),
             (-1.35, 1.88), (-1.3, 1.89), (-1.25, 1.86), (-1.2, 1.87), (-1.15, 1.91), (-1.1, 1.87), (-1.05, 1.85), (-1.0, 1.77),
             (-0.95, 1.77), (-0.9, 1.78), (-0.85, 1.78), (-0.8, 1.78), (-0.75, 1.79), (-0.7, 1.77), (-0.65, 1.77), (-0.6, 1.67),
             (-0.55, 1.66), (-0.5, 1.71), (-0.45, 1.71), (-0.4, 1.77), (-0.35, 1.79), (-0.3, 1.34), (-0.25, 1.45), (-0.2, 1.44),
             (-0.15, 1.34), (-0.1, 1.25), (-0.05, 1.27), (0.0, 1.26)]
    assert replay(jumped, 22.3, 6.8, 5.4) == {NONE}
    assert replay(came_in, 8.3, 6.2, 8.5) == {NONE, RIGHT}
    assert replay(close, 8.0, 10.4, 11.1) == {NONE, LEFT}

  def test_without_hops(self):
    h = [(0.0, -3.0), (0.05, -2.9), (0.1, -2.4), (0.15, -2.3)]
    assert [round(o, 2) for _, o in without_hops(h, -2.3)] == [-2.5, -2.4, -2.4, -2.3]      # only the half metre step is taken out
    assert [round(o, 2) for _, o in without_hops([(t, -o) for t, o in h], 2.3)] == [2.5, 2.4, 2.4, 2.3]
    gap = [(0.0, 3.0), (0.2, 2.6), (0.25, 2.55)]
    assert without_hops(gap, 2.55) is gap                                                  # readings missing in between: may well be a real movement
    steady = [(0.05 * i, 3.0 - 0.05 * i) for i in range(20)]
    assert without_hops(steady, 2.0) is steady                                             # nothing to take out: the same record
    away = [(0.0, 2.0), (0.05, 2.6)]
    assert without_hops(away, 2.6) is away                                                 # a jump away from us never causes an alert anyway

  def test_reading_that_swings_back_and_forth(self):
    # +-0.3 m at 1.6 Hz around 2.6 m: every swing towards us looks like a move of 0.6 m at more than 1 m/s.
    # The first swing cannot be told from a car starting to come over; after that it has been this close before, so no more alerts
    swing = lambda t: [(7, 12.0, 2.6 + 0.3 * math.sin(2 * math.pi * 1.6 * t), 0.0, 10.0, True)]
    assert {s for t, s in run(swing, 12.0) if t > 1.5} == {NONE}

  def test_radar_renumbering_keeps_the_history(self):
    # the radar gives the same car a new number in the middle of its move, and now measures a point 0.1 m further out
    def scene(t):
      off = 3.0 - 0.6 * max(t - 2.0, 0.0)
      return [(5, 10.0, off, 0.0, 10.0, True)] if t < 2.6 else [(6, 10.2, off + 0.1, 0.0, 10.2, True)]
    t_new = first(run(scene, 6.0))
    cand = run.cands[int(t_new / DT)]
    assert cand["id"] == 6 and abs(cand["lv"] - 0.6) < 0.15
    # starting from scratch at 2.6 s would need at least 0.5 s of history; with the hand-over the alert comes almost as
    # early as for one unbroken track
    t_same = first(run(lambda t: [(5, 10.0, 3.0 - 0.6 * max(t - 2.0, 0.0), 0.0, 10.0, True)], 6.0))
    assert t_new - 2.6 < 0.4 and t_new - t_same <= 0.2

  def test_no_hand_over_to_a_different_car(self):
    # a track vanishes and another car's track appears 2 m further ahead / 0.8 m further in: its history must start empty
    def scene(t):
      return [(5, 10.0, 2.9, 0.0, 10.0, True)] if t < 3.0 else [(6, 12.5, 2.1, 0.0, 10.0, True)]
    assert sides(run(scene, 8.0)) == {NONE}
    assert sides(run(lambda t: [(5, 10.0, 2.9, 0.0, 10.0, True)] if t < 3.0 else [(6, 10.0, 2.1, 0.0, 10.0, True)], 8.0)) == {NONE}

  def test_second_track_on_the_same_car_is_not_a_movement(self):
    # a second radar point appears on the near side of a car that keeps its lane, 0.45 m closer to us than the first
    def scene(t):
      pts = [(5, 10.0, 2.7, 0.0, 10.0, True)]
      return pts + [(6, 10.1, 2.25, 0.0, 10.0, True)] if t >= 3.0 else pts
    assert sides(run(scene, 8.0)) == {NONE}
    # the first point disappears and only the nearer one is left
    assert sides(run(lambda t: scene(t)[1:] if t >= 4.0 else scene(t), 8.0)) == {NONE}

  def test_things_that_are_not_traffic_in_our_direction(self):
    assert sides(run(lambda t: mover(t, v_lead=0.0), 8.0)) == {NONE}     # guard rail, parked car
    assert sides(run(lambda t: mover(t, v_lead=-12.0), 8.0)) == {NONE}   # oncoming
    assert sides(run(lambda t: [(7, 20.0, max(3.3 - max(t - 2, 0) * 0.8, 0), 0.0, 10.0, False)], 8.0)) == {NONE}   # not measured

  def test_only_cars_that_end_up_between_us_and_the_lead(self):
    assert sides(run(mover, 8.0, lead=(15.0, 1))) == {NONE}              # goes in front of our lead
    assert sides(run(mover, 8.0, lead=(21.0, 1))) == {NONE}              # level with our lead
    assert sides(run(mover, 8.0, lead=(40.0, 1))) == {NONE, LEFT}
    assert sides(run(mover, 8.0, lead=(40.0, 7))) == {NONE}              # it is our lead already

  def test_close_car_that_the_camera_already_calls_the_lead(self):
    # seen on the road twice in one drive: a car squeezes in 5 m ahead and the camera takes it as the lead while it is still beside us
    def near(d, **kw):
      return lambda t: mover(t, start=2.4, speed=0.6, d=d, **kw)
    assert sides(run(near(5.0), 8.0, lead=(5.0, 7))) == {NONE, LEFT}                # matched to the radar point
    assert sides(run(near(5.0, sign=-1.0), 8.0, lead=(6.0, -1))) == {NONE, RIGHT}    # only the camera sees it as the lead
    assert sides(run(near(5.0), 8.0, lead=(5.0, 1))) == {NONE}                       # another car is the lead, level with it
    assert sides(run(near(5.0), 8.0, lead=(2.5, -1))) == {NONE, LEFT}                # still within the size of one car
    assert sides(run(near(9.0), 8.0, lead=(4.0, -1))) == {NONE}                      # goes in front of our lead
    assert sides(run(near(18.0), 8.0, lead=(18.0, 7))) == {NONE}                     # far enough: as before
    # our own lead wandering inside the lane, or going back to the middle after a small swing
    for start in (0.6, 1.0, 1.4):
      assert sides(run(lambda t, start=start: mover(t, start=start, speed=0.6, d=6.0), 8.0, lead=(6.0, 7))) == {NONE}
    for seed in range(8):
      rnd = random.Random(seed)
      out = run(lambda t, rnd=rnd: [(7, 6.0, 0.6 * math.sin(t) + rnd.gauss(0, 0.12), 0.0, 10.0, True)], 120.0, lead=(6.0, 7))
      assert sides(out) == {NONE}, seed

  def test_range(self):
    assert sides(run(lambda t: mover(t, d=1.5), 8.0)) == {NONE}          # too close: radar glitches
    assert sides(run(lambda t: mover(t, d=45.0), 8.0)) == {NONE}         # too far for 36 km/h
    assert sides(run(lambda t: mover(t, d=30.0), 8.0, v_ego=25.0)) == {NONE, LEFT}
    assert sides(run(lambda t: mover(t, d=45.0, speed=0.5), 8.0, v_ego=25.0)) == {NONE}   # this far out the sideways reading is too shaky for 0.5 m/s

  def test_car_pulling_away_is_ignored(self):
    assert sides(run(lambda t: mover(t, v_lead=16.0), 8.0)) == {NONE}
    assert sides(run(lambda t: mover(t, v_lead=16.0, d=8.0), 8.0)) == {NONE, LEFT}   # but not when it is right in front of the bumper

  def test_own_blinker_leaves_the_other_side(self):
    def alerts(side, off_at=99.0, flip=False):
      m = RadarSideMonitor()
      out = set()
      for i in range(int(8.0 / DT)):
        t = i * DT
        pts = [(tid, d, -y, vr, vl, ok) for tid, d, y, vr, vl, ok in mover(t)] if flip else mover(t)
        out.add(m.update(t, 10.0, pts, STRAIGHT, None, -1, t < off_at, side))
      return out - {NONE}
    here = alerts(NONE, 0.0)
    assert len(here) == 1
    here = here.pop()
    other = LEFT if here == RIGHT else RIGHT
    assert alerts(here) == set() and alerts(NONE) == set()          # the side we move to, hazard lights
    assert alerts(other) == {here}                                  # a car from behind our back comes over as well
    assert alerts(other, flip=True) == set() and alerts(here, flip=True) == {other}

  def test_own_blinker(self):
    assert sides(run(mover, 8.0, blinker=lambda t: True)) == {NONE}
    # blinker switched off at t=3: stays quiet for R_BLINKER_HOLD, the car is in front by then
    out = run(lambda t: mover(t, speed=0.5), 12.0, blinker=lambda t: t < 3.0)
    assert first(out) is None or first(out) >= 3.0 + R_BLINKER_HOLD

  def test_standing_still(self):
    assert sides(run(mover, 8.0, v_ego=0.5)) == {NONE}

  def test_curve_does_not_look_like_a_cut_in(self):
    # We close in on a car that stays 3 m left of our path on a bend. In the car's own frame its sideways position
    # changes a lot; relative to the path it does not.
    k = 0.004
    def scene(t):
      d = 34.0 - 1.5 * t
      return [(5, d, 3.0 - k * (d + RADAR_TO_CAMERA) ** 2, -1.5, 8.5, True)]
    assert sides(run(scene, 14.0, path=curve(k))) == {NONE}
    # the same radar points on a straight road really are a car moving over
    assert sides(run(scene, 14.0, path=curve(-k))) != {NONE}

  def test_cut_in_on_a_curve(self):
    k = 0.004
    def scene(t):
      d = 20.0
      off = max(3.3 - max(t - 2.0, 0.0) * 0.8, 0.0)
      return [(5, d, -off - k * (d + RADAR_TO_CAMERA) ** 2, 0.0, 10.0, True)]
    assert sides(run(scene, 8.0, path=curve(k))) == {NONE, RIGHT}

  def test_no_path_no_alert(self):
    assert sides(run(mover, 8.0, path=None)) == {NONE}
    assert sides(run(mover, 8.0, path=([], []))) == {NONE}
    assert sides(run(mover, 8.0, path=([0.0, 1.0], [float("nan")] * 2))) == {NONE}

  def test_track_jump_is_not_a_movement(self):
    # the radar reuses a track for another object: 3.2 m -> 1.4 m in one step
    assert sides(run(lambda t: [(9, 20.0, 3.2 if t < 3.0 else 1.4, 0.0, 10.0, True)], 8.0)) == {NONE}
    # a track that drops out and comes back somewhere else
    def scene(t):
      if 3.0 <= t < 3.5:
        return []
      return [(9, 20.0, 3.0 if t < 3.0 else 1.6, 0.0, 10.0, True)]
    assert sides(run(scene, 8.0)) == {NONE}

  def test_closest_one_wins(self):
    out = run(lambda t: mover(t, d=25.0, tid=1) + mover(t, d=12.0, tid=2, sign=-1.0), 8.0)
    t = first(out)
    assert out[int(t / DT)][1] == RIGHT and run.cands[int(t / DT)]["id"] == 2

  def test_history_is_dropped_with_the_track(self):
    run(lambda t: mover(t) if t < 3.0 else [], 6.0)
    assert run.monitor.hist == {} and run.monitor.offs == {}

  def test_garbage_never_raises(self):
    rnd = random.Random(1)
    vals = [0.0, 1.0, -1.0, 3.0, 20.0, 1e9, -1e9, float("nan"), float("inf"), -float("inf")]
    m = RadarSideMonitor()
    t = 0.0
    for _ in range(40000):
      t += rnd.choice([0.05, 0.05, 0.05, 0.0, -1.0, 5.0, 0.001])
      pts = [(rnd.randrange(4), rnd.choice(vals) * rnd.random(), rnd.choice(vals) * rnd.random(), rnd.choice(vals),
              rnd.choice(vals), rnd.random() < 0.8) for _ in range(rnd.randrange(5))]
      path = rnd.choice([None, STRAIGHT, curve(0.01), ([], []), ([0.0], [0.0]), ([0.0, 0.0, 0.0], [1.0, 2.0, 3.0]),
                         ([0.0, 10.0], [float("nan"), 1.0]), ([5.0, 1.0, 9.0], [0.0, 1.0, 2.0])])
      side = m.update(t, rnd.choice(vals), pts, path, rnd.choice([None, 10.0, float("nan")]), rnd.randrange(-1, 4), rnd.random() < 0.1)
      assert side in (NONE, LEFT, RIGHT)
      assert (side == NONE) == (m.cand is None)
      if m.cand is not None:
        assert all(math.isfinite(v) for v in m.cand.values())

  def test_helpers(self):
    assert path_lateral(15.0, [0.0, 10.0, 20.0], [0.0, 1.0, 3.0]) == 2.0
    assert path_lateral(-5.0, [0.0, 10.0], [1.0, 2.0]) == 1.0 and path_lateral(50.0, [0.0, 10.0], [1.0, 2.0]) == 2.0
    assert path_lateral(5.0, [0.0], [0.0]) is None
    h = [(i * DT, 2.6 - 0.8 * i * DT) for i in range(20)]
    move, rate = sideways_move(h, h[-1][1], 0.35, 0.0)
    assert abs(rate - 0.8) < 1e-6 and move >= 0.35
    assert sideways_move([(t, -o) for t, o in h], -h[-1][1], 0.35, 0.0) == (move, rate)       # same from the right
    assert sideways_move([(i * DT, 1.6 + 0.8 * i * DT) for i in range(20)], 3.0, 0.35, 0.0) is None   # moving away
    assert sideways_move(h[:6], h[5][1], 0.35, 0.0) is None                                   # too little history
    assert sideways_move(h, h[-1][1], 0.35, 5.0) is None                                      # no lag allowed


class TestMonitorWithRadar:
  def drive(self, radar_side, duration, v_ego=10.0, leads=None):
    m = CutInMonitor()
    out = []
    for i in range(int(duration / DT)):
      t = i * DT
      m.update(t, v_ego, leads(t) if leads else [NO_LEAD] * 3, radar_side(t))
      out.append((t, m.side, m.lead_idx, m.source, m.sound, m.low_speed))
    return out

  def test_radar_side_lights_the_frame_but_never_selects_a_lead(self):
    out = self.drive(lambda t: LEFT if 2.0 <= t < 4.0 else NONE, 8.0)
    on = [o for o in out if o[1] != NONE]
    assert on and {o[1] for o in on} == {LEFT}
    assert abs(on[0][0] - (2.0 + R_ON_TIME)) < 2 * DT and R_ON_TIME < ON_TIME   # radar candidates confirm faster than camera ones
    assert all(o[2] is None for o in out)                    # lead_idx stays None: the early slowdown is never used
    assert {o[3] for o in on} == {"r"} and all(o[4] for o in on)   # sound follows as usual

  def test_too_short_is_ignored(self):
    assert all(o[1] == NONE for o in self.drive(lambda t: RIGHT if 2.0 <= t < 2.0 + R_ON_TIME - DT else NONE, 6.0))

  def test_standing_still(self):
    assert all(o[1] == NONE for o in self.drive(lambda t: LEFT, 6.0, v_ego=0.2))

  def test_long_radar_alert_is_cut_off(self):
    out = self.drive(lambda t: LEFT if t >= 1.0 else NONE, 20.0)
    on = [o[0] for o in out if o[1] != NONE]
    assert on[-1] - on[0] <= MAX_TIME + 2 * DT

  def test_camera_prediction_takes_over(self):
    cam = [NO_LEAD, (0.8, 9.0, 3.0), (0.9, 9.0, 3.0)]        # the camera model predicts a car coming in from the right
    out = self.drive(lambda t: LEFT if t >= 1.0 else NONE, 6.0, leads=lambda t: cam if t >= 3.0 else [NO_LEAD] * 3)
    assert any(o[1] == LEFT and o[3] == "r" for o in out)
    assert any(o[1] == RIGHT and o[2] is not None and o[3] == "v" for o in out)

  def test_without_radar_argument_nothing_changes(self):
    a, b = CutInMonitor(), CutInMonitor()
    rnd = random.Random(3)
    for i in range(4000):
      leads = [(rnd.random(), rnd.uniform(0, 40), rnd.uniform(-4, 4)) for _ in range(3)]
      v = rnd.uniform(0, 20)
      assert a.update(i * DT, v, leads) == b.update(i * DT, v, leads, NONE)
      assert (a.lead_idx, a.low_speed, a.sound) == (b.lead_idx, b.low_speed, b.sound)

  def test_bus_with_two_radar_points(self):
    # seen on the road beside coaches: the reflection slides along the body, so one point drifts towards us while the other stays
    def coach(moving_with_it, sign=1.0, dv=0.0, dd=0.4, stop_at=2.3):
      def scene(t):
        a = max(3.5 - max(t - 2.0, 0.0) * 1.2, stop_at)
        b = a - 0.2 if moving_with_it else 3.4
        return [(7, 13.0, sign * a, 0.0, 10.0, True), (8, 13.0 + dd, sign * b, dv, 10.0 + dv, True)]
      return scene
    assert sides(run(coach(False), 8.0)) == {NONE}
    assert sides(run(coach(False, sign=-1.0), 8.0)) == {NONE}
    # the whole bus coming over: both points move, alert as before
    assert sides(run(coach(True), 8.0)) == {NONE, LEFT}
    assert abs(first(run(coach(True), 8.0)) - first(run(lambda t: coach(True)(t)[:1], 8.0))) < 0.11
    # the other point is a different car (speed or distance differs): not held back
    assert sides(run(coach(False, dv=3.0), 8.0)) == {NONE, LEFT}
    assert sides(run(coach(False, dd=6.0), 8.0)) == {NONE, LEFT}
    # it really is in our lane now: alert whatever the other point says
    assert sides(run(coach(False, stop_at=0.5), 8.0)) == {NONE, LEFT}


# 2027-01-01 19:15: a car drifting in slowly from the right (0.4 m/s, two radar points on it). The frame used to go on three times within three seconds
NEAR_POINT = [-2.54, -2.55, -2.55, -2.5, -2.43, -2.43, -2.52, -2.45, -2.48, -2.42, -2.41, -2.41, -2.46, -2.59, -2.5, -2.32, -2.3, -2.31,
              -2.35, -2.32, -2.33, -2.3, -2.33, -2.34, -2.34, -2.31, -2.27, -2.2, -2.27, -2.37, -2.33, -2.29, -2.14, -2.07, -2.04, -1.88,
              -2.05, -2.05, -2.13, -2.22, -2.3, -2.26, -2.2, -2.15, -2.09, -2.03, -1.96, -1.88, -1.81, -1.83, -1.85, -1.87, -1.85, -1.83,
              -1.81, -1.79, -1.78, -1.77, -1.76, -1.75, -1.74, -1.72, -1.71, -1.72, -1.72, -1.73, -1.74, -1.76, -1.77, -1.79, -1.78, -1.77,
              -1.76, -1.71, -1.67, -1.62, -1.57, -1.52, -1.46, -1.41, -1.41]
FAR_POINT = [-3.08, -3.06, -3.03, -3.06, -3.1, -3.13, -3.17, -3.13, -3.1, -3.06, -3.02, -3.0, -2.98, -2.96, -2.94, -2.92, -2.89, -2.87,
             -2.84, -2.8, -2.81, -2.82, -2.85, -2.9, -2.94, -2.87, -2.83, -2.69, -2.71, -2.87, -2.9, -2.85, -2.78, -2.71, -2.64, -2.52,
             -2.57, -2.57, -2.63, -2.7, -2.74, -2.62, -2.56, -2.57, -2.65, -2.55, -2.52, -2.46, -2.49, -2.45, -2.31, -2.35, -2.32, -2.32,
             -2.3, -2.35, -2.26, -2.34, -2.33, -2.27, -2.3, -2.27, -2.23, -2.23, -2.25, -2.19, -2.14, -2.06, -2.08, -2.11, -2.12, -2.14,
             -2.12, -2.14, -2.02, -2.0, -1.97, -1.95, -1.93, -1.89, -1.84]


def watch(points, secs, v_ego=9.5, lead=None, blinker=None):
  """points(t) -> [(id, distance, offset, speed)]. Returns the times the frame and the chime were switched on, and how long the frame stayed on"""
  r, m = RadarSideMonitor(), CutInMonitor()
  log = []
  for i in range(int(round(secs / 0.05))):
    t = i * 0.05
    pts = [(tid, d, off, v - v_ego, v, True) for tid, d, off, v in points(t)]
    lead_d, lead_id = lead(t) if lead else (None, -1)
    side = r.update(10.0 + t, v_ego, pts, STRAIGHT, lead_d, lead_id, bool(blinker and blinker(t)))
    m.update(10.0 + t, v_ego, [(0.0, 0.0, 0.0)] * 3, side, 0.0, r.waiting, r.again)
    log.append((t, m.side != NONE, m.sound))
  rises = [[t for (_, *a), (t, *b) in zip(log, log[1:], strict=False) if b[k] and not a[k]] for k in (0, 1)]
  return rises[0], rises[1], round(0.05 * sum(x[1] for x in log), 2)


class TestOneFramePerCar:
  def test_slow_car_lights_the_frame_once(self):
    n = len(NEAR_POINT)
    def points(t):
      i = int(round(t / 0.05))
      extra = 0.7 * 0.05 * max(0, i - n + 1)
      i = min(i, n - 1)
      return [(1, 9.0, min(NEAR_POINT[i] + extra, 0.0), 9.5), (2, 9.0, min(FAR_POINT[i] + extra, 0.0), 9.5)]
    frame, chime, _ = watch(points, 6.0)
    assert len(frame) == 1 and len(chime) == 1
    # without the new information (as before): more than once
    r, m = RadarSideMonitor(), CutInMonitor()
    was, count = NONE, 0
    for i in range(n):
      pts = [(1, 9.0, NEAR_POINT[i], 0.0, 9.5, True), (2, 9.0, FAR_POINT[i], 0.0, 9.5, True)]
      now = m.update(10.0 + i * 0.05, 9.5, [(0.0, 0.0, 0.0)] * 3, r.update(10.0 + i * 0.05, 9.5, pts, STRAIGHT, None, -1, False))
      count += now != NONE and was == NONE
      was = now
    assert count == 2

  @staticmethod
  def step_in(t, stop, back=0.0):
    """moves in from 3.4 m for a while, then waits (or backs off) next to our lane"""
    off = -3.4 + 1.0 * min(max(t - 1.0, 0.0), stop)
    return off - back * max(0.0, t - 1.0 - stop)

  def test_stays_a_little_longer_only_while_the_car_waits(self):
    wait = watch(lambda t: [(1, 12.0, self.step_in(t, 1.2), 9.5)], 8.0)
    back = watch(lambda t: [(1, 12.0, self.step_in(t, 1.2, 1.0), 9.5)], 8.0)
    gone = watch(lambda t: [(1, 12.0, self.step_in(t, 1.2), 9.5)] if t < 2.2 else [], 8.0)
    assert len(wait[0]) == len(back[0]) == len(gone[0]) == 1
    assert 0.5 < wait[2] - gone[2] <= 1.3 and back[2] < wait[2] - 0.25

  def test_same_car_again_is_silent_another_car_is_not(self):
    # waits for a moment next to the lane, then comes in: frame again, no second chime
    def twice(t):
      return [(1, 12.0, self.step_in(t, 1.2) + self.step_in(t - 3.5, 1.1) + 3.4, 9.5)]
    frame, chime, _ = watch(twice, 8.0)
    assert len(frame) == 2 and len(chime) == 1
    # a second car behind/ahead of it on the same side: chimes again
    def other(t):
      return [(1, 12.0, self.step_in(t, 1.2), 9.5), (7, 18.5, self.step_in(t - 3.5, 1.5), 9.5)]
    frame, chime, _ = watch(other, 8.0)
    assert len(frame) == 2 and len(chime) == 2
    # the same car, but a long time later
    def later(t):
      return [(1, 12.0, self.step_in(t, 1.2) + self.step_in(t - 8.0, 1.1) + 3.4, 9.5)]
    frame, chime, _ = watch(later, 13.0)
    assert len(frame) == 2 and len(chime) == 2

  def test_our_own_signal_or_becoming_the_lead_ends_the_wait(self):
    points = lambda t: [(1, 12.0, self.step_in(t, 1.2), 9.5)]
    normal = watch(points, 8.0)[2]
    assert watch(points, 8.0, blinker=lambda t: t > 2.0)[2] < normal - 0.3
    assert watch(points, 8.0, lead=lambda t: (12.0, 1) if t > 2.25 else (None, -1))[2] < normal - 0.3

  def test_radar_gives_the_waiting_car_a_new_number(self):
    points = lambda t: [(1 if t < 2.4 else 9, 12.0, self.step_in(t, 1.2), 9.5)]
    assert watch(points, 8.0)[2] == watch(lambda t: [(1, 12.0, self.step_in(t, 1.2), 9.5)], 8.0)[2]
