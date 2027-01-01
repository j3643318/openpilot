"""
Quick braking when much too close to the car ahead. The main case is 2027-01-01 21:05: a white Yaris came in 21 m ahead, 5 km/h slower,
and braked hard six seconds later while the following distance was set to 3 bars.
"""
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest

from cereal import log, messaging
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
from openpilot.selfdrive.controls.lib import brake_reaction, longitudinal_planner
from openpilot.selfdrive.controls.lib.brake_reaction import FAST, NORMAL, ReactiveMpc, jerk_scale
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, get_jerk_factor, get_STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
DT = 0.01
T_IDXS = np.array(ModelConstants.T_IDXS)
KPH = 1 / 3.6


def lead(d, v, a=0.0, status=True):
  return SimpleNamespace(status=status, dRel=d, vLead=v, aLeadK=a)


NO_LEAD = lead(0.0, 0.0, status=False)


def scale(v_ego, *leads, personality=P.relaxed):
  return jerk_scale(v_ego, leads, personality, get_T_FOLLOW(personality), get_STOP_DISTANCE(personality))


def wanted(v, personality=P.relaxed):
  """distance kept behind a car of the same speed"""
  return v * get_T_FOLLOW(personality) + get_STOP_DISTANCE(personality)


class FakeParams:
  def __init__(self, real, on):
    self.real, self.on = real, on

  def get_bool(self, key):
    return key in self.on

  def __getattr__(self, name):
    return getattr(self.real, name)


def car_params():
  return CarInterface.get_non_essential_params(CAR.TOYOTA_PRIUS_TSS2)


def drive(quick, v0, traffic, secs=20.0, personality=P.relaxed, set_kph=None, delay=0.2, tau=0.3):
  """traffic(t) -> (number, position, speed) of the car ahead. Returns time, gap, own speed, own acceleration per 50 ms"""
  pl = LongitudinalPlanner(car_params(), init_v=v0)
  pl.params = FakeParams(pl.params, {"QuickLeadBrake"} if quick else set())
  pl.quick_brake, pl.jam_enabled, pl.smooth_stops, pl.dynamic_follow = quick, False, False, False
  cmds = deque([0.0] * int(round(delay / DT)))
  x, v, act, track, num, out = 0.0, v0, 0.0, None, None, []
  for k in range(int(secs / DT)):
    if k % 5 == 0:
      n, xl, vl = traffic(k * DT)
      if n != num:                                     # another car: the radar starts a new track
        num, track = n, Track(n, vl, KalmanParams(0.05))
      gap = xl - x
      track.update(gap, 0.0, vl - v, vl, 1.0)
      sm = {s: getattr(messaging.new_message(s), s) for s in ("radarState", "controlsState", "selfdriveState", "carState", "liveParameters",
                                                              "carControl", "modelV2", "carStateTOP", "liveMapDataTOP", "gpsLocation")}
      one = sm["radarState"].leadOne
      one.status, one.radar, one.modelProb = True, True, 0.99
      one.dRel, one.vRel, one.vLead = float(max(gap, 0.0)), float(vl - v), float(vl)
      one.vLeadK, one.aLeadK, one.aLeadTau = float(track.vLeadK), float(track.aLeadK), 1.5
      md = sm["modelV2"]
      md.position.x = [float(z) for z in (v + 0.5) * T_IDXS]
      md.velocity.x = [float(v)] + [float(v + 0.5)] * (len(T_IDXS) - 1)
      md.acceleration.x = [0.0] * len(T_IDXS)
      md.meta.disengagePredictions.gasPressProbs = [1.0] * 6
      sm["selfdriveState"].enabled = True
      sm["selfdriveState"].personality = personality
      sm["controlsState"].longControlState = 1
      cs = sm["carState"]
      cs.vEgo, cs.aEgo, cs.vCruise = float(v), float(act), float(set_kph or v0 * 3.6 + 1)
      sm["carControl"].orientationNED = [0.0, 0.0, 0.0]
      pl.update(sm)
      out.append((k * DT, gap, v, act))
    cmds.append(float(pl.output_a_target))
    act += (cmds.popleft() - act) * DT / tau
    v = max(0.0, v + act * DT)
    x += v * DT
  return np.array(out)


def steady_then_brake(v0, decel, v_end, t0=3.0, personality=P.relaxed):
  n = (v0 - v_end) / decel
  gap = wanted(v0, personality)

  def traffic(t):
    d = float(np.clip(t - t0, 0.0, n))
    return 1, gap + v0 * min(t, t0) + v0 * d - decel * d * d / 2 + v_end * max(t - t0 - n, 0.0), v0 - decel * d
  return traffic


def cut_in(v0, gap, dv, t0=3.0, brake=None):
  """a car comes in `gap` metres ahead (the one before it was 60 m away); brake: (seconds after that, m/s^2)"""
  def traffic(t):
    if t < t0:
      return 1, 60.0 + v0 * t, v0
    s, v1 = t - t0, v0 + dv
    b = max(s - brake[0], 0.0) if brake else 0.0
    b = min(b, v1 / brake[1]) if brake else 0.0
    dec = brake[1] if brake else 0.0
    stopped = brake is not None and b >= v1 / dec - 1e-9
    run = (v1 * brake[0] + v1 * b - dec * b * b / 2) if stopped else v1 * s - dec * b * b / 2
    return 2, v0 * t0 + gap + run, v1 - dec * b
  return traffic


class TestScale:
  @pytest.mark.parametrize("v", [5.0, 13.9, 27.0])
  def test_normal_following_is_untouched(self, v):
    for personality in (P.relaxed, P.standard, P.aggressive):
      assert scale(v, lead(wanted(v, personality), v), personality=personality) == 1.0
      assert scale(v, lead(wanted(v, personality) * 2, v), personality=personality) == 1.0
    assert scale(v) == 1.0
    assert scale(v, NO_LEAD, NO_LEAD) == 1.0

  def test_ordinary_slowdown_is_untouched(self):
    # the car ahead slows a little while the distance is right
    assert scale(13.9, lead(wanted(13.9), 13.2, -0.5)) == 1.0

  def test_too_close_and_closing_in(self):
    v = 13.9
    assert scale(v, lead(10.0, v - 5)) == pytest.approx(FAST / get_jerk_factor(P.relaxed))
    assert scale(v, lead(8.0, v - 5), personality=P.standard) == pytest.approx(FAST / get_jerk_factor(P.standard))
    assert scale(v, NO_LEAD, lead(10.0, v - 5)) == pytest.approx(FAST / get_jerk_factor(P.relaxed))     # second car ahead counts too

  def test_too_close_but_not_closing_in(self):
    v = 13.9
    assert scale(v, lead(6.0, v)) == pytest.approx(NORMAL / get_jerk_factor(P.relaxed))
    assert scale(v, lead(6.0, v), personality=P.standard) == 1.0

  def test_one_bar_never_changes(self):
    for d in (3.0, 8.0, 20.0):
      for v_lead in (0.0, 5.0, 13.9):
        assert scale(13.9, lead(d, v_lead), personality=P.aggressive) == 1.0

  def test_hard_braking_counts_before_the_speed_has_dropped(self):
    v = 13.9
    assert scale(v, lead(24.0, v, -4.0)) < scale(v, lead(24.0, v)) - 0.3

  def test_closer_is_never_slower(self):
    for v_lead in (0.0, 6.0, 12.0):
      for a in (0.0, -3.0):
        s = [scale(13.9, lead(d, v_lead, a)) for d in np.arange(40.0, 1.0, -0.5)]
        assert all(b <= a + 1e-9 for a, b in zip(s, s[1:], strict=False))
        assert min(s) >= FAST / get_jerk_factor(P.relaxed) - 1e-9

  def test_standing_behind_a_standing_car(self):
    assert scale(0.0, lead(5.5, 0.0)) == 1.0
    assert scale(0.0, lead(2.5, 0.0)) == pytest.approx(NORMAL / get_jerk_factor(P.relaxed))


class TestSolver:
  def test_only_the_comfort_weights_change(self, monkeypatch):
    seen = []
    monkeypatch.setattr(LongitudinalMpc, "set_cost_weights", lambda self, w, c: seen.append((list(w), list(c))))
    mpc = ReactiveMpc(car_params())
    mpc.x0[1] = 12.0
    seen.clear()
    mpc.set_weights(True, personality=P.relaxed, v_lead0=10.0, v_lead1=22.0)
    LongitudinalMpc.set_weights(mpc, True, personality=P.relaxed, v_lead0=10.0, v_lead1=22.0)
    assert seen[0] == seen[1]                          # 1 = exactly the original
    mpc.jerk_scale = 0.3
    mpc.set_weights(True, personality=P.relaxed, v_lead0=10.0, v_lead1=22.0)
    full, less = seen[0], seen[2]
    assert less[0][:4] == full[0][:4] and less[1] == full[1]
    assert less[0][4:] == pytest.approx([0.3 * z for z in full[0][4:]])


class TestPlanner:
  def test_off_is_the_original(self, monkeypatch):
    traffic = cut_in(50 * KPH, 21.0, -5 * KPH, brake=(5.5, 4.5))
    off = drive(False, 50 * KPH, traffic, secs=14.0)
    monkeypatch.setattr(longitudinal_planner, "ReactiveMpc", LongitudinalMpc)
    assert np.allclose(off, drive(False, 50 * KPH, traffic, secs=14.0))

  def test_the_yaris(self):
    for gap in (18.0, 21.0, 24.0):
      traffic = cut_in(50 * KPH, gap, -5 * KPH, brake=(5.5, 4.5))
      off, on = (drive(q, 50 * KPH, traffic, secs=16.0) for q in (False, True))
      assert on[:, 1].min() > off[:, 1].min() + 1.2, gap
      before = (on[:, 0] > 3.0) & (on[:, 0] < 8.5)
      assert on[before, 3].min() > off[before, 3].min() - 0.2          # until the other car brakes it still feels the same

  @pytest.mark.parametrize("kph,decel,end", [(50, 4.0, 0), (50, 6.0, 0), (80, 5.0, 20), (100, 3.0, 50)])
  def test_hard_braking_ahead(self, kph, decel, end):
    traffic = steady_then_brake(kph * KPH, decel, end * KPH)
    off, on = (drive(q, kph * KPH, traffic) for q in (False, True))
    assert on[:, 1].min() > off[:, 1].min() + 0.5
    assert on[:, 3].min() > -3.55

  @pytest.mark.parametrize("kph", [30, 50, 80])
  def test_ordinary_following_feels_the_same(self, kph):
    v0, w = kph * KPH, 2 * np.pi / 12

    def traffic(t):                                    # speed goes up and down by 2.5 km/h every 12 s
      return 1, wanted(v0) + v0 * t - 0.7 / w * (np.cos(w * t) - 1), v0 + 0.7 * np.sin(w * t)
    off, on = (drive(q, v0, traffic, secs=30.0) for q in (False, True))
    assert np.abs(on[:, 3] - off[:, 3]).max() < 0.03

  @pytest.mark.parametrize("kph,gap,dv", [(50, 21, 0), (50, 16, -3), (30, 10, -2), (80, 25, -3), (100, 30, -5)])
  def test_ordinary_cut_in_feels_the_same(self, kph, gap, dv):
    traffic = cut_in(kph * KPH, gap, dv * KPH)
    off, on = (drive(q, kph * KPH, traffic) for q in (False, True))
    assert on[:, 3].min() > off[:, 3].min() - 0.12
    assert on[:, 1].min() > off[:, 1].min() - 0.1

  def test_never_closer_than_before(self):
    rng = np.random.default_rng(5)
    for _ in range(12):
      kph = float(rng.uniform(25, 100))
      traffic = cut_in(kph * KPH, float(rng.uniform(0.25, 0.6)) * kph, float(rng.uniform(-12, 3)) * KPH, brake=(float(rng.uniform(1, 6)), float(rng.uniform(1, 5))))
      off, on = (drive(q, kph * KPH, traffic, secs=18.0) for q in (False, True))
      assert on[:, 1].min() > off[:, 1].min() - 0.15, kph

  def test_a_fault_only_switches_it_off(self, monkeypatch):
    def broken(*_):
      raise ValueError
    monkeypatch.setattr(longitudinal_planner, "jerk_scale", broken)
    traffic = cut_in(50 * KPH, 21.0, -5 * KPH)
    assert np.allclose(drive(True, 50 * KPH, traffic, secs=8.0), drive(False, 50 * KPH, traffic, secs=8.0))

  def test_bad_radar_numbers(self):
    pl = LongitudinalPlanner(car_params(), init_v=10.0)
    pl.quick_brake = True
    sm = {"selfdriveState": SimpleNamespace(personality=P.relaxed), "radarState": SimpleNamespace(leadOne=lead(float("nan"), 5.0), leadTwo=NO_LEAD)}
    assert pl.brake_reaction(sm, 10.0) == 1.0
    sm["radarState"] = SimpleNamespace(leadOne=lead(10.0, float("nan"), float("inf")), leadTwo=NO_LEAD)
    assert 0.0 < pl.brake_reaction(sm, 10.0) <= 1.0

  def test_same_numbers_as_the_planner(self):
    # the wanted distance must be the one the planner aims for, otherwise normal following would count as too close
    assert brake_reaction.get_safe_obstacle_distance is longitudinal_planner.ReactiveMpc.update.__globals__["get_safe_obstacle_distance"]
