"""
Stops behind a standing car, with a car that behaves like the user's Prius PHV: below about 10 km/h it brakes weaker than asked
and pushes forward, and after standing for a second it pushes a little more. Numbers from the six system stops of 2027-01-01.
"""
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest

from cereal import messaging
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.common.pid import PIDController
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
from openpilot.selfdrive.controls.lib import smooth_stops
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, V_DESIRED_TAU, real_speed_tau
from openpilot.selfdrive.controls.lib.smooth_stops import HOLD_DECEL, HOLD_GAP_SLIP, SmoothStopController
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.modeld.constants import ModelConstants

DT = 0.01
T_IDXS = np.array(ModelConstants.T_IDXS)
PUSH_BP = [0.0, 1.1, 1.5, 2.0, 2.5, 3.2, 4.5]        # m/s
PUSH_V = [0.36, 0.36, 0.25, 0.45, 0.7, 0.4, 0.0]     # m/s^2


class FakeParams:
  def __init__(self, real, on):
    self.real, self.on = real, on

  def get_bool(self, key):
    return key in self.on

  def __getattr__(self, name):
    return getattr(self.real, name)


class Feedback:
  """the part of carcontroller.py that corrects the command with the measured acceleration"""
  def __init__(self):
    self.pid = PIDController(0.0, ([2., 4., 8., 12., 27.], [.45, .385, .32, .235, .11]), k_f=1.0, pos_limit=2.0, neg_limit=-3.5, rate=1 / (DT * 3))
    self.aego = FirstOrderFilter(0.0, 0.25, DT * 3)
    self.k, self.out = 0, 0.0

  def update(self, cmd, v, a, driving):
    self.k += 1
    if self.k % 3 == 0:
      prev = self.aego.x
      self.aego.update(a)
      future = a + (self.aego.x - prev) / (DT * 3) * float(np.interp(v, [2., 5.], [0.25, 0.5]))
      self.pid.i -= 0.03 * DT * 3 * float(np.sign(self.pid.i))
      self.out = float(np.clip(self.pid.update(cmd - future, speed=v, feedforward=cmd, freeze_integrator=not driving), -3.5, 2.0))
    return self.out


def car_params(rate=None):
  CP = CarInterface.get_non_essential_params(CAR.TOYOTA_PRIUS_TSS2)
  if rate is not None:
    CP.stoppingDecelRate = rate
  return CP


def long_control(monkeypatch, smooth, rate=None):
  monkeypatch.setattr(smooth_stops, "read_smooth_stops_params", lambda params: smooth)
  return LongControl(car_params(rate))


def car_state(v, standstill=None):
  return SimpleNamespace(vEgo=v, aEgo=0.0, standstill=v < 1e-3 if standstill is None else standstill, brakePressed=False,
                         cruiseState=SimpleNamespace(standstill=False))


def drive(monkeypatch, v0, gap, smooth=True, real_speed=None, push=1.0, still_push=0.0, secs=20.0, see=0.0, feedback=True):
  """Closed loop: planner + long control + car. Returns time, speed, acceleration, command, gap, state per 10 ms"""
  lc = long_control(monkeypatch, smooth)
  pl = LongitudinalPlanner(car_params(), init_v=v0)
  pl.params = FakeParams(pl.params, {"SmoothStops"} if (smooth if real_speed is None else real_speed) else set())
  pl.smooth_stops = smooth if real_speed is None else real_speed
  track = None
  fb = Feedback()
  cmds = deque([0.0] * 20)
  x, v, a, act, t_still, out = 0.0, v0, 0.0, 0.0, None, []
  for k in range(int(secs / DT)):
    seen = v if v >= see else 0.0
    if k % 5 == 0:
      if track is None:
        track = Track(1, 0.0, KalmanParams(0.05))
      track.update(gap - x, 0.0, -v, 0.0, 1.0)
      sm = {s: getattr(messaging.new_message(s), s) for s in ("radarState", "controlsState", "selfdriveState", "carState", "liveParameters",
                                                              "carControl", "modelV2", "carStateTOP", "liveMapDataTOP", "gpsLocation")}
      lead = sm["radarState"].leadOne
      lead.status, lead.radar, lead.modelProb = True, True, 0.99
      lead.dRel, lead.vRel, lead.vLeadK, lead.aLeadK = float(max(gap - x, 0.0)), float(-v), float(track.vLeadK), float(track.aLeadK)
      lead.aLeadTau = 1.5
      md = sm["modelV2"]
      md.position.x = [float(z) for z in (v + 0.5) * T_IDXS]
      md.velocity.x = [float(v)] + [float(v + 0.5)] * (len(T_IDXS) - 1)
      md.acceleration.x = [0.0] * len(T_IDXS)
      md.meta.disengagePredictions.gasPressProbs = [1.0] * 6
      sm["controlsState"].longControlState = lc.long_control_state
      sm["selfdriveState"].enabled = True
      sm["selfdriveState"].personality = 2
      cs = sm["carState"]
      cs.vEgo, cs.aEgo, cs.vCruise, cs.standstill = float(seen), float(a), 55.0, bool(seen < 1e-3)
      sm["carControl"].orientationNED = [0.0, 0.0, 0.0]
      pl.update(sm)
    cmd = lc.update(True, car_state(seen), float(pl.output_a_target), bool(pl.output_should_stop), (-3.5, 2.0), lead.dRel, True, 0.0)
    cmds.append(fb.update(cmd, seen, a, lc.long_control_state == LongCtrlState.pid) if feedback else cmd)
    act += (cmds.popleft() - act) * DT / 0.07
    if v < 0.02 and t_still is None and k > 100:
      t_still = k * DT
    elif v > 1.5:
      t_still = None
    extra = 0.0 if t_still is None else still_push * float(np.clip(k * DT - t_still - 0.8, 0.0, 1.0)) * float(np.interp(v, [0.5, 1.5], [1.0, 0.0]))
    force = act + push * float(np.interp(v, PUSH_BP, PUSH_V)) + extra
    if v <= 0.0 and force <= 0.02:
      v = a = 0.0
    else:
      a = force
      v = max(0.0, v + a * DT)
    x += v * DT
    out.append((k * DT, v, a, cmd, gap - x, int(lc.long_control_state)))
  return np.array(out)


def stop_of(o):
  """index of the standstill, and how far the car rolled on after it"""
  w = np.where(o[:, 1] < 0.01)[0]
  assert len(w), "never stopped"
  return w[0], o[w[0], 4] - o[-1, 4]


class TestHold:
  def test_grabs_quickly_then_slowly(self, monkeypatch):
    lc = long_control(monkeypatch, True)
    lc.long_control_state, lc.last_output_accel = LongCtrlState.stopping, -0.25
    out = [lc.update(True, car_state(0.0), 0.0, True, (-3.5, 2.0), 3.0, True) for _ in range(6000)]
    assert out[79] <= -HOLD_DECEL
    assert abs(out[0] + 0.25) < 0.02             # no step
    assert out[300] > -HOLD_DECEL - 0.15         # a short stop is not held harder than needed, so the start is not late
    assert abs(min(out) - lc.CP.stopAccel) < 0.02

  def test_rolling_is_stopped(self, monkeypatch):
    lc = long_control(monkeypatch, True)
    lc.long_control_state, lc.last_output_accel = LongCtrlState.stopping, -1.3
    out = [lc.update(True, car_state(0.1 + 0.001 * i), 0.0, True, (-3.5, 2.0), 3.0, True) for i in range(100)]
    assert out[19] > -1.45 and out[-1] <= lc.CP.stopAccel + 0.02

  def test_roll_the_wheels_do_not_show(self, monkeypatch):
    lc = long_control(monkeypatch, True)
    lc.long_control_state, lc.last_output_accel = LongCtrlState.stopping, -1.3
    gaps = [3.0] * 50 + list(np.linspace(3.0, 3.0 - HOLD_GAP_SLIP - 0.1, 100)) + [3.0 - HOLD_GAP_SLIP - 0.1] * 50
    out = [lc.update(True, car_state(0.0), 0.0, True, (-3.5, 2.0), g, True) for g in gaps]
    assert out[49] > -1.35 and out[-1] <= lc.CP.stopAccel + 0.02
    # a lead that pulls away or is lost is not a roll
    lc.smooth.arm_hold()
    lc.last_output_accel = -1.3
    out = [lc.update(True, car_state(0.0), 0.0, True, (-3.5, 2.0), 3.0 + 0.005 * i, i < 150) for i in range(200)]
    assert out[-1] > -1.4

  def test_car_with_a_faster_rate_keeps_it(self, monkeypatch):
    lc = long_control(monkeypatch, True, rate=0.3)
    lc.long_control_state, lc.last_output_accel = LongCtrlState.stopping, -1.2
    for _ in range(200):
      lc.update(True, car_state(0.0), 0.0, True, (-3.5, 2.0), 3.0, True)
    assert lc.last_output_accel < -1.7

  @pytest.mark.parametrize("smooth", [True, False])
  @pytest.mark.parametrize("still_push", [0.0, 0.25, 0.5, 0.8])
  def test_does_not_roll_on(self, monkeypatch, smooth, still_push):
    for see in (0.0, 0.1):
      o = drive(monkeypatch, 5.6, 20.0, smooth=smooth, still_push=still_push, secs=16.0, see=see)
      i, roll = stop_of(o)
      assert roll < 0.02, (see, roll)
      assert o[i, 4] > 1.5

  def test_steep_downhill_rolls_little(self, monkeypatch):
    o = drive(monkeypatch, 5.6, 20.0, still_push=1.2, secs=16.0)
    _, roll = stop_of(o)
    assert roll < 0.3 and o[-1, 1] == 0.0

  def test_landing_stays_soft(self, monkeypatch):
    o = drive(monkeypatch, 8.3, 35.0)
    i, _ = stop_of(o)
    assert o[i - 20:i, 2].mean() > -0.7


class TestGapFloor:
  def test_only_close_behind_a_standing_car(self):
    floor = SmoothStopController.gap_floor
    assert floor(-0.3, 1.5, 3.0, True, 0.0, -1.2) == pytest.approx(-1.125)
    assert floor(-0.3, 1.5, 3.0, True, 0.0, -0.3) == pytest.approx(-0.325)          # builds up, no step
    assert floor(-3.0, 1.5, 3.0, True, 0.0, -3.0) == -3.0                           # the plan brakes harder: untouched
    for args in ((1.5, 3.0, False, 0.0), (1.5, 0.0, True, 0.0), (1.5, 3.0, True, 1.0), (5.0, 6.0, True, 0.0), (0.0, 1.0, True, 0.0)):
      assert floor(0.4, *args, 0.0) == 0.4
    assert floor(-0.3, 3.9, 0.5, True, 0.0, -2.5) == pytest.approx(-2.5)

  @pytest.mark.parametrize("smooth", [True, False])
  def test_car_that_does_not_answer(self, monkeypatch, smooth):
    # no correction in the car interface and a push as strong as the brake the plan asks for: the plan alone never stops this car
    for v0, gap in ((2.8, 12.0), (5.6, 20.0)):
      o = drive(monkeypatch, v0, gap, smooth=smooth, feedback=False)
      i, roll = stop_of(o)
      assert o[i, 4] > 1.3 and roll < 0.02


class TestRealSpeed:
  def test_time_constant(self):
    assert real_speed_tau(2.0, 1.0) == 0.5
    assert real_speed_tau(6.0, 1.0) == V_DESIRED_TAU
    assert 0.5 < real_speed_tau(4.0, 1.0) < V_DESIRED_TAU
    for v in (0.0, 1.0, 2.0, 30.0):              # slower than planned: as before
      assert real_speed_tau(v, v) == real_speed_tau(v, v + 1.0) == V_DESIRED_TAU

  @pytest.mark.parametrize("v0,gap", [(13.9, 60.0), (8.3, 35.0), (5.6, 20.0), (2.8, 12.0)])
  def test_stops_farther_back(self, monkeypatch, v0, gap):
    new = drive(monkeypatch, v0, gap)
    old = drive(monkeypatch, v0, gap, real_speed=False)
    i, j = stop_of(new)[0], stop_of(old)[0]
    assert new[i, 4] > old[j, 4] + 0.3 and new[i, 4] > 2.3
    assert new[:i, 2].min() > old[:j, 2].min() - 0.4       # without braking much harder

  def test_car_that_does_what_it_is_told(self, monkeypatch):
    new = drive(monkeypatch, 8.3, 35.0, push=0.0)
    old = drive(monkeypatch, 8.3, 35.0, push=0.0, real_speed=False)
    assert abs(new[stop_of(new)[0], 4] - old[stop_of(old)[0], 4]) < 0.5
