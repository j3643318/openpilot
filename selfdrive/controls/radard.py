#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from typing import Any

import capnp
from cereal import messaging, log, car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D
from openpilot.selfdrive.controls.lib.cut_in_monitor import CutInMonitor, RadarSideMonitor, NONE, LEFT, RIGHT, R_BLINKER_HOLD
from openpilot.selfdrive.controls.lib.cut_in_recorder import CutInRecorder
from openpilot.selfdrive.controls.lib.drive_stats import DriveStats
from openpilot.selfdrive.controls.lib.long_recorder import LongRecorder
from openpilot.selfdrive.controls.lib.lead_depart_monitor import LeadDepartMonitor
from openpilot.selfdrive.controls.lib.path_lead import PathLead
from openpilot.selfdrive.controls.lib.radar_health_monitor import RadarHealthMonitor
from openpilot.selfdrive.controls.lib.traffic_light_monitor import TrafficLightMonitor


# Default lead acceleration decay set to 50% at 1s
_LEAD_ACCEL_TAU = 1.5

# radar tracks
SPEED, ACCEL = 0, 1     # Kalman filter states enum

# stationary qualification parameters
V_EGO_STATIONARY = 4.   # no stationary object flag below this speed
LOW_SPEED_LEAD_MIN_CNT = 20  # ~1s at 20Hz, Smooth Stops only: the unconfirmed low-speed override only trusts
                             # tracks that were tracked in from a distance. Clutter / crossing traffic popping
                             # up at close range would otherwise drive the settle lead floor to max braking.
                             # Toggle off = 0 = stock.

RADAR_TO_CENTER = 2.7   # (deprecated) RADAR is ~ 2.7m ahead from center of car
RADAR_TO_CAMERA = 1.52  # RADAR is ~ 1.5m ahead from center of mesh frame


class KalmanParams:
  def __init__(self, dt: float):
    # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
    # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]
    #Q = np.matrix([[10., 0.0], [0.0, 100.]])
    #R = 1e3
    #K = np.matrix([[ 0.05705578], [ 0.03073241]])
    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.cnt = 0
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)

  def update(self, d_rel: float, y_rel: float, v_rel: float, v_lead: float, measured: float):
    # relative values, copy
    self.dRel = d_rel   # LONG_DIST
    self.yRel = y_rel   # -LAT_DIST
    self.vRel = v_rel   # REL_SPEED
    self.vLead = v_lead
    self.measured = measured   # measured or estimate

    # computed velocity and accelerations
    if self.cnt > 0:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "status": True,
      "fcw": self.is_potential_fcw(model_prob),
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float, min_cnt: int = 0):
    # stop for stuff in front of you and low speed, even without model confirmation
    # Radar points closer than 0.75, are almost always glitches on toyota radars
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25) and (self.cnt >= min_cnt)

  def is_potential_fcw(self, model_prob: float):
    return model_prob > .9

  def __str__(self):
    ret = f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"
    return ret


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track]):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])

    # This isn't exactly right, but it's a good heuristic
    return prob_d * prob_y * prob_v

  track = max(tracks.values(), key=prob)

  # if no 'sane' match is found return -1
  # stationary radar points can be false positives
  dist_sane = abs(track.dRel - offset_vision_dist) < max([(offset_vision_dist)*.25, 5.0])
  vel_sane = (abs(track.vRel + v_ego - lead.v[0]) < 10) or (v_ego + track.vRel > 3)
  if dist_sane and vel_sane:
    return track
  else:
    return None


def get_RadarState_from_vision(lead_msg: capnp._DynamicStructReader, v_ego: float, model_v_ego: float):
  lead_v_rel_pred = lead_msg.v[0] - model_v_ego
  return {
    "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
    "yRel": float(-lead_msg.y[0]),
    "vRel": float(lead_v_rel_pred),
    "vLead": float(v_ego + lead_v_rel_pred),
    "vLeadK": float(v_ego + lead_v_rel_pred),
    "aLeadK": float(lead_msg.a[0]),
    "aLeadTau": 0.3,
    "fcw": False,
    "modelProb": float(lead_msg.prob),
    "status": True,
    "radar": False,
    "radarTrackId": -1,
  }


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, low_speed_override: bool = True, prob_threshold: float = .5,
             low_speed_min_cnt: int = 0) -> dict[str, Any]:
  # Determine leads, this is where the essential logic happens
  if len(tracks) > 0 and ready and lead_msg.prob > prob_threshold:
    track = match_vision_to_track(v_ego, lead_msg, tracks)
  else:
    track = None

  lead_dict = {'status': False}
  if track is not None:
    lead_dict = track.get_RadarState(lead_msg.prob)
  elif (track is None) and ready and (lead_msg.prob > prob_threshold):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego)

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego, low_speed_min_cnt)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)

      # Only choose new track if it is actually closer than the previous one
      if (not lead_dict['status']) or (closest_track.dRel < lead_dict['dRel']):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


def cut_in_speed(params) -> int:
  """Speed picked in the settings (km/h) below which the cut-in early slowdown works"""
  try:
    return int(params.get("CutInMaxSpeed") or 60)
  except (ValueError, TypeError):
    return 60


LEAD_DEPART_HOLD = 0.5   # [s] the "lead has driven off" flag stays up this long so that the sound process cannot miss it
LEAD_DEPART_IGNORE_GEARS = (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse, car.CarState.GearShifter.unknown)


class RadarD:
  def __init__(self, delay: float = 0.0):
    self.current_time = 0.0

    # cut-in detection: red frame on screen, optional sound, optional early slowdown
    params = Params()
    self.params = params
    self.cut_in_params_t = 0.0
    # the early slowdown is switched on in the settings (CutInBrake); the button on the driving screen, which is only
    # shown while it is on in the settings, pauses and resumes it (CutInBrakeOn)
    self.cut_in_brake = params.get_bool("CutInBrake") and params.get_bool("CutInBrakeOn")
    self.cut_in_enabled = params.get_bool("CutInBrake") or params.get_bool("CutInAlert") or params.get_bool("CutInSound")
    self.cut_in_monitor = CutInMonitor(cut_in_speed(params))
    self.cut_in_radar = RadarSideMonitor()   # radar version: cars in the next lane moving towards our path (red frame and sound only)
    self.cut_in_radar_ok = True
    self.cut_in_recorder = CutInRecorder()   # keeps a small record of every cut-in alert, shown on the device's web page
    self.cut_in_cfg: dict[str, Any] = {}
    # a car the radar sees in the middle of our path before the camera has picked it becomes leadTwo
    self.path_lead = PathLead()
    self.path_lead_enabled = params.get_bool("RadarPathLead")

    # chime when the stopped car in front drives off
    self.lead_depart_enabled = params.get_bool("LeadDepartAlert")
    self.lead_depart_monitor = LeadDepartMonitor()
    self.lead_depart_t = -1e9

    # background record of where the driving model wanted to stop (red lights), and the guess shown by the small traffic light on the
    # driving screen. Set up in main(). No sound, controls nothing.
    self.light_monitor: TrafficLightMonitor | None = None

    self.tracks: dict[int, Track] = {}
    self.kalman_params = KalmanParams(DT_MDL)

    self.v_ego = 0.0
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_MDL))+1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False

    self.ready = False

    # Smooth Stops (from TOP 0.10.1.10): see LOW_SPEED_LEAD_MIN_CNT
    self.frame = 0
    self.low_speed_min_cnt = 0

    # T.O.P record: per-drive smoothness numbers (steering and accel/brake). Only adds things up, changes no control.
    # Set up in main(); has its own socket so it never touches the checks of the radar's own inputs.
    self.drive_stats: DriveStats | None = None
    self.pers_frame = 0
    self.pers_now: int | None = None
    self.stats_sm: messaging.SubMaster | None = None
    # the seconds around every time the driver steps in, every hard brake and every stop of the system. Set up in main(), record only.
    self.long_recorder: LongRecorder | None = None

    # the radar's own status: a notice when its view is blocked (rain, dirt), and a per-drive summary. Never disengages.
    self.radar_health: RadarHealthMonitor | None = RadarHealthMonitor()

  def stats_pers(self) -> int | None:
    """the following distance setting, read once a second (the steering wheel button changes it)"""
    self.pers_frame += 1
    if self.pers_frame % 20 == 1:
      try:
        v = self.params.get("LongitudinalPersonality")
        self.pers_now = int(v) if v is not None else None
      except Exception:
        self.pers_now = None
    return self.pers_now

  def update_drive_stats(self, sm: messaging.SubMaster) -> None:
    if self.drive_stats is None or self.stats_sm is None or not sm.seen['carState']:
      return
    try:
      self.stats_sm.update(0)
      cs = sm['carState']
      md = sm['modelV2']
      lane = None
      if len(md.laneLines) >= 3 and len(md.laneLineProbs) >= 3 and len(md.laneLines[1].y) and len(md.laneLines[2].y):
        lane = (float(md.laneLines[1].y[0]), float(md.laneLines[2].y[0]), float(md.laneLineProbs[1]), float(md.laneLineProbs[2]))
      track = None
      if self.stats_sm.seen['controlsState'] and self.stats_sm['controlsState'].lateralControlState.which() == 'torqueState':
        ts = self.stats_sm['controlsState'].lateralControlState.torqueState
        if ts.active:
          track = (float(ts.desiredLateralAccel), float(ts.actualLateralAccel), float(ts.output), bool(ts.saturated))
      ned = self.stats_sm['carControl'].orientationNED
      one = self.radar_state.leadOne if self.radar_state is not None else None       # from the previous frame, good enough for an average
      self.drive_stats.update(self.current_time, float(cs.vEgo), float(cs.aEgo), float(cs.steeringAngleDeg), bool(cs.steeringPressed),
                              bool(cs.gasPressed), bool(cs.brakePressed), bool(cs.cruiseState.enabled),
                              bool(cs.leftBlinker or cs.rightBlinker), bool(self.stats_sm['carControl'].latActive), lane, track,
                              hold=bool(cs.brakeholdGovernor), fault=bool(cs.accFaulted), still=bool(cs.standstill), main_on=bool(cs.cruiseState.available),
                              parked=cs.gearShifter in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse),
                              pitch=math.degrees(ned[1]) if len(ned) == 3 and math.isfinite(ned[1]) else None,
                              lead=(float(one.dRel), float(one.vLead)) if one is not None and one.status else None, pers=self.stats_pers())
    except Exception:
      cloudlog.exception("T.O.P drive stats failed, switched off for this drive")
      self.drive_stats = None

  def update_long_recorder(self, sm: messaging.SubMaster) -> None:
    if self.long_recorder is None or self.stats_sm is None or not sm.seen['carState']:
      return
    try:
      if self.drive_stats is None:
        self.stats_sm.update(0)
      cs, cc = sm['carState'], self.stats_sm['carControl']
      lead = self.radar_state.leadOne if self.radar_state is not None else None     # of the previous frame (0.05 s ago)
      self.long_recorder.update(self.current_time, float(cs.vEgo), float(cs.aEgo), float(cc.actuators.accel),
                                float(self.stats_sm['carOutput'].actuatorsOutput.accel), bool(cc.longActive),
                                cc.actuators.longControlState == car.CarControl.Actuators.LongControlState.stopping, bool(cs.gasPressed),
                                bool(cs.brakePressed), float(cs.vCruise),
                                (float(lead.dRel), float(lead.vLead), bool(lead.radar)) if lead is not None and lead.status else None)
    except Exception:
      cloudlog.exception("T.O.P long recorder failed, switched off for this drive")
      self.long_recorder = None

  def update_radar_health(self, rr: car.RadarData) -> None:
    if self.radar_health is None:
      return
    try:
      self.radar_state.radarBlocked = self.radar_health.update(self.current_time, float(self.v_ego), bool(rr.statusSeen), int(rr.status),
                                                               int(rr.preFault), int(rr.invalidCounter))
    except Exception:
      cloudlog.exception("T.O.P radar status check failed, switched off for this drive")
      self.radar_health = None

  def update_lights(self, sm: messaging.SubMaster) -> None:
    try:
      cs, md, lead = sm['carState'], sm['modelV2'], self.radar_state.leadOne
      if not cs.canValid or not len(md.position.x) or not len(md.velocity.x):
        return
      self.light_monitor.update(self.current_time, float(cs.vEgo), bool(cs.standstill), cs.gearShifter not in LEAD_DEPART_IGNORE_GEARS,
                                bool(cs.gasPressed), bool(cs.brakePressed), bool(cs.cruiseState.enabled),
                                bool(cs.leftBlinker or cs.rightBlinker or abs(cs.steeringAngleDeg) > 45.),
                                float(lead.dRel) if lead.status else None,
                                float(md.position.x[-1]), float(md.velocity.x[-1]), float(md.action.desiredAcceleration))
      self.radar_state.trafficLight = self.light_monitor.light
    except Exception:
      cloudlog.exception("T.O.P traffic light record failed, switched off for this drive")
      self.light_monitor = None

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    if self.frame % int(1. / DT_MDL) == 0:
      self.low_speed_min_cnt = LOW_SPEED_LEAD_MIN_CNT if self.params.get_bool("SmoothStops") else 0
    self.frame += 1

    self.ready = sm.seen['modelV2']
    self.current_time = 1e-9*max(sm.logMonoTime.values())

    if sm.recv_frame['carState'] != self.last_v_ego_frame:
      self.v_ego = sm['carState'].vEgo
      self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame['carState']

    self.update_drive_stats(sm)
    self.update_long_recorder(sm)

    ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel, pt.measured] for pt in rr.points}

    # *** remove missing points from meta data ***
    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    # *** compute the tracks ***
    for ids in ar_pts:
      rpt = ar_pts[ids]

      # align v_ego by a fixed time to align it with the radar measurement
      v_lead = rpt[2] + self.v_ego_hist[0]

      # create the track if it doesn't exist or it's a new track
      if ids not in self.tracks:
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)
      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead, rpt[3])

    # *** publish radarState ***
    self.radar_state_valid = sm.all_checks()
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime['modelV2']
    self.radar_state.radarErrors = rr.errors
    self.radar_state.carStateMonoTime = sm.logMonoTime['carState']
    self.update_radar_health(rr)

    if len(sm['modelV2'].velocity.x):
      model_v_ego = sm['modelV2'].velocity.x[0]
    else:
      model_v_ego = self.v_ego
    leads_v3 = sm['modelV2'].leadsV3
    if len(leads_v3) > 1:
      self.radar_state.leadOne = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[0], model_v_ego, low_speed_override=True,
                                          low_speed_min_cnt=self.low_speed_min_cnt)
      self.radar_state.leadTwo = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[1], model_v_ego, low_speed_override=False)

      # the switches can be changed while driving (settings, button on the driving screen): check them once a second
      if not (0. <= self.current_time - self.cut_in_params_t < 1.):
        self.cut_in_params_t = self.current_time
        brake_setting = self.params.get_bool("CutInBrake")
        self.cut_in_brake = brake_setting and self.params.get_bool("CutInBrakeOn")
        self.cut_in_enabled = brake_setting or self.params.get_bool("CutInAlert") or self.params.get_bool("CutInSound")
        self.lead_depart_enabled = self.params.get_bool("LeadDepartAlert")
        self.path_lead_enabled = self.params.get_bool("RadarPathLead")
        brake_kph = cut_in_speed(self.params)
        self.cut_in_monitor.set_speed(brake_kph)
        self.cut_in_cfg = {"alert": self.params.get_bool("CutInAlert"), "sound": self.params.get_bool("CutInSound"),
                           "brake": self.cut_in_brake, "brake_kph": brake_kph}

      # chime when the stopped car in front drives off. Only sets a flag; the sound process plays it.
      if self.lead_depart_enabled:
        cs = sm['carState']
        lead_one = self.radar_state.leadOne
        ego_stopped = bool(cs.canValid and cs.standstill and cs.gearShifter not in LEAD_DEPART_IGNORE_GEARS)
        if self.lead_depart_monitor.update(self.current_time, ego_stopped, bool(cs.gasPressed),
                                           bool(lead_one.status), lead_one.dRel, lead_one.vLead):
          self.lead_depart_t = self.current_time
        self.radar_state.leadDepart = 0. <= self.current_time - self.lead_depart_t < LEAD_DEPART_HOLD

      if self.light_monitor is not None and self.ready:
        self.update_lights(sm)

      if (self.cut_in_enabled or self.path_lead_enabled) and self.ready:
        preds = [(l.prob, l.x[0], l.y[0]) if len(l.x) and len(l.y) else (0., 0., 0.) for l in leads_v3]

        # Radar version. The camera model only recognises a car once it is almost straight ahead, so also watch the radar
        # points next to our path. This only lights the frame and plays the sound.
        # Any error just switches this check off.
        radar_side = waiting = NONE
        again = False
        steer_deg = float(sm['carState'].steeringAngleDeg)
        radar_info: dict[str, Any] = {"n": len(self.tracks), "ok": self.cut_in_radar_ok, "steer": steer_deg}
        if self.cut_in_radar_ok:
          try:
            pos = sm['modelV2'].position
            path = (list(pos.x), list(pos.y)) if len(pos.x) > 1 and len(pos.x) == len(pos.y) else None
            lead_one = self.radar_state.leadOne
            left, right = bool(sm['carState'].leftBlinker), bool(sm['carState'].rightBlinker)
            blinker = left or right
            radar_side = self.cut_in_radar.update(
              self.current_time, self.v_ego,
              [(tid, tr.dRel, tr.yRel, tr.vRel, tr.vLead, tr.measured) for tid, tr in self.tracks.items()], path,
              lead_one.dRel if lead_one.status else None,
              lead_one.radarTrackId if lead_one.status and lead_one.radar else -1, blinker,
              NONE if left == right else LEFT if left else RIGHT)
            waiting, again = self.cut_in_radar.waiting, self.cut_in_radar.again
            offs = self.cut_in_radar.offs

            # A car that drives in the middle of our path, closer than the lead the camera has picked: the camera is still on the car
            # behind it, or has the distance wrong. Keep the distance to it already now, as the second lead. leadOne is not touched.
            # With the switch off this only goes into the T.O.P record (what it would have picked), so it can be checked against the video.
            tid = self.path_lead.update(self.current_time, self.v_ego, steer_deg, self.tracks, offs, self.cut_in_radar.hist,
                                        lead_one.dRel if lead_one.status else None,
                                        lead_one.radarTrackId if lead_one.status and lead_one.radar else -1,
                                        self.current_time - max(self.cut_in_radar.blinker_t.values()) <= R_BLINKER_HOLD)
            closer = tid >= 0 and (not self.radar_state.leadTwo.status or self.tracks[tid].dRel < self.radar_state.leadTwo.dRel)
            if self.path_lead_enabled and closer:
              self.radar_state.leadTwo = self.tracks[tid].get_RadarState()

            radar_info.update(path=path is not None, blinker=blinker, cand=self.cut_in_radar.cand, hist=self.cut_in_radar.hist,
                              pts=[(tid, tr.dRel, offs[tid], tr.vLead) for tid, tr in self.tracks.items() if tid in offs])
          except Exception:
            cloudlog.exception("cut-in radar check failed, switched off")
            self.cut_in_radar_ok = False
            radar_side = waiting = NONE
            radar_info = {"n": len(self.tracks), "ok": False, "steer": steer_deg}

        if not self.cut_in_enabled:
          return
        side = self.cut_in_monitor.update(self.current_time, self.v_ego, preds, radar_side, steer_deg, waiting, again)
        self.radar_state.cutInLeft = side == LEFT
        self.radar_state.cutInRight = side == RIGHT
        self.radar_state.cutInLowSpeed = self.cut_in_monitor.low_speed
        self.radar_state.cutInSound = self.cut_in_monitor.sound

        # Optional, only below the set speed: treat the car that is cutting in as a lead before the model
        # is sure about it, so the normal following distance logic starts making room earlier.
        idx = self.cut_in_monitor.lead_idx
        substituted = False
        if self.cut_in_brake and idx is not None and self.cut_in_monitor.low_speed and not self.radar_state.leadTwo.status:
          self.radar_state.leadTwo = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[idx], model_v_ego,
                                              low_speed_override=False, prob_threshold=0.)
          substituted = bool(self.radar_state.leadTwo.status)

        self.cut_in_recorder.update(self.current_time, self.v_ego, preds, self.cut_in_monitor, self.radar_state.leadOne,
                                    substituted, self.cut_in_cfg, radar_info)

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None

    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)


# fuses camera and radar data for best lead detection
def main() -> None:
  config_realtime_process(5, Priority.CTRL_LOW)

  # wait for stats about the car to come in from controls
  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  # *** setup messaging
  sm = messaging.SubMaster(['modelV2', 'carState', 'liveTracks'], poll='modelV2')
  pm = messaging.PubMaster(['radarState'])

  RD = RadarD(CP.radarDelay)
  try:
    params = Params()

    def stats_cfg() -> dict:
      return {"NNFF": params.get_bool("NNFF"), "平滑煞停": params.get_bool("SmoothStops"), "塞車緩和": params.get_bool("JamSmooth"), "雷達先認前車": params.get_bool("RadarPathLead"), "急煞快反應": params.get_bool("QuickLeadBrake"),
              "實驗模式": params.get_bool("ExperimentalMode"), "ToyotaTune": params.get_bool("ToyotaTune"), "動態跟車": params.get_bool("Dynamic_Follow"),
              "加速模式": {0: "Sport", 1: "普通", 2: "Eco", 3: "預設"}.get(params.get("AccelPersonality"), "預設"),
              "跟車距離": {0: "1格", 1: "2格", 2: "3格"}.get(params.get("LongitudinalPersonality"), "?")}
    from opendbc.car.toyota.values import ToyotaFlags
    RD.drive_stats = DriveStats(steer_ratio=CP.steerRatio, wheelbase=CP.wheelbase, cfg=stats_cfg(), cfg_fn=stats_cfg,
                                brake_hold=CP.brand == "toyota" and bool(CP.flags & ToyotaFlags.AUTO_BRAKE_HOLD.value))
    RD.stats_sm = messaging.SubMaster(['carControl', 'controlsState', 'carOutput'])
    if RD.radar_health is not None:
      RD.drive_stats.d["radar"] = RD.radar_health.stats
    RD.drive_stats.d["path_lead"] = RD.path_lead.events
  except Exception:
    cloudlog.exception("T.O.P drive stats could not start")
    RD.drive_stats = None

  try:
    if RD.stats_sm is None:
      RD.stats_sm = messaging.SubMaster(['carControl', 'controlsState', 'carOutput'])
    RD.long_recorder = LongRecorder()
  except Exception:
    cloudlog.exception("T.O.P long recorder could not start")

  try:
    RD.light_monitor = TrafficLightMonitor()
  except Exception:
    cloudlog.exception("T.O.P traffic light record could not start")

  while 1:
    sm.update()

    RD.update(sm, sm['liveTracks'])
    RD.publish(pm)


if __name__ == "__main__":
  main()
