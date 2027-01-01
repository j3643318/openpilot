#!/usr/bin/env python3
"""
隔壁車方向燈背景試判斷的執行程式 (T.O.P)，判斷方法在 lib/side_lamp_monitor.py。
窄角和廣角鏡頭輪流看，各 10 張/秒。廣角連不上就只看窄角。

獨立執行，低優先權，只用小核心。只讀資料、只寫自己的記錄檔，不發出任何訊息給其他程式。
出錯或太慢時自己停下來 (待命，不結束)，不影響駕駛；selfdrived 也把它列在「停掉沒關係」的名單。

只接 liveTracks、modelV2、radarState 三種訊息。carState 和 liveCalibration 已經有很多程式在讀 (上限 15 個，超過會把大家都踢掉)，
所以車速用模型的，鏡頭角度從 CalibrationParams 讀。
"""
import json
import os
import time

import cereal.messaging as messaging
from cereal import log
from msgq.visionipc import VisionIpcClient, VisionStreamType

from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.cut_in_monitor import path_lateral
from openpilot.selfdrive.controls.lib.side_lamp_monitor import RADAR_TO_CAMERA, LampView, SideLampMonitor, clock, lamp_log_path, lamp_status, own_move, \
                                                                  status_file, store

CALIB_DT = 30.0            # [s] 每隔多久重讀鏡頭角度
STATUS_DT = 60.0           # [s] 每隔多久存一次執行狀況
SLOW_MS, SLOW_N = 45.0, 100  # 連續這麼多次的平均運算時間超過這個值 [毫秒]，這趟就不再判斷
STANDING_V = 0.5           # [m/s] 我的車速低於這個就是停著
RECONNECT_T = 10.0         # [s] 鏡頭中斷後，隔多久才再連一次
KEEP_DRIVES = 6


class Status:
  """每趟一筆的執行狀況: 看了幾張、花多少時間、統計"""
  def __init__(self, path: str | None = None):
    self.path = status_file(path)
    self.old = lamp_status(path)[-(KEEP_DRIVES - 1):]
    self.d = {"start": clock(), "end": "", "min": 0.0, "frames": 0, "wide": 0, "lost": 0, "ms": 0.0, "ms_max": 0.0, "off": "", "stat": {}}
    self.t0 = time.monotonic()
    self.total = 0.0
    self.recent = 0.0
    self.recent_n = 0
    self.saved_t = self.t0

  def add(self, ms: float) -> bool:
    """回傳 False = 太慢，該停了"""
    self.d["frames"] += 1
    self.total += ms
    self.d["ms_max"] = round(max(self.d["ms_max"], ms), 1)
    self.recent += ms
    self.recent_n += 1
    if self.recent_n >= SLOW_N:
      slow = self.recent / self.recent_n > SLOW_MS
      self.recent, self.recent_n = 0.0, 0
      return not slow
    return True

  def save(self, stat: dict) -> None:
    self.saved_t = time.monotonic()
    # 剛開機時系統時鐘還沒校正，所以開始時間用「現在減掉已經過的時間」回推
    self.d.update(start=clock(self.saved_t - self.t0), end=clock(), min=round((self.saved_t - self.t0) / 60, 1), ms=round(self.total / max(1, self.d["frames"]), 1),
                  stat={k: round(v) for k, v in stat.items()})
    tmp = self.path + ".tmp"
    try:
      with open(tmp, "w", encoding="utf8") as f:
        json.dump(self.old + [self.d], f, ensure_ascii=False)
      os.replace(tmp, self.path)
    except OSError:
      pass


def set_calib(view: LampView, params: Params) -> None:
  try:
    raw = params.get("CalibrationParams")
    if not raw:
      return
    with log.Event.from_bytes(raw) as m:
      c = m.liveCalibration
      rpy = list(c.rpyCalib)
      h = float(c.height[0]) if len(c.height) else 1.22
  except Exception:        # 檔案壞掉: 用原本的角度繼續
    cloudlog.exception("side_lampd: could not read the camera angle")
    return
  if len(rpy) == 3 and abs(rpy[1]) < 0.2 and abs(rpy[2]) < 0.2:
    view.set_calib(float(rpy[1]), float(rpy[2]), h if 0.8 < h < 2.0 else 1.22)


def radar_points(sm) -> tuple[list, int] | None:
  """(編號, 前方距離, 左右位置, 離行進路線中心, 對方車速) 和目前前車的編號。模型的路線不能用就回傳 None"""
  md = sm['modelV2']
  if not len(md.velocity.x) or len(md.position.x) < 2 or len(md.position.x) != len(md.position.y):
    return None
  v_ego = float(md.velocity.x[0])
  xs, ys = list(md.position.x), list(md.position.y)
  pts = []
  for p in sm['liveTracks'].points:
    d = float(p.dRel)
    if 0.0 < d < 60.0:
      y = float(p.yRel)
      path_y = path_lateral(d + RADAR_TO_CAMERA, xs, ys)
      if path_y is not None:
        pts.append((int(p.trackId), d, y, y + path_y, float(p.vRel) + v_ego))
  lead = sm['radarState'].leadOne
  return pts, int(lead.radarTrackId) if lead.status and lead.radar else -1


def moving_myself(md) -> bool:
  """我自己正在變換車道或轉彎"""
  lane = None
  if len(md.laneLines) >= 3 and len(md.laneLineProbs) >= 3 and len(md.laneLines[1].y) and len(md.laneLines[2].y):
    lane = (float(md.laneLines[1].y[0]), float(md.laneLines[2].y[0]), float(md.laneLineProbs[1]), float(md.laneLineProbs[2]))
  yaw_rate = float(md.orientationRate.z[0]) if len(md.orientationRate.z) else 0.0
  return own_move(md.meta.laneChangeState != log.LaneChangeState.off, lane, yaw_rate)


def standing(md) -> bool:
  """我停著"""
  return len(md.velocity.x) > 0 and float(md.velocity.x[0]) < STANDING_V


def connect(sm) -> tuple[VisionIpcClient, VisionIpcClient | None]:
  """等駕駛模型正常出結果 (表示鏡頭已經穩定) 才連。回傳 (窄角, 廣角)，窄角連上為止，廣角連不上就是 None"""
  while True:
    sm.update(200)
    if sm.updated['modelV2'] and sm['modelV2'].frameId > 40:
      client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_ROAD, True)
      if client.connect(False):
        wide = None
        if VisionStreamType.VISION_STREAM_WIDE_ROAD in VisionIpcClient.available_streams("camerad", False):
          wide = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, True)
          if not wide.connect(False):
            wide = None
        return client, wide
      time.sleep(RECONNECT_T)


def make_view(client: VisionIpcClient, wide: bool, params: Params) -> LampView:
  view = LampView(client.width, client.height, client.stride, client.uv_offset, wide=wide)
  set_calib(view, params)
  return view


def save_event(path: str, e: dict) -> None:
  try:
    store(path, e)
  except OSError:          # 暫時不能寫 (空間滿了等等): 少記一筆，繼續看
    pass


def run(path: str | None = None) -> None:
  params = Params()
  path = path or lamp_log_path()
  sm = messaging.SubMaster(['modelV2', 'radarState', 'liveTracks'])
  status = Status(path)
  client, wide = connect(sm)
  views = [make_view(client, False, params)] + ([make_view(wide, True, params)] if wide is not None else [])
  calib_t = time.monotonic()
  mon = SideLampMonitor(views[0], lambda e: save_event(path, e), views[1] if wide is not None else None)
  cloudlog.warning(f"side_lampd: watching {client.width}x{client.height}, wide camera: {wide is not None}")
  n = 0
  try:
    while True:
      buf = client.recv(200)
      if buf is None:
        if not client.is_connected():
          status.d["lost"] += 1
          mon.finish_all()
          time.sleep(RECONNECT_T)
          client, wide = connect(sm)
          if len(views) == 1:
            wide = None                                       # 一開始沒有廣角的這趟就不用
        continue
      sm.update(0)
      t0 = time.thread_time()
      if sm.updated['liveTracks'] and sm.seen['modelV2'] and sm.seen['radarState']:
        rs = sm['radarState']
        r = radar_points(sm)
        if r is not None:
          mon.update_radar(sm.logMonoTime['liveTracks'] * 1e-9, r[0], r[1], (bool(rs.cutInLeft), bool(rs.cutInRight)),
                           moving_myself(sm['modelV2']), standing(sm['modelV2']))
      n += 1
      seen = False
      if n % 2 == 0:
        if mon.cars:
          mon.update_frame(client.timestamp_eof * 1e-9, buf.data)
          seen = True
      elif wide is not None:                                  # 旁邊的車可能還沒被雷達抓到，所以一直看
        w = wide.recv(20)
        if w is not None:
          mon.update_frame(wide.timestamp_eof * 1e-9, w.data, True)
          status.d["wide"] += 1
          seen = True
      if seen:
        if not status.add((time.thread_time() - t0) * 1e3):
          status.d["off"] = "太慢"
          cloudlog.error("side_lampd: too slow, stopped for this drive")
          return
      now = time.monotonic()
      if now - calib_t > CALIB_DT:
        calib_t = now
        for v in views:
          set_calib(v, params)
      if now - status.saved_t > STATUS_DT:
        status.save(mon.stat)
  except KeyboardInterrupt:
    raise
  except Exception as e:
    status.d["off"] = type(e).__name__
    raise
  finally:
    try:
      mon.finish_all()
      status.save(mon.stat)
    except Exception:
      cloudlog.exception("side_lampd: could not save")


def main() -> None:
  try:
    os.nice(10)
    set_core_affinity([0, 1, 2, 3])
    run()
  except Exception:
    cloudlog.exception("side_lampd failed, idle for this drive")
  while True:              # 停下來以後待命，不要結束
    time.sleep(10)


if __name__ == "__main__":
  main()
