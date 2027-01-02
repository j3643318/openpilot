"""
行車平順度統計 (T.O.P)。

每一趟 (發動到熄火) 累計幾個簡單的數字，寫在 /data/media/0/top_drive_stats.json，原始數字附在 T.O.P 記錄頁
(使用者把整頁貼給 Claude，由 Claude 判讀)，用來回答「方向盤穩不穩、加減速順不順」，不必靠感覺：

方向盤 (只算系統在轉、駕駛沒有施力、沒有打方向燈的時候)
  - 直線時在車道內的位置: 平均偏哪一邊、左右晃多少 (用鏡頭看到的左右車道線)
  - 直線時方向盤來回修正的次數 (每分鐘)
  - 橫向頓挫 (橫向加速度變化的快慢)
  - 駕駛出手修正方向盤的次數
油門煞車 (只算系統在控制、駕駛沒有踩油門或煞車的時候)
  - 加減速的強度分佈、最大減速、急煞次數
  - 頓挫 (加速度變化的快慢)、加速減速來回切換的次數 (每分鐘)
  - 每次停車前最後 1 秒的減速 (停下來那一下會不會點頭)
  - 駕駛踩油門、踩煞車介入的次數
自動煞停維持: 每次撐了幾秒、其中腳踩著煞車幾秒、怎麼結束的、有沒有跳故障、坡度；停住了卻沒有啟動的，是哪個條件不符合

這裡只做加總，不影響任何控制。由 radard 每 0.05 秒呼叫一次，外面包了 try，出錯就停止統計。
"""
from __future__ import annotations

import json
import math
import os
import queue
import threading
from collections import deque
from datetime import datetime, timedelta

from openpilot.selfdrive.controls.lib.cut_in_recorder import LOCAL_TZ, log_path, now_str

BANDS_KPH = (40.0, 70.0)             # 車速分三段: 40 以下、40~70、70 以上
BAND_NAMES = ("40以下", "40到70", "70以上")
MAX_DRIVES = 12                      # 檔案裡保留最近這麼多趟
MIN_DRIVE_M = 300.0                  # 開不到這麼遠的不算一趟 (挪車)
FOLLOW_MIN_V = 5.0                   # [m/s] 跟車距離只在這個車速以上、和前車車速差不到 FOLLOW_DV 時才算 (穩定跟著)
FOLLOW_DV = 1.0
PERS_NAMES = ("1格", "2格", "3格")
MAX_PERS_LOG = 30
SAVE_EVERY = 30.0                    # [s] 每隔這麼久存一次 (熄火時程序直接被關掉，所以要定時存)

LAT_MIN_V = 20 / 3.6                 # [m/s] 低於這個車速不算方向盤的統計
LAT_SETTLE = 2.0                     # [s] 駕駛放手、方向燈熄掉、系統接手之後，等這麼久才開始算
STRAIGHT_LAT_ACCEL = 0.7             # [m/s2] 橫向加速度小於這個算直線
LANE_MIN_PROB = 0.5                  # 左右車道線都要有這個把握才算車道內位置
LANE_WIDTH = (2.6, 4.5)              # [m] 車道寬在這個範圍內才算 (不然多半是認錯線)
LANE_SLOW_TAU = 8.0                  # [s] 車道內位置的慢速平均；「晃動」是位置減掉這個平均
STEER_GAP_DEG = 0.5                  # [度] 方向盤反向轉超過這麼多才算一次來回
LAT_JERK_TAU = 0.3                   # [s]
LAT_JERK_HIGH = 1.0                  # [m/s3] 橫向頓挫超過這個的時間另外計

TRACK_MIN = 0.3                      # [m/s2] 系統要求的橫向加速度大於這個 (真的在轉彎) 才比較「要求」和「實際」
TRACK_DELAY = 6                      # 實際反應和這麼多筆以前 (0.3 秒) 的要求比，扣掉轉向延遲

LONG_SETTLE = 1.0                    # [s] 駕駛放開油門之後，等這麼久才開始算
ACCEL_EDGES = (-2.0, -1.5, -1.0, -0.5, 0.5, 1.0, 1.5)   # [m/s2] 加減速分佈的分界
JERK_TAU = 0.4                       # [s]
JERK_HIGH = 2.0                      # [m/s3] 頓挫超過這個的時間另外計
ACCEL_GAP = 0.4                      # [m/s2] 加速度反向變化超過這麼多才算一次來回
HARD_BRAKE = -2.0                    # [m/s2] 減速超過這個算一次急煞
HARD_BRAKE_END = -1.5
STOP_V = 0.3                         # [m/s] 低於這個算停住
STOP_FROM_V = 2.0                    # [m/s] 停住前 15 秒內要到過這個車速才算一次停車
STOP_LAST_T = 1.0                    # [s] 看停住前這麼久的平均減速
MAX_STOPS = 40
HOLD_MIN = 2.0                       # [s] 自動煞停維持: 撐不到這麼久的不記
HOLD_AFTER = 5.0                     # [s] 結束後再看這麼久有沒有跳故障
MAX_HOLDS = 60
NO_HOLD_MIN = 3.0                    # [s] 停這麼久 (不算系統自己停住的時間) 煞停維持都沒有啟動，就記下原因


def stats_path(base: str | None = None) -> str:
  return os.path.join(os.path.dirname(base or log_path()), "top_drive_stats.json")


def read_drives(path: str | None = None) -> list[dict]:
  try:
    with open(path or stats_path(), encoding="utf8") as f:
      d = json.load(f)
    drives = d.get("drives", []) if isinstance(d, dict) else []
    return [x for x in drives if isinstance(x, dict)]
  except Exception:
    return []


def band_of(v: float) -> int:
  kph = v * 3.6
  return 0 if kph < BANDS_KPH[0] else (1 if kph < BANDS_KPH[1] else 2)


class Reversals:
  """數一個訊號來回的次數: 從上一個極值往反方向走超過 gap 就算一次"""
  def __init__(self, gap: float):
    self.gap = gap
    self.reset()

  def reset(self) -> None:
    self.ext: float | None = None
    self.dir = 0

  def update(self, x: float) -> bool:
    if self.ext is None:
      self.ext = x
      return False
    if self.dir == 0:
      if abs(x - self.ext) >= self.gap:
        self.dir = 1 if x > self.ext else -1
        self.ext = x
      return False
    if (x - self.ext) * self.dir > 0:
      self.ext = x
      return False
    if (self.ext - x) * self.dir >= self.gap:
      self.dir = -self.dir
      self.ext = x
      return True
    return False


def _lat_band() -> dict:
  return {"t": 0.0, "m": 0.0, "st_t": 0.0, "rev": 0, "ln_n": 0, "ln_s": 0.0, "ln_ss": 0.0, "ln_dd": 0.0,
          "jk_n": 0, "jk_ss": 0.0, "jk_hi": 0.0,
          "tr_n": 0, "tr_dd": 0.0, "tr_da": 0.0, "tr_ee": 0.0, "tr_out": 0.0, "sat": 0.0}


def _long_band() -> dict:
  return {"t": 0.0, "m": 0.0, "hist": [0.0] * (len(ACCEL_EDGES) + 1), "jk_n": 0, "jk_ss": 0.0, "jk_hi": 0.0, "rev": 0}


class DriveStats:
  def __init__(self, path: str | None = None, threaded: bool = True, steer_ratio: float = 15.0, wheelbase: float = 2.7,
               cfg: dict | None = None, cfg_fn=None, brake_hold: bool = False):
    self.path = path or stats_path()
    self.sr_l = max(steer_ratio, 5.0) * max(wheelbase, 1.0)
    self.cfg = dict(cfg or {})
    self.cfg_fn = cfg_fn         # 每次存檔時重讀設定 (路上改的也記得到)
    self.des_hist: deque = deque(maxlen=TRACK_DELAY + 1)
    self.t_prev: float | None = None
    self.t_save = 0.0
    self.d: dict = {"id": os.urandom(4).hex(), "start": now_str(), "end": "", "t": 0.0, "m": 0.0, "vmax": 0.0, "lat_t": 0.0, "long_t": 0.0,
                    "steer_fix": 0, "gas_ovr": 0, "brake_ovr": 0, "gas_t": 0.0, "gas_max": 0.0, "hard_brake": 0, "a_min": 0.0, "stops": [], "hold": [], "no_hold": [],
                    "fol": [[0.0, 0.0, 0.0] for _ in BAND_NAMES], "fol_gas": [[0.0, 0.0, 0.0] for _ in BAND_NAMES],
                    "pers_t": [0.0, 0.0, 0.0], "pers_log": [],
                    "lat": [_lat_band() for _ in BAND_NAMES], "long": [_long_band() for _ in BAND_NAMES], "cfg": self.cfg}
    # 方向盤
    self.lat_block_t = -1e9      # 最後一次「不能算」的時間 (駕駛施力、方向燈、系統沒在轉)
    self.steer_rev = Reversals(STEER_GAP_DEG)
    self.a_lat_prev: float | None = None
    self.lat_jerk = 0.0
    self.lane_slow: float | None = None
    self.prev_pressed = False
    self.prev_lat_active = False
    self.blinker_t = -1e9
    # 油門煞車
    self.long_block_t = -1e9
    self.accel_rev = Reversals(ACCEL_GAP)
    self.a_prev: float | None = None
    self.jerk = 0.0
    self.in_hard_brake = False
    self.prev_gas = False
    self.prev_brake = False
    self.prev_cruise = False
    self.gas_run = 0.0                         # 定速中這一次油門已經踩了幾秒
    self.long_ok = False
    self.pers: int | None = None               # 目前的跟車距離設定 (0~2)
    self.v_hist: deque = deque(maxlen=400)   # (t, v, a, 系統控制中) 最近 20 秒
    self.stopped = True
    self.brake_hold = brake_hold               # 有沒有開自動煞停維持
    self.wait: dict | None = None              # 這一次停車: 沒有維持的時候各是什麼情況，各幾秒
    self.hold: list | None = None            # 這一次煞停維持 [開始時間, 腳踩煞車秒數, 有沒有故障, 坡度]
    self.hold_end: tuple[float, list] | None = None   # 剛結束的那一次，等著看有沒有跳故障
    self.q: queue.Queue | None = None
    if threaded:
      self.q = queue.Queue(maxsize=4)
      threading.Thread(target=self._worker, daemon=True).start()

  # ---- 存檔 ----
  def _worker(self) -> None:
    while True:
      snap = self.q.get()
      try:
        self._store(snap)
      except Exception:
        pass

  def _store(self, snap: dict) -> None:
    # 讀舊檔、換掉這一趟、寫回去。都在另一條執行緒做，不佔用雷達程序的時間
    drives = [x for x in read_drives(self.path) if x.get("id") != snap["id"]]
    drives.append(snap)
    text = json.dumps({"drives": drives[-MAX_DRIVES:]}, ensure_ascii=False, separators=(",", ":"))
    tmp = self.path + ".tmp"
    with open(tmp, "w", encoding="utf8") as f:
      f.write(text)
    os.replace(tmp, self.path)

  def snapshot(self) -> dict:
    def short(x):   # 小數留 3 位，記錄頁才不會太長
      if isinstance(x, float):
        return round(x, 3)
      if isinstance(x, list):
        return [short(v) for v in x]
      if isinstance(x, dict):
        return {k: short(v) for k, v in x.items()}
      return x
    if self.cfg_fn is not None:
      try:
        self.d["cfg"] = self.cfg_fn()
      except Exception:
        pass
    d = short(self.d)
    d["end"] = now_str()
    # 剛開機時系統時鐘還沒校正，所以開始時間用「現在減掉已經開的時間」回推
    d["start"] = (datetime.now(LOCAL_TZ) - timedelta(seconds=self.d["t"])).strftime("%Y-%m-%d %H:%M:%S")
    return d

  def save(self) -> None:
    if self.d["m"] < MIN_DRIVE_M:
      return
    snap = self.snapshot()
    if self.q is None:
      self._store(snap)
    else:
      try:
        self.q.put_nowait(snap)
      except queue.Full:
        pass

  # ---- 每一筆 ----
  def update(self, t: float, v: float, a: float, steer_deg: float, steer_pressed: bool, gas: bool, brake: bool,
             cruise_on: bool, blinker: bool, lat_active: bool, lane: tuple[float, float, float, float] | None,
             track: tuple[float, float, float, bool] | None = None, hold: bool = False, fault: bool = False, still: bool = False,
             main_on: bool = True, parked: bool = False, pitch: float | None = None,
             lead: tuple[float, float] | None = None, pers: int | None = None) -> None:
    """track: 轉向控制器的 (要求的橫向加速度, 實際的橫向加速度, 輸出扭力 -1~1, 是否已到上限)、hold: 自動煞停維持中、fault: 車子回報定速故障、still: 車子停著、
    main_on: ACC 主開關開著、parked: P 檔或 R 檔、pitch: 坡度 (度，正的是上坡)"""
    dt = 0.05 if self.t_prev is None else min(max(t - self.t_prev, 0.0), 0.2)
    self.t_prev = t
    d = self.d
    b = band_of(v)
    d["t"] += dt
    d["m"] += v * dt
    d["vmax"] = max(d["vmax"], v * 3.6)

    self._lateral(t, dt, b, v, steer_deg, steer_pressed, blinker, lat_active, lane)
    self._tracking(t, dt, b, track)
    self._longitudinal(t, dt, b, v, a, gas, brake, cruise_on)
    self._follow(dt, b, v, gas, cruise_on, lead)
    self._personality(dt, cruise_on, pers)
    self._brake_hold(t, dt, still, gas, brake, cruise_on, hold, fault, pitch)
    self._no_hold(t, dt, still, gas, cruise_on, hold, main_on, parked, pitch)

    if t - self.t_save >= SAVE_EVERY:
      self.t_save = t
      self.save()

  def _lateral(self, t, dt, b, v, steer_deg, steer_pressed, blinker, lat_active, lane) -> None:
    d = self.d
    if blinker:
      self.blinker_t = t
    # 駕駛出手修正: 系統在轉的時候駕駛施力 (打方向燈變換車道的不算)
    if steer_pressed and not self.prev_pressed and lat_active and self.prev_lat_active and t - self.blinker_t > 1.5 and v >= LAT_MIN_V:
      d["steer_fix"] += 1
    self.prev_pressed = steer_pressed
    self.prev_lat_active = lat_active
    if lat_active:
      d["lat_t"] += dt

    a_lat = v * v * math.radians(steer_deg) / self.sr_l
    if not lat_active or steer_pressed or blinker or v < LAT_MIN_V:
      self.lat_block_t = t
    if t - self.lat_block_t < LAT_SETTLE:
      self.steer_rev.reset()
      self.a_lat_prev = None
      self.lat_jerk = 0.0
      self.lane_slow = None
      return

    s = d["lat"][b]
    s["t"] += dt
    s["m"] += v * dt
    if self.a_lat_prev is not None and dt > 0:
      k = dt / (LAT_JERK_TAU + dt)
      self.lat_jerk += k * ((a_lat - self.a_lat_prev) / dt - self.lat_jerk)
      s["jk_n"] += 1
      s["jk_ss"] += self.lat_jerk ** 2
      if abs(self.lat_jerk) > LAT_JERK_HIGH:
        s["jk_hi"] += dt
    self.a_lat_prev = a_lat

    if abs(a_lat) >= STRAIGHT_LAT_ACCEL:
      self.steer_rev.reset()
      self.lane_slow = None
      return
    s["st_t"] += dt
    if self.steer_rev.update(steer_deg):
      s["rev"] += 1
    if lane is not None:
      yl, yr, pl, pr = lane
      if pl >= LANE_MIN_PROB and pr >= LANE_MIN_PROB and LANE_WIDTH[0] <= yr - yl <= LANE_WIDTH[1]:
        pos = -(yl + yr) / 2.0          # 車子在車道裡的位置，正的是偏右
        if self.lane_slow is None:
          self.lane_slow = pos
        self.lane_slow += dt / (LANE_SLOW_TAU + dt) * (pos - self.lane_slow)
        s["ln_n"] += 1
        s["ln_s"] += pos
        s["ln_ss"] += pos * pos
        s["ln_dd"] += (pos - self.lane_slow) ** 2
      else:
        self.lane_slow = None

  def _tracking(self, t, dt, b, track) -> None:
    # 轉彎時車子有沒有轉到系統要求的程度: tr_da / tr_dd 是「實際 / 要求」的比例 (1 = 剛好，小於 1 = 轉不夠)
    if track is None or t - self.lat_block_t < LAT_SETTLE or not all(math.isfinite(x) for x in track[:3]):
      self.des_hist.clear()
      return
    desired, actual, out, sat = track
    self.des_hist.append(desired)
    s = self.d["lat"][b]
    if sat:
      s["sat"] += dt
    if len(self.des_hist) <= TRACK_DELAY or abs(self.des_hist[0]) < TRACK_MIN:
      return
    want = self.des_hist[0]
    s["tr_n"] += 1
    s["tr_dd"] += want * want
    s["tr_da"] += want * actual
    s["tr_ee"] += (want - actual) ** 2
    s["tr_out"] += abs(out)

  def _no_hold(self, t, dt, still, gas, cruise_on, hold, main_on, parked, pitch) -> None:
    """停住了，煞停維持卻一直沒有啟動: 記下是哪個條件不符合"""
    if not self.brake_hold:
      return
    if still:
      if self.wait is None:
        self.wait = {"t0": t, "hold": False, "main": 0.0, "gear": 0.0, "gas": 0.0, "slope": 0.0, "pitch": None}
      w = self.wait
      w["hold"] = w["hold"] or hold
      w["pitch"] = pitch if pitch is not None else w["pitch"]
      if not hold and not cruise_on:
        # 條件都符合卻沒有啟動，剩下的只有坡度 (下坡太陡時程式不啟動)
        w["main" if not main_on else "gear" if parked else "gas" if gas else "slope"] += dt
    elif self.wait is not None:
      w, self.wait = self.wait, None
      why = max(("main", "gear", "gas", "slope"), key=lambda k: w[k])
      if not w["hold"] and sum(w[k] for k in ("main", "gear", "gas", "slope")) >= NO_HOLD_MIN and len(self.d["no_hold"]) < MAX_HOLDS:
        ts = (datetime.now(LOCAL_TZ) - timedelta(seconds=t - w["t0"])).strftime("%H:%M:%S")
        self.d["no_hold"].append([ts, round(t - w["t0"], 1), why, None if w["pitch"] is None else round(w["pitch"], 1)])

  def _brake_hold(self, t, dt, still, gas, brake, cruise_on, hold, fault, pitch) -> None:
    if self.hold_end is not None:
      t_end, rec = self.hold_end
      if fault:
        rec[4] = 1
      if fault or t - t_end > HOLD_AFTER:
        self.hold_end = None
    if hold:
      if self.hold is None:
        self.hold = [t, 0.0, fault, None]
      self.hold[1] += dt if brake else 0.0
      self.hold[2] = self.hold[2] or fault
      self.hold[3] = pitch if pitch is not None else self.hold[3]
    elif self.hold is not None:
      (t0, foot, bad, slope), self.hold = self.hold, None
      if t - t0 >= HOLD_MIN and len(self.d["hold"]) < MAX_HOLDS:
        # 怎麼結束的: gas 踩油門起步 (正常)、cc 開定速、roll 沒踩油門車子卻動了 (鬆掉)、off 其他 (打 P 檔、關掉巡航)
        why = "gas" if gas else ("cc" if cruise_on else ("off" if still else "roll"))
        ts = (datetime.now(LOCAL_TZ) - timedelta(seconds=t - t0)).strftime("%H:%M:%S")
        rec = [ts, round(t - t0, 1), round(foot, 1), why, int(bad), None if slope is None else round(slope, 1)]
        self.d["hold"].append(rec)
        self.hold_end = (t, rec)

  def _personality(self, dt, cruise_on, pers) -> None:
    """跟車距離設定: 定速中各用了幾秒，以及每一次改變的時間 (按方向盤上的車距鍵會改；改了畫面只有右下角的格子會變)"""
    if pers is None or not 0 <= pers <= 2:
      return
    if pers != self.pers:
      if len(self.d["pers_log"]) < MAX_PERS_LOG:
        self.d["pers_log"].append([datetime.now(LOCAL_TZ).strftime("%H:%M:%S"), PERS_NAMES[pers]])
      self.pers = pers
    if cruise_on:
      self.d["pers_t"][pers] += dt

  def _follow(self, dt, b, v, gas, cruise_on, lead) -> None:
    """lead: (離前車幾公尺, 前車車速)。穩定跟車時的距離: 系統自己控制的 (fol) 和定速中踩著油門的 (fol_gas) 分開記"""
    if lead is None or v < FOLLOW_MIN_V or abs(lead[1] - v) > FOLLOW_DV or not (0.0 < lead[0] < 150.0):
      return
    s = self.d["fol"][b] if self.long_ok else (self.d["fol_gas"][b] if gas and cruise_on else None)
    if s is not None:
      s[0] += dt
      s[1] += lead[0] * dt
      s[2] += v * dt

  def _longitudinal(self, t, dt, b, v, a, gas, brake, cruise_on) -> None:
    d = self.d
    # 定速中油門踩著的總秒數和最長的一次 (踩著的時候系統不會煞車)
    if gas and cruise_on:
      self.gas_run += dt
      d["gas_t"] += dt
      d["gas_max"] = max(d["gas_max"], self.gas_run)
    else:
      self.gas_run = 0.0
    # 駕駛介入: 系統控制中踩油門；系統控制中踩煞車 (踩下去系統就退出，所以看前一筆)
    if gas and not self.prev_gas and cruise_on:
      d["gas_ovr"] += 1
    if brake and not self.prev_brake and (cruise_on or self.prev_cruise) and v > 1.5:
      d["brake_ovr"] += 1
    self.prev_gas, self.prev_brake, self.prev_cruise = gas, brake, cruise_on

    ctrl = cruise_on and not gas and not brake
    if not ctrl:
      self.long_block_t = t
    ok = t - self.long_block_t >= LONG_SETTLE
    self.long_ok = ok
    self.v_hist.append((t, v, a, ok))

    # 停車: 系統控制下從行進到停住，記停住前最後 1 秒的平均減速
    if v > STOP_FROM_V:
      self.stopped = False
    elif v < STOP_V and not self.stopped:
      self.stopped = True
      h = [x for x in self.v_hist if x[0] >= t - 15.0]
      last = [x for x in h if x[0] >= t - STOP_LAST_T - 0.03]
      if last and all(x[3] for x in last) and any(x[1] > STOP_FROM_V for x in h) and len(d["stops"]) < MAX_STOPS:
        span = max(t - last[0][0], 0.2)
        d["stops"].append([round((last[0][1] - v) / span, 2), round(-min(x[2] for x in h if x[0] >= t - 2.0), 2)])

    if not ok:
      self.accel_rev.reset()
      self.a_prev = None
      self.jerk = 0.0
      self.in_hard_brake = False
      return
    d["long_t"] += dt
    s = d["long"][b]
    s["t"] += dt
    s["m"] += v * dt
    i = 0
    while i < len(ACCEL_EDGES) and a >= ACCEL_EDGES[i]:
      i += 1
    s["hist"][i] += dt
    d["a_min"] = min(d["a_min"], a)
    if self.a_prev is not None and dt > 0:
      k = dt / (JERK_TAU + dt)
      self.jerk += k * ((a - self.a_prev) / dt - self.jerk)
      s["jk_n"] += 1
      s["jk_ss"] += self.jerk ** 2
      if abs(self.jerk) > JERK_HIGH:
        s["jk_hi"] += dt
    self.a_prev = a
    if v > 1.0 and self.accel_rev.update(a):
      s["rev"] += 1
    if a < HARD_BRAKE and not self.in_hard_brake:
      self.in_hard_brake = True
      d["hard_brake"] += 1
    elif a > HARD_BRAKE_END:
      self.in_hard_brake = False


# ---- 記錄頁 ----
# 使用者不看這一段，數字由 Claude 判讀，所以頁面上只放原始數字 (一趟一行) 和欄位說明
LEGEND = ("欄位: t 秒、m 公尺、vmax km/h、lat_t 系統轉方向盤秒數、long_t 系統控制油門煞車秒數、steer_fix 駕駛出手修正方向盤次數、"
          "gas_ovr/brake_ovr 駕駛踩油門/煞車介入次數、gas_t/gas_max 定速中油門踩著的總秒數/最長一次的秒數 (踩著時系統不會煞車)、"
          "pers_t 定速中跟車距離設定在 1格/2格/3格 各幾秒、pers_log 設定每次改變 [時間, 改成幾格] (第一筆是出發時的設定)、"
          "fol/fol_gas 穩定跟車 (和前車車速差不到 3.6 km/h) 各三段車速的 [秒數, 距離x秒, 車速(m/s)x秒]，fol 是系統自己控制、fol_gas 是定速中踩著油門 (平均距離 = 第2個/第1個，3 格應該是 1.8x車速+5.5)、"
          "hard_brake 減速超過 2.0 次數、a_min 最大減速、stops 每次停車 [停住前1秒平均減速, 前2秒最大減速]；"
          "hold 每次自動煞停維持 [開始時間, 撐了幾秒, 其中腳踩煞車幾秒, 怎麼結束 (gas 踩油門、cc 開定速、roll 沒踩油門車子卻動了、off 其他), 有沒有跳故障, 坡度 (度，正的是上坡)]；"
          "no_hold 停住 3 秒以上煞停維持卻沒有啟動 [開始時間, 停了幾秒, 原因 (main ACC 主開關關著、gear 在 P 或 R 檔、gas 踩著油門、slope 其他條件都符合，應該是下坡太陡), 坡度]；"
          "lat/long 各三段車速 (40以下、40到70、70以上)。lat: t/m 有效秒數/公尺、st_t 直線秒數、rev 直線時方向盤來回次數 (0.5 度)、"
          "ln_n/ln_s/ln_ss/ln_dd 車道內位置 (正=偏右) 的筆數/總和/平方和/減掉 8 秒平均後的平方和、jk_n/jk_ss/jk_hi 橫向頓挫筆數/平方和/超過 1.0 的秒數、"
          "tr_* 轉彎時 (要求 >0.3) 筆數/要求平方和/要求x實際和/誤差平方和/輸出扭力絕對值和 (tr_da/tr_dd = 實際轉到要求的幾成)、sat 扭力到上限的秒數。"
          "long: hist 加速度落在各區間的秒數 (分界 " + ",".join(f"{e:g}" for e in ACCEL_EDGES) + ")、jk_* 頓挫 (jk_hi 超過 2.0 的秒數)、rev 加減速來回次數 (0.4)。"
          "radar 雷達自己回報的狀態: seen 有沒有這個訊息、mv 行駛中 (20 以上) 狀態 0/1/2/3 各幾秒、st 停住時各幾秒 (1 正常、3 故障)、"
          "pre 視線開始受阻的秒數、cnt_n/cnt_s/cnt_max 受阻計數的筆數/總和/最大 (1358 開始受阻、2659 故障)、warn 提示次數；"
          "path_lead 雷達先認前車 (設定裡這一項關著時只是記錄「如果開著會認哪一台」，沒有控制車子) [時間, 幾秒, 離它幾公尺, 它的時速, 自己的時速, 原本認定的前車幾公尺 (null 沒有), 之後原本的做法有沒有認到它]")


def report_lines(path: str | None = None, limit: int = 6) -> list[str]:
  drives = read_drives(path)
  if not drives:
    return ["還沒有資料 (開超過 300 公尺之後才會開始記)"]
  out = ["(這一段是給 Claude 分析用的數字，不用看，整頁貼給他就可以)", LEGEND]
  out += [json.dumps(d, ensure_ascii=False, separators=(",", ":")) for d in reversed(drives[-limit:])]
  return out
