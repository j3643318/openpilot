"""
油門煞車介入記錄 (T.O.P)

系統在控制油門煞車的時候，遇到下面的情況，就把前 10 秒和後幾秒的數據記下來，附在 T.O.P 記錄頁給 Claude 判讀：
- brake 駕駛踩煞車、gas 駕駛踩油門
- hard 系統自己重煞 (減速超過 2.5)
- stop 系統自己把車停住 (記停住時離前車多遠、停住之後有沒有又往前溜)

2027-01-01 的紀錄只知道「這一趟踩了一次煞車」，原因要用影像一格一格量，也看不出當時系統下了什麼命令。有了這份記錄就直接看得到。

這裡只記錄，不影響任何控制。由 radard 每 0.05 秒呼叫一次，外面包了 try，出錯就停止記錄。
"""
from __future__ import annotations

import json
import os
import queue
import threading
from collections import deque
from datetime import datetime

from openpilot.selfdrive.controls.lib.cut_in_recorder import LOCAL_TZ, append_line, log_path, read_events

ROW_DT = 0.25              # [s] 每隔這麼久留一筆
PRE = 10.0                 # [s] 事件前留這麼久
POST = {"brake": 5.0, "gas": 5.0, "hard": 5.0, "stop": 7.0}   # [s] 事件後再記這麼久
MAX_LEN = 25.0             # [s] 一筆記錄最長
MAX_PER_DRIVE = {"brake": 25, "gas": 15, "hard": 15, "stop": 25}   # 每一趟每一種最多記幾次
DRIVING_HOLD = 0.5         # [s] 踩煞車時系統會先退出，所以看這麼久以內系統有沒有在控制
STILL_V = 0.05             # [m/s] 低於這個算停住
STOP_FROM_V = 2.0          # [m/s] 停住前 15 秒內要到過這個車速，才算一次停車
STOP_LOOK = 15.0           # [s]
PARKED_T = 8.0             # [s] 停住超過這麼久才踩煞車，不算介入 (等紅燈時踩著而已)
HARD = -2.5                # [m/s2]
HARD_END = -1.5

# 每一筆最後一欄: 下面各項相加
DRIVING, GAS, BRAKE, RADAR, STOPPING = 1, 2, 4, 8, 16


def long_log_path(base: str | None = None) -> str:
  return os.path.join(os.path.dirname(base or log_path()), "top_long_events.jsonl")


class LongRecorder:
  def __init__(self, path: str | None = None, threaded: bool = True):
    self.path = path or long_log_path()
    self.rows: deque = deque(maxlen=int(PRE / ROW_DT) + 1)    # [(t, 一筆)]
    self.row_t = -1e9
    self.ev: dict | None = None
    self.end_t = 0.0
    self.count = dict.fromkeys(MAX_PER_DRIVE, 0)
    self.driving_t = -1e9
    self.prev_gas = self.prev_brake = self.in_hard = False
    self.fast_t = -1e9                 # 最後一次車速超過 STOP_FROM_V 的時間
    self.still_t: float | None = None  # 從什麼時候開始停住
    self.was_still = True
    self.t_prev: float | None = None
    self.q: queue.Queue | None = None
    if threaded:
      self.q = queue.Queue(maxsize=8)
      threading.Thread(target=self._worker, daemon=True).start()

  def _worker(self) -> None:
    while True:
      e = self.q.get()
      try:
        append_line(self.path, json.dumps(e, ensure_ascii=False, separators=(",", ":")))
      except Exception:
        pass

  def _emit(self, e: dict) -> None:
    if self.q is None:
      append_line(self.path, json.dumps(e, ensure_ascii=False, separators=(",", ":")))
      return
    try:
      self.q.put_nowait(e)
    except queue.Full:
      pass

  def _start(self, t: float, why: str, v_set: float) -> None:
    if self.count[why] >= MAX_PER_DRIVE[why]:
      return
    if self.ev is not None:            # 前一筆還沒記完: 併在一起
      if t - self.ev["t"] <= MAX_LEN - PRE:
        self.count[why] += 1
        self.ev["why"].append([why, round(t - self.ev["t"], 1)])
        self.end_t = min(max(self.end_t, t + POST[why]), self.ev["t"] + MAX_LEN - PRE)
      return
    self.count[why] += 1
    self.ev = {"t": t, "ts": datetime.now(LOCAL_TZ).strftime("%Y-%m-%d %H:%M:%S"), "why": [[why, 0.0]], "set": round(v_set), "s": list(self.rows)}
    self.end_t = t + POST[why]

  def _finish(self) -> None:
    e, self.ev = self.ev, None
    t = e.pop("t")
    rows = e.pop("s")
    e["t0"] = round(rows[0][0] - t, 2) if rows else 0.0
    e["s"] = [r[1] for r in rows]
    self._emit(e)

  def update(self, t: float, v: float, a: float, cmd: float, out: float, driving: bool, stopping: bool, gas: bool, brake: bool,
             v_set: float, lead: tuple[float, float, bool] | None) -> None:
    """cmd: 系統要的加速度、out: 修正之後實際送給車子的、driving: 系統正在控制油門煞車、stopping: 停住後煞著的狀態、
    v_set: 定速設定 (km/h)、lead: 前車 (距離, 車速 m/s, 是不是雷達量的)，沒有就 None"""
    dt = 0.05 if self.t_prev is None else min(max(t - self.t_prev, 0.0), 0.2)
    self.t_prev = t
    if driving and not brake:
      self.driving_t = t
    recent = t - self.driving_t <= DRIVING_HOLD
    still = v < STILL_V
    if v > STOP_FROM_V:
      self.fast_t = t
    parked = self.still_t is not None and t - self.still_t > PARKED_T
    self.still_t = (self.still_t if self.still_t is not None else t) if still else None

    row = (t, [round(v * 3.6, 1), round(a, 2), round(cmd, 2), round(out, 2), round(lead[0], 1) if lead else None, round(lead[1] * 3.6, 1) if lead else None,
               DRIVING * driving + GAS * gas + BRAKE * brake + RADAR * bool(lead and lead[2]) + STOPPING * stopping])
    if t - self.row_t >= ROW_DT - 0.01:
      self.row_t = t
      self.rows.append(row)
      if self.ev is not None:
        self.ev["s"].append(row)

    if brake and not self.prev_brake and recent and not parked:
      self._start(t, "brake", v_set)
    if gas and not self.prev_gas and recent:
      self._start(t, "gas", v_set)
    if a < HARD and not self.in_hard:
      self.in_hard = True
      if driving and not brake:
        self._start(t, "hard", v_set)
    elif a > HARD_END:
      self.in_hard = False
    if still and not self.was_still and driving and not brake and t - self.fast_t <= STOP_LOOK:
      self._start(t, "stop", v_set)
      if self.ev is not None:
        self.ev["gap"] = round(lead[0], 2) if lead else None
        self.ev["roll"] = 0.0
    self.was_still = still
    self.prev_gas, self.prev_brake = gas, brake

    if self.ev is not None:
      if "roll" in self.ev and driving and stopping and not gas and not brake:
        self.ev["roll"] = round(self.ev["roll"] + v * dt, 3)
      if t >= self.end_t:
        self._finish()


# ---- 記錄頁 ----
LEGEND = ("每一行是一次: why [情況, 第幾秒] (brake 駕駛踩煞車、gas 駕駛踩油門、hard 系統自己重煞、stop 系統把車停住)、set 定速設定、"
          "gap 停住時離前車幾公尺、roll 停住後系統煞著的時候又往前幾公尺。s 從 t0 秒開始每 0.25 秒一筆: "
          "[車速 km/h, 加速度, 系統要的加速度, 實際送給車子的, 離前車公尺, 前車車速 km/h, 狀態 (1 系統控制中 + 2 踩油門 + 4 踩煞車 + 8 前車是雷達量的 + 16 停住煞著)]")


def report_lines(path: str | None = None, limit: int = 12) -> list[str]:
  """limit: 駕駛介入和重煞列最近幾次、單純停車列最近幾次"""
  events = [e for e in read_events(path or long_log_path(), 300) if isinstance(e, dict) and isinstance(e.get("why"), list) and e["why"]]
  if not events:
    return ["還沒有資料 (系統控制油門煞車時，踩油門、踩煞車、重煞或系統停車才會記)"]
  plain = [all(w[0] == "stop" for w in e["why"]) and not e.get("roll", 0) > 0.1 for e in events]
  show = sorted([i for i, p in enumerate(plain) if not p][-limit:] + [i for i, p in enumerate(plain) if p][-limit:], reverse=True)
  return [LEGEND] + [json.dumps(events[i], ensure_ascii=False, separators=(",", ":")) for i in show]
