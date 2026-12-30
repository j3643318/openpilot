"""
紅綠燈背景試判斷 (T.O.P)

駕駛模型沒有「燈號顏色」這種輸出，這裡看的是它規劃的路線: 前面沒車卻打算停下來，多半是紅燈；停著的時候路線突然變長，多半是綠燈。
每一次「模型想停」和「實際停車」記一行，寫在 top_light_log.jsonl，附在 T.O.P 記錄頁，之後和行車影像裡真正的燈號對照，看判斷準不準。

另外把目前的推測 (light: 無、紅、綠) 給行車畫面右側的紅綠燈圖示用。

只記錄和顯示: 沒有聲音，不切換實驗模式，也不參與任何油門、煞車、轉向控制。
"""
from __future__ import annotations

import json
import math
import os
import queue
import threading
from collections import deque
from datetime import datetime, timedelta

from openpilot.selfdrive.controls.lib.cut_in_recorder import LOCAL_TZ, log_path

# ***** 停著的時候: 判斷可以走了 *****
MIN_STOP_TIME = 2.0        # [s] 停多久才開始看
STAY_LEN = 15.0            # [m] 模型規劃的路線 (10 秒) 短於這個 = 不走
STAY_TIME = 1.0            # [s] 先連續這麼久「不走」，之後變成可以走才算綠燈 (一停下來就說可以走的不算)
GO_LEN = 30.0              # [m] 路線長過這個 = 可以走
GO_TIME = 0.5              # [s] 連續這麼久才算

# ***** 開著的時候: 判斷要停 *****
AI_MIN_V = 4.0             # [m/s] 自己快於這個車速才看模型想不想停
AI_END_V = 1.0             # [m/s] 模型規劃 10 秒後的速度低於這個 = 想停
AI_ON_TIME = 0.3           # [s] 連續這麼久才算
AI_OFF_TIME = 5.0          # [s] 不想停了這麼久，而且車子也沒停下來，就結案 (可能是誤判)
LEAD_MARGIN = 10.0         # [m] 前車在模型想停的位置之前、或只超過這麼多: 是因為前車才停，不算紅燈
STOP_FROM_V = 6.0          # [m/s] 停下來之前 15 秒內要到過這個車速，才算一次停車 (塞車蠕動不算)
STOP_LEAD_D = 20.0         # [m] 停住時前車在這個距離內: 是跟著前車停的，不看燈號
STOP_LEAD_PART = 0.5       # 停著的時間有這麼多比例前面都有車，才算跟著前車停 (等紅燈時橫向經過的車、機車會短暫被當成前車)
MOVE_V = 0.5               # [m/s]
DATA_GAP = 1.0             # [s] 資料中斷超過這麼久就全部重來
# ***** 畫面上的紅綠燈圖示 *****
NONE, RED, GREEN = 0, 1, 2
SHOW_OFF_TIME = 1.0        # [s] 模型不想停了，紅燈再留這麼久才熄，避免閃爍
SHOW_GO_TIME = 3.0         # [s] 綠燈起步以後，再亮這麼久
SHOW_LEAD_TIME = 2.0       # [s] 停著時前面一直有車超過這麼久才熄 (等紅燈時橫向經過的車不算)

PROF_DT = 1.0              # [s] 事件前後每隔多久留一筆 [相對秒數, 時速, 路線長度, 路線最後的時速]
PROF_LEN = 12              # 留幾筆
MAX_LINES = 300            # 檔案保留最近這麼多行


def clock(ago: float = 0.0) -> str:
  """台灣時間，ago 秒以前"""
  return (datetime.now(LOCAL_TZ) - timedelta(seconds=ago)).strftime("%Y-%m-%d %H:%M:%S")


def light_log_path(base: str | None = None) -> str:
  return os.path.join(os.path.dirname(base or log_path()), "top_light_log.jsonl")


def read_lights(path: str | None = None, limit: int = MAX_LINES) -> list[dict]:
  out = []
  try:
    with open(path or light_log_path(), encoding="utf8") as f:
      for line in f:
        try:
          d = json.loads(line)
        except ValueError:
          continue
        if isinstance(d, dict):
          out.append(d)
  except OSError:
    return []
  return out[-limit:]


class TrafficLightMonitor:
  def __init__(self, path: str | None = None, threaded: bool = True):
    self.path = path or light_log_path()
    self.last_t: float | None = None
    self._reset()
    self.q: queue.Queue | None = None
    if threaded:
      self.q = queue.Queue(maxsize=20)
      threading.Thread(target=self._worker, daemon=True).start()

  def _reset(self) -> None:
    self.v_hist: deque = deque()          # (t, v) 最近 15 秒
    self.on_t: float | None = None        # 模型開始想停的時間
    self.ep: dict | None = None           # 進行中的「模型想停」
    self.stop: dict | None = None         # 進行中的停車
    self.prof: deque = deque(maxlen=PROF_LEN)   # 最近 12 秒的 (t, 時速, 路線長度, 路線最後的時速)
    self.light = NONE                     # 目前的推測，給畫面用
    self.near_t: float | None = None      # 停著時，前面從什麼時候開始有車
    self.still_t = -1e9                   # 最後一次停著的時間
    self._reset_stop()

  def _reset_stop(self) -> None:
    self.stop_t: float | None = None
    self.lead_time = 0.0                  # 停著的時候，前面有車的時間合計
    self.stay_t: float | None = None
    self.go_t: float | None = None
    self.armed = False
    self.fired = False
    self.len_hist: deque = deque(maxlen=10)

  # ---- 存檔 ----
  def _worker(self) -> None:
    while True:
      e = self.q.get()
      try:
        self._store(e)
      except Exception:
        pass

  def _store(self, e: dict) -> None:
    with open(self.path, "a", encoding="utf8") as f:
      f.write(json.dumps(e, ensure_ascii=False, separators=(",", ":")) + "\n")
    if os.path.getsize(self.path) > 200_000:
      keep = read_lights(self.path)
      tmp = self.path + ".tmp"
      with open(tmp, "w", encoding="utf8") as f:
        f.writelines(json.dumps(x, ensure_ascii=False, separators=(",", ":")) + "\n" for x in keep)
      os.replace(tmp, self.path)

  def _emit(self, e: dict) -> None:
    if self.q is None:
      self._store(e)
    else:
      try:
        self.q.put_nowait(e)
      except queue.Full:
        pass

  # ---- 每一筆 ----
  def update(self, t: float, v: float, standstill: bool, in_drive: bool, gas: bool, brake: bool, cruise_on: bool, turning: bool,
             lead_d: float | None, plan_len: float, plan_v_end: float, plan_a: float) -> None:
    """lead_d: 前車距離，沒有前車是 None。plan_len / plan_v_end: 模型規劃 10 秒的路線長度和最後的速度；plan_a: 模型想要的加速度"""
    if not all(math.isfinite(x) for x in (v, plan_len, plan_v_end, plan_a)):
      return      # 壞掉的一筆不看；連續太久會當成資料中斷
    dt = 0.0 if self.last_t is None else t - self.last_t
    if not 0 <= dt <= DATA_GAP:
      self._reset()
      dt = 0.0
    self.last_t = t
    if not in_drive:
      self._reset()
      return

    self.v_hist.append((t, v))
    while t - self.v_hist[0][0] > 15.0:
      self.v_hist.popleft()
    if self.stop_t is None and (not self.prof or t - self.prof[-1][0] >= PROF_DT - 0.05):
      self.prof.append((t, v * 3.6, plan_len, plan_v_end * 3.6))

    if not standstill:
      if self.stop_t is not None and v > MOVE_V:
        self._finish_stop(t, gas)
      self._watch_moving(t, v, gas, brake, cruise_on, turning, lead_d, plan_len, plan_v_end, plan_a)
      self._show_moving(t, v, lead_d, plan_len)
      return

    if self.stop_t is None:
      self._start_stop(t, cruise_on, turning)
    elif lead_d is not None and lead_d < STOP_LEAD_D:
      self.lead_time += dt
    self._watch_stopped(t, lead_d, plan_len)
    self._show_stopped(t, lead_d)

  # ---- 畫面 ----
  def _show_moving(self, t, v, lead_d, plan_len) -> None:
    self.near_t = None
    near = lead_d is not None and lead_d < STOP_LEAD_D
    if self.ep is not None and t - self.ep["last"] <= SHOW_OFF_TIME:
      self.light = RED
    elif self.light == RED and v <= AI_MIN_V and plan_len < STAY_LEN and not near:
      pass                                # 紅燈前慢慢往前挪
    elif self.light == GREEN and t - self.still_t <= SHOW_GO_TIME:
      pass
    else:
      self.light = NONE

  def _show_stopped(self, t, lead_d) -> None:
    self.still_t = t
    if lead_d is not None and lead_d < STOP_LEAD_D:
      if self.near_t is None:
        self.near_t = t
      if t - self.near_t > SHOW_LEAD_TIME:
        self.light = NONE                 # 跟在前車後面，看不出燈號
      return
    self.near_t = None
    if self.armed and self.go_t is not None and t - self.go_t >= GO_TIME:
      self.light = GREEN
    elif self.stay_t is not None and t - self.stay_t >= STAY_TIME:
      self.light = RED

  def _watch_moving(self, t, v, gas, brake, cruise_on, turning, lead_d, plan_len, plan_v_end, plan_a) -> None:
    for_lead = lead_d is not None and lead_d < plan_len + LEAD_MARGIN
    wants = plan_v_end < AI_END_V and not for_lead and (v > AI_MIN_V or self.ep is not None)
    if not wants:
      self.on_t = None
    elif self.on_t is None:
      self.on_t = t

    e = self.ep
    if e is None:
      if self.on_t is None or t - self.on_t < AI_ON_TIME:
        return
      e = self.ep = {"t0": self.on_t, "last": t, "kph": round(v * 3.6, 1), "d": round(plan_len, 1), "a": 0.0, "vmin": v * 3.6,
                     "brk": False, "gas": False, "turn": False, "cc": cruise_on}
    if wants:
      e["last"] = t
      e["a"] = min(e["a"], plan_a)
    e["vmin"] = min(e["vmin"], v * 3.6)
    e["brk"] |= brake
    e["gas"] |= gas
    e["turn"] |= turning
    if t - e["last"] > AI_OFF_TIME:
      self.ep = None
      self._emit({"ts": clock(t - e["t0"]), "type": "ai_only", "kph": e["kph"], "d": e["d"], "s": round(e["last"] - e["t0"], 1), "a": round(e["a"], 2),
                  "vmin": round(e["vmin"], 1), "brk": e["brk"], "gas": e["gas"], "turn": e["turn"], "cc": e["cc"],
                  "lead": lead_d is not None, "prof": self._prof(e["t0"])})

  def _prof(self, t0: float) -> list:
    return [[round(q[0] - t0, 1), round(q[1]), round(q[2]), round(q[3])] for q in self.prof]

  def _start_stop(self, t, cruise_on, turning) -> None:
    self._reset_stop()
    self.stop_t = t
    e, self.ep, self.on_t = self.ep, None, None
    if max(q[1] for q in self.v_hist) < STOP_FROM_V:
      self.stop = None      # 塞車蠕動，不記
      return
    self.stop = {"type": "stop", "turn": turning or bool(e and e["turn"]), "cc": cruise_on or bool(e and e["cc"]), "ai": None,
                 "prof": self._prof(t)}
    if e is not None:
      self.stop["ai"] = {"s": round(t - e["t0"], 1), "kph": e["kph"], "d": e["d"], "a": round(e["a"], 2)}

  def _watch_stopped(self, t, lead_d, plan_len) -> None:
    if not self.len_hist or t - self.len_hist[-1][0] >= 0.95:
      self.len_hist.append((t, plan_len))
    if lead_d is not None and lead_d < STOP_LEAD_D:     # 前面有車: 不是看燈號，車走了之後重新開始看 (路口對面的車不算)
      self.armed = False
      self.stay_t = self.go_t = None
      return
    if plan_len < STAY_LEN:
      self.go_t = None
      if self.stay_t is None:
        self.stay_t = t
      if t - self.stay_t >= STAY_TIME:
        self.armed = True
      return
    self.stay_t = None
    if plan_len <= GO_LEN:
      self.go_t = None
      return
    if self.go_t is None:
      self.go_t = t
    if not self.armed or self.fired or t - self.go_t < GO_TIME or t - self.stop_t < MIN_STOP_TIME:
      return
    self.fired = True
    if self.stop is not None:
      self.stop["green"] = round(t - self.stop_t, 1)

  def _finish_stop(self, t, gas) -> None:
    s = self.stop
    behind_lead = self.stop_t is not None and self.lead_time > STOP_LEAD_PART * (t - self.stop_t)
    if s is not None and not (behind_lead and s["ai"] is None):      # 跟著前車停的、模型也沒說要停: 不記
      s = {"ts": clock(t - self.stop_t), **s}
      s["wait"] = round(t - self.stop_t, 1)
      s["lead"] = behind_lead
      s.setdefault("green", None)
      s["armed"] = self.armed
      s["gas"] = gas
      s["len"] = [[round(q[0] - t, 1), round(q[1])] for q in self.len_hist]
      self._emit(s)
    self.stop = None
    self._reset_stop()


# ---- 記錄頁 ----
LEGEND = ("欄位: ts 停住的時間 (stop) 或模型開始想停的時間 (ai_only)。stop = 停下來一次 (前面沒車)，ai = 模型在停住前幾秒 s、時速 kph、"
          "離停止點 d 公尺時就想停，null 是模型沒反應 (可能看漏)；wait 停了幾秒才走、green 停下後第幾秒判斷可以走 (null 沒有)、len 起步前每秒的路線長度。"
          "ai_only = 模型想停但車子沒停 (可能誤判): s 想停幾秒、a 想要的最大減速、vmin 期間最低時速、brk/gas 駕駛踩煞車/油門。"
          "turn 正在轉彎、cc 系統控制油門煞車、lead 停著時前面一直有車。prof = 每秒一筆 [相對 ts 的秒數, 時速, 路線長度, 路線最後的時速]")


def report_lines(path: str | None = None, limit: int = 40) -> list[str]:
  ev = read_lights(path)
  if not ev:
    return ["還沒有資料"]
  stops = [e for e in ev if e.get("type") == "stop"]
  out = ["(這一段是給 Claude 對照行車影像用的，不用看。只在背景記錄，不會提醒，也沒有控制車子)",
         f"前面沒車的停車 {len(stops)} 次，其中模型事先想停 {sum(1 for e in stops if e.get('ai'))} 次；"
         f"模型想停但車子沒停 {sum(1 for e in ev if e.get('type') == 'ai_only')} 次；綠燈判斷 {sum(1 for e in stops if e.get('green') is not None)} 次", LEGEND]
  return out + [json.dumps(e, ensure_ascii=False, separators=(",", ":")) for e in ev[-limit:]]
