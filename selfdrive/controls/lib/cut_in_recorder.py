"""
切入記錄 (Cut-in Recorder)

每次切入提醒發生時，把當下的數值寫成一行文字，存在車機裡，之後可以從車機內建網頁 (http://車機IP:8082/topdata) 看到，
用來檢查提醒準不準、要不要調整門檻。不記錄位置，也不影響任何控制。
檔案只保留最近幾百筆。
"""
import json
import os
import queue
import threading
import time

from openpilot.system.hardware.hw import Paths
from openpilot.selfdrive.controls.lib.cut_in_monitor import NONE, LEFT, LEAD_PROB, RADAR_TO_CAMERA, max_dist

MAX_FILE_BYTES = 400_000   # 檔案超過這個大小就只留最近的 KEEP_LINES 行
KEEP_LINES = 400
SAMPLE_DT = 0.25           # [s] 提醒期間每隔多久記一次
MAX_SAMPLES = 32
MISS_QUIET_TIME = 3.0      # [s] 前車突然換成更近的車，而這段時間內沒有提醒過 -> 記成「可能漏報」
MISS_MIN_GAP = 5.0         # [s] 兩筆「可能漏報」至少隔這麼久
MISS_JUMP = 4.0            # [m] 前車距離一下子近了這麼多，才算換了一台車


def log_path() -> str:
  # 車機上是 /data/media/0/cutin_log.jsonl
  return os.path.join(os.path.dirname(os.path.normpath(Paths.log_root())), "cutin_log.jsonl")


def append_line(path: str, line: str) -> None:
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, "a", encoding="utf8") as f:
    f.write(line + "\n")
  if os.path.getsize(path) > MAX_FILE_BYTES:
    with open(path, encoding="utf8") as f:
      lines = f.readlines()[-KEEP_LINES:]
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf8") as f:
      f.writelines(lines)
    os.replace(tmp, path)


def read_events(path: str | None = None, limit: int = 200) -> list[dict]:
  out = []
  try:
    with open(path or log_path(), encoding="utf8") as f:
      for line in f.readlines()[-limit:]:
        try:
          out.append(json.loads(line))
        except ValueError:
          pass
  except OSError:
    pass
  return out


class CutInRecorder:
  def __init__(self, path: str | None = None, threaded: bool = True):
    self.path = path or log_path()
    self.ok = True
    self.ev: dict | None = None
    self.cand_idx = 1
    self.last_xy = (0.0, 0.0)
    self.ev_t0 = 0.0
    self.last_sample_t = 0.0
    self.last_alert_end = -1e9
    self.last_miss_t = -1e9
    self.prev_lead: tuple[float, float, float] | None = None
    self.prev_t: float | None = None
    self.q: queue.Queue | None = None
    if threaded:
      # 寫檔放在另一條執行緒，不佔用雷達程序的時間
      self.q = queue.Queue(maxsize=50)
      threading.Thread(target=self._worker, daemon=True).start()

  def _worker(self) -> None:
    while True:
      line = self.q.get()
      try:
        append_line(self.path, line)
      except Exception:
        pass

  def _emit(self, d: dict) -> None:
    d["ts"] = time.strftime("%Y-%m-%d %H:%M:%S")
    line = json.dumps(d, ensure_ascii=False, separators=(",", ":"))
    if self.q is None:
      append_line(self.path, line)
    else:
      try:
        self.q.put_nowait(line)
      except queue.Full:
        pass

  def update(self, t: float, v_ego: float, leads, monitor, lead_one, substituted: bool, cfg: dict) -> None:
    """每一筆資料呼叫一次。任何錯誤都只會讓記錄停掉，不會影響雷達程序"""
    if not self.ok:
      return
    try:
      self._update(t, v_ego, leads, monitor, lead_one, substituted, cfg)
    except Exception:
      self.ok = False

  def _update(self, t, v_ego, leads, monitor, lead_one, substituted, cfg) -> None:
    if len(leads) < 3:
      return
    if self.prev_t is not None and not (0 <= t - self.prev_t <= 1.0):
      self.ev = None
      self.prev_lead = None
    self.prev_t = t

    r2 = lambda v: round(float(v), 2)
    p0, x0, y0 = leads[0]
    side = monitor.side

    if side != NONE:
      idx = monitor.lead_idx if monitor.lead_idx is not None else self.cand_idx
      self.cand_idx = idx
      p, x, y = leads[idx]
      if self.ev is None:
        self.ev = {
          "type": "cut_in",
          "side": "L" if side == LEFT else "R",
          "kph": round(v_ego * 3.6, 1),
          "idx": idx,                                           # 1 = 2 秒後的預測, 2 = 4 秒後的預測
          "p": [r2(leads[0][0]), r2(leads[1][0]), r2(leads[2][0])],
          "x": round(x - RADAR_TO_CAMERA, 1), "y": r2(y),       # 對方現在的位置: 前方幾公尺、左右幾公尺 (右為正)
          "lead": [r2(p0), round(x0 - RADAR_TO_CAMERA, 1), r2(y0)],
          "radar_lead": [bool(lead_one.status), round(float(lead_one.dRel), 1), round(float(lead_one.vRel), 1), bool(lead_one.radar)],
          "low": bool(monitor.low_speed), "snd": bool(monitor.sound), "sub": False,
          "cfg": cfg, "s": [],
        }
        self.ev_t0 = t
        self.last_sample_t = -1e9
      if monitor.lead_idx is not None:
        self.last_xy = (x, y)
      self.ev["sub"] = self.ev["sub"] or bool(substituted)
      self.ev["low"] = self.ev["low"] or bool(monitor.low_speed)
      self.ev["snd"] = self.ev["snd"] or bool(monitor.sound)
      if t - self.last_sample_t >= SAMPLE_DT and len(self.ev["s"]) < MAX_SAMPLES:
        self.last_sample_t = t
        self.ev["s"].append([r2(t - self.ev_t0), r2(p0), r2(p), round(x - RADAR_TO_CAMERA, 1), r2(y), round(v_ego * 3.6)])
    elif self.ev is not None:
      ev, self.ev = self.ev, None
      ev["dur"] = r2(t - self.ev_t0)
      # 提醒結束時，那台車是不是真的成了前車
      ev["became_lead"] = bool(p0 > LEAD_PROB and abs(x0 - self.last_xy[0]) < 6.0 and abs(y0) < 1.5)
      ev["end"] = [r2(p0), round(x0 - RADAR_TO_CAMERA, 1), r2(y0), round(v_ego * 3.6)]
      self.last_alert_end = t
      self._emit(ev)

    # 可能漏報: 沒有提醒，前車卻突然換成一台更近的車
    if side == NONE and self.prev_lead is not None and v_ego > 1.0:
      pp, px, py = self.prev_lead
      new_closer = p0 > LEAD_PROB and (pp <= LEAD_PROB or px - x0 > MISS_JUMP) and (x0 - RADAR_TO_CAMERA) < max_dist(v_ego)
      if new_closer and t - self.last_alert_end > MISS_QUIET_TIME and t - self.last_miss_t > MISS_MIN_GAP:
        self.last_miss_t = t
        self._emit({"type": "new_lead_no_alert", "kph": round(v_ego * 3.6, 1),
                    "lead": [r2(p0), round(x0 - RADAR_TO_CAMERA, 1), r2(y0)],
                    "prev": [r2(pp), round(px - RADAR_TO_CAMERA, 1), r2(py)],
                    "p": [r2(leads[0][0]), r2(leads[1][0]), r2(leads[2][0])], "cfg": cfg})
    self.prev_lead = (p0, x0, y0)

