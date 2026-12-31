"""
切入記錄 (Cut-in Recorder)

每次切入提醒發生時，把當下的數值寫成一行文字，存在車機裡，之後可以從車機內建網頁 (http://車機IP:8082/topdata) 看到，
用來檢查提醒準不準、要不要調整門檻。不記錄位置，也不影響任何控制。
每一筆都附上事件前 4.5 秒的資料 (鏡頭的三組預測、雷達看到的目標)，這樣事後可以看出對方是怎麼靠過來的。
另外記兩種「對照用」的事件:
  side_lead           雷達看到某個目標 5 秒內從旁邊移到正前方、成了前車 (真正的切入)，並註明當時有沒有提醒
  new_lead_no_alert   鏡頭突然認出一台新的、較近的前車，而且沒有提醒過
檔案只保留最近幾百筆。
"""
import json
import os
import queue
import threading
from collections import deque
from datetime import datetime, timedelta, timezone

from openpilot.system.hardware.hw import Paths
from openpilot.selfdrive.controls.lib.cut_in_monitor import NONE, LEFT, LEAD_PROB, RADAR_TO_CAMERA, max_dist

MAX_FILE_BYTES = 1_500_000 # 檔案超過這個大小就只留最近的 KEEP_LINES 行
KEEP_LINES = 300
SAMPLE_DT = 0.25           # [s] 提醒期間每隔多久記一次
MAX_SAMPLES = 32
HIST_DT = 0.15             # [s] 事件前的資料每隔多久留一筆
HIST_LEN = 30              # 留幾筆 (30 筆 x 0.15 秒 = 4.5 秒)
HIST_TRACKS = 6            # 每一筆最多留幾個雷達目標 (由近到遠)
HIST_MAX_DIST = 60.0       # [m] 比這個遠的雷達目標不留
HIST_MAX_OFF = 4.5         # [m] 離行進路線中心超過這個距離的不留
MISS_QUIET_TIME = 3.0      # [s] 這段時間內沒有提醒過，才記成「可能漏報」
MISS_MIN_GAP = 5.0         # [s] 兩筆「可能漏報」至少隔這麼久
MISS_JUMP = 3.0            # [m] 原本沒有前車: 新前車和原本鏡頭看的位置至少差這麼多，才算換了一台車 (把握度在門檻上下跳動的不算)
MISS_LEAD_JUMP = 8.0       # [m] 原本就有前車: 距離一下子近了這麼多，才算中間插進一台車 (實車記錄裡 4~5 公尺的跳動多半是同一台車)
SIDE_OFF = 1.5             # [m] 雷達目標離中心至少這麼遠，算「在旁邊」
SIDE_IN = 1.0              # [m] 離中心不到這麼遠而且是前車，算「進來了」
SIDE_MIN_V = 1.5           # [m/s] 對方自己要在往前走才算 (停著的車、護欄不算)
SIDE_DEDUP_T = 2.0         # [s] 這麼短的時間內、
SIDE_DEDUP_D = 3.0         # [m] 距離差這麼少的第二筆視為同一台車 (雷達常在同一台車上追兩個點)，不重複記
FINE_LEN = 36              # 事件裡附上對方最近這麼多筆 (每筆 0.05 秒) 的左右位置，用來看雷達讀數實際有多抖 (和雷達版判斷看的 1.8 秒一樣長)
SIDE_MIN_EGO = 10 / 3.6    # [m/s] 自己慢於這個車速時不記「雷達看到實際切入」(起步、停車場裡近處的讀數亂跳)
SIDE_OWN_LEAD_T = 10.0     # [s] 這段時間內本來就是正前方的前車、只是讀數晃到旁邊又回來的，不算切入
SIDE_MIN_T = 0.25          # [s] 要連續這麼久都在旁邊才算 (只有一兩筆讀數跳到旁邊的不算)
SIDE_SAME_D = 2.0          # [m] 同一個位置 (前後差不到這麼多、
SIDE_SAME_V = 1.5          # [m/s] 速度也差不多) 本來就有一個在正前方的雷達點: 是同一台車上的第二個反射點，不算切入
SIDE_SAME_OFF = 0.8        # [m] 上面說的「在正前方」
LOCAL_TZ = timezone(timedelta(hours=8))   # 記錄上的時間一律用台灣時間 (1019 的系統時鐘是 UTC)


def now_str() -> str:
  return datetime.now(LOCAL_TZ).strftime("%Y-%m-%d %H:%M:%S")
SIDE_WINDOW = 5.0          # [s] 這麼短的時間內從旁邊變成前車，才算切入
LEAD_WAIT = 3.0            # [s] 雷達版提醒結束後，再等這麼久看對方有沒有成為前車
STATUS_DT = 20.0           # [s] 每隔多久更新一次狀態檔


def log_path() -> str:
  # 車機上是 /data/media/0/cutin_log.jsonl
  return os.path.join(os.path.dirname(os.path.normpath(Paths.log_root())), "cutin_log.jsonl")


def status_path(path: str | None = None) -> str:
  return os.path.join(os.path.dirname(path or log_path()), "cutin_status.json")


def read_status(path: str | None = None) -> dict:
  try:
    with open(status_path(path), encoding="utf8") as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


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
    self.status_file = status_path(self.path)
    self.ok = True
    self.ev: dict | None = None
    self.pending: tuple[dict, float] | None = None
    self.cand_idx = 1
    self.last_xy = (0.0, 0.0)
    self.ev_t0 = 0.0
    self.ev_led = False
    self.last_sample_t = 0.0
    self.last_alert_end = -1e9
    self.last_miss_t = -1e9
    self.prev_lead: tuple[float, float, float] | None = None
    self.prev_t: float | None = None
    self.buf: deque = deque(maxlen=HIST_LEN)
    self.last_hist_t = -1e9
    self.side_seen: dict[int, tuple[float, float]] = {}
    self.own_lead: dict[int, float] = {}   # 每個雷達目標最後一次「在正前方當前車、而且沒有從旁邊進來的記錄」的時間
    self.inlane: deque = deque(maxlen=600)  # 最近 2 秒在正前方的雷達點 (時間, 編號, 前方距離, 速度)
    self.last_side_id = -1
    self.last_side = (-1e9, 0.0)
    self.last_blinker_t = -1e9
    self.status_t: float | None = None
    self.stat = {"frames": 0, "n_max": 0, "path": 0, "alerts": 0, "radar_alerts": 0}
    self.q: queue.Queue | None = None
    if threaded:
      # 寫檔放在另一條執行緒，不佔用雷達程序的時間
      self.q = queue.Queue(maxsize=50)
      threading.Thread(target=self._worker, daemon=True).start()

  def _worker(self) -> None:
    while True:
      job = self.q.get()
      try:
        self._write(*job)
      except Exception:
        pass

  @staticmethod
  def _write(path: str, text: str, append: bool) -> None:
    if append:
      append_line(path, text)
    else:
      tmp = path + ".tmp"
      with open(tmp, "w", encoding="utf8") as f:
        f.write(text)
      os.replace(tmp, path)

  def _put(self, path: str, text: str, append: bool) -> None:
    if self.q is None:
      self._write(path, text, append)
    else:
      try:
        self.q.put_nowait((path, text, append))
      except queue.Full:
        pass

  def _emit(self, d: dict) -> None:
    d["ts"] = now_str()
    self._put(self.path, json.dumps(d, ensure_ascii=False, separators=(",", ":")), True)

  def update(self, t: float, v_ego: float, leads, monitor, lead_one, substituted: bool, cfg: dict, radar: dict | None = None) -> None:
    """
    每一筆資料呼叫一次。任何錯誤都只會讓記錄停掉，不會影響雷達程序。
    radar: {"pts": [(編號, 前方距離, 離行進路線中心的左右距離(左為正), 對方速度)], "cand": 雷達版判斷為切入的目標或 None,
            "n": 雷達目標總數, "path": 有沒有模型路線, "ok": 雷達版是否正常, "blinker": 自己有沒有打方向燈,
            "hist": 雷達版替每個目標留的位置記錄 {編號: [(時間, 左右距離)]}}
    """
    if not self.ok:
      return
    try:
      self._update(t, v_ego, leads, monitor, lead_one, substituted, cfg, radar or {})
    except Exception:
      self.ok = False

  @staticmethod
  def _fine(radar: dict, tid: int, t: float) -> list:
    """這個雷達目標最近 FINE_LEN 筆的 [幾秒前, 離中心的左右距離]"""
    h = (radar.get("hist") or {}).get(tid)
    return [[round(ht - t, 2), round(float(ho), 2)] for ht, ho in list(h)[-FINE_LEN:]] if h else []

  def _history(self, t: float) -> list:
    return [[round(h[0] - t, 2)] + h[1:] for h in self.buf]

  def _finish(self, ev: dict, became_lead: bool) -> None:
    ev["became_lead"] = bool(became_lead)
    self._emit(ev)

  def _update(self, t, v_ego, leads, monitor, lead_one, substituted, cfg, radar) -> None:
    if len(leads) < 3:
      return
    if self.prev_t is not None and not (0 <= t - self.prev_t <= 1.0):
      self.ev = None
      self.prev_lead = None
      self.buf.clear()
      self.side_seen.clear()
      self.own_lead.clear()
      self.inlane.clear()
      if self.pending is not None:
        self._finish(self.pending[0], False)
        self.pending = None
    self.prev_t = t

    r1 = lambda v: round(float(v), 1)
    r2 = lambda v: round(float(v), 2)
    p0, x0, y0 = leads[0]
    side = monitor.side
    kph = round(v_ego * 3.6, 1)
    pts = radar.get("pts") or []
    rcand = radar.get("cand")
    if radar.get("blinker"):
      self.last_blinker_t = t
    lead_id = int(getattr(lead_one, "radarTrackId", -1)) if (lead_one.status and lead_one.radar) else -1

    # 狀態檔: 讓網頁看得出雷達有沒有資料
    st = self.stat
    st["frames"] += 1
    st["n_max"] = max(st["n_max"], int(radar.get("n", 0)))
    st["path"] += 1 if radar.get("path") else 0
    if self.status_t is None:
      self.status_t = t
    elif not (0 <= t - self.status_t < STATUS_DT):
      self.status_t = t
      self._put(self.status_file, json.dumps({
        "ts": now_str(), "radar_now": int(radar.get("n", 0)), "radar_max": st["n_max"],
        "path_pct": round(100 * st["path"] / max(st["frames"], 1)), "radar_check_ok": bool(radar.get("ok", False)),
        "alerts": st["alerts"], "radar_alerts": st["radar_alerts"], "kph": round(kph)}, separators=(",", ":")), False)
      st["frames"] = st["path"] = st["n_max"] = 0

    # 先前結束的雷達版提醒: 對方後來有沒有成為前車
    if self.pending is not None:
      pev, deadline = self.pending
      if lead_id >= 0 and lead_id == pev.get("r", {}).get("id"):
        self._finish(pev, True)
        self.pending = None
      elif t > deadline or (side != NONE and self.ev is None):
        self._finish(pev, False)
        self.pending = None

    if side != NONE:
      radar_src = monitor.lead_idx is None and (self.ev.get("src") == "r" if self.ev is not None else monitor.source == "r")
      if self.ev is None:
        st["alerts"] += 1
        self.ev = {
          "type": "cut_in",
          "src": "r" if radar_src else "v",                      # r = 雷達判斷, v = 鏡頭預測
          "side": "L" if side == LEFT else "R",
          "kph": kph,
          "steer": round(float(radar.get("steer", 0.0))),        # 自己的方向盤角度
          "p": [r2(leads[0][0]), r2(leads[1][0]), r2(leads[2][0])],
          "lead": [r2(p0), r1(x0 - RADAR_TO_CAMERA), r2(y0)],
          "radar_lead": [bool(lead_one.status), r1(lead_one.dRel), r1(lead_one.vRel), bool(lead_one.radar)],
          "low": bool(monitor.low_speed), "snd": bool(monitor.sound), "sub": False,
          "cfg": cfg, "s": [], "hist": self._history(t),
        }
        if radar_src:
          st["radar_alerts"] += 1
          rc = rcand or {"id": -1, "d": 0.0, "off": 0.0, "lv": 0.0}
          self.ev["r"] = {"id": int(rc["id"]), "d": r1(rc["d"]), "off": r2(rc["off"]), "lv": r2(rc["lv"]), "mv": r2(rc.get("mv", 0.0))}
          self.ev["fine"] = self._fine(radar, int(rc["id"]), t)
          self.ev["idx"] = 0
          self.ev["x"], self.ev["y"] = r1(rc["d"]), r2(-rc["off"])   # y: 右為正，和鏡頭的寫法一致
          self.last_xy = (rc["d"] + RADAR_TO_CAMERA, -rc["off"])
        else:
          idx = monitor.lead_idx if monitor.lead_idx is not None else self.cand_idx
          self.cand_idx = idx
          self.ev["idx"] = idx                                    # 1 = 2 秒後的預測, 2 = 4 秒後的預測
          self.ev["x"], self.ev["y"] = r1(leads[idx][1] - RADAR_TO_CAMERA), r2(leads[idx][2])   # 對方現在的位置: 前方幾公尺、左右幾公尺 (右為正)
        self.ev_t0 = t
        self.ev_led = False
        self.last_sample_t = -1e9

      if self.ev["src"] == "r":
        rid = self.ev["r"]["id"]
        for tid, d, off, _ in pts:
          if tid == rid:
            self.last_xy = (d + RADAR_TO_CAMERA, -off)
            break
        x, y = self.last_xy
        p = 0.0
        if lead_id >= 0 and lead_id == rid:
          self.ev_led = True
      else:
        idx = monitor.lead_idx if monitor.lead_idx is not None else self.cand_idx
        self.cand_idx = idx
        p, x, y = leads[idx]
        if monitor.lead_idx is not None:
          self.last_xy = (x, y)
      self.ev["sub"] = self.ev["sub"] or bool(substituted)
      self.ev["low"] = self.ev["low"] or bool(monitor.low_speed)
      self.ev["snd"] = self.ev["snd"] or bool(monitor.sound)
      if t - self.last_sample_t >= SAMPLE_DT and len(self.ev["s"]) < MAX_SAMPLES:
        self.last_sample_t = t
        self.ev["s"].append([r2(t - self.ev_t0), r2(p0), r2(p), r1(x - RADAR_TO_CAMERA), r2(y), round(v_ego * 3.6)])
    elif self.ev is not None:
      ev, self.ev = self.ev, None
      ev["dur"] = r2(t - self.ev_t0)
      ev["end"] = [r2(p0), r1(x0 - RADAR_TO_CAMERA), r2(y0), round(v_ego * 3.6)]
      self.last_alert_end = t
      if ev["src"] == "r":
        if self.ev_led:
          self._finish(ev, True)
        else:
          self.pending = (ev, t + LEAD_WAIT)   # 再等一下，看對方有沒有成為前車
      else:
        # 提醒結束時，那台車是不是真的成了前車
        self._finish(ev, p0 > LEAD_PROB and abs(x0 - self.last_xy[0]) < 6.0 and abs(y0) < 1.5)

    alerted = side != NONE or t - self.last_alert_end <= MISS_QUIET_TIME

    # 對照用 1: 雷達看到某個目標短時間內從旁邊移到正前方、成了前車 (真正的切入)
    seen = self.side_seen
    present = set()
    far = max_dist(v_ego) * 1.5
    while self.inlane and t - self.inlane[0][0] > 2.0:
      self.inlane.popleft()
    for tid, d, off, v_lead in pts:
      present.add(tid)
      if abs(off) < SIDE_SAME_OFF and (tid not in seen or t - seen[tid][0] > SIDE_WINDOW):   # 不是剛從旁邊進來的點
        self.inlane.append((t, tid, d, v_lead))
      if abs(off) >= SIDE_OFF and d < far:
        if v_lead >= SIDE_MIN_V:
          prev = seen.get(tid)
          start = prev[2] if prev is not None and t - prev[0] <= 0.15 else t
          seen[tid] = (t, off, start, max(prev[3] if prev is not None else 0.0, t - start))
        else:
          seen.pop(tid, None)
      elif tid == lead_id and abs(off) < SIDE_IN and tid not in seen:
        self.own_lead[tid] = t
      elif tid == lead_id and tid != self.last_side_id and tid in seen and abs(off) < SIDE_IN and v_ego > 1.0:
        t_side, off_side, _, side_run = seen[tid]
        same_car = t - self.last_side[0] <= SIDE_DEDUP_T and abs(d - self.last_side[1]) <= SIDE_DEDUP_D
        was_own_lead = t - self.own_lead.get(tid, -1e9) <= SIDE_OWN_LEAD_T
        # 同一台車 (多半是大車) 上的第二個反射點: 0.3~2 秒前，同一個位置、同樣速度，本來就有別的點在正前方
        second_point = any(q[1] != tid and 0.3 <= t - q[0] and abs(q[3] - v_lead) < SIDE_SAME_V and
                           abs(q[2] + (q[3] - v_ego) * (t - q[0]) - d) < SIDE_SAME_D for q in self.inlane)
        if (t - t_side <= SIDE_WINDOW and v_lead >= SIDE_MIN_V and not same_car and not was_own_lead and v_ego >= SIDE_MIN_EGO
            and side_run >= SIDE_MIN_T and not second_point):
          self.last_side_id = tid
          self.last_side = (t, d)
          ev2 = {"type": "side_lead", "side": "L" if off_side > 0 else "R", "kph": kph, "id": int(tid), "d": r1(d), "v": r1(v_lead),
                 "from": r2(off_side), "dt": r2(t - t_side), "alerted": bool(alerted), "steer": round(float(radar.get("steer", 0.0))),
                 "blinker": bool(t - self.last_blinker_t <= SIDE_WINDOW + 2.0), "cfg": cfg, "fine": self._fine(radar, tid, t)}
          if not alerted:
            ev2["hist"] = self._history(t)
          self._emit(ev2)
        del seen[tid]
    for tid in list(seen):
      if tid not in present:
        del seen[tid]
    for tid in list(self.own_lead):
      if tid not in present:
        del self.own_lead[tid]

    # 對照用 2: 沒有提醒，鏡頭卻突然認出一台新的、較近的前車
    if side == NONE and self.prev_lead is not None and v_ego > 1.0:
      pp, px, py = self.prev_lead
      changed = abs(px - x0) > MISS_JUMP if pp <= LEAD_PROB else px - x0 > MISS_LEAD_JUMP
      new_closer = p0 > LEAD_PROB and changed and (x0 - RADAR_TO_CAMERA) < max_dist(v_ego)
      if new_closer and not alerted and t - self.last_miss_t > MISS_MIN_GAP:
        self.last_miss_t = t
        # 新前車如果比我快、正在拉開 (從旁邊超過去再併進來)，本來就不提醒: 記下相對速度，統計時分開算
        vrel = None
        if lead_one.status and abs(lead_one.dRel - (x0 - RADAR_TO_CAMERA)) < 6.0:
          vrel = r1(lead_one.vRel)
        self._emit({"type": "new_lead_no_alert", "kph": kph, "vrel": vrel,
                    "lead": [r2(p0), r1(x0 - RADAR_TO_CAMERA), r2(y0)],
                    "prev": [r2(pp), r1(px - RADAR_TO_CAMERA), r2(py)],
                    "p": [r2(leads[0][0]), r2(leads[1][0]), r2(leads[2][0])],
                    "blinker": bool(t - self.last_blinker_t <= SIDE_WINDOW + 2.0), "cfg": cfg, "hist": self._history(t)})
    self.prev_lead = (p0, x0, y0)

    # 留下最近 4.5 秒的資料，事件發生時一起寫進去
    # 每一筆: [時間, 車速, 鏡頭三組預測 [把握, 前方, 左右(右為正)], 雷達目標 [編號, 前方, 離中心(左為正), 對方速度], 雷達版判斷的目標編號]
    if t - self.last_hist_t >= HIST_DT:
      self.last_hist_t = t
      near = sorted((q for q in pts if q[1] < HIST_MAX_DIST and abs(q[2]) < HIST_MAX_OFF), key=lambda q: q[1])[:HIST_TRACKS]
      self.buf.append([t, round(kph),
                       [[r2(l[0]), r1(l[1] - RADAR_TO_CAMERA), r2(l[2])] for l in leads[:3]],
                       [[int(q[0]), r1(q[1]), r2(q[2]), r1(q[3])] for q in near],
                       int(rcand["id"]) if rcand else -1])
