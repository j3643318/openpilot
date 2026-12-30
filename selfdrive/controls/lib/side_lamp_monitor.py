"""
隔壁車方向燈背景試判斷 (T.O.P)

駕駛模型不會回報別台車的方向燈。這裡用雷達知道隔壁車在哪裡，再到行車鏡頭的畫面裡看那台車的左右尾燈，
有沒有規律地閃橘燈 (法規每分鐘 60 到 120 下)。連續看到兩下，而且兩下在車身上的同一個位置，才算方向燈。

每一次「對方打燈」記一行，寫下第一下、第二下的時間，以及之後有沒有切進來、比紅框早多少；
對方切進來但沒看到打燈的也記一行。存在 top_lamp_log.jsonl，附在 T.O.P 記錄頁，之後和行車影像對照，看判斷準不準。

只記錄: 不顯示、沒有聲音，也不參與任何油門、煞車、轉向控制。由獨立的 side_lampd 執行，它停掉不影響其他程式。
"""
from __future__ import annotations

import json
import math
import os
from collections import deque
from datetime import datetime, timedelta

import numpy as np

from openpilot.selfdrive.controls.lib.cut_in_recorder import LOCAL_TZ, log_path

LEFT, RIGHT = 0, 1         # 車身的左燈、右燈 (從後面看，和自己車子的左右相同)

# ***** 看哪些車 *****
MIN_D, MAX_D = 2.0, 45.0   # [m] 雷達距離
MIN_OFF, MAX_OFF = 1.0, 5.0  # [m] 離自己行進路線中心這麼遠，算「在隔壁車道」
IN_OFF = 1.0               # [m] 離中心不到這麼遠，算「進來了」
OUT_OFF = 1.5              # [m] 之前要到過這麼外面，才算從旁邊進來
MIN_V_NEW = 1.5            # [m/s] 對方要在往前開才開始看 (停著的車、護欄不看)
MIN_V_KEEP = 0.3           # [m/s] 已經在看的，慢到這個車速以下才放掉
MAX_CARS = 6               # 同時最多看幾台 (由近到遠)
RADAR_TO_CAMERA = 1.52     # [m] 鏡頭到車頭的距離 (與 radard 相同)
# 雷達常替同一台車換編號: 舊編號消失這麼久之內，在差不多位置出現的新編號視為同一台
HANDOVER_T, HANDOVER_D, HANDOVER_Y, HANDOVER_V = 0.5, 2.0, 1.0, 2.0
SAME_D, SAME_Y, SAME_V = 4.0, 1.6, 1.5   # 同一台車身上的第二個雷達點

# ***** 在畫面裡取哪一塊 *****
COLS, ROWS = 72, 40        # 每台車取這麼多點
HALF_W = 1.7               # [m] 雷達點左右各這麼寬
Z_LOW, Z_HIGH = 0.45, 1.75 # [m] 離地高度
MID_GAP = 0.15             # [m] 車身正中間這麼寬不看 (車牌)
TOP_K = 14                 # 取最亮的這麼多點平均
MIN_VISIBLE = 0.6          # 那一側的取樣點至少這麼多比例在畫面裡，才算看得到

# ***** 怎樣算閃燈 *****
WINDOW = 2.4               # [s] 看最近這麼長
MIN_CONTRAST = 18.0        # 亮和暗至少差這麼多
MIN_LEVEL = 26.0           # 亮的時候至少這麼橘
MIN_RATIO = 1.5            # 亮至少是暗的這麼多倍
ON_MIN, ON_MAX = 0.12, 0.75        # [s] 一下亮多久
OFF_MIN = 0.12             # [s] 兩下之間至少暗多久
PERIOD_MIN, PERIOD_MAX = 0.45, 1.05  # [s] 兩下開始的間隔
FRESH = 0.6                # [s] 第二下要是剛剛才亮的
# 上面只看「亮度有沒有規律變化」，夜間遠處的車燈、路燈晃動也會碰巧像。再比較亮的時候和暗的時候的兩張小圖:
CELL_C, CELL_R = 3, 4      # 小圖先合併成大約 14 x 13 公分一格
SPOT_DAY, SPOT_NIGHT = 2.0, 9.0    # 要有一小塊 (約 40 公分見方) 平均亮起來這麼多。白天燈看起來小又淡，晚上很亮但雜光也多
LUM_NIGHT, LUM_DAY = 45.0, 80.0    # 整張畫面的平均亮度: 低於前者算晚上，高於後者算白天，中間按比例
SPOT_NEG, SPOT_ADD = 2.5, 1.5      # 而且要超過「別處變暗的程度 x 2.5 + 1.5」(背景晃動時，變亮和變暗的地方會差不多)
SPOT_CLEAN = 5.0           # 超過「別處變化」這麼多倍，算非常乾淨，晚上的門檻減半
SPOT_LIKE = 0.3            # 兩下亮起來的程度要相近
SPOT_S = (0.2, 1.65)       # [m] 燈在車身左右這個範圍內
MAX_DRIFT = 0.45           # [m] 一下亮著的時候，位置最多移動這麼多 (路燈、招牌會飄過去)
HIGH_Z, HIGH_P = 1.33, 25.0  # 比這個還高的位置 (大客車、貨車，也是遠方路燈會出現的地方)，要更亮才算
SAME_SPOT = 0.5            # [m] 兩下亮的位置在車身上最多差這麼多 (雷達的左右讀數會抖)
SAME_HEIGHT = 0.32         # [m] 高度也一樣
FLASH_END = 1.6            # [s] 這麼久沒有再閃，算打完
WAIT_IN = 6.0              # [s] 打完以後，再等這麼久看它有沒有切進來
BOTH_DT = 0.2              # [s] 左右兩邊差這麼少一起閃: 雙黃燈

SERIES = 45                # 每一行附上最近這麼多筆亮度 (10 Hz)，用來事後檢查
DATA_GAP = 1.0             # [s] 資料中斷超過這麼久就全部重來
MAX_LINES = 400            # 檔案保留最近這麼多行
MAX_BYTES = 400_000

FOCAL = {1928: 2648.0, 1344: 1522.0 * 3 / 4}   # 行車鏡頭的焦距 [像素]，按畫面寬度 (comma 3、3X)


def clock(ago: float = 0.0) -> str:
  """台灣時間，ago 秒以前"""
  return (datetime.now(LOCAL_TZ) - timedelta(seconds=ago)).strftime("%Y-%m-%d %H:%M:%S.%f")[:-5]


def lamp_log_path(base: str | None = None) -> str:
  return os.path.join(os.path.dirname(base or log_path()), "top_lamp_log.jsonl")


def store(path: str, e: dict) -> None:
  with open(path, "a", encoding="utf8") as f:
    f.write(json.dumps(e, ensure_ascii=False, separators=(",", ":")) + "\n")
  if os.path.getsize(path) > MAX_BYTES:
    keep = read_lamps(path)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf8") as f:
      f.writelines(json.dumps(x, ensure_ascii=False, separators=(",", ":")) + "\n" for x in keep[-MAX_LINES // 2:])
    os.replace(tmp, path)


def read_lamps(path: str | None = None, limit: int = MAX_LINES) -> list[dict]:
  out = []
  try:
    with open(path or lamp_log_path(), encoding="utf8", errors="replace") as f:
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


def status_file(base: str | None = None) -> str:
  return os.path.join(os.path.dirname(base or log_path()), "top_lamp_status.json")


def lamp_status(base: str | None = None) -> list[dict]:
  """最近幾趟的執行狀況"""
  try:
    with open(status_file(base), encoding="utf8") as f:
      d = json.load(f)
    return [x for x in d if isinstance(x, dict)] if isinstance(d, list) else []
  except (OSError, ValueError):
    return []


class LampView:
  """把「前方幾公尺、左右幾公尺、離地多高」換成畫面上的點，讀出那一塊有多橘"""
  def __init__(self, width: int, height: int, stride: int, uv_offset: int, focal: float | None = None):
    self.w, self.h, self.stride, self.uv = int(width), int(height), int(stride), int(uv_offset)
    if focal is None:
      focal = FOCAL.get(self.w)
      if focal is None:
        raise ValueError(f"unknown camera width {self.w}")
    self.f = float(focal)
    self.set_calib(0.0, 0.0)
    self.s = np.linspace(HALF_W, -HALF_W, COLS, dtype=np.float32)         # 相對雷達點的左右位置，左為正
    self.z = np.linspace(Z_HIGH, Z_LOW, ROWS, dtype=np.float32)
    self.left = self.s > MID_GAP
    self.right = self.s < -MID_GAP

  def set_calib(self, pitch: float, yaw: float, cam_height: float = 1.22) -> None:
    self.cx = self.w / 2 + self.f * math.tan(yaw)
    self.cy = self.h / 2 - self.f * math.tan(pitch)
    self.cam_h = cam_height

  def read(self, buf: np.ndarray, d: float, y: float) -> tuple:
    """回傳 (左燈亮度, 右燈亮度, 橘光小圖)；那一側不在畫面裡就是 None"""
    dist = d + RADAR_TO_CAMERA
    u = (self.cx - self.f * (y + self.s) / dist).astype(np.int32)
    v = (self.cy + self.f * (self.cam_h - self.z) / dist).astype(np.int32)
    cols = np.flatnonzero((u >= 0) & (u < self.w))
    rows = np.flatnonzero((v >= 0) & (v < self.h))
    if not len(cols) or len(rows) < MIN_VISIBLE * ROWS:
      return None, None, None
    uu, vv = u[cols], v[rows][:, None]
    lum = buf[vv * self.stride + uu].astype(np.float32)
    ci = self.uv + (vv >> 1) * self.stride + (uu >> 1) * 2
    cb = buf[ci].astype(np.float32) - 128.0
    cr = buf[ci + 1].astype(np.float32) - 128.0
    r = np.minimum(lum + 1.402 * cr, 255.0)
    g = np.minimum(lum - 0.344 * cb - 0.714 * cr, 255.0)
    b = np.maximum(lum + 1.772 * cb, 0.0)
    warm = np.where(r > 110.0, np.clip(np.minimum(g, r) - b, 0.0, 120.0), 0.0)   # 橘光: 紅綠都比藍強。純紅的尾燈綠很弱，分數低
    full = np.zeros((ROWS, COLS), np.uint8)
    full[np.ix_(rows, cols)] = warm
    out = []
    for side in (self.left, self.right):
      m = side[cols]
      n = int(m.sum())
      if n < MIN_VISIBLE * int(side.sum()):
        out.append(None)
        continue
      p = warm[:, m].ravel()
      out.append(float(np.partition(p, -TOP_K)[-TOP_K:].mean()))
    return out[0], out[1], full


def flashes(hist) -> list[tuple[float, float, int, int]]:
  """hist: (時間, 亮度) 由舊到新。回傳每一下閃燈 (開始, 結束, 第幾筆開始, 第幾筆結束)，只留長度合理的"""
  if len(hist) < 5:
    return []
  y = np.array([h[1] for h in hist])
  if y.max() < MIN_LEVEL or y.max() - y.min() < MIN_CONTRAST:
    return []
  lo, hi = float(np.percentile(y, 15)), float(np.percentile(y, 93))
  if hi - lo < MIN_CONTRAST or hi < MIN_LEVEL or hi < MIN_RATIO * lo:
    return []
  up, down = lo + 0.55 * (hi - lo), lo + 0.4 * (hi - lo)
  runs, on, start = [], False, 0
  for i, val in enumerate(y):
    if not on and val > up:
      on, start = True, i
    elif on and val < down:
      on = False
      runs.append((start, i, True))
  if on:
    runs.append((start, len(y), False))     # 還亮著
  out = []
  for a, b, done in runs:
    t0 = hist[a][0]
    t1 = hist[b][0] if done else hist[-1][0]
    if ON_MIN <= t1 - t0 <= ON_MAX or (not done and 0.05 <= t1 - t0 <= ON_MAX):
      out.append((t0, t1, a, b))
  return out


def _cells(m: np.ndarray) -> np.ndarray:
  """合併成一格一格，再取 3x3 平均"""
  c = m.reshape(ROWS // CELL_R, CELL_R, COLS // CELL_C, CELL_C).mean((1, 3))
  c = c[:-2] + c[1:-1] + c[2:]
  return (c[:, :-2] + c[:, 1:-1] + c[:, 2:]) / 9.0


def spot(on: np.ndarray, off: np.ndarray, side: int) -> tuple[float, float, float, float]:
  """亮的圖減暗的圖: (這一側變亮最多的一塊亮了多少, 變暗最多的一塊暗了多少, 變亮那塊的左右位置 (左為正), 高度)"""
  diff = _cells(on.astype(np.float32) - off)
  half = diff.shape[1] // 2
  part = diff[:, :half] if side == LEFT else diff[:, half:]
  i = int(part.argmax())
  r, c = divmod(i, part.shape[1])
  top = float(part.flat[i])
  if side == RIGHT:
    c += half
  s = HALF_W - (c + 1.5) * CELL_C * 2 * HALF_W / COLS
  z = Z_HIGH - (r + 1.5) * CELL_R * (Z_HIGH - Z_LOW) / ROWS
  return top, float(-diff.min()), s, z


def spot_min(lum: float) -> float:
  return float(np.interp(lum, [LUM_NIGHT, LUM_DAY], [SPOT_NIGHT, SPOT_DAY]))


def _drift(hist: list, i: int, j: int, off: np.ndarray, side: int) -> float:
  """一下亮著的時候，亮的那一塊從頭到尾移動了多少 [m]。車燈固定在車身上，路燈和招牌會飄過去"""
  if j - i < 2:
    return 0.0
  _, _, s1, z1 = spot(hist[i][2], off, side)
  _, _, s2, z2 = spot(hist[j - 1][2], off, side)
  return math.hypot(s1 - s2, z1 - z2)


def blinking(hist: list, t: float, side: int, need: float = SPOT_NIGHT) -> dict | None:
  """最近兩下是不是同一盞方向燈。side: 看左燈還是右燈，hist: (時間, 亮度, 橘光小圖)，need: 至少要亮起來多少
  是的話回傳 first 前一下開始、last 最後一下開始、s 燈在車身上的左右位置，其餘是記錄用的數值"""
  fl = flashes(hist)
  if len(fl) < 2:
    return None
  a, b = fl[-2], fl[-1]
  if not PERIOD_MIN <= b[0] - a[0] <= PERIOD_MAX or b[0] - a[1] < OFF_MIN or t - b[0] > FRESH:
    return None
  def mean(i, j):
    return np.mean([hist[k][2] for k in range(i, j)], axis=0, dtype=np.float32)
  off = mean(a[3], b[2])
  p1, n1, s1, z1 = spot(mean(a[2], a[3]), off, side)
  p2, n2, s2, z2 = spot(mean(b[2], b[3]), off, side)
  if p1 > SPOT_CLEAN * (n1 + 1.0) and p2 > SPOT_CLEAN * (n2 + 1.0):    # 只有那一點在變、別處都沒動: 暗一點的燈也算
    need = min(need, SPOT_NIGHT / 2)
  if min(p1, p2) < max(need, SPOT_LIKE * max(p1, p2)) or p1 < SPOT_NEG * n1 + SPOT_ADD or p2 < SPOT_NEG * n2 + SPOT_ADD:
    return None
  if not all(SPOT_S[0] <= abs(s) <= SPOT_S[1] for s in (s1, s2)):
    return None
  if abs(s1 - s2) > SAME_SPOT or abs(z1 - z2) > SAME_HEIGHT:
    return None
  dr = max(_drift(hist, a[2], a[3], off, side), _drift(hist, b[2], b[3], off, side))
  z = (z1 + z2) / 2
  if dr > MAX_DRIFT or (z > HIGH_Z and min(p1, p2) < HIGH_P):
    return None
  return {"first": a[0], "last": b[0], "s": (s1 + s2) / 2, "q": [round(p1), round(p2), round(n1), round(n2), round(z, 2), round(dr, 2)]}


class Car:
  def __init__(self, tid: int, t: float):
    self.tid = tid
    self.t = self.t0 = t
    self.d = self.y = self.off = self.v = 0.0
    self.pos: deque = deque(maxlen=140)                       # (t, off, d) 最近 7 秒
    self.lamp = (deque(maxlen=50), deque(maxlen=50))          # 左燈、右燈: (t, 亮度, 橘光小圖)
    self.seen = [0, 0]                                        # 兩側各有幾筆看得到
    self.ep: dict | None = None
    self.in_done = False


class SideLampMonitor:
  def __init__(self, view: LampView, emit):
    self.view = view
    self.emit = emit
    self.last_t: float | None = None
    self.lum: float | None = None                             # 整張畫面的平均亮度，分辨白天晚上
    self.stat = {"cars": 0, "car_s": 0.0, "near": 0, "away": 0, "both": 0, "in": 0, "in_lamp": 0}
    self.reset()

  def reset(self) -> None:
    self.cars: dict[int, Car] = {}
    self.gone: list[Car] = []                                 # 剛從雷達消失的，等新編號接手，或等結案
    self.alert_t = [-1e9, -1e9]                               # 左右兩邊的紅框最近一次亮起的時間
    self.alert_on = [False, False]
    self.lane_change_t = -1e9

  # ---- 雷達 ----
  def update_radar(self, t: float, pts: list, lead_id: int = -1, alert=(False, False), lane_change: bool = False) -> None:
    """pts: (編號, 前方距離, 左右位置 (左為正，相對車身), 離行進路線中心 (左為正), 對方車速)"""
    if self.last_t is not None and not 0.0 <= t - self.last_t <= DATA_GAP:
      self.finish_all()
      self.reset()
    self.last_t = t
    if lane_change:
      self.lane_change_t = t
    for s in (LEFT, RIGHT):
      if alert[s] and not self.alert_on[s]:
        self.alert_t[s] = t
      self.alert_on[s] = bool(alert[s])

    now = set()
    for tid, d, y, off, v in pts:
      if not all(map(math.isfinite, (d, y, off, v))):
        continue
      c = self.cars.get(tid)
      if c is None:
        if v < MIN_V_NEW or not MIN_D <= d <= MAX_D or abs(off) > MAX_OFF:
          continue
        c = self._take_over(tid, t, d, y, v)
        if c is None:
          if abs(off) < MIN_OFF or len(self.cars) >= 3 * MAX_CARS:
            continue
          c = Car(tid, t)
          self.stat["cars"] += 1
        self.cars[tid] = c
      elif v < MIN_V_KEEP or not 0.0 < d <= MAX_D + 5.0 or abs(off) > MAX_OFF + 1.0:
        continue
      now.add(tid)
      c.t, c.d, c.y, c.off, c.v = t, d, y, off, v
      c.pos.append((t, off, d))
      self._check_in(c, t, tid == lead_id)
    for tid in [i for i in self.cars if i not in now]:
      c = self.cars.pop(tid)
      if c.ep is not None:                                    # 同一台車身上還有另一個雷達點: 交給它繼續看
        for o in self.cars.values():
          if o.ep is None and self._same_car(o, c):
            o.ep, c.ep = c.ep, None
            break
      self.gone.append(c)
    for c in list(self.gone):
      if t - c.t > HANDOVER_T:
        self.gone.remove(c)
        self._close(c, t)
    for c in self.cars.values():
      if c.ep is not None and t - c.ep["last"] > FLASH_END + (0.0 if c.in_done else WAIT_IN):
        self._close(c, t)

  def _take_over(self, tid: int, t: float, d: float, y: float, v: float) -> Car | None:
    best = None
    for c in self.gone:
      if abs(c.d - d) < HANDOVER_D and abs(c.y - y) < HANDOVER_Y and abs(c.v - v) < HANDOVER_V:
        if best is None or abs(c.d - d) < abs(best.d - d):
          best = c
    if best is not None:
      self.gone.remove(best)
      best.tid = tid
    return best

  # ---- 鏡頭 ----
  def update_frame(self, t: float, buf: np.ndarray) -> int:
    """t: 這張畫面的時間。回傳看了幾台車"""
    cars = sorted((c for c in self.cars.values() if MIN_OFF <= abs(c.off) <= MAX_OFF or c.ep is not None or (c.pos and max(abs(p[1]) for p in c.pos) > OUT_OFF)),
                  key=lambda c: c.d)[:MAX_CARS]
    n = 0
    lum = float(buf[:self.view.stride * self.view.h:1009].mean())
    self.lum = lum if self.lum is None else self.lum + 0.1 * (lum - self.lum)
    for c in cars:
      if not -0.2 <= t - c.t <= 0.3:
        continue
      n += 1
      self.stat["car_s"] += 0.1
      left, right, full = self.view.read(buf, c.d, c.y)
      for side, r in ((LEFT, left), (RIGHT, right)):
        h = c.lamp[side]
        if r is None:
          continue
        if h and not 0.0 < t - h[-1][0] < 0.5:
          h.clear()
        h.append((t, r, full))
        c.seen[side] += 1
      self._check_flash(c, t)
    return n

  def _check_flash(self, c: Car, t: float) -> None:
    found = [None, None]
    for side in (LEFT, RIGHT):
      h = [x for x in c.lamp[side] if t - x[0] <= WINDOW]
      if h and h[-1][0] == t:
        found[side] = blinking(h, t, side, spot_min(self.lum))
    for side in (LEFT, RIGHT):
      if found[side] is None:
        continue
      first, last, s = found[side]["first"], found[side]["last"], found[side]["s"]
      other = found[1 - side]
      both = other is not None and abs(other["last"] - last) < BOTH_DT
      if c.ep is None:
        if self._same_car_open(c, first) or self._closer_lamp(c, first, last, s):
          return
        self._drop_farther(c, first, last, s)
        c.ep = {"spot": s, "q": found[side]["q"],"first": first, "second": t, "start2": last, "last": last, "n": 2, "lamp": side, "both": both, "side": LEFT if c.off > 0 else RIGHT,
                "d": c.d, "off": c.off, "v": c.v, "min_off": abs(c.off), "in_t": None, "lead": False,
                "ser": [[x[0], x[1]] for x in list(c.lamp[side])[-SERIES:]]}
      else:
        e = c.ep
        if last > e["last"] + 0.3:
          if self._closer_lamp(c, first, last, s):            # 其實是比較近的那台車在閃
            c.ep = None
            return
          e["n"] += 1
          e["last"] = last
          e["both"] = e["both"] or both
          if side != e["lamp"]:
            e["both"] = e["both"] or both
            e["mix"] = True

  @staticmethod
  def _same_car(a: Car, b: Car) -> bool:
    return abs(a.d - b.d) < SAME_D and abs(a.y - b.y) < SAME_Y and abs(a.v - b.v) < SAME_V

  def _same_car_open(self, c: Car, first: float) -> bool:
    """同一台車身上的另一個雷達點已經記了同一次打燈"""
    for o in self.cars.values():
      if o is not c and o.ep is not None and self._same_car(o, c) and first - o.ep["last"] < FLASH_END:
        return True
    return False

  def _lamp_col(self, c: Car, s: float) -> float:
    return (c.y + s) / (c.d + RADAR_TO_CAMERA)                # 燈在畫面上的左右位置 (角度)

  def _same_lamp(self, c: Car, first: float, last: float, s: float, o: Car) -> bool:
    """兩台車同時閃、在畫面上又是同一個位置: 是比較近的那台車的燈，剛好擋在比較遠的那台前面"""
    e = o.ep
    if e is None or min(abs(a - b) for a in (e["last"], e["start2"]) for b in (first, last)) > 0.15:
      return False
    return abs(self._lamp_col(c, s) - self._lamp_col(o, e["spot"])) < 0.6 / (min(c.d, o.d) + RADAR_TO_CAMERA)

  def _closer_lamp(self, c: Car, first: float, last: float, s: float) -> bool:
    return any(o is not c and o.d <= c.d and self._same_lamp(c, first, last, s, o) for o in self.cars.values())

  def _drop_farther(self, c: Car, first: float, last: float, s: float) -> None:
    for o in self.cars.values():
      if o is not c and o.d > c.d and self._same_lamp(c, first, last, s, o):
        o.ep = None

  # ---- 結果 ----
  def _check_in(self, c: Car, t: float, is_lead: bool) -> None:
    e = c.ep
    if e is not None:
      e["min_off"] = min(e["min_off"], abs(c.off))
      e["lead"] = e["lead"] or (is_lead and abs(c.off) < IN_OFF)
    if abs(c.off) >= OUT_OFF:
      c.in_done = False
      return
    if c.in_done or abs(c.off) >= IN_OFF:
      return
    side = self._came_from(c, t)
    if side is None:
      return
    c.in_done = True
    if e is not None:
      e["in_t"] = t
      return
    if self._same_car_open(c, t) or any(o is not c and o.in_done and abs(o.d - c.d) < SAME_D and abs(o.v - c.v) < SAME_V for o in self.cars.values()):
      return
    self.stat["in"] += 1
    near = RIGHT if side == LEFT else LEFT
    h = list(c.lamp[near])[-SERIES:]
    self.emit({"type": "in_no_lamp", "ts": clock(), "side": "L" if side == LEFT else "R", "d": round(c.d, 1), "kph": round(c.v * 3.6),
               "seen": round(0.1 * sum(1 for x in c.lamp[near] if t - x[0] < 5.0), 1), "max": round(max((x[1] for x in h), default=0.0)),
               "own": t - self.lane_change_t < 3.0, "alert": round(t - self.alert_t[side], 1) if t - self.alert_t[side] < 5.0 else None,
               "ser": [round(x[1]) for x in h]})

  @staticmethod
  def _came_from(c: Car, t: float) -> int | None:
    """5 秒內、連續 0.25 秒以上在旁邊: 回傳從哪一邊來"""
    n = [0, 0]
    for p in c.pos:
      if t - p[0] <= 5.0 and abs(p[1]) >= OUT_OFF:
        n[LEFT if p[1] > 0 else RIGHT] += 1
    if max(n) < 5:
      return None
    return LEFT if n[LEFT] > n[RIGHT] else RIGHT

  def _close(self, c: Car, t: float) -> None:
    e, c.ep = c.ep, None
    if e is None:
      return
    side = e["side"]
    near = RIGHT if side == LEFT else LEFT                    # 左邊的車，靠我們這邊的是右燈
    kind = "both" if e["both"] else "near" if e["lamp"] == near else "away"
    self.stat[kind] += 1
    if e["in_t"] is not None:
      self.stat["in"] += 1
      self.stat["in_lamp"] += kind != "away"
    al = self.alert_t[side]
    self.emit({"type": "lamp", "ts": clock(t - e["first"]), "side": "L" if side == LEFT else "R", "lamp": kind, "n": e["n"],
               "d": round(e["d"], 1), "off": round(e["off"], 1), "kph": round(e["v"] * 3.6),
               "ok": round(e["second"] - e["first"], 1), "dur": round(e["last"] - e["first"], 1),
               "in": round(e["in_t"] - e["first"], 1) if e["in_t"] is not None else None, "min_off": round(e["min_off"], 1), "lead": e["lead"],
               "alert": round(al - e["first"], 1) if -3.0 < al - e["first"] < 15.0 else None,
               "q": e["q"], "own": -2.0 < self.lane_change_t - e["first"] < 12.0,
               "ser": [round(x[1]) for x in e["ser"]]})

  def finish_all(self) -> None:
    for c in list(self.cars.values()) + self.gone:
      self._close(c, self.last_t if self.last_t is not None else c.t)
    self.cars, self.gone = {}, []


# ---- 記錄頁 ----
LEGEND = ("欄位: lamp = 看到對方打燈。ts 第一下閃燈的時間；side 對方在我的左邊 L 或右邊 R；lamp 燈的位置 near 靠我這側 (往我這邊切)、away 另一側、both 雙黃燈；"
          "n 看到幾下；d/off/kph 當時前方距離、離行進路線中心、對方時速；ok 第一下之後幾秒確認 (第二下)；dur 打了多久；in 第一下之後幾秒進到我的車道 (null 沒進來)、"
          "min_off 最靠近中心幾公尺、lead 有沒有成為前車；alert 第一下之後幾秒紅框亮起 (負的 = 紅框比較早，null 沒亮)；own 我自己在變換車道；"
          "q = [第一下、第二下亮起的程度, 別處變暗的程度 x2, 燈的高度, 飄移]。in_no_lamp = 對方進到我的車道但沒看到打燈: seen 那 5 秒內看得到燈的秒數、max 最亮多少。"
          "ser = 每 0.1 秒的亮度")


def report_lines(path: str | None = None, status: list[dict] | None = None, limit: int = 60) -> list[str]:
  ev = read_lamps(path)
  lamp = [e for e in ev if e.get("type") == "lamp"]
  near = [e for e in lamp if e.get("lamp") == "near"]
  came = [e for e in near if e.get("in") is not None and not e.get("own")]
  none = [e for e in ev if e.get("type") == "in_no_lamp" and not e.get("own")]
  early = sorted(e["alert"] - e.get("ok", 0) for e in near if isinstance(e.get("alert"), (int, float)))
  out = ["(這一段是給 Claude 對照行車影像用的，不用看。只在背景記錄，不會提醒，也沒有控制車子)",
         f"往我這邊打燈 {len(near)} 次，其中之後切進來 {len(came)} 次；往另一邊 {sum(1 for e in lamp if e.get('lamp') == 'away')} 次、"
         f"雙黃燈 {sum(1 for e in lamp if e.get('lamp') == 'both')} 次；切進來但沒看到打燈 {len(none)} 次"]
  if early:
    out.append(f"有亮紅框的 {len(early)} 次裡，方向燈 (看到兩下) 比紅框早: 中間值 {early[len(early) // 2]:.1f} 秒")
  for d in reversed(status or []):
    st = d.get("stat") or {}
    out.append(f"執行狀況 {d.get('start', '')} 起 {d.get('min', 0)} 分鐘: 看了 {d.get('frames', 0)} 張、每張 {d.get('ms', 0)} 毫秒 (最久 {d.get('ms_max', 0)})、"
               f"鏡頭中斷 {d.get('lost', 0)} 次、追過 {st.get('cars', 0)} 台共 {st.get('car_s', 0)} 秒" + (f"、已停用: {d['off']}" if d.get("off") else ""))
  if not ev:
    return out + ["(還沒有記錄)"]
  return out + [LEGEND] + [json.dumps(e, ensure_ascii=False, separators=(",", ":")) for e in ev[-limit:]]
