"""
隔壁車方向燈背景試判斷 (T.O.P)

駕駛模型不會回報別台車的方向燈。這裡用雷達知道隔壁車在哪裡，再到行車鏡頭的畫面裡看那台車的左右尾燈，
有沒有規律地閃橘燈 (法規每分鐘 60 到 120 下)。連續看到兩下，而且兩下在車身上的同一個位置，才算方向燈。

雷達的左右讀數會晃，所以先用畫面把那台車對準 (Car.yt)，每一張小圖才會停在車身上的同一個地方；
再把小圖分成許多小格，每一格和「自己平常的樣子」比，太陽照亮的車身、旁邊的黃色計程車都不會干擾。
塞車時一張小圖裡常常有好幾台車，看到燈以後先和雷達上的每一台車比位置，是別台車的就不算在這台身上 (_owner)。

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
MIN_D, MAX_D = 2.0, 30.0   # [m] 雷達距離。更遠的燈太小，常常分不出是哪一台車的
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
HALF_W = 1.7               # [m] 車子左右各這麼寬
Z_LOW, Z_HIGH = 0.45, 1.75 # [m] 離地高度
STEP_S, STEP_Z = 2 * HALF_W / (COLS - 1), (Z_HIGH - Z_LOW) / (ROWS - 1)   # [m] 一點的寬、高
MIN_VISIBLE = 0.6          # 那一側的取樣點至少這麼多比例在畫面裡，才算看得到
# 對準車子: 在上一張的位置附近找最像的地方
PAD_C, PAD_R = 10, 6       # 左右、上下多取這麼多點來找 (約 48 公分、20 公分)
MIN_MATCH = 0.45           # 相似度低於這個: 這一張不移動；連續 MAX_LOST 張就是跟丟了，從雷達的位置重來
MAX_LOST = 3
MIN_TEXTURE = 60.0         # 明暗變化太少的小圖 (整片黑) 沒辦法對準，不移動
MAX_AWAY, MAX_AWAY_Z = 0.8, 0.45   # [m] 畫面對到的位置和雷達 (平均) 差這麼多、高低修正太多: 對到別的東西，重來
KEEP_REF = 0.7             # 參考圖每次留下這麼多比例
CORE_C, CORE_R = 8, 2      # 對準只用車身中間: 左右各去掉、上面去掉這麼多格 (2x2 點一格)，外圍常常是背景
PULL = 0.05                # 離雷達的平均位置每 0.5 公尺，相似度扣這麼多 (平方增加)，才不會被背景帶走

# ***** 怎樣算閃燈 *****
WINDOW = 2.4               # [s] 看最近這麼長
ON_MIN, ON_MAX = 0.12, 0.75        # [s] 一下亮多久
OFF_MIN = 0.12             # [s] 兩下之間至少暗多久
PERIOD_MIN, PERIOD_MAX = 0.45, 1.05  # [s] 兩下開始的間隔
FRESH = 0.6                # [s] 第二下要是剛剛才亮的
CELL_C, CELL_R = 3, 4      # 小圖合併成大約 14 x 13 公分一格，再取 3x3 格平均 (約 40 公分見方)
N_SPOTS = 4                # 每一側看變化最大的這麼多處
SPOT_DAY, SPOT_NIGHT = 2.0, 9.0    # 那一處要亮起來這麼多。白天燈看起來小又淡，晚上很亮但雜光也多
LUM_NIGHT, LUM_DAY = 45.0, 80.0    # 整張畫面的平均亮度: 低於前者算晚上，高於後者算白天，中間按比例
SPOT_NEG, SPOT_ADD = 2.5, 1.5      # 而且要超過「別處變暗的程度 x 2.5 + 1.5」(背景晃動時，變亮和變暗的地方會差不多)
SPOT_CLEAN = 5.0           # 超過「別處變化」這麼多倍，算非常乾淨，晚上的門檻減半
SPOT_LIKE = 0.3            # 兩下亮起來的程度要相近
MIN_SEP = 2.5              # 亮和暗的差別要是「亮的時候、暗的時候各自抖動」的這麼多倍
MAX_WIDE = 6               # 格。白天一盞燈亮起來大約 3 到 5 格寬，陽光掃過整台車會更寬 (晚上燈的光暈本來就大，不看)
MAX_DRIFT = 0.45           # [m] 一下亮著的時候，位置最多移動這麼多 (路燈、招牌會飄過去)
HIGH_Z, HIGH_P = 1.33, 25.0  # 比這個還高的位置 (大客車、貨車，也是遠方路燈會出現的地方)，要更亮才算
SAME_SPOT = 0.5            # [m] 兩下亮的位置在車身上最多差這麼多
SAME_HEIGHT = 0.32         # [m] 高度也一樣

# ***** 是誰的燈 *****
SPOT_S = (0.2, 1.45)       # [m] 燈離那台車的正中間這麼遠
BODY = 1.15                # [m] 比較近的車，左右這個範圍內會擋住後面的東西: 看到的燈是它的
LAMP_S = 0.72              # [m] 一般車的燈離正中間大約這麼遠
OTHER = 0.2                # [m] 另一台車的燈位置比這台更合理、超過這麼多，就是另一台的
SMOOTH = 0.1               # 其他車的左右位置每次更新這麼多比例 (雷達讀數會在車尾左右跳)

# ***** 記錄 *****
FLASH_END = 1.6            # [s] 這麼久沒有再閃，算打完
WAIT_IN = 6.0              # [s] 打完以後，再等這麼久看它有沒有切進來
BOTH_DT, BOTH_S, BOTH_P = 0.2, 0.9, 0.4   # 左右兩盞燈同時閃 (差這麼多秒以內)、相隔這麼多公尺、亮度相近: 雙黃燈

OWN_T = 4.0                # [s] 我自己這麼久之內換過車道、轉過彎，「進到我的車道」不算是對方切進來
OWN_OFF = 0.9              # [m] 我離車道中央這麼遠: 正在跨線
OWN_PROB, OWN_WIDTH = 0.3, (2.4, 4.6)   # 車道線要看得到、車道寬要合理
OWN_TURN = 0.12            # [rad/s] 車身轉得比這個快: 路口轉彎、匝道 (約每秒 7 度)
SLOW_IN = 2.8              # [m/s] 對方慢於這個車速進來又沒有亮紅框 (停車場、路口停等) 不記

SERIES = 24                # 每一行附上最近這麼多筆亮度 (10 Hz)，用來事後檢查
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


def own_move(changing: bool, lane: tuple | None, yaw_rate: float) -> bool:
  """我自己是不是正在變換車道或轉彎。lane: (左線位置, 右線位置 (右為正), 左線可信度, 右線可信度)
  只看模型，不讀車子的方向燈訊號 (那個訊息已經有太多程式在讀)"""
  if changing or abs(yaw_rate) > OWN_TURN:
    return True
  if lane is None or not all(map(math.isfinite, lane)) or min(lane[2:]) < OWN_PROB:
    return False
  return OWN_WIDTH[0] < lane[1] - lane[0] < OWN_WIDTH[1] and abs(lane[0] + lane[1]) / 2 > OWN_OFF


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
    self.s = HALF_W + STEP_S * (PAD_C - np.arange(COLS + 2 * PAD_C, dtype=np.float32))    # 相對車子正中間的左右位置，左為正
    self.z = Z_HIGH + STEP_Z * (PAD_R - np.arange(ROWS + 2 * PAD_R, dtype=np.float32))

  def set_calib(self, pitch: float, yaw: float, cam_height: float = 1.22) -> None:
    self.cx = self.w / 2 + self.f * math.tan(yaw)
    self.cy = self.h / 2 - self.f * math.tan(pitch)
    self.cam_h = cam_height

  def look(self, buf: np.ndarray, d: float, y: float, dz: float, ref: np.ndarray | None, y_radar: float) -> tuple | None:
    """在 (前方 d, 左右 y, 高低修正 dz) 附近找和 ref 最像的位置，y_radar 是雷達的平均左右位置
    回傳 (橘光小圖 (一格一格), 左右修正, 高低修正, 相似度, 這次的明暗小圖, 左側看得到嗎, 右側看得到嗎)，不在畫面裡就是 None"""
    dist = d + RADAR_TO_CAMERA
    u = (self.cx - self.f * (y + self.s) / dist).astype(np.int32)
    v = (self.cy + self.f * (self.cam_h - self.z - dz) / dist).astype(np.int32)
    ok_u = (u >= 0) & (u < self.w)
    if ok_u[PAD_C:-PAD_C].mean() < 0.3 or ((v >= 0) & (v < self.h)).mean() < MIN_VISIBLE:
      return None
    u, v = np.clip(u, 0, self.w - 1), np.clip(v, 0, self.h - 1)
    lum = buf[v[:, None] * self.stride + u].astype(np.float32)
    small = lum.reshape(ROWS // 2 + PAD_R, 2, COLS // 2 + PAD_C, 2).mean((1, 3))
    dc = dr = 0
    match = 1.0
    if ref is not None:
      dr, dc, match = _align(small, ref, y - y_radar)
      if match < MIN_MATCH:
        dr = dc = 0
    a, b = PAD_R + dr, PAD_C + dc
    u, v, ok_u, lum = u[b:b + COLS], v[a:a + ROWS], ok_u[b:b + COLS], lum[a:a + ROWS, b:b + COLS]
    now = lum.reshape(ROWS // 2, 2, COLS // 2, 2).mean((1, 3))[CORE_R:, CORE_C:-CORE_C]
    ci = self.uv + (v[:, None] >> 1) * self.stride + (u >> 1) * 2
    cb = buf[ci].astype(np.float32) - 128.0
    cr = buf[ci + 1].astype(np.float32) - 128.0
    red = np.minimum(lum + 1.402 * cr, 255.0)
    green = np.minimum(lum - 0.344 * cb - 0.714 * cr, 255.0)
    blue = np.maximum(lum + 1.772 * cb, 0.0)
    # 橘光: 紅綠都比藍強。純紅的尾燈綠很弱，分數低。太暗的地方顏色不準，漸漸不算
    warm = np.clip(np.minimum(green, red) - blue, 0.0, 120.0) * np.clip((red - 90.0) / 40.0, 0.0, 1.0) * ok_u
    half = COLS // 2
    return _cells(warm), -dc * STEP_S, -dr * STEP_Z, match, now, bool(ok_u[:half].mean() >= MIN_VISIBLE), bool(ok_u[half:].mean() >= MIN_VISIBLE)


def _unit(m: np.ndarray) -> np.ndarray | None:
  m = m - m.mean()
  n = float(np.sqrt((m * m).sum()))
  return m / n if n > MIN_TEXTURE else None


def _align(small: np.ndarray, ref: np.ndarray, away: float) -> tuple[int, int, float]:
  """small 裡哪個位置和 ref 最像: 回傳 (往下幾點, 往右幾點, 相似度)，單位是原本的取樣點。away: 目前的位置在雷達左邊幾公尺"""
  r = _unit(ref)
  if r is None:
    return 0, 0, 1.0
  h, w = ref.shape
  win = np.lib.stride_tricks.sliding_window_view(small[CORE_R:, CORE_C:-CORE_C], (h, w))
  flat = win.reshape(win.shape[0] * win.shape[1], h * w)
  norm = np.sqrt(np.maximum(np.einsum("ij,ij->i", flat, flat) - h * w * flat.mean(1) ** 2, 1.0))
  m = ((flat @ r.ravel()) / norm).reshape(win.shape[:2])
  right = 2 * np.arange(m.shape[1]) - PAD_C                   # 往右幾點
  m = m - PULL * ((away - right * STEP_S) / 0.5) ** 2
  i, j = divmod(int(m.argmax()), m.shape[1])
  best = float(m[i, j])

  def peak(a, b, c):                                          # 相鄰三個值的頂點，抓到半格
    k = a - 2 * b + c
    return 0.5 * (a - c) / k if k < -1e-6 else 0.0
  di = peak(m[i - 1, j], m[i, j], m[i + 1, j]) if 0 < i < m.shape[0] - 1 else 0.0
  dj = peak(m[i, j - 1], m[i, j], m[i, j + 1]) if 0 < j < m.shape[1] - 1 else 0.0
  return (int(np.clip(round(2 * (i + di)) - PAD_R, -PAD_R, PAD_R)), int(np.clip(round(2 * (j + dj)) - PAD_C, -PAD_C, PAD_C)), best)


def _cells(m: np.ndarray) -> np.ndarray:
  """合併成一格一格，再取 3x3 平均"""
  c = m.reshape(ROWS // CELL_R, CELL_R, COLS // CELL_C, CELL_C).mean((1, 3))
  c = c[:-2] + c[1:-1] + c[2:]
  return (c[:, :-2] + c[:, 1:-1] + c[:, 2:]) / 9.0


GRID_R, GRID_C = ROWS // CELL_R - 2, COLS // CELL_C - 2
HALF_C = GRID_C // 2


def flashes(ts: np.ndarray, y: np.ndarray, need: float) -> list[tuple[float, float, int, int]]:
  """ts 時間、y 亮度，由舊到新。回傳每一下閃燈 (開始, 結束, 第幾筆開始, 第幾筆結束)，只留長度合理的"""
  if len(y) < 5:
    return []
  o = np.sort(y)
  lo, hi = float(o[int(0.15 * (len(o) - 1))]), float(o[int(round(0.93 * (len(o) - 1)))])
  if hi - lo < need:
    return []
  up, down = lo + 0.55 * (hi - lo), lo + 0.4 * (hi - lo)
  runs, on, start = [], False, 0
  for i, val in enumerate(y.tolist()):
    if not on and val > up:
      on, start = True, i
    elif on and val < down:
      on = False
      runs.append((start, i, True))
  if on:
    runs.append((start, len(y), False))     # 還亮著
  out = []
  for a, b, done in runs:
    t0 = float(ts[a])
    t1 = float(ts[b]) if done else float(ts[-1])
    if ON_MIN <= t1 - t0 <= ON_MAX or (not done and 0.05 <= t1 - t0 <= ON_MAX):
      out.append((t0, t1, a, b))
  return out


def _place(r: int, c: int) -> tuple[float, float]:
  """第幾列第幾格 -> (左右位置 (左為正), 高度)"""
  return HALF_W - (c + 1.5) * CELL_C * STEP_S, Z_HIGH - (r + 1.5) * CELL_R * STEP_Z


def spot(diff: np.ndarray, r: int, c: int) -> tuple[float, float, float, float]:
  """亮的圖減暗的圖，在 (r, c) 附近: (亮了多少, 別處變暗最多的一塊暗了多少, 左右位置, 高度)"""
  r0, c0 = max(0, r - 2), max(0, c - 2)
  part = diff[r0:r + 3, c0:c + 3]
  i, j = divmod(int(part.argmax()), part.shape[1])
  s, z = _place(r0 + i, c0 + j)
  return float(part[i, j]), float(-diff.min()), s, z


def spot_min(lum: float) -> float:
  return float(np.interp(lum, [LUM_NIGHT, LUM_DAY], [SPOT_NIGHT, SPOT_DAY]))


def _drift(maps: np.ndarray, i: int, j: int, off: np.ndarray, r: int, c: int) -> float:
  """一下亮著的時候，亮的那一塊從頭到尾移動了多少 [m]。車燈固定在車身上，路燈和招牌會飄過去"""
  if j - i < 2:
    return 0.0
  _, _, s1, z1 = spot(maps[i] - off, r, c)
  _, _, s2, z2 = spot(maps[j - 1] - off, r, c)
  return math.hypot(s1 - s2, z1 - z2)


def _check(ts: np.ndarray, maps: np.ndarray, t: float, r: int, c: int, need: float) -> dict | None:
  """(r, c) 這一格最近兩下是不是同一盞方向燈"""
  y = maps[:, r, c]
  fl = flashes(ts, y, 0.5 * need)
  if len(fl) < 2:
    return None
  a, b = fl[-2], fl[-1]
  if not PERIOD_MIN <= b[0] - a[0] <= PERIOD_MAX or b[0] - a[1] < OFF_MIN or t - b[0] > FRESH:
    return None
  on1, on2, off = maps[a[2]:a[3]], maps[b[2]:b[3]], maps[a[3]:b[2]]
  off_m = off.mean(0)
  p1, n1, s1, z1 = spot(on1.mean(0) - off_m, r, c)
  p2, n2, s2, z2 = spot(on2.mean(0) - off_m, r, c)
  day = need < (SPOT_DAY + SPOT_NIGHT) / 2
  if p1 > SPOT_CLEAN * (n1 + 1.0) and p2 > SPOT_CLEAN * (n2 + 1.0):    # 只有那一點在變、別處都沒動: 暗一點的燈也算
    need = min(need, SPOT_NIGHT / 2)
  if min(p1, p2) < max(need, SPOT_LIKE * max(p1, p2)) or p1 < SPOT_NEG * n1 + SPOT_ADD or p2 < SPOT_NEG * n2 + SPOT_ADD:
    return None
  if abs(s1 - s2) > SAME_SPOT or abs(z1 - z2) > SAME_HEIGHT:
    return None
  y_off = y[a[3]:b[2]]
  sep = min(p1, p2) / (0.3 + float(y_off.std()) + 0.5 * float(np.concatenate([y[a[2]:a[3]], y[b[2]:b[3]]]).std()))
  dr = max(_drift(maps, a[2], a[3], off_m, r, c), _drift(maps, b[2], b[3], off_m, r, c))
  z = (z1 + z2) / 2
  wide = int((((on1.mean(0) + on2.mean(0)) / 2 - off_m).max(0) > 0.5 * min(p1, p2)).sum())    # 亮起來的地方有幾格寬
  if sep < MIN_SEP or dr > MAX_DRIFT or (day and wide > MAX_WIDE) or (z > HIGH_Z and min(p1, p2) < HIGH_P):
    return None
  return {"first": a[0], "last": b[0], "s": (s1 + s2) / 2, "z": z, "p": min(p1, p2), "cell": (r, c),
          "q": [round(p1), round(p2), round(n1), round(n2), round(z, 2), round(dr, 2), round(sep, 1), wide]}


def blinking(ts: np.ndarray, maps: np.ndarray, t: float, need: float = SPOT_NIGHT) -> list[dict]:
  """這台車的小圖裡有沒有在閃的燈 (左半、右半各最多一盞)。ts: 時間，maps: (第幾張, 列, 格) 的橘光，need: 至少要亮起來多少"""
  if len(ts) < 6:
    return []
  o = np.sort(maps, axis=0)
  n = len(o) - 1
  amp = o[int(round(0.93 * n))] - o[int(0.15 * n)]
  out = []
  for c0 in (0, HALF_C):
    part = amp[:, c0:c0 + HALF_C].copy()
    best = None
    for _ in range(N_SPOTS):
      r, c = divmod(int(part.argmax()), HALF_C)
      if part[r, c] < 0.5 * need:
        break
      f = _check(ts, maps, t, r, c0 + c, need)
      if f is not None and (best is None or f["p"] > best["p"]):
        best = f
      part[max(0, r - 1):r + 2, max(0, c - 1):c + 2] = 0.0
    if best is not None:
      out.append(best)
  return out


class Car:
  def __init__(self, tid: int, t: float):
    self.tid = tid
    self.t = self.t0 = t
    self.d = self.y = self.off = self.v = 0.0
    self.pos: deque = deque(maxlen=140)                       # (t, off, d) 最近 7 秒
    self.ylog: deque = deque(maxlen=20)                       # 雷達的左右讀數，最近 1 秒
    self.yt = 0.0                                             # 畫面對準後的左右位置
    self.zt = 0.0                                             # 高低修正 (車子點頭、路面起伏)
    self.ref: np.ndarray | None = None                        # 對準用的參考圖
    self.lost = 0                                             # 連續幾張對不準
    self.maps: deque = deque(maxlen=32)                       # (t, 橘光小圖, 左側看得到嗎, 右側看得到嗎)
    self.ys: deque = deque(maxlen=20)                         # 最近雷達位置和畫面位置的差，平均後就是車子正中間
    self.ep: dict | None = None
    self.in_done = False

  def radar_y(self) -> float:
    """最近 1 秒雷達的平均左右位置"""
    p = list(self.ylog)
    return sum(p) / len(p) if p else self.y

  def mid(self) -> float:
    """車子正中間的左右位置: 雷達的讀數會在車尾左右跳，取平均"""
    return self.yt + sum(self.ys) / len(self.ys) if self.ys else self.y


class SideLampMonitor:
  def __init__(self, view: LampView, emit):
    self.view = view
    self.emit = emit
    self.last_t: float | None = None
    self.lum: float | None = None                             # 整張畫面的平均亮度，分辨白天晚上
    self.stat = {"cars": 0, "car_s": 0.0, "near": 0, "away": 0, "both": 0, "in": 0, "in_lamp": 0, "own": 0}
    self.pts: list = []                                       # 雷達上所有的車 (包含沒在看的)
    self.reset()

  def reset(self) -> None:
    self.cars: dict[int, Car] = {}
    self.avg_y: dict[int, float] = {}                         # 雷達上每一台車平均後的左右位置
    self.gone: list[Car] = []                                 # 剛從雷達消失的，等新編號接手，或等結案
    self.alert_t = [-1e9, -1e9]                               # 左右兩邊的紅框最近一次亮起的時間
    self.alert_on = [False, False]
    self.own_t = -1e9                                         # 我自己最近一次變換車道或轉彎

  # ---- 雷達 ----
  def update_radar(self, t: float, pts: list, lead_id: int = -1, alert=(False, False), own: bool = False) -> None:
    """pts: (編號, 前方距離, 左右位置 (左為正，相對車身), 離行進路線中心 (左為正), 對方車速)。own: 我自己正在變換車道或轉彎"""
    if self.last_t is not None and not 0.0 <= t - self.last_t <= DATA_GAP:
      self.finish_all()
      self.reset()
    self.last_t = t
    if own:
      self.own_t = t
    self.pts = [p for p in pts if all(map(math.isfinite, p[1:]))]
    self.avg_y = {p[0]: self.avg_y.get(p[0], p[2]) + SMOOTH * (p[2] - self.avg_y.get(p[0], p[2])) for p in self.pts}
    for s in (LEFT, RIGHT):
      if alert[s] and not self.alert_on[s]:
        self.alert_t[s] = t
      self.alert_on[s] = bool(alert[s])

    now = set()
    for tid, d, y, off, v in self.pts:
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
      c.ylog.append(y)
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
      if self._follow(c, t, buf):
        self._check_flash(c, t)
    return n

  def _follow(self, c: Car, t: float, buf: np.ndarray) -> bool:
    """用畫面對準這台車，存一張橘光小圖"""
    if c.maps and not 0.0 < t - c.maps[-1][0] < 0.5:
      self._restart(c)
    if c.ref is None:
      c.yt, c.zt = c.y, 0.0
    r = self.view.look(buf, c.d, c.yt, c.zt, c.ref, c.radar_y())
    if r is None:
      self._restart(c)
      return False
    cells, dy, dz, match, now, see_l, see_r = r
    c.lost = c.lost + 1 if match < MIN_MATCH else 0
    c.yt += dy
    c.zt += dz
    c.ys.append(c.y - c.yt)
    if c.lost >= MAX_LOST or abs(c.mid() - c.yt) > MAX_AWAY or abs(c.zt) > MAX_AWAY_Z:
      self._restart(c)                                        # 下一張從雷達的位置重來
      return False
    c.ref = now if c.ref is None or c.lost else KEEP_REF * c.ref + (1.0 - KEEP_REF) * now
    c.maps.append((t, cells, see_l, see_r))
    return True

  @staticmethod
  def _restart(c: Car) -> None:
    c.ref = None
    c.lost = 0
    c.maps.clear()
    c.ys.clear()

  def _check_flash(self, c: Car, t: float) -> None:
    m = [x for x in c.maps if t - x[0] <= WINDOW]
    found: list[dict | None] = [None, None]
    mid = c.mid() - c.yt                                      # 車子正中間在小圖裡的位置
    for f in blinking(np.array([x[0] for x in m]), np.array([x[1] for x in m]), t, spot_min(self.lum)):
      s = f["s"] - mid
      side = LEFT if s > 0 else RIGHT
      if SPOT_S[0] <= abs(s) <= SPOT_S[1] and self._owner(c, s, f["z"]) and (found[side] is None or f["p"] > found[side]["p"]):
        found[side] = {**f, "s": s}
    l, r = found
    both = l is not None and r is not None and abs(l["last"] - r["last"]) < BOTH_DT and l["s"] - r["s"] > BOTH_S and min(l["p"], r["p"]) > BOTH_P * max(l["p"], r["p"])
    if l is not None and r is not None and not both:          # 只有一邊是真的在閃，另一邊是它的光暈
      found[LEFT if l["p"] < r["p"] else RIGHT] = None
    for side in (LEFT, RIGHT):
      f = found[side]
      if f is None:
        continue
      first, last, s = f["first"], f["last"], f["s"]
      e = c.ep
      if e is not None and last <= e["last"] + 0.3:           # 同一下
        continue
      if self._closer_lamp(c, first, last, s):                # 其實是比較近的那台車在閃
        c.ep = None
        return
      if e is not None and side != e["lamp"] and not both:    # 換另一邊打燈: 前一次先結案
        self._close(c, t)
        e = None
      if e is None:
        if self._same_car_open(c, first):
          return
        self._drop_farther(c, first, last, s)
        r0, c0 = f["cell"]
        c.ep = {"spot": s, "q": f["q"], "first": first, "second": t, "start2": last, "last": last, "n": 2, "lamp": side, "both": 2 * both,
                "side": LEFT if c.off > 0 else RIGHT,
                "d": c.d, "off": c.off, "v": c.v, "min_off": abs(c.off), "in_t": None, "lead": False,
                "ser": [float(x[1][r0, c0]) for x in list(c.maps)[-SERIES:]]}
      else:
        e["n"] += 1
        e["last"] = last
        e["both"] += both

  def _owner(self, c: Car, s: float, z: float) -> bool:
    """這盞燈是不是 c 的。同一個方向上可能有好幾台車: 比較近的車會擋住後面的，左右對不上的是別台車的"""
    col, up = self._lamp_col(c, s), (z - self.view.cam_h) / (c.d + RADAR_TO_CAMERA)
    mine = abs(abs(s) - LAMP_S)
    for tid, d, y, _, v in self.pts:
      if tid == c.tid or (abs(d - c.d) < SAME_D and abs(y - c.y) < SAME_Y and abs(v - c.v) < SAME_V):
        continue
      dist = d + RADAR_TO_CAMERA
      so, zo = abs(col * dist - self.avg_y.get(tid, y)), self.view.cam_h + up * dist
      if not Z_LOW - 0.1 <= zo <= Z_HIGH + 0.6:
        continue
      if d < c.d - 1.0 and so < BODY:
        return False
      if so <= SPOT_S[1] and abs(so - LAMP_S) < mine - OTHER:
        return False
    return True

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
    return (c.mid() + s) / (c.d + RADAR_TO_CAMERA)            # 燈在畫面上的左右位置 (角度)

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
    alert = t - self.alert_t[side] < 5.0
    if t - self.own_t < OWN_T or (c.v < SLOW_IN and not alert):
      self.stat["own"] += 1
      return
    self.stat["in"] += 1
    look = [x for x in c.maps if t - x[0] < 5.0 and x[3 if side == LEFT else 2]]    # 靠我們這側的燈看得到的
    self.emit({"type": "in_no_lamp", "ts": clock(), "side": "L" if side == LEFT else "R", "d": round(c.d, 1), "kph": round(c.v * 3.6),
               "seen": round(0.1 * len(look), 1), "alert": round(t - self.alert_t[side], 1) if alert else None})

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
    kind = "both" if e["both"] >= 0.6 * e["n"] else "near" if e["lamp"] == near else "away"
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
               "s": round(e["spot"], 2), "q": e["q"], "own": -2.0 < self.own_t - e["first"] < 12.0,
               "ser": [round(x) for x in e["ser"]]})

  def finish_all(self) -> None:
    for c in list(self.cars.values()) + self.gone:
      self._close(c, self.last_t if self.last_t is not None else c.t)
    self.cars, self.gone = {}, []


# ---- 記錄頁 ----
LEGEND = ("欄位: lamp = 看到對方打燈。ts 第一下閃燈的時間；side 對方在我的左邊 L 或右邊 R；lamp 燈的位置 near 靠我這側 (往我這邊切)、away 另一側、both 雙黃燈；"
          "n 看到幾下；d/off/kph 當時前方距離、離行進路線中心、對方時速；ok 第一下之後幾秒確認 (第二下)；dur 打了多久；in 第一下之後幾秒進到我的車道 (沒寫 = 沒進來)、"
          "min_off 最靠近中心幾公尺、lead 成為前車；alert 第一下之後幾秒紅框亮起 (負的 = 紅框比較早，沒寫 = 沒亮)；own 我自己在變換車道或轉彎；s 燈離車子正中間幾公尺；"
          "q = [第一下、第二下亮起的程度, 別處變暗的程度 x2, 燈的高度, 飄移, 乾淨程度, 幾格寬]；ser = 每 0.1 秒的亮度。"
          "in_no_lamp = 對方進到我的車道但沒看到打燈 (我自己變換車道、轉彎、停車場不算): seen 那 5 秒內看得到燈的秒數")
MIN_TRIP = 3.0             # [分] 比這個短的不算一趟
MAX_REPORT = 240           # 一趟最多列這麼多筆


def _counts(ev: list[dict]) -> str:
  lamp = [e for e in ev if e.get("type") == "lamp"]
  near = [e for e in lamp if e.get("lamp") == "near"]
  came = [e for e in near if e.get("in") is not None and not e.get("own")]
  none = [e for e in ev if e.get("type") == "in_no_lamp" and not e.get("own")]
  early = sorted(e["alert"] - e.get("ok", 0) for e in near if isinstance(e.get("alert"), (int, float)))
  out = (f"往我這邊打燈 {len(near)} 次，其中之後切進來 {len(came)} 次；往另一邊 {sum(1 for e in lamp if e.get('lamp') == 'away')} 次、"
         f"雙黃燈 {sum(1 for e in lamp if e.get('lamp') == 'both')} 次；切進來但沒看到打燈 {len(none)} 次")
  if early:
    out += f"；有亮紅框的 {len(early)} 次裡，方向燈 (看到兩下) 比紅框早: 中間值 {early[len(early) // 2]:.1f} 秒"
  return out


def _line(e: dict) -> str:
  """一筆寫短一點，整趟才列得下: 省略日期、沒有的項目"""
  d = {k: v for k, v in e.items() if v is not None and v is not False and k != "ser"}
  if isinstance(d.get("ts"), str):
    d["ts"] = d["ts"][11:]
  if e.get("lamp") == "near" and isinstance(e.get("ser"), list):    # 往我這邊打的才需要事後細看
    d["ser"] = " ".join(map(str, e["ser"]))
  return json.dumps(d, ensure_ascii=False, separators=(",", ":"))


def report_lines(path: str | None = None, status: list[dict] | None = None, limit: int = MAX_REPORT) -> list[str]:
  """最近一趟全部列出來，更早的只列次數"""
  ev = read_lamps(path)
  trips = [d for d in status or [] if isinstance(d.get("start"), str)]
  out = ["(這一段是給 Claude 對照行車影像用的，不用看。只在背景記錄，不會提醒，也沒有控制車子)"]
  for d in reversed(status or []):
    st = d.get("stat") if isinstance(d.get("stat"), dict) else {}
    out.append(f"執行狀況 {d.get('start', '')} 起 {d.get('min', 0)} 分鐘: 看了 {d.get('frames', 0)} 張、每張 {d.get('ms', 0)} 毫秒 (最久 {d.get('ms_max', 0)})、"
               f"鏡頭中斷 {d.get('lost', 0)} 次、追過 {st.get('cars', 0)} 台共 {st.get('car_s', 0)} 秒、自己換車道或轉彎時略過 {st.get('own', 0)} 次"
               + (f"、已停用: {d['off']}" if d.get("off") else ""))
  if not ev:
    return out + ["(還沒有記錄)"]
  long = [d for d in trips if isinstance(d.get("min"), (int, float)) and d["min"] >= MIN_TRIP]
  start = (long or trips or [{"start": ""}])[-1]["start"]     # 最近一趟夠長的，和它之後的都列
  now = [e for e in ev if str(e.get("ts", "")) >= start]
  old = ev[:-len(now)] if now else ev
  if old:
    out.append(f"更早的 {len(old)} 筆: {_counts(old)}")
  out.append(f"這一趟 {start} 起 {len(now)} 筆: {_counts(now)}")
  if len(now) > limit:
    out.append(f"(太多了，只列最後 {limit} 筆)")
  return out + [LEGEND] + [_line(e) for e in now[-limit:]]
