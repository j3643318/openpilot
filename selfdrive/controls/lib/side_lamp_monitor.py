"""
隔壁車方向燈背景試判斷 (T.O.P)

駕駛模型不會回報別台車的方向燈。這裡直接看行車鏡頭的原始畫面: 方向燈亮的時候是「很小、顏色非常濃」的橘色，
陽光照在車身上、橘色的砂石車、紅色的尾燈都到不了那個濃度。做法:

1. 在整張畫面裡找濃橘色的小點 (LampView.find)。只看顏色、查表，很快。
2. 有規律地亮、暗、亮 (法規每分鐘 60 到 120 下)，而且沿著車子移動的方向接得起來，才算在閃 (Blinks)。
3. 拿雷達上的每一台車來比位置，決定是誰的燈 (_whose)。比較近的車會擋住後面的。

窄角鏡頭看前方 30 公尺內的車。廣角鏡頭多看旁邊: 和我們並行、雷達還沒抓到的車，它的後照鏡、葉子板或車尾的方向燈
(_beside)，等它往前超、雷達抓到以後再接起來，就知道早了幾秒。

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

LEFT, RIGHT = 0, 1         # 左、右 (從後面看，和自己車子的左右相同)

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

# ***** 找濃橘色的小點 *****
# 每一點的「橘色濃度」= 紅、綠之中比較小的，減掉藍 (0 到 255)。方向燈 90 以上；陽光下的車身、砂石車大約 40 到 80
AMBER = 90.0
AMBER_0 = 60.0             # 算亮度時從這裡起算
BLOCK = 4                  # 每 4x4 個顏色點一格，相鄰的格子合成一個點
MAX_PIXELS, MAX_BLOCKS = 8000, 500   # 濃橘色的點太多 (隧道的鈉燈、路口整片招牌): 這一張不看
VIEW_TOP = 0.045           # 從地平線往上看這麼多 (角度的 tan)，再高的是路燈、招牌、大車頂的燈
VIEW_LOW = (0.115, 0.28)   # 往下看到哪裡: 窄角、廣角
# 廣角鏡頭的角度: 用同時出現在窄角和廣角的 258 台車對出來的 (comma 3，誤差約 2 點)，以 1928 寬為準
WIDE_FU, WIDE_FV, WIDE_DV = 611.0, 541.0, 14.0

# ***** 晚上的光暈 *****
# 晚上紅色尾燈的中心過曝，看起來也是橘黃色，方向燈在它旁邊一亮一暗，合起來的點只差一點點。但燈四周的光暈不會騙人:
# 尾燈的光暈是紅的，方向燈的是橘的，亮和暗差 5 倍以上。所以晚上另外量每個點四周的橘色光暈
NIGHT = 50.0               # 整張畫面的平均明暗低於這個才量
GLOW_RB = (85.0, 190.0)    # 光暈的「紅減藍」在這個範圍。再高的是過曝的中心
GLOW_HUE = (0.33, 0.72)    # (綠減藍) / (紅減藍): 紅色 0 到 0.2，方向燈 0.35 到 0.65
GLOW_PAD = (24, 8)         # 點。量到燈的邊緣外面多遠: 窄角、廣角 (以 1928 寬為準)
GLOW_TOP = 0.01            # 比地平線高這麼多的不量: 路燈、招牌
GLOW_MAX = 40              # 一張最多量幾個 (先量大的)
GLOW_MIN = (5000.0, 5000.0)  # 一下至少要有這麼多光暈: 窄角、廣角
SIZE_COST = 0.3            # 配對時，亮度差 e 倍算多遠
# 雷達量到的點常常不在車子正中間 (偏到 0.5 公尺以上)，光靠它會把左燈當成右燈。晚上改看畫面: 同一台車另一邊的紅色尾燈在哪一邊
PAIR_S = (0.55, 1.75)      # [m] 在燈的左右兩邊，這個範圍內找紅色的光
PAIR_Z = 0.3               # [m] 高度差這麼多以內
PAIR_RED = 70.0            # 「紅減藍」超過這個，而且不是橘色的才算
PAIR_MIN = 12              # 點 (彩色的一點是 2 x 2)。至少要有這麼多
PAIR_FIT = 0.15            # 和畫面合不合，差這麼多 (選是哪一台車的燈的時候)
PAIR_SURE = 0.45           # [m] 離雷達的點這麼遠，左右還和畫面相反，才算不合 (雷達的點會偏)
PAIR_RATIO = 2.5           # 一邊是另一邊的這麼多倍才算數，否則照雷達的
RED_BAR = 0.5              # 光暈不到亮度的這個比例: 是紅色的燈 (整條紅色 LED 尾燈)

# ***** 怎樣算閃燈 *****
ON_MIN, ON_MAX = 0.15, 0.75        # [s] 一下亮多久
OFF_MIN = 0.15             # [s] 兩下之間至少暗多久
PERIOD_MIN, PERIOD_MAX = 0.45, 1.05  # [s] 兩下開始的間隔
PERIOD_DIFF = 0.2          # [s] 連續兩個間隔最多差這麼多
DAY_LIGHT = (200.0, 100.0)      # 每一下至少這麼亮 (濃度超過 60 的部分加總): 窄角、廣角。更小的常常是雜點
NIGHT_LIGHT = (1800.0, 1500.0)  # 晚上方向燈會暈開，亮很多；路燈的反光、過曝的紅色尾燈到不了
LUM_NIGHT, LUM_DAY = 42.0, 58.0 # 整張畫面的平均明暗: 低於前者算晚上，高於後者算白天，中間按比例
EDGE = 50                  # 點。離畫面左右邊緣這麼近的不算 (窄角): 紅色尾燈滑進、滑出畫面，看起來也像亮一下
LIGHT_LIKE = 0.2           # 兩下的亮度最多差 5 倍
DIM, BRIGHT = 0.35, 2.5    # 暗到這一下最亮的 0.35 倍以下: 暗了；突然亮成 2.5 倍: 新的一下 (有些燈暗的時候還留一點橘光)
FOLLOW = (0.017, 0.07)     # 亮著的時候，0.1 秒最多移動多少 (角度的 tan): 窄角、廣角
JOIN = ((0.010, 0.023), (0.025, 0.06))   # 暗掉再亮，位置和預測最多差多少 (+ 每秒增加): 窄角、廣角
MERGE = (0.017, 0.025)     # 暗掉的時候，這麼近 (角度的 tan) 還有一樣亮的點: 是和旁邊的燈連成一塊，不是暗了
JOIN_SPEED = 0.4           # 移動得快的燈 (正從旁邊往前超的車) 會越走越慢，位置再多容許這麼多比例

# ***** 是誰的燈 *****
SPOT_S = (0.2, 1.45)       # [m] 燈離那台車的正中間這麼遠
SPOT_Z = (0.4, 1.25)       # [m] 燈離地這麼高
LAMP_S, LAMP_Z = 0.72, 0.9 # [m] 一般車的燈大約在這裡
BELOW = -0.002             # 燈要比鏡頭低 (上下角度小於這個)。國道護欄上的濃霧誘導燈也是每秒閃一下，但裝得比鏡頭高
OTHER_LIGHT = 0.25         # 同一台車左右兩盞燈，亮度不會差到 4 倍
STAY_S, STAY_Z = 0.7, 0.35 # [m] 兩下在車身上的位置最多差這麼多。路邊的燈不會跟著車子走
BODY = 1.15                # [m] 比較近的車，左右這個範圍內會擋住後面的東西
EDGE_S = 0.85              # [m] 但已經在它的邊緣外面這麼遠，
EDGE_FIT = 0.1             # [m] 而且明顯比較像後面那台車的燈: 是從它旁邊露出來的，算後面那台的
BODY_Z = 1.8               # [m] 高度也一樣
SMOOTH = 0.1               # 雷達的左右位置每次更新這麼多比例 (讀數會在車尾左右跳)

# ***** 旁邊的車 (廣角) *****
BESIDE_A = 0.36            # 從正前方偏這麼多以上 (角度的 tan，約 20 度) 才算旁邊，窄角看不到的地方
BESIDE_Z = 0.95            # [m] 假設燈這麼高，估計多遠
BESIDE_D = 12.0            # [m] 離鏡頭這麼近以內
BESIDE_Y = (1.2, 4.5)      # [m] 估計的左右距離要在隔壁車道
BESIDE_JOIN = 3.0          # [s] 從旁邊 (後照鏡) 換到車尾的燈，中間最多隔這麼久

# ***** 記錄 *****
FLASH_END = 1.6            # [s] 這麼久沒有再閃，算打完
WAIT_IN = 6.0              # [s] 打完以後，再等這麼久看它有沒有切進來
BOTH_DT = 0.2              # [s] 同一台車左右兩盞燈差這麼少一起閃: 雙黃燈

OWN_T = 4.0                # [s] 我自己這麼久之內換過車道、轉過彎，「進到我的車道」不算是對方切進來
OWN_OFF = 0.9              # [m] 我離車道中央這麼遠: 正在跨線
OWN_PROB, OWN_WIDTH = 0.3, (2.4, 4.6)   # 車道線要看得到、車道寬要合理
OWN_TURN = 0.12            # [rad/s] 車身轉得比這個快: 路口轉彎、匝道 (約每秒 7 度)
SLOW_IN = 2.8              # [m/s] 對方慢於這個車速進來又沒有亮紅框 (停車場、路口停等) 不記

DATA_GAP = 1.0             # [s] 資料中斷超過這麼久就全部重來
ALERT_GAP = 3.0            # [s] 紅框關掉後這麼久之內又亮，算同一次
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


def min_light(wide: int, lum: float) -> float:
  return float(np.interp(lum, [LUM_NIGHT, LUM_DAY], [NIGHT_LIGHT[wide], DAY_LIGHT[wide]]))


def _amber_table() -> np.ndarray:
  """顏色 (V x 256 + U) -> 橘色濃度超過 AMBER_0 多少"""
  cb, cr = np.meshgrid(np.arange(256) - 128.0, np.arange(256) - 128.0)
  green_blue, red_blue = -2.116 * cb - 0.714 * cr, 1.402 * cr - 1.772 * cb
  return np.clip(np.minimum(green_blue, red_blue) - AMBER_0, 0, 255).astype(np.uint8).reshape(-1)


TABLE = _amber_table()


def _glow_table() -> np.ndarray:
  """顏色 (V x 256 + U) -> 橘色光暈有多濃。紅色燈的光暈是紅的，過曝的中心 (紅燈、橘燈都一樣是橘黃色) 不算"""
  cb, cr = np.meshgrid(np.arange(256) - 128.0, np.arange(256) - 128.0)
  green_blue, red_blue = -2.116 * cb - 0.714 * cr, 1.402 * cr - 1.772 * cb
  hue = green_blue / np.maximum(red_blue, 1.0)
  ok = (red_blue >= GLOW_RB[0]) & (red_blue < GLOW_RB[1]) & (hue >= GLOW_HUE[0]) & (hue <= GLOW_HUE[1])
  return np.where(ok, red_blue - GLOW_RB[0] + 20.0, 0.0).astype(np.uint8).reshape(-1)


GLOW = _glow_table()


def _red_table() -> np.ndarray:
  """顏色 (V x 256 + U) -> 是不是紅色的燈。過曝的中心變成橘色，和方向燈分不出來，所以只算周圍紅色的部分"""
  cb, cr = np.meshgrid(np.arange(256) - 128.0, np.arange(256) - 128.0)
  green_blue, red_blue = -2.116 * cb - 0.714 * cr, 1.402 * cr - 1.772 * cb
  return ((red_blue >= PAIR_RED) & (green_blue < 0.25 * red_blue)).reshape(-1)


RED_LIGHT = _red_table()


class LampView:
  """一顆鏡頭: 找出畫面裡濃橘色的小點，位置換成角度 (和正前方的夾角的 tan，左為正、上為正)"""
  def __init__(self, width: int, height: int, stride: int, uv_offset: int, focal: float | None = None, wide: bool = False):
    self.w, self.h, self.stride, self.uv = int(width), int(height), int(stride), int(uv_offset)
    if self.stride % 2 or self.uv % 2 or self.stride < self.w:
      raise ValueError(f"unexpected picture layout {self.stride} {self.uv}")
    self.wide = int(wide)
    if wide:
      self.f, self.fv, self.dv = (x * self.w / 1928 for x in (WIDE_FU, WIDE_FV, WIDE_DV))
      full = 1928
    else:
      if focal is None:
        focal = FOCAL.get(self.w)
        if focal is None:
          raise ValueError(f"unknown camera width {self.w}")
      self.f = self.fv = float(focal)
      self.dv, full = 0.0, 2648.0
    self.px = ((self.w if wide else self.f) / full) ** 2      # 同一盞燈佔的點數，和 comma 3 比
    self.block = BLOCK if self.px > 0.2 else 1
    self.busy = 0                                             # 濃橘色太多而沒看的張數
    self.lum: float | None = None                             # 整張畫面的平均明暗
    self.color: np.ndarray | None = None                      # 這一張的顏色 (只在處理這一張的時候有)
    self.set_calib(0.0, 0.0)

  def set_calib(self, pitch: float, yaw: float, cam_height: float = 1.22) -> None:
    self.cx = self.w / 2 + self.f * math.tan(yaw)
    self.cy = self.h / 2 + self.dv - self.fv * math.tan(pitch)
    self.cam_h = cam_height
    top, low = self.cy - VIEW_TOP * self.fv, self.cy + VIEW_LOW[self.wide] * self.fv
    self.r0, self.r1 = (int(np.clip(v, 0, self.h)) // 2 for v in (top, low))

  def at_edge(self, a: float) -> bool:
    return not self.wide and not EDGE < (self.cx - a * self.f) * 1928 / self.w < 1928 - EDGE

  def night(self) -> bool:
    return self.lum is not None and self.lum < NIGHT

  def find(self, buf: np.ndarray) -> list[tuple[float, float, float, int, float]]:
    """回傳 [(左右角度, 上下角度, 亮度, 點數, 四周的橘色光暈 (只有晚上量))]"""
    lum = float(buf[:self.stride * self.h:1009].mean())
    self.lum = lum if self.lum is None else self.lum + 0.1 * (lum - self.lum)
    n = self.stride // 2
    a = self.uv + self.r0 * self.stride
    color = buf[a:a + (self.r1 - self.r0) * self.stride].view(np.uint16)
    self.color = color.reshape(-1, n)
    amber = TABLE[color]
    hit = np.flatnonzero(amber >= AMBER - AMBER_0)
    if not len(hit):
      return []
    if len(hit) > MAX_PIXELS:
      self.busy += 1
      return []
    r, c = np.divmod(hit, n)
    ok = c < self.w // 2                                      # 每一列後面的空白不算
    r, c, light = r[ok], c[ok], amber[hit[ok]].astype(np.float32)
    if not len(r):
      return []
    m = n // self.block + 3
    keys, inv = np.unique((r // self.block + 1) * m + c // self.block + 1, return_inverse=True)
    if len(keys) > MAX_BLOCKS:
      self.busy += 1
      return []
    label = _connect(keys.tolist(), m)
    lab = np.array([label[k] for k in keys.tolist()])[inv.reshape(-1)]
    total = np.bincount(lab, light)
    u = 2.0 * np.bincount(lab, light * c) / total + 0.5
    v = 2.0 * (np.bincount(lab, light * r) / total + self.r0) + 0.5
    size = np.bincount(lab)
    glow = self._glow(color.reshape(-1, n), r, c, lab, total, (self.cy - v) / self.fv < GLOW_TOP) if self.night() else [0.0] * len(total)
    return [((self.cx - x) / self.f, (self.cy - y) / self.fv, w / self.px, k, g) for x, y, w, k, g in
            zip(u.tolist(), v.tolist(), total.tolist(), size.tolist(), glow, strict=True)]

  def other_lamp(self, a: float, up: float, dist: float) -> int | None:
    """
    晚上: 在 dist 公尺遠、角度 (a, up) 的燈，同一台車的另一盞尾燈在它的右邊還是左邊。
    在右邊，這盞就是車子的左燈 (LEFT)；在左邊就是右燈 (RIGHT)；兩邊都有或都沒有就是 None
    """
    if self.color is None or not self.night():
      return None
    x, y = (self.cx - a * self.f) / 2, (self.cy - up * self.fv) / 2 - self.r0
    k = self.f / dist / 2
    top, bottom = max(0, round(y - PAIR_Z * k)), round(y + PAIR_Z * k) + 1
    near, far = PAIR_S[0] * k, PAIR_S[1] * k
    red = [int(RED_LIGHT[self.color[top:bottom, max(0, round(lo)):max(0, round(hi))]].sum()) for lo, hi in ((x - far, x - near), (x + near, x + far))]
    if max(red) < PAIR_MIN or max(red) < PAIR_RATIO * min(red):
      return None
    return LEFT if red[1] > red[0] else RIGHT

  def _glow(self, color: np.ndarray, r: np.ndarray, c: np.ndarray, lab: np.ndarray, total: np.ndarray, low: np.ndarray) -> list[float]:
    """每個點的範圍往外多量一圈，把橘色光暈加起來"""
    n = len(total)
    order = np.argsort(lab, kind="stable")
    start = np.searchsorted(lab[order], np.arange(n))
    r, c, pad = r[order], c[order], max(2, round(GLOW_PAD[self.wide] * self.w / 1928 / 2))
    r_lo, r_hi = np.minimum.reduceat(r, start).tolist(), np.maximum.reduceat(r, start).tolist()
    c_lo, c_hi = np.minimum.reduceat(c, start).tolist(), np.maximum.reduceat(c, start).tolist()
    out = [0.0] * n
    for i in np.argsort(np.where(low, -total, 0.0), kind="stable")[:GLOW_MAX].tolist():
      if low[i]:
        part = color[max(0, r_lo[i] - pad):r_hi[i] + pad + 1, max(0, c_lo[i] - pad):min(self.w // 2, c_hi[i] + pad + 1)]
        out[i] = float(GLOW[part].sum(dtype=np.int64)) / self.px
    return out


def _connect(keys: list[int], m: int) -> dict[int, int]:
  """相鄰的格子 (含斜角) 編成同一號"""
  left = set(keys)
  label: dict[int, int] = {}
  n = 0
  for k in keys:
    if k not in left:
      continue
    left.discard(k)
    todo = [k]
    while todo:
      a = todo.pop()
      label[a] = n
      for b in (a - m - 1, a - m, a - m + 1, a - 1, a + 1, a + m - 1, a + m, a + m + 1):
        if b in left:
          left.discard(b)
          todo.append(b)
    n += 1
  return label


class Flash:
  """一個亮點從亮到暗。before 是同一盞燈的上一下"""
  def __init__(self, t: float, p: tuple):
    self.t0 = self.t = t
    self.pos = deque([(t, p[0], p[1])], maxlen=6)
    self.light, self.size = p[2], p[3]
    self.glow = p[4] if len(p) > 4 else 0.0                   # 最亮時四周的橘色光暈
    self.recent = deque([p[2]], maxlen=3)                     # 最近三張的亮度
    self.n = 1                                                # 這盞燈連續第幾下
    self.seen = 1                                             # 看到幾張
    self.first = self.second = t                              # 這盞燈第一下亮起、第二下確認的時間
    self.start2 = t
    self.period = self.on = self.before = 0.0                 # 和上一下的間隔、上一下亮多久、多亮
    self.speed = (0.0, 0.0)
    self.edge = False                                         # 碰到畫面邊緣
    self.past: tuple | None = None                            # 上一下最後的 (時間, 左右角度, 上下角度)
    # 以下 GlowBlinks 用
    self.rest = False                                         # 這盞燈亮著，但沒有橘色光暈: 方向燈在暗的時候
    self.last_on: Flash | None = None                         # 同一盞燈上一次有光暈的時候
    self.core = 0.0                                           # 燈本身多亮 (不看光暈)
    self.old: Flash | None = None                             # 接在哪一下後面

  def add(self, t: float, p: tuple) -> None:
    self.t = t
    self.seen += 1
    self.pos.append((t, p[0], p[1]))
    self.recent.append(p[2])
    self.glow = max(self.glow, p[4] if len(p) > 4 else 0.0)
    if p[2] > self.light:
      self.light, self.size = p[2], p[3]
    a, b = self.pos[0], self.pos[-1]
    if len(self.pos) >= 3:
      self.speed = ((b[1] - a[1]) / (b[0] - a[0]), (b[2] - a[2]) / (b[0] - a[0]))

  def jumped(self, light: float) -> bool:
    """本來穩穩亮著 (晚上緊鄰的紅色尾燈)，突然亮很多: 方向燈在旁邊亮起來，連成一塊。燈要一兩張的時間才全亮，所以也和前兩張比"""
    k = self.recent
    return light > BRIGHT * self.light or (len(k) == 3 and k[1] <= 1.5 * k[0] and light > BRIGHT * k[1])

  def at(self, t: float) -> tuple[float, float]:
    k, x, y = self.pos[-1]
    return x + self.speed[0] * (t - k), y + self.speed[1] * (t - k)

  def follow(self, o: "Flash") -> None:
    """接在 o 後面"""
    self.n, self.first, self.second, self.start2, self.speed, self.before = o.n + 1, o.first, o.second, o.start2, o.speed, o.light
    self.past = o.pos[-1]
    self.period, self.on = self.t0 - o.t0, o.t - o.t0 + 0.1


class Blinks:
  """一顆鏡頭: 把每一張的亮點接成一下一下的閃燈"""
  def __init__(self, view: LampView):
    self.wide = view.wide
    self.view = view
    self.lit: list[Flash] = []
    self.done: list[Flash] = []
    self.t: float | None = None

  def _far(self, o: Flash, p: tuple, t: float) -> float:
    """亮起來的點 p 離暗掉的燈 o 該在的位置多遠，小於 1 才可能是同一盞"""
    x, y = o.at(t)
    return math.hypot(p[0] - x, p[1] - y) / (JOIN[self.wide][0] + (JOIN[self.wide][1] + JOIN_SPEED * math.hypot(*o.speed)) * (t - o.t))

  def _amber(self, f: Flash) -> bool:
    return not self.view.night() or f.glow >= RED_BAR * f.light

  def step(self, t: float, points: list) -> list[Flash]:
    """回傳這一張剛確認的 (同一盞燈第二下以後，每一下一次)"""
    if self.t is not None and not 0.0 < t - self.t < 0.35:
      self.lit, self.done = [], []
    self.t = t
    need = min_light(self.wide, self.view.lum if self.view.lum is not None else LUM_DAY)
    out = []
    free = list(points)
    keep = []
    for f in sorted(self.lit, key=lambda f: -f.seen):
      x, y = f.at(t)
      p = min(free, key=lambda p: math.hypot(p[0] - x, p[1] - y), default=None)
      if p is None or math.hypot(p[0] - x, p[1] - y) > FOLLOW[self.wide] or \
         (f.seen >= 2 and (p[2] < DIM * f.light or (p[2] >= need and f.jumped(p[2])))):
        if ON_MIN <= f.t - f.t0 + 0.1 <= ON_MAX and f.light >= need and not f.edge and \
           not any(q[2] >= DIM * f.light and math.hypot(q[0] - x, q[1] - y) < MERGE[self.wide] for q in points):
          self.done.append(f)
        continue
      free.remove(p)
      f.add(t, p)
      f.edge = f.edge or self.view.at_edge(p[0])
      keep.append(f)
      if f.seen == 2:
        if f.n >= 2 and not (f.light >= need and not f.edge and LIGHT_LIKE < f.light / f.before < 1.0 / LIGHT_LIKE and self._amber(f)):
          f.n = 1                                             # 太暗，或和上一下差太多: 不是同一盞
          f.first = f.second = f.start2 = f.t0
        if f.n >= 2:
          if f.n == 2:
            f.second, f.start2 = t, f.t0
          out.append(f)
    self.done = [f for f in self.done if t - f.t0 <= PERIOD_MAX + 0.05]
    for p in free:
      f = Flash(t, p)
      f.edge = self.view.at_edge(p[0])
      best = None
      for o in self.done:
        gap, period = t - o.t, t - o.t0
        if gap < OFF_MIN or not PERIOD_MIN <= period <= PERIOD_MAX or (o.n >= 2 and abs(period - o.period) > PERIOD_DIFF):
          continue
        far = self._far(o, p, t)
        if far < 1.0 and (best is None or far < best[0]):
          best = (far, o)
      if best is not None:
        self.done.remove(best[1])
        f.follow(best[1])
      keep.append(f)
    self.lit = keep
    return out


class GlowBlinks(Blinks):
  """晚上用: 跟著燈 (紅色尾燈亮著的時候一直都在)，看它四周的橘色光暈一亮一暗"""
  def _pair(self, t: float, points: list) -> list[tuple[Flash, tuple | None]]:
    """這一張的每個點是哪一盞燈: 位置最近，而且燈本身的亮度差不多的先配 (旁邊車身上的小反光才不會搶走)"""
    cost = []
    for i, f in enumerate(self.lit):
      x, y = f.at(t)
      for j, p in enumerate(points):
        far = math.hypot(p[0] - x, p[1] - y) / FOLLOW[self.wide]
        if far <= 1.0:
          cost.append((far + SIZE_COST * abs(math.log((p[4] + 1.0) / (f.core + 1.0))), i, j))
    mine: dict[int, int] = {}
    used = set()
    for _, i, j in sorted(cost):
      if i not in mine and j not in used:
        mine[i] = j
        used.add(j)
    return [(f, points[mine[i]] if i in mine else None) for i, f in enumerate(self.lit)]

  def step(self, t: float, points: list) -> list[Flash]:
    if self.t is not None and not 0.0 < t - self.t < 0.35:
      self.lit, self.done = [], []
    self.t = t
    if not self.view.night():
      self.lit, self.done = [], []
      return []
    need = GLOW_MIN[self.wide]
    out = []
    free = sorted(((a, up, glow, size, light) for a, up, light, size, glow in points if up < GLOW_TOP), key=lambda p: -p[4])[:GLOW_MAX]
    seen = list(free)
    keep = []
    prev: dict[int, tuple] = {}
    for f, p in self._pair(t, free):
      x, y = f.at(t)
      same = p is not None
      fell = same and f.seen >= 2 and p[2] < DIM * f.light
      if not same or fell or (p[2] >= need and f.jumped(p[2]) and (f.seen >= 2 or f.rest)):
        if not f.rest and ON_MIN <= f.t - f.t0 + 0.1 <= ON_MAX and f.light >= need and not f.edge and \
           not any(q[2] >= DIM * f.light and math.hypot(q[0] - x, q[1] - y) < MERGE[self.wide] for q in seen):
          self.done.append(f)
          f.last_on = f
        if same:
          prev[id(p)] = (f.last_on, fell)
        continue
      free.remove(p)
      f.add(t, p)
      f.core = p[4]
      f.edge = f.edge or self.view.at_edge(p[0])
      keep.append(f)
      if f.rest:
        continue
      if f.seen == 2 and f.n >= 2 and not (f.light >= need and not f.edge and LIGHT_LIKE < f.light / f.before < 1.0 / LIGHT_LIKE):
        f.n = 1
        f.first = f.second = f.start2 = f.t0
        self.done.append(f.old)
      if f.seen == 2 and f.n >= 2:
        if f.n == 2:
          f.second, f.start2 = t, f.t0
        out.append(f)
    self.done = [f for f in self.done if t - f.t0 <= PERIOD_MAX + 0.05]
    for p in sorted(free, key=lambda p: (id(p) not in prev, -p[4])):    # 本來就跟著的燈先接，再來是比較亮的
      f = Flash(t, p)
      f.core = p[4]
      f.edge = self.view.at_edge(p[0])
      f.last_on, f.rest = prev.get(id(p), (None, False))
      f.rest = f.rest or p[2] < 0.5 * need
      keep.append(f)
      if f.rest:
        continue
      best = None
      for o in self.done:
        gap, period = t - o.t, t - o.t0
        if gap < OFF_MIN or not PERIOD_MIN <= period <= PERIOD_MAX or (o.n >= 2 and abs(period - o.period) > PERIOD_DIFF):
          continue
        far = 0.0 if o is f.last_on else self._far(o, p, t)
        if far < 1.0 and (best is None or far < best[0]):
          best = (far, o)
      if best is not None:
        self.done.remove(best[1])
        f.follow(best[1])
        f.old = best[1]
    self.lit = keep
    return out


class Car:
  def __init__(self, tid: int, t: float):
    self.tid = tid
    self.t = self.t0 = t
    self.d = self.y = self.off = self.v = 0.0
    self.pos: deque = deque(maxlen=140)                       # (t, off, d, y) 最近 7 秒
    self.lit = [-1e9, -1e9]                                   # 左燈、右燈最近一下亮起的時間
    self.ep: dict | None = None
    self.in_done = False


class SideLampMonitor:
  def __init__(self, view: LampView, emit, wide: LampView | None = None):
    self.view, self.wide = view, wide
    self.emit = emit
    self.last_t: float | None = None
    self.stat = {"cars": 0, "car_s": 0.0, "near": 0, "away": 0, "both": 0, "in": 0, "in_lamp": 0, "own": 0, "beside": 0, "nobody": 0}
    self.pts: list = []                                       # 雷達上所有的車 (包含沒在看的)
    self.reset()

  def reset(self) -> None:
    self.cars: dict[int, Car] = {}
    self.avg_y: dict[int, float] = {}                         # 雷達上每一台車平均後的左右位置
    self.gone: list[Car] = []                                 # 剛從雷達消失的，等新編號接手，或等結案
    self.alert_t = [-1e9, -1e9]                               # 左右兩邊的紅框最近一次亮起的時間
    self.alert_on = [False, False]
    self.alert_end = [-1e9, -1e9]                             # 紅框上次關掉的時間
    self.still = False                                        # 我停著
    self.own_t = -1e9                                         # 我自己最近一次變換車道或轉彎
    views = [v for v in (self.view, self.wide) if v is not None]                  # 窄角、廣角
    self.blinks = [Blinks(v) for v in views]
    self.glows = [GlowBlinks(v) for v in views]
    self.side: list[dict | None] = [None, None]               # 左邊、右邊正在打燈、雷達還沒抓到的車

  # ---- 雷達 ----
  def update_radar(self, t: float, pts: list, lead_id: int = -1, alert=(False, False), own: bool = False, still: bool = False) -> None:
    """pts: (編號, 前方距離, 左右位置 (左為正，相對車身), 離行進路線中心 (左為正), 對方車速)。own: 我自己正在變換車道或轉彎、still: 我停著"""
    if self.last_t is not None and not 0.0 <= t - self.last_t <= DATA_GAP:
      self.finish_all()
      self.reset()
    self.last_t = t
    self.still = still
    if own:
      self.own_t = t
    self.pts = [p for p in pts if all(map(math.isfinite, p[1:]))]
    self.avg_y = {p[0]: self.avg_y.get(p[0], p[2]) + SMOOTH * (p[2] - self.avg_y.get(p[0], p[2])) for p in self.pts}
    for s in (LEFT, RIGHT):
      if alert[s] and not self.alert_on[s] and t - self.alert_end[s] > ALERT_GAP:    # 同一次切入斷開又亮的，算第一次亮的時間
        self.alert_t[s] = t
      if alert[s]:
        self.alert_end[s] = t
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
      c.pos.append((t, off, d, y))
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
    for s in (LEFT, RIGHT):
      if self.side[s] is not None and t - self.side[s]["last"] > FLASH_END + WAIT_IN:
        self._close_side(s, t)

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
  def update_frame(self, t: float, buf: np.ndarray, wide: bool = False) -> int:
    """t: 這張畫面的時間。回傳看到幾個濃橘色的點"""
    view = self.wide if wide else self.view
    points = view.find(buf)
    if not wide:
      self.stat["car_s"] += 0.1 * sum(1 for c in self.cars.values() if abs(c.off) >= MIN_OFF)
    for f in self.blinks[int(wide)].step(t, points) + self.glows[int(wide)].step(t, points):
      self._flash(f, view, t)
    view.color = None
    return len(points)

  def _whose(self, a: float, up: float, view: LampView) -> tuple[int, float, float] | None:
    """(左右角度, 上下角度) 的燈是誰的: 回傳 (雷達編號, 離車子正中間幾公尺 (左為正), 高度)"""
    best = None
    front, fit = 1e9, 9.0                                     # 擋在這個方向上最近的車，和這個位置像不像它的燈 (越小越像)
    for tid, d, _, _, v in self.pts:
      if v < MIN_V_KEEP and tid not in self.cars:             # 路邊的東西
        continue
      dist = d + RADAR_TO_CAMERA
      s, z = a * dist - self.avg_y[tid], self.view.cam_h + up * dist
      cost = abs(abs(s) - LAMP_S) + 0.5 * abs(z - LAMP_Z)
      if abs(s) < 1.6:
        pair = view.other_lamp(a, up, dist)                   # 晚上: 畫面裡另一盞尾燈的位置，和這台車合不合
        if pair is not None and (pair == (LEFT if s > 0 else RIGHT) or abs(s) > PAIR_SURE):
          cost += -PAIR_FIT if pair == (LEFT if s > 0 else RIGHT) else PAIR_FIT
      if abs(s) < BODY and 0.2 < z < BODY_Z and d < front:
        front, fit = d, cost if abs(s) > EDGE_S else 0.0
      if SPOT_S[0] <= abs(s) <= SPOT_S[1] and SPOT_Z[0] <= z <= SPOT_Z[1]:
        if best is None or cost < best[0]:
          best = (cost, tid, s, z, d)
    if best is None or (best[4] > front + 1.0 and best[0] > fit - EDGE_FIT):   # 被比較近的車擋住: 應該是那台的，但位置不像燈
      near = [p for p in self.pts if p[1] == front]
      if best is None or not near:
        return None
      tid, d = near[0][0], near[0][1]
      s = a * (d + RADAR_TO_CAMERA) - self.avg_y[tid]
      return (tid, s, self.view.cam_h + up * (d + RADAR_TO_CAMERA)) if abs(s) >= SPOT_S[0] else None
    return best[1], best[2], best[3]

  def _flash(self, f: Flash, view: LampView, t: float) -> None:
    _, a, up = f.pos[-1]
    if up > BELOW:
      return
    who = self._whose(a, up, view)
    c = self.cars.get(who[0]) if who is not None else None
    if c is None:
      if who is None and view.wide:
        self._beside(f, a, up)
      elif who is None:
        self.stat["nobody"] += 1
      return
    s, z = who[1], who[2]
    if not self._watching(c) or not self._stays(c, f.past, s, z):
      return
    side = view.other_lamp(a, up, c.d + RADAR_TO_CAMERA)      # 晚上看畫面，看不出來才照雷達的位置
    if side is None:
      side = LEFT if s > 0 else RIGHT
    e = c.ep
    if e is not None and side != e["lamp"] and f.light < OTHER_LIGHT * e["light"]:    # 正在打燈的車，另一邊又很暗地閃: 旁邊或後面別台車的燈
      return
    c.lit[side] = f.t0
    both = abs(c.lit[LEFT] - c.lit[RIGHT]) < BOTH_DT
    if e is not None and f.t0 <= e["last"] + 0.3:             # 同一下 (另一顆鏡頭、或雙黃燈的另一邊)
      e["both"] += both
      if side == e["lamp"]:
        e["first"] = min(e["first"], f.first)
      return
    if e is not None and side != e["lamp"] and not both:      # 換另一邊打燈: 前一次先結案
      self._close(c, t)
      e = None
    if e is not None:
      e["n"] += 1
      e["last"] = f.t0
      e["light"] = max(e["light"], f.light)
      e["both"] += both
      return
    if self._same_car_open(c, f.first):
      return
    where = LEFT if c.off > 0 else RIGHT
    c.ep = {"light": f.light, "still": self.still, "spot": s, "first": f.first, "second": f.second,
            "start2": f.start2, "last": f.t0, "n": f.n, "lamp": side, "both": int(both),
            "side": where, "d": c.d, "off": c.off, "v": c.v, "min_off": abs(c.off), "in_t": None, "lead": False, "wide": view.wide,
            "q": [round(f.light), f.size, round(z, 2), round(f.period, 2), round(f.on, 2)]}
    b = self.side[where]
    if b is not None and side != where and f.first - b["last"] < BESIDE_JOIN:    # 剛才在旁邊打燈的就是它
      if b["first"] < f.first:
        c.ep.update(first=b["first"], second=b["second"], n=f.n + b["n"])
      self.side[where] = None

  def _stays(self, c: Car, past: tuple | None, s: float, z: float) -> bool:
    """上一下也在 c 身上的同一個位置"""
    if past is None:
      return False
    k, a, up = past
    p = min(c.pos, key=lambda p: abs(p[0] - k))
    if abs(p[0] - k) > 0.15:                                  # 那時候雷達還沒看到它
      return True
    dist = p[2] + RADAR_TO_CAMERA
    return abs(a * dist - p[3] - s) < STAY_S and abs(up * dist + self.view.cam_h - z) < STAY_Z

  @staticmethod
  def _watching(c: Car) -> bool:
    """在隔壁車道，或剛從隔壁過來"""
    return MIN_OFF <= abs(c.off) <= MAX_OFF or c.ep is not None or any(abs(p[1]) > OUT_OFF for p in c.pos)

  def _beside(self, f: Flash, a: float, up: float) -> None:
    """廣角看到、雷達還沒抓到的車在旁邊打燈"""
    if abs(a) < BESIDE_A or up > -0.02:
      return
    dist = (self.view.cam_h - BESIDE_Z) / -up
    if dist > BESIDE_D or not BESIDE_Y[0] <= abs(a) * dist <= BESIDE_Y[1]:
      return
    s = LEFT if a > 0 else RIGHT
    b = self.side[s]
    if b is not None and f.first - b["last"] > BESIDE_JOIN:
      self._close_side(s, f.t)
      b = None
    if b is None:
      self.side[s] = {"first": f.first, "second": f.second, "last": f.t0, "n": f.n, "deg": math.degrees(math.atan(a)), "end": 0.0, "in_t": None,
                      "y": a * dist, "q": [round(f.light), f.size, round(up, 3), round(f.period, 2), round(f.on, 2)]}
      b = self.side[s]
    elif f.t0 > b["last"] + 0.3:
      b["n"] += 1
      b["last"] = f.t0
    b["end"] = math.degrees(math.atan(a))

  def _close_side(self, s: int, t: float) -> None:
    b, self.side[s] = self.side[s], None
    if b is None:
      return
    self.stat["beside"] += 1
    al = self.alert_t[s]
    self.emit({"type": "beside", "ts": clock(t - b["first"]), "side": "L" if s == LEFT else "R", "n": b["n"], "ok": round(b["second"] - b["first"], 1),
               "dur": round(b["last"] - b["first"], 1), "deg": [round(b["deg"]), round(b["end"])], "y": round(b["y"], 1),
               "in": round(b["in_t"] - b["first"], 1) if b["in_t"] is not None else None,
               "alert": round(al - b["first"], 1) if -3.0 < al - b["first"] < 20.0 else None, "q": b["q"], "own": -2.0 < self.own_t - b["first"] < 12.0})

  @staticmethod
  def _same_car(a: Car, b: Car) -> bool:
    return abs(a.d - b.d) < SAME_D and abs(a.y - b.y) < SAME_Y and abs(a.v - b.v) < SAME_V

  def _same_car_open(self, c: Car, first: float) -> bool:
    """同一台車身上的另一個雷達點已經記了同一次打燈"""
    for o in self.cars.values():
      if o is not c and o.ep is not None and self._same_car(o, c) and first - o.ep["last"] < FLASH_END:
        return True
    return False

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
    if t - self.own_t < OWN_T or self.still or (c.v < SLOW_IN and not alert):    # 我停著等紅燈: 是橫向來的車轉進來
      self.stat["own"] += 1
      return
    self.stat["in"] += 1
    if self.side[side] is not None and t - self.side[side]["last"] < FLASH_END + BESIDE_JOIN:    # 在旁邊的時候打過燈
      self.side[side]["in_t"] = t
      self.stat["in_lamp"] += 1
      self._close_side(side, t)
      return
    seen = 0
    for k, _, d, y in c.pos:                                  # 靠我們這側的燈，窄角看得到多久
      u = self.view.cx - self.view.f * (y + (-LAMP_S if side == LEFT else LAMP_S)) / (d + RADAR_TO_CAMERA)
      seen += t - k < 5.0 and 0 <= u < self.view.w
    self.emit({"type": "in_no_lamp", "ts": clock(), "side": "L" if side == LEFT else "R", "d": round(c.d, 1), "kph": round(c.v * 3.6),
               "seen": round(0.05 * seen, 1), "alert": round(t - self.alert_t[side], 1) if alert else None})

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
               "alert": round(al - e["first"], 1) if -3.0 < al - e["first"] < 20.0 else None,
               "beside": round(c.t0 - e["first"], 1) if c.t0 - e["first"] >= 0.1 else None, "cam": "w" if e["wide"] else None,
               "s": round(e["spot"], 2), "q": e["q"], "own": -2.0 < self.own_t - e["first"] < 12.0, "still": e["still"]})

  def finish_all(self) -> None:
    for c in list(self.cars.values()) + self.gone:
      self._close(c, self.last_t if self.last_t is not None else c.t)
    for s in (LEFT, RIGHT):
      self._close_side(s, self.last_t if self.last_t is not None else 0.0)
    self.cars, self.gone = {}, []


# ---- 記錄頁 ----
LEGEND = ("欄位: lamp = 看到對方打燈。ts 第一下閃燈的時間；side 對方在我的左邊 L 或右邊 R；lamp 燈的位置 near 靠我這側 (往我這邊切)、away 另一側、both 雙黃燈；still 我停著；"
          "n 看到幾下；d/off/kph 當時前方距離、離行進路線中心、對方時速；ok 第一下之後幾秒確認 (第二下)；dur 打了多久；in 第一下之後幾秒進到我的車道 (沒寫 = 沒進來)、"
          "min_off 最靠近中心幾公尺、lead 成為前車；alert 第一下之後幾秒紅框亮起 (負的 = 紅框比較早，沒寫 = 沒亮)；own 我自己在變換車道或轉彎；s 燈離車子正中間幾公尺；"
          "cam w = 廣角先看到；beside 第一下比雷達抓到這台車還早幾秒。"
          "beside = 廣角看到旁邊有車打燈，雷達還沒抓到: deg 從正前方偏幾度 (開始、最後)，y 估計左右幾公尺。"
          "q = [亮度, 點數, 燈的高度 (beside 是上下角度), 間隔, 亮多久]。"
          "in_no_lamp = 對方進到我的車道但沒看到打燈 (我自己變換車道、轉彎、停車場不算): seen 那 5 秒內窄角看得到燈的秒數")
MIN_TRIP = 3.0             # [分] 比這個短的不算一趟
MAX_REPORT = 240           # 一趟最多列這麼多筆


def _counts(ev: list[dict]) -> str:
  lamp = [e for e in ev if e.get("type") == "lamp" and not e.get("still")]
  still = sum(1 for e in ev if e.get("type") == "lamp" and e.get("still"))
  near = [e for e in lamp if e.get("lamp") == "near"]
  came = [e for e in near if e.get("in") is not None and not e.get("own")]
  none = [e for e in ev if e.get("type") == "in_no_lamp" and not e.get("own")]
  early = sorted(e["alert"] - e.get("ok", 0) for e in near if isinstance(e.get("alert"), (int, float)))
  out = (f"往我這邊打燈 {len(near)} 次，其中之後切進來 {len(came)} 次；往另一邊 {sum(1 for e in lamp if e.get('lamp') == 'away')} 次、"
         f"雙黃燈 {sum(1 for e in lamp if e.get('lamp') == 'both')} 次；切進來但沒看到打燈 {len(none)} 次")
  side = [e for e in ev if e.get("type") == "beside"]
  if side:
    out += f"；廣角看到旁邊打燈 {len(side)} 次，其中切進來 {sum(1 for e in side if e.get('in') is not None)} 次"
  if still:
    out += f"；我停著的時候看到 {still} 次 (不算在前面)"
  if early:
    out += f"；有亮紅框的 {len(early)} 次裡，方向燈 (看到兩下) 比紅框早: 中間值 {early[len(early) // 2]:.1f} 秒"
  return out


def _line(e: dict) -> str:
  """一筆寫短一點，整趟才列得下: 省略日期、沒有的項目"""
  d = {k: v for k, v in e.items() if v is not None and v is not False and k != "ser"}
  if isinstance(d.get("ts"), str):
    d["ts"] = d["ts"][11:]
  return json.dumps(d, ensure_ascii=False, separators=(",", ":"))


def report_lines(path: str | None = None, status: list[dict] | None = None, limit: int = MAX_REPORT) -> list[str]:
  """最近一趟全部列出來，更早的只列次數"""
  ev = read_lamps(path)
  trips = [d for d in status or [] if isinstance(d.get("start"), str)]
  out = ["(這一段是給 Claude 對照行車影像用的，不用看。只在背景記錄，不會提醒，也沒有控制車子)"]
  for d in reversed(status or []):
    st = d.get("stat") if isinstance(d.get("stat"), dict) else {}
    out.append(f"執行狀況 {d.get('start', '')} 起 {d.get('min', 0)} 分鐘: 看了 {d.get('frames', 0)} 張 (廣角 {d.get('wide', 0)})、每張 {d.get('ms', 0)} 毫秒 (最久 {d.get('ms_max', 0)})、"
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
