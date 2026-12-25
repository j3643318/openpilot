"""
隔壁車切入偵測 (Cut-in Monitor)

鏡頭模型除了回報「現在的前車」，還會預測「2 秒後」和「4 秒後」會變成前車的那台車，連同它現在的位置。
原本的程式只在把握超過五成時採用 2 秒後的預測，4 秒後的預測沒有使用。
這裡把兩組預測都拿來用：預測的那台車現在還偏在左邊或右邊、又不是目前的前車，就視為正在切入。
切入的判斷不分車速 (畫面紅框用)；另外回報「現在是否低於設定車速」，提示音和提早減速各有自己的設定車速。
只負責判斷，不直接控制油門或煞車。

實車記錄顯示，鏡頭模型多半要等對方幾乎進到正前方才認得它，所以另外加了雷達版 (RadarSideMonitor)：
直接看雷達追到的隔壁車道車輛，相對於自己的行進路線往中間靠，就視為正在切入。
雷達版只用來亮紅框和響提示音，不會讓車子提早減速。
"""
import math
from bisect import bisect_right
from collections import deque

# ***** 可以自行微調的數值 *****
MAX_SPEED_KPH = 60         # [km/h] 提示音、提早減速只在低於各自的設定車速時作用 (紅框不受限)。這是兩者的預設值，可在 設定 → T.O.P 調整
MIN_SET_KPH = 20           # [km/h] 設定可以調到的最低車速
MAX_SET_KPH = 60           # [km/h] 提早減速的設定車速上限
SOUND_MAX_SET_KPH = 100    # [km/h] 提示音的設定車速上限；設定超過這個值 = 不限車速
SPEED_HYST_KPH = 5         # [km/h] 啟用後要超過設定值這麼多才關閉，避免在設定值上下反覆開關
MIN_SPEED = 1.0            # [m/s] 自車幾乎停住時不提醒
PROB_2S = 0.30             # 「2 秒後會是前車」的把握超過這個值才算 (調低 = 更早提醒，但誤報變多)
PROB_4S = 0.45             # 「4 秒後會是前車」的把握超過這個值才算
MIN_LAT = 0.7              # [m] 對方現在至少偏離正前方這麼多才算「從旁邊進來」
MAX_LAT = 4.0              # [m] 偏離超過這個距離的不看 (隔兩個車道)
ON_TIME = 0.25             # [s] 連續符合這麼久才成立
HOLD_TIME = 0.8            # [s] 條件消失後，提醒再維持這麼久，避免閃爍
MAX_TIME = 6.0             # [s] 同一次提醒最長持續時間

# ***** 雷達版可以微調的數值 (第一版是照道理訂的，要靠實車記錄再調) *****
R_OFF_MIN = 0.8            # [m] 對方離我的行進路線中心至少這麼遠，才算「還在旁邊」
R_OFF_MAX = 2.6            # [m] 離中心超過這個距離的先不看 (還在隔壁車道正中間)
R_LAT_V = 0.4              # [m/s] 往中間靠的速度至少這麼多 (調低 = 更早提醒，但誤報變多)
R_PRED_T = 1.5             # [s] 照目前的速度，這麼久之後
R_PRED_OFF = 1.5           # [m] 會靠到離中心這麼近，才提醒
R_MIN_V_LEAD = 1.5         # [m/s] 對方自己往前的速度至少這麼多 (排除護欄、路邊停的車、對向車)
R_AWAY_V = 2.5             # [m/s] 對方比我快這麼多、
R_AWAY_DIST = 12.0         # [m] 而且在這個距離以外: 正在拉開，不提醒
R_BLINKER_HOLD = 2.0       # [s] 自己打方向燈時，以及關掉後這麼久之內，雷達版不判斷 (自己在變換車道)

# ***** 一般不用動 *****
LEAD_PROB = 0.5            # 原本程式認定前車的門檻
MIN_DIST = 0.5             # [m] 比這個還近的不看
SAME_CAR_DX = 2.5          # [m] 前後差距小於這個值，
SAME_CAR_DY = 1.0          # [m] 而且左右差距小於這個值，視為同一台車
R_MIN_DIST = 2.0           # [m] 雷達版: 比這個還近的不看
R_WINDOW = 1.0             # [s] 雷達版: 用最近這段時間的位置算橫向速度 (太短的話，雷達左右位置的雜訊就會被當成移動)
R_MIN_PTS = 14             # 這段時間內至少要有這麼多筆
R_MIN_SPAN = 0.75          # [s] 而且前後至少隔這麼久
R_MAX_RESID = 0.3          # [m] 位置跳動超過這個程度就不採信
R_MAX_LAT_V = 4.0          # [m/s] 橫向速度超過這個值視為雷達追錯目標
R_TRACK_GAP = 0.3          # [s] 同一個目標中斷超過這麼久，
R_JUMP = 1.5               # [m] 或位置一下子跳這麼多，就重新累積
DATA_GAP = 1.0             # [s] 資料中斷超過這麼久就重新開始

RADAR_TO_CAMERA = 1.52     # [m] 與 radard 相同: 鏡頭到雷達 (車頭) 的距離

NONE, LEFT, RIGHT = 0, 1, 2


def max_dist(v_ego: float) -> float:
  """只看這個距離內的車 [m]，車速越快看越遠"""
  return max(15.0, 6.0 + 2.5 * v_ego)


class CutInMonitor:
  def __init__(self, max_speed_kph: float = MAX_SPEED_KPH, sound_max_kph: float | None = MAX_SPEED_KPH):
    self.set_speeds(max_speed_kph, sound_max_kph)
    self.last_t: float | None = None
    self.reset()

  def set_speeds(self, max_speed_kph: float, sound_max_kph: float | None) -> None:
    """max_speed_kph: 提早減速的設定車速 (20 到 60)。sound_max_kph: 提示音的設定車速 (20 到 100)，None 或超過 100 = 不限車速"""
    max_speed_kph = min(max(max_speed_kph, MIN_SET_KPH), MAX_SET_KPH)
    self.max_speed = max_speed_kph / 3.6                        # [m/s]
    self.max_speed_off = (max_speed_kph + SPEED_HYST_KPH) / 3.6  # [m/s]
    if sound_max_kph is None or not (sound_max_kph <= SOUND_MAX_SET_KPH):
      self.sound_max_speed = self.sound_max_speed_off = float('inf')
    else:
      sound_max_kph = max(sound_max_kph, MIN_SET_KPH)
      self.sound_max_speed = sound_max_kph / 3.6
      self.sound_max_speed_off = (sound_max_kph + SPEED_HYST_KPH) / 3.6

  def reset(self) -> None:
    self.side = NONE                    # 目前提醒的方向: NONE / LEFT / RIGHT
    self.lead_idx: int | None = None    # 正在切入的是哪一組預測 (1 = 2 秒後, 2 = 4 秒後)，沒有就是 None (雷達版一律是 None)
    self.source = ""                    # 這次提醒是誰判斷的: "v" = 鏡頭預測, "r" = 雷達
    self.low_speed = False              # 正在提醒，而且車速低於提早減速的設定車速
    self.sound = False                  # 正在提醒，而且車速低於提示音的設定車速 (或設定為不限車速)
    self.moving = False
    self.below_set = False
    self.below_sound = False
    self.pending_side = NONE
    self.pending_t = 0.0
    self.seen_t = 0.0
    self.on_t = 0.0
    self.blocked = False

  @staticmethod
  def find(v_ego: float, leads: list[tuple[float, float, float]]) -> tuple[int, int] | None:
    """leads: 三組預測 (現在、2 秒後、4 秒後) 的 (把握, 前方距離 x, 左右位置 y)，y 往右為正。回傳 (哪一組, 方向)"""
    if len(leads) < 3:
      return None
    prob0, x0, y0 = leads[0]
    for idx, min_prob in ((1, PROB_2S), (2, PROB_4S)):
      prob, x, y = leads[idx]
      if prob < min_prob:
        continue
      if not (MIN_DIST < x - RADAR_TO_CAMERA < max_dist(v_ego)):
        continue
      if not (MIN_LAT <= abs(y) <= MAX_LAT):
        continue
      if prob0 > LEAD_PROB:
        # 就是目前的前車，或是切進前車更前面的車: 都不用另外處理
        if abs(x - x0) < SAME_CAR_DX and abs(y - y0) < SAME_CAR_DY:
          continue
        if x > x0 - SAME_CAR_DX:
          continue
      return idx, (LEFT if y < 0 else RIGHT)
    return None

  def update(self, t: float, v_ego: float, leads: list[tuple[float, float, float]], radar_side: int = NONE) -> int:
    """每一筆資料呼叫一次，回傳目前提醒的方向。radar_side: 雷達版這一筆的判斷 (NONE / LEFT / RIGHT)"""
    if self.last_t is not None and not (0 <= t - self.last_t <= DATA_GAP):
      self.reset()
    self.last_t = t

    # 幾乎停住時不判斷；除此之外不分車速
    self.moving = v_ego > (MIN_SPEED * 0.5 if self.moving else MIN_SPEED)
    # 是否低於設定車速 (提早減速、提示音各一個)
    self.below_set = v_ego < (self.max_speed_off if self.below_set else self.max_speed)
    self.below_sound = v_ego < (self.sound_max_speed_off if self.below_sound else self.sound_max_speed)

    cand = self.find(v_ego, leads) if self.moving else None
    if cand is None and self.moving and radar_side in (LEFT, RIGHT):
      cand = (None, radar_side)   # 只有雷達看到: 亮框、響提示音，但 lead_idx 是 None，不會提早減速
    self.lead_idx = None

    if cand is None:
      self.pending_side = NONE
      self.blocked = False
    else:
      idx, side = cand
      if side != self.pending_side:
        self.pending_side = side
        self.pending_t = t
      confirmed = t - self.pending_t >= ON_TIME
      if confirmed and not self.blocked:
        if self.side == NONE:
          self.on_t = t
        if self.side == NONE or idx is not None:
          self.source = "v" if idx is not None else "r"
        self.side = side
        self.seen_t = t
        self.lead_idx = idx

    if self.side != NONE:
      if t - self.on_t > MAX_TIME:
        # 持續太久 (例如有車一直並排)，先關掉，等這次條件消失後才會再提醒
        self.side = NONE
        self.lead_idx = None
        self.blocked = True
      elif t - self.seen_t > HOLD_TIME:
        self.side = NONE

    self.low_speed = self.side != NONE and self.below_set
    self.sound = self.side != NONE and self.below_sound
    return self.side


def path_lateral(x: float, xs, ys) -> float | None:
  """行進路線在前方 x 公尺處的左右位置 (右為正)。資料不能用就回傳 None"""
  n = min(len(xs), len(ys))
  if n < 2:
    return None
  if x <= xs[0]:
    y = ys[0]
  elif x >= xs[n - 1]:
    y = ys[n - 1]
  else:
    i = min(max(bisect_right(xs, x, 0, n), 1), n - 1)
    x0, x1 = xs[i - 1], xs[i]
    y = ys[i] if x1 <= x0 else ys[i - 1] + (ys[i] - ys[i - 1]) * (x - x0) / (x1 - x0)
  return y if math.isfinite(y) else None


def fit_line(h) -> tuple[float, float] | None:
  """h: [(t, 位置)]。回傳 (每秒移動多少, 跳動程度)。資料太少就回傳 None"""
  n = len(h)
  if n < R_MIN_PTS or h[-1][0] - h[0][0] < R_MIN_SPAN:
    return None
  mt = sum(p[0] for p in h) / n
  mo = sum(p[1] for p in h) / n
  stt = sum((p[0] - mt) ** 2 for p in h)
  if stt <= 0:
    return None
  slope = sum((p[0] - mt) * (p[1] - mo) for p in h) / stt
  resid = math.sqrt(sum((p[1] - mo - slope * (p[0] - mt)) ** 2 for p in h) / n)
  return slope, resid


class RadarSideMonitor:
  """雷達版切入判斷。位置一律用「相對於自己行進路線中心」的左右距離 (左為正)，所以彎道上隔壁車道的車不會被當成切入"""

  def __init__(self):
    self.hist: dict[int, deque] = {}
    self.offs: dict[int, float] = {}    # 每個雷達目標這一筆的左右距離 (記錄用)
    self.cand: dict | None = None       # 這一筆判斷為切入的目標 (記錄用)
    self.last_t: float | None = None
    self.blinker_t = -1e9

  def update(self, t: float, v_ego: float, pts, path, lead_d: float | None, lead_id: int, blinker: bool) -> int:
    """
    pts: 雷達目標 [(編號, 前方距離, 左右位置(左為正), 相對速度, 對方速度, 是否為實測)]
    path: 模型規劃的行進路線 (xs, ys)，ys 右為正；沒有就不判斷
    lead_d / lead_id: 目前前車的距離與雷達編號 (沒有前車: None / -1)
    """
    if self.last_t is not None and not (0 <= t - self.last_t <= DATA_GAP):
      self.hist.clear()
    self.last_t = t
    if blinker:
      self.blinker_t = t
    quiet = t - self.blinker_t > R_BLINKER_HOLD
    limit = max_dist(v_ego)

    self.cand = None
    offs: dict[int, float] = {}
    best = None
    if path is not None:
      xs, ys = path
      for tid, d, y, v_rel, v_lead, measured in pts:
        if not (math.isfinite(d) and math.isfinite(y)):
          continue
        py = path_lateral(d + RADAR_TO_CAMERA, xs, ys)
        if py is None:
          continue
        off = y + py
        offs[tid] = off
        h = self.hist.get(tid)
        if h is None or t - h[-1][0] > R_TRACK_GAP or abs(off - h[-1][1]) > R_JUMP:
          h = self.hist[tid] = deque()
        h.append((t, off))
        while t - h[0][0] > R_WINDOW:
          h.popleft()

        if not quiet or not measured or v_ego <= MIN_SPEED:
          continue
        if not (R_MIN_DIST < d < limit) or not (v_lead >= R_MIN_V_LEAD):
          continue
        if v_rel > R_AWAY_V and d > R_AWAY_DIST:
          continue
        if tid == lead_id or (lead_d is not None and d > lead_d - SAME_CAR_DX):
          continue   # 就是目前的前車，或是切進前車更前面的車
        if not (R_OFF_MIN <= abs(off) <= R_OFF_MAX):
          continue
        fit = fit_line(h)
        if fit is None:
          continue
        slope, resid = fit
        toward = -slope if off > 0 else slope
        if not (R_LAT_V <= toward <= R_MAX_LAT_V) or resid > R_MAX_RESID:
          continue
        if abs(off) - toward * R_PRED_T > R_PRED_OFF:
          continue
        if best is None or d < best[1]:
          best = (tid, d, off, toward)

    for tid in list(self.hist):
      if tid not in offs:
        del self.hist[tid]
    self.offs = offs
    if best is None:
      return NONE
    self.cand = {"id": int(best[0]), "d": float(best[1]), "off": float(best[2]), "lv": float(best[3])}
    return LEFT if best[2] > 0 else RIGHT
