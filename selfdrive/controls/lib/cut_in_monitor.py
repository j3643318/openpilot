"""
隔壁車切入偵測 (Cut-in Monitor)

鏡頭模型除了回報「現在的前車」，還會預測「2 秒後」和「4 秒後」會變成前車的那台車，連同它現在的位置。
原本的程式只在把握超過五成時採用 2 秒後的預測，4 秒後的預測沒有使用。
這裡把兩組預測都拿來用：預測的那台車現在還偏在左邊或右邊、又不是目前的前車，就視為正在切入。
切入的判斷不分車速 (畫面紅框和提示音用)；另外回報「現在是否低於設定車速」，給提早減速用。
只負責判斷，不直接控制油門或煞車。

實車記錄顯示，鏡頭模型多半要等對方幾乎進到正前方才認得它，所以另外加了雷達版 (RadarSideMonitor)：
直接看雷達追到的隔壁車道車輛，相對於自己的行進路線往中間靠，就視為正在切入。
雷達版只用來亮紅框和響提示音，不會讓車子提早減速。
"""
import math
from bisect import bisect_right
from collections import deque

# ***** 可以自行微調的數值 *****
MAX_SPEED_KPH = 60         # [km/h] 提早減速只在低於設定車速時作用 (紅框和提示音不受限)。這是預設值，可在 設定 → T.O.P 調整
MIN_SET_KPH = 20           # [km/h] 設定可以調到的最低車速
MAX_SET_KPH = 60           # [km/h] 提早減速的設定車速上限
SPEED_HYST_KPH = 5         # [km/h] 啟用後要超過設定值這麼多才關閉，避免在設定值上下反覆開關
MIN_SPEED = 1.0            # [m/s] 自車幾乎停住時不提醒
PROB_2S = 0.30             # 「2 秒後會是前車」的把握超過這個值才算 (調低 = 更早提醒，但誤報變多)
PROB_4S = 0.45             # 「4 秒後會是前車」的把握超過這個值才算
MIN_LAT = 0.7              # [m] 對方現在至少偏離正前方這麼多才算「從旁邊進來」
MAX_LAT = 4.0              # [m] 偏離超過這個距離的不看 (隔兩個車道)
ON_TIME = 0.25             # [s] 連續符合這麼久才成立
HOLD_TIME = 0.8            # [s] 條件消失後，提醒再維持這麼久，避免閃爍
HOLD_WAIT = 1.5            # [s] 但剛才那台車還在旁邊、沒有退開 (慢慢靠過來，靠一下停一下)，就維持到這麼久，紅框才不會一直斷開
QUIET_AGAIN = 3.0          # [s] 紅框關掉後這麼久之內，同一台車又亮起來: 紅框照亮，提示音不再響
MAX_TIME = 6.0             # [s] 同一次提醒最長持續時間
TURN_DEG = 60.0            # [度] 自己的方向盤轉超過這麼多 (路口轉彎)，鏡頭版不判斷: 車頭在轉，正前方的車看起來也像從旁邊進來。
TURN_HOLD = 1.0            # [s] 轉回來以後再等這麼久。雷達版看的是離行進路線的距離，而且轉彎時常有真的切入，所以照常判斷

# ***** 雷達版可以微調的數值 *****
# 第一版要等 1 秒才亮框，實車記錄顯示亮的時候對方離中心只剩 1.7~2.3 公尺。這一版改成「一有明顯的橫向移動就算」:
# 比較對方現在的位置和 0.25~1.5 秒前的位置，往中間移動夠多、夠快就成立。
# 1019 上路後的記錄: 7 次提醒有 5 次對方沒有進來。3 次是時速 60 以上、44 公尺外並行的車 (1.5 秒內讀數飄了 1 公尺，每秒 0.7 公尺)，
# 1 次是近距離超過隔壁慢車時讀數來回晃。所以再加兩條: 每秒靠近的速度也按距離放大；讀數要一路往中間，不能是來回晃。
R_ON_TIME = 0.1            # [s] 雷達版連續符合這麼久就成立 (鏡頭版是 ON_TIME)
R_OFF_MIN = 0.8            # [m] 對方離我的行進路線中心至少這麼遠，才算「還在旁邊」
R_OFF_MAX = 3.0            # [m] 離中心超過這個距離的先不看
R_MOVE = 0.35              # [m] 往中間至少移動這麼多才算 (調低 = 更早提醒，但誤報變多)
R_MOVE_DIST = 15.0         # [m] 超過這個距離，上面的門檻按距離等比例放大 (實測雷達的左右讀數越遠越抖)
R_FAST_MOVE = 1.25         # 只觀察不到半秒就要成立的話，移動量要是 R_MOVE 的這麼多倍
R_LAT_V = 0.35             # [m/s] 而且平均每秒至少靠近這麼多 (超過 R_MOVE_DIST 一樣按距離放大)
R_STEADY = 0.25            # 半秒以前的每一筆位置，都要比現在更外面至少 R_MOVE 的這麼多倍: 來回晃的不算，要一路往中間靠才算
R_STEADY_AGE = 0.5         # [s] 上面那一條看的是這麼久以前的位置
R_SIB_D = 3.0              # [m] 大車 (遊覽車、貨車) 身上常有兩個以上的雷達點。旁邊前後差這麼多、
R_SIB_OFF = 1.0            # [m] 左右差這麼多、
R_SIB_V = 1.0              # [m/s] 速度也一樣的另一個點，視為同一台車
R_SIB_MOVE = 0.4           # 同一台車的另一個點，同一段時間沒有跟著往中間移動到這個比例: 是反射點在車身上滑動，不是車子靠過來
R_SIB_IN = 1.6             # [m] 但已經離中心這麼近 (真的壓進來了) 就不管上面這條，照樣提醒
R_HOP = 0.3                # [m] 一筆 (0.05 秒) 就往中間跳這麼多，是反射點換位置，不是車子在移動: 把這一跳扣掉再判斷一次。
R_HOP_DT = 0.12            # [s] 兩筆之間隔超過這麼久 (中間漏了幾筆) 就不算跳動，可能是真的在移動
R_HOP_IN = 1.7             # [m] 已經離中心這麼近就不管上面這條 (用實車紀錄的提醒重播: 真的切入沒有漏也沒有變慢)
R_PRED_T = 2.0             # [s] 照目前的速度，這麼久之後
R_PRED_OFF = 1.5           # [m] 會靠到離中心這麼近，才提醒
R_FAR_DIST = 25.0          # [m] 超過這個距離，至少要觀察半秒以上
R_MIN_V_LEAD = 1.5         # [m/s] 對方自己往前的速度至少這麼多 (排除護欄、路邊停的車、對向車)
R_AWAY_V = 2.5             # [m/s] 對方比我快這麼多、
R_AWAY_DIST = 12.0         # [m] 而且在這個距離以外: 正在拉開，不提醒
R_LEAD_FROM = 1.5          # [m] 對方貼得很近切進來時，鏡頭常常在它還沒到正前方就先認它當前車。最近 1.8 秒內它離中心曾經有這麼遠
R_LEAD_DIST = 12.0         # [m] 而且就在這個距離以內: 是剛從旁邊進來的前車，照樣提醒
R_WAIT_OUT = 0.3           # [m] 提醒過的車比它最靠近的時候退開這麼多，就不算還在旁邊等
R_BLINKER_HOLD = 2.0       # [s] 自己打方向燈時，以及關掉後這麼久之內，雷達版不判斷那一邊的車 (自己在變換車道，新車道的車看起來都像切進來)。
                           # 另一邊照常判斷: 自己往右換車道，左邊的車只會越離越遠，還會靠過來的就是真的切入 (2027-01-01 21:04:59)

# ***** 一般不用動 *****
LEAD_PROB = 0.5            # 原本程式認定前車的門檻
MIN_DIST = 0.5             # [m] 比這個還近的不看
SAME_CAR_DX = 2.5          # [m] 前後差距小於這個值，
SAME_CAR_DY = 1.0          # [m] 而且左右差距小於這個值，視為同一台車
R_MIN_DIST = 2.0           # [m] 雷達版: 比這個還近的不看
R_LAGS = (0.25, 0.35, 0.5, 0.75, 1.0, 1.5)   # [s] 雷達版: 和多久以前的位置比
R_AVG_N = 4                # 現在和當時的位置各取這麼多筆平均 (一筆 0.05 秒)
R_AVG_SPAN = 0.3           # [s] 這幾筆前後不能隔超過這麼久
R_WINDOW = 1.8             # [s] 每個目標保留這麼久的位置
R_MAX_LAT_V = 3.0          # [m/s] 橫向速度超過這個值視為雷達追錯目標
R_TRACK_GAP = 0.3          # [s] 同一個目標中斷超過這麼久，
R_JUMP = 0.5               # [m] 或位置一筆之內跳這麼多，就重新累積
R_HANDOVER_T = 0.25        # [s] 雷達常常替同一台車換編號: 舊編號消失這麼久之內，
R_HANDOVER_D = 1.5         # [m] 在前後差這麼多、
R_HANDOVER_OFF = 0.5       # [m] 左右差這麼多、
R_HANDOVER_V = 1.5         # [m/s] 速度差這麼多以內出現的新編號，視為同一台車，沿用先前的位置記錄
DATA_GAP = 1.0             # [s] 資料中斷超過這麼久就重新開始

RADAR_TO_CAMERA = 1.52     # [m] 與 radard 相同: 鏡頭到雷達 (車頭) 的距離

NONE, LEFT, RIGHT = 0, 1, 2


def max_dist(v_ego: float) -> float:
  """只看這個距離內的車 [m]，車速越快看越遠"""
  return max(15.0, 6.0 + 2.5 * v_ego)


class CutInMonitor:
  def __init__(self, max_speed_kph: float = MAX_SPEED_KPH):
    self.set_speed(max_speed_kph)
    self.last_t: float | None = None
    self.turn_t = -1e9                  # 最後一次「自己正在轉彎」的時間
    self.reset()

  def set_speed(self, max_speed_kph: float) -> None:
    """max_speed_kph: 提早減速的設定車速 (20 到 60)"""
    max_speed_kph = min(max(max_speed_kph, MIN_SET_KPH), MAX_SET_KPH)
    self.max_speed = max_speed_kph / 3.6                        # [m/s]
    self.max_speed_off = (max_speed_kph + SPEED_HYST_KPH) / 3.6  # [m/s]

  def reset(self) -> None:
    self.side = NONE                    # 目前提醒的方向: NONE / LEFT / RIGHT
    self.lead_idx: int | None = None    # 正在切入的是哪一組預測 (1 = 2 秒後, 2 = 4 秒後)，沒有就是 None (雷達版一律是 None)
    self.source = ""                    # 這次提醒是誰判斷的: "v" = 鏡頭預測, "r" = 雷達
    self.low_speed = False              # 正在提醒，而且車速低於提早減速的設定車速
    self.sound = False                  # 正在提醒 (不分車速)
    self.moving = False
    self.below_set = False
    self.pending_side = NONE
    self.pending_t = 0.0
    self.seen_t = 0.0
    self.on_t = 0.0
    self.off_t = -1e9                   # 紅框上次關掉的時間和方向
    self.off_side = NONE
    self.muted = False                  # 這次是同一台車又亮起來，提示音不再響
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

  def update(self, t: float, v_ego: float, leads: list[tuple[float, float, float]], radar_side: int = NONE, steer_deg: float = 0.0,
             waiting: int = NONE, again: bool = False) -> int:
    """每一筆資料呼叫一次，回傳目前提醒的方向。radar_side: 雷達版這一筆的判斷 (NONE / LEFT / RIGHT)、steer_deg: 方向盤角度、
    waiting: 雷達剛提醒過的車還在哪一邊沒有退開、again: 雷達這一筆判斷的就是剛提醒過的那一台"""
    if self.last_t is not None and not (0 <= t - self.last_t <= DATA_GAP):
      self.reset()
    self.last_t = t

    # 幾乎停住時不判斷；除此之外不分車速
    self.moving = v_ego > (MIN_SPEED * 0.5 if self.moving else MIN_SPEED)
    # 是否低於提早減速的設定車速
    self.below_set = v_ego < (self.max_speed_off if self.below_set else self.max_speed)

    if abs(steer_deg) > TURN_DEG:
      self.turn_t = t
    turning = 0 <= t - self.turn_t <= TURN_HOLD
    cand = self.find(v_ego, leads) if self.moving and not turning else None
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
      confirmed = t - self.pending_t >= (ON_TIME if idx is not None else R_ON_TIME)
      if confirmed and not self.blocked:
        if self.side == NONE:
          self.on_t = t
          self.muted = idx is None and again and side == self.off_side and t - self.off_t < QUIET_AGAIN
        if self.side == NONE or idx is not None:
          self.source = "v" if idx is not None else "r"
        self.side = side
        self.seen_t = t
        self.lead_idx = idx

    was = self.side
    if self.side != NONE:
      if t - self.on_t > MAX_TIME:
        # 持續太久 (例如有車一直並排)，先關掉，等這次條件消失後才會再提醒
        self.side = NONE
        self.lead_idx = None
        self.blocked = True
      elif t - self.seen_t > (HOLD_WAIT if waiting == self.side else HOLD_TIME):
        self.side = NONE
      if self.side == NONE:
        self.off_t, self.off_side = t, was

    self.low_speed = self.side != NONE and self.below_set
    self.sound = self.side != NONE and not self.muted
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


def sideways_move(h, off_now: float, min_move: float, min_lag: float, min_rate: float = R_LAT_V) -> tuple[float, float] | None:
  """
  h: 這個目標最近的位置 [(時間, 離中心的左右距離)]，新的在後面。
  比較「最近幾筆的平均」和「R_LAGS 秒前那幾筆的平均」，回傳往中間移動得最快、而且移動量夠多的那一組 (移動量, 每秒速度)。
  都不成立就回傳 None。
  """
  n = len(h)
  if n < 2 * R_AVG_N:
    return None
  pts = list(h)
  recent = pts[n - R_AVG_N:]
  if recent[-1][0] - recent[0][0] > R_AVG_SPAN:
    return None
  t_now = sum(q[0] for q in recent) / R_AVG_N
  o_now = sum(q[1] for q in recent) / R_AVG_N
  sign = 1.0 if off_now > 0 else -1.0
  best = None
  k = n - R_AVG_N   # 往回找: pts[:k] 是比「現在」更早的
  for lag in R_LAGS:
    if lag < min_lag:
      continue
    while k > 0 and pts[k - 1][0] > recent[-1][0] - lag:
      k -= 1
    if k < R_AVG_N:
      break
    old = pts[k - R_AVG_N:k]
    if old[-1][0] - old[0][0] > R_AVG_SPAN:
      continue
    dt = t_now - sum(q[0] for q in old) / R_AVG_N
    if dt <= 0:
      continue
    move = sign * (sum(q[1] for q in old) / R_AVG_N - o_now)
    rate = move / dt
    need = min_move * (R_FAST_MOVE if lag < 0.5 else 1.0)
    if move >= need and min_rate <= rate <= R_MAX_LAT_V and (best is None or rate > best[1]):
      best = (move, rate)
  if best is not None:
    # 來回晃的讀數也會湊出一段「往中間」的移動: 半秒以前只要有一筆已經跟現在差不多近，就不算
    t_old = recent[-1][0] - R_STEADY_AGE
    older = [sign * q[1] for q in pts if q[0] < t_old]
    if older and min(older) - sign * o_now < R_STEADY * min_move:
      return None
  return best


def without_hops(h, off_now: float):
  """把一筆之內往中間跳 R_HOP 以上的落差扣掉，回傳只剩連續移動的位置記錄。沒有這種跳動就原樣回傳"""
  sign = 1.0 if off_now > 0 else -1.0
  pts = list(h)
  shift = 0.0
  out = []
  for i in range(len(pts) - 1, -1, -1):
    out.append((pts[i][0], pts[i][1] - sign * shift))
    if i > 0:
      step = sign * (pts[i - 1][1] - pts[i][1])
      if step >= R_HOP and pts[i][0] - pts[i - 1][0] <= R_HOP_DT:
        shift += step
  return h if shift == 0.0 else out[::-1]


def _mean_at(h, t: float) -> float | None:
  """h 裡在時間 t 前後 0.12 秒內的平均左右位置；那個時候還沒有資料就回傳 None"""
  v = [o for ht, o in h if abs(ht - t) <= 0.12]
  return sum(v) / len(v) if v else None


class RadarSideMonitor:
  """雷達版切入判斷。位置一律用「相對於自己行進路線中心」的左右距離 (左為正)，所以彎道上隔壁車道的車不會被當成切入"""

  def __init__(self):
    self.hist: dict[int, deque] = {}
    self.offs: dict[int, float] = {}    # 每個雷達目標這一筆的左右距離 (記錄用)
    self.cand: dict | None = None       # 這一筆判斷為切入的目標 (記錄用)
    self.warned: dict | None = None     # 剛判斷為切入的那台車，跟著它的位置
    self.waiting = NONE                 # 那台車還在哪一邊，沒有進來也沒有退開
    self.again = False                  # 這一筆判斷為切入的，是剛才亮過紅框的那台車
    self.last: dict[int, tuple[float, float, float, float]] = {}   # 每個目標最後一筆 (時間, 前方距離, 左右距離, 速度)
    self.last_t: float | None = None
    self.blinker_t = {LEFT: -1e9, RIGHT: -1e9}   # 自己最後一次打左、右方向燈的時間

  def _adopt(self, t: float, d: float, off: float, v_lead: float, present: set, taken: set) -> deque | None:
    """
    新編號出現時，找剛消失 (這一筆已經不在)、位置和速度都對得上的舊編號，沿用它的位置記錄。
    雷達換編號時量到的可能是車身上的另一個點，所以把舊記錄整個平移到新的位置，不把這個落差當成移動。
    """
    best = None
    for old_id, (lt, ld, lo, lv) in self.last.items():
      if old_id in present or old_id in taken or old_id not in self.hist or not (0 < t - lt <= R_HANDOVER_T):
        continue
      if abs(d - ld) <= R_HANDOVER_D and abs(off - lo) <= R_HANDOVER_OFF and abs(v_lead - lv) <= R_HANDOVER_V:
        if best is None or abs(off - lo) < best[0]:
          best = (abs(off - lo), old_id, off - lo)
    if best is None:
      return None
    taken.add(best[1])
    return deque((ht, ho + best[2]) for ht, ho in self.hist[best[1]])

  def _same_car_stayed(self, tid: int, t: float, move: float, rate: float, seen: dict) -> bool:
    """同一台車身上的另一個雷達點，在同一段時間裡是不是留在原地 (代表車子沒有真的靠過來)"""
    _, d, off, v = seen[tid]
    if abs(off) < R_SIB_IN:
      return False
    sign = 1.0 if off > 0 else -1.0
    t_old = t - 0.1 - move / rate
    was = _mean_at(self.hist[tid], t_old)
    if was is None:
      return False
    for sid, (_, sd, soff, sv) in seen.items():
      if sid == tid or soff * sign <= 0 or abs(sd - d) > R_SIB_D or abs(sv - v) > R_SIB_V:
        continue
      s_was, s_now = _mean_at(self.hist[sid], t_old), _mean_at(self.hist[sid], t - 0.1)
      if s_was is None or s_now is None or abs(s_was - was) > R_SIB_OFF:
        continue
      if sign * (s_was - s_now) < R_SIB_MOVE * move:
        return True
    return False

  def _follow_warned(self, t: float, best, seen: dict, lead_id: int, clear: dict) -> None:
    """跟著剛提醒過的那台車 (雷達換了編號，或換成車身上另一個點也認得)，看它是不是還在旁邊"""
    w = self.warned
    if w is not None and (t - w["t"] > QUIET_AGAIN + HOLD_WAIT or t - w["seen"] > R_TRACK_GAP or
                          not clear[LEFT if w["off"] > 0 else RIGHT]):
      w = None
    same = None
    if w is not None:
      sign = 1.0 if w["off"] > 0 else -1.0
      for tid, (_, d, off, v) in seen.items():
        if off * sign <= 0 or abs(d - w["d"]) > R_SIB_D or abs(v - w["v"]) > R_SIB_V or abs(off - w["off"]) > R_SIB_OFF:
          continue
        far = (tid != w["id"], abs(off - w["off"]))
        if same is None or far < same[0]:
          same = (far, tid, d, off, v)
    self.again = False
    self.waiting = NONE
    if best is not None:
      tid, d, off = best[:3]
      v, near = seen[tid][3], abs(off)
      run_t, was_lit, lit = t, False, False                # 這次連續符合從什麼時候開始、在那之前有沒有亮過紅框、現在有沒有
      if w is not None and off * w["off"] > 0 and (tid == w["id"] or (abs(d - w["d"]) <= R_SIB_D and abs(off - w["off"]) <= R_SIB_OFF and
                                                                      abs(v - w["v"]) <= R_SIB_V)):
        near = min(near, w["near"] + (near - abs(w["off"]) if tid != w["id"] else 0.0))
        run_t, was_lit, lit = (w["run"], w["was_lit"], w["lit"]) if w["run"] is not None else (t, w["lit"], w["lit"])
      w = {"t": t, "seen": t, "id": tid, "d": d, "off": off, "v": v, "near": near, "run": run_t, "was_lit": was_lit,
           "lit": lit or t - run_t >= R_ON_TIME - 0.01}
      self.again = was_lit
      self.waiting = LEFT if off > 0 else RIGHT
    elif same is not None:
      _, tid, d, off, v = same
      # 換成車身上另一個點的話，左右會差一截: 最靠近的位置跟著平移 (上面也是)
      shift = abs(off) - abs(w["off"]) if tid != w["id"] else 0.0
      near = min(w["near"] + shift, abs(off))
      w.update(seen=t, id=tid, d=d, off=off, v=v, near=near, run=None)
      if tid != lead_id and R_OFF_MIN <= abs(off) <= near + R_WAIT_OUT:
        self.waiting = LEFT if off > 0 else RIGHT
    elif w is not None:
      w["run"] = None
    self.warned = w

  def update(self, t: float, v_ego: float, pts, path, lead_d: float | None, lead_id: int, blinker: bool, blinker_side: int = NONE) -> int:
    """
    pts: 雷達目標 [(編號, 前方距離, 左右位置(左為正), 相對速度, 對方速度, 是否為實測)]
    path: 模型規劃的行進路線 (xs, ys)，ys 右為正；沒有就不判斷
    lead_d / lead_id: 目前前車的距離與雷達編號 (沒有前車: None / -1)
    blinker: 自己有沒有打方向燈、blinker_side: 打的是哪一邊 (NONE = 不知道或雙黃燈，兩邊都不判斷)
    """
    if self.last_t is not None and not (0 <= t - self.last_t <= DATA_GAP):
      self.hist.clear()
      self.last.clear()
      self.warned = None
    self.last_t = t
    if blinker:
      for side in ((blinker_side,) if blinker_side in (LEFT, RIGHT) else (LEFT, RIGHT)):
        self.blinker_t[side] = t
    clear = {side: t - self.blinker_t[side] > R_BLINKER_HOLD for side in (LEFT, RIGHT)}
    limit = max_dist(v_ego)

    self.cand = None
    offs: dict[int, float] = {}
    seen: dict[int, tuple[float, float, float, float]] = {}
    taken: set = set()
    present = {q[0] for q in pts}
    best = None
    found = []
    if path is not None:
      xs, ys = path
      for tid, d, y, v_rel, v_lead, measured in pts:
        if not (math.isfinite(d) and math.isfinite(y) and math.isfinite(v_lead)):
          continue
        py = path_lateral(d + RADAR_TO_CAMERA, xs, ys)
        if py is None:
          continue
        off = y + py
        offs[tid] = off
        seen[tid] = (t, d, off, v_lead)
        h = self.hist.get(tid)
        if h is None:
          h = self._adopt(t, d, off, v_lead, present, taken)
          if h is None:
            h = deque()
          self.hist[tid] = h
        elif t - h[-1][0] > R_TRACK_GAP or abs(off - h[-1][1]) > R_JUMP:
          h = self.hist[tid] = deque()
        h.append((t, off))
        while t - h[0][0] > R_WINDOW:
          h.popleft()

        if not clear[LEFT if off > 0 else RIGHT] or not measured or v_ego <= MIN_SPEED:
          continue
        if not (R_MIN_DIST < d < limit) or not (v_lead >= R_MIN_V_LEAD):
          continue
        if v_rel > R_AWAY_V and d > R_AWAY_DIST:
          continue
        if tid == lead_id or (lead_d is not None and d > lead_d - SAME_CAR_DX):
          # 就是目前的前車，或是切進前車更前面的車: 不用提醒。
          # 例外: 前車就是它 (雷達編號相同，或只有鏡頭認得、距離對得上)，而且它剛剛還在旁邊
          is_lead = tid == lead_id or (lead_id < 0 and abs(d - lead_d) <= R_SIB_D)
          if not (is_lead and d <= R_LEAD_DIST and max(abs(q[1]) for q in h) >= R_LEAD_FROM):
            continue
        if not (R_OFF_MIN <= abs(off) <= R_OFF_MAX):
          continue
        far_k = max(1.0, d / R_MOVE_DIST)
        mv = sideways_move(h, off, R_MOVE * far_k, 0.5 if d > R_FAR_DIST else 0.0, R_LAT_V * far_k)
        if mv is not None and abs(off) >= R_HOP_IN:
          smooth = without_hops(h, off)
          if smooth is not h:
            mv = sideways_move(smooth, off, R_MOVE * far_k, 0.5 if d > R_FAR_DIST else 0.0, R_LAT_V * far_k)
        if mv is None:
          continue
        move, rate = mv
        if abs(off) - rate * R_PRED_T > R_PRED_OFF:
          continue
        found.append((tid, d, off, rate, move))
      for c in found:   # 等這一筆所有雷達點都看過，才比對同一台車的其他點
        if (best is None or c[1] < best[1]) and not self._same_car_stayed(c[0], t, c[4], c[3], seen):
          best = c

    for tid in list(self.hist):
      if tid not in offs and (tid not in self.last or t - self.last[tid][0] > R_HANDOVER_T):
        del self.hist[tid]   # 剛消失的先留一下，等新編號來接
    for tid in list(self.last):
      if tid not in seen and t - self.last[tid][0] > R_HANDOVER_T:
        del self.last[tid]
    self.last.update(seen)
    self.offs = offs
    self._follow_warned(t, best, seen, lead_id, clear)
    if best is None:
      return NONE
    self.cand = {"id": int(best[0]), "d": float(best[1]), "off": float(best[2]), "lv": float(best[3]), "mv": float(best[4])}
    return LEFT if best[2] > 0 else RIGHT
