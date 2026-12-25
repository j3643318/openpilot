"""
隔壁車切入偵測 (Cut-in Monitor)

鏡頭模型除了回報「現在的前車」，還會預測「2 秒後」和「4 秒後」會變成前車的那台車，連同它現在的位置。
原本的程式只在把握超過五成時採用 2 秒後的預測，4 秒後的預測沒有使用。
這裡把兩組預測都拿來用：預測的那台車現在還偏在左邊或右邊、又不是目前的前車，就視為正在切入。
切入的判斷不分車速 (畫面紅框用)；另外回報「現在是否低於設定車速」，提示音和提早減速各有自己的設定車速。
只負責判斷，不直接控制油門或煞車。
"""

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

# ***** 一般不用動 *****
LEAD_PROB = 0.5            # 原本程式認定前車的門檻
MIN_DIST = 0.5             # [m] 比這個還近的不看
SAME_CAR_DX = 2.5          # [m] 前後差距小於這個值，
SAME_CAR_DY = 1.0          # [m] 而且左右差距小於這個值，視為同一台車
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
    self.lead_idx: int | None = None    # 正在切入的是哪一組預測 (1 = 2 秒後, 2 = 4 秒後)，沒有就是 None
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

  def update(self, t: float, v_ego: float, leads: list[tuple[float, float, float]]) -> int:
    """每一筆資料呼叫一次，回傳目前提醒的方向"""
    if self.last_t is not None and not (0 <= t - self.last_t <= DATA_GAP):
      self.reset()
    self.last_t = t

    # 幾乎停住時不判斷；除此之外不分車速
    self.moving = v_ego > (MIN_SPEED * 0.5 if self.moving else MIN_SPEED)
    # 是否低於設定車速 (提早減速、提示音各一個)
    self.below_set = v_ego < (self.max_speed_off if self.below_set else self.max_speed)
    self.below_sound = v_ego < (self.sound_max_speed_off if self.below_sound else self.sound_max_speed)

    cand = self.find(v_ego, leads) if self.moving else None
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
