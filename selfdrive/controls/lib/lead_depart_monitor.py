"""
前車起步提醒 (Lead Departure Alert)

自車停住 (例如停紅燈) 且前車也停著時開始監看，前車開走而自車還沒動，就回報一次。
只負責判斷要不要提醒駕駛，不參與任何油門、煞車、轉向控制。
"""

# ***** 可以自行微調的數值 *****
MIN_EGO_STOP_TIME = 3.0    # [s]   自車至少停多久才開始監看，避免塞車走走停停一直響
MIN_LEAD_STILL_TIME = 1.0  # [s]   前車至少停多久才算「停著」
MAX_LEAD_DIST = 15.0       # [m]   只監看這個距離內的前車
DEPART_DIST = 1.5          # [m]   前車比原本停的位置多離開多遠才提醒 (調小 = 更早響，但也更容易誤報)
DEPART_SPEED = 1.0         # [m/s] 前車至少要有的速度 (1.0 m/s = 3.6 km/h)
MIN_ALERT_INTERVAL = 5.0   # [s]   兩次提醒的最短間隔

# ***** 雜訊過濾，一般不用動 *****
LEAD_STILL_SPEED = 0.5     # [m/s] 低於這個速度視為靜止
DEPART_COUNT = 3           # 連續幾筆雷達資料 (20Hz) 符合才成立
LEAD_LOST_TIME = 1.0       # [s]   前車短暫消失可以容忍的時間
LEAD_JUMP_DIST = 3.0       # [m]   距離瞬間跳動超過這個值，視為換了一個目標
REF_FILTER = 0.1           # 停車基準距離的低通濾波係數


class LeadDepartMonitor:
  def __init__(self):
    self.last_t: float | None = None
    self.last_alert_t: float | None = None
    self.reset()

  def reset(self) -> None:
    self.ego_stop_t: float | None = None
    self._reset_lead()

  def _reset_lead(self) -> None:
    self.armed = False
    self.still_t: float | None = None
    self.seen_t: float | None = None
    self.last_d = 0.0
    self.ref_d = 0.0
    self.depart_cnt = 0

  def update(self, t: float, ego_stopped: bool, gas_pressed: bool, lead_visible: bool, d_rel: float, v_lead: float) -> bool:
    """每收到一筆 radarState 呼叫一次，需要提醒的那一次回傳 True"""
    # 雷達資料中斷過，之前的狀態不可信
    if self.last_t is not None and t - self.last_t > LEAD_LOST_TIME:
      self.reset()
    self.last_t = t

    if not ego_stopped:
      self.reset()
      return False
    if self.ego_stop_t is None:
      self.ego_stop_t = t

    if not lead_visible:
      self.depart_cnt = 0
      if self.seen_t is not None and t - self.seen_t > LEAD_LOST_TIME:
        self._reset_lead()
      return False

    # 距離突然大幅跳動: 換成另一個目標了 (行人、橫向來車經過)，重新開始監看
    if self.seen_t is not None and abs(d_rel - self.last_d) > LEAD_JUMP_DIST:
      self._reset_lead()
    self.seen_t = t
    self.last_d = d_rel

    # 前車靜止: 更新基準距離，停夠久就開始監看
    if v_lead < LEAD_STILL_SPEED:
      self.depart_cnt = 0
      if self.still_t is None:
        self.still_t = t
        self.ref_d = d_rel
      self.ref_d += REF_FILTER * (d_rel - self.ref_d)
      if d_rel < MAX_LEAD_DIST and t - self.still_t >= MIN_LEAD_STILL_TIME and t - self.ego_stop_t >= MIN_EGO_STOP_TIME:
        self.armed = True
      return False

    if not self.armed:
      if v_lead >= DEPART_SPEED:
        self.still_t = None
      return False

    # 前車移動中: 速度和離開的距離都要達到，而且要持續
    departing = v_lead >= DEPART_SPEED and d_rel - self.ref_d >= DEPART_DIST
    self.depart_cnt = self.depart_cnt + 1 if departing else 0
    if self.depart_cnt < DEPART_COUNT:
      return False

    # 同一次起步只提醒一次，前車再次停住後才會重新監看
    self.armed = False
    self.still_t = None
    self.depart_cnt = 0

    # 駕駛已經踩油門就不用提醒
    recently_alerted = self.last_alert_t is not None and t - self.last_alert_t < MIN_ALERT_INTERVAL
    if gas_pressed or recently_alerted:
      return False
    self.last_alert_t = t
    return True
