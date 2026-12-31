"""
自動煞停維持: 保持中定期把煞車請求放開一下再接上。

Toyota 的煞車電腦 (ESP) 大約 10 秒沒有看到「放開」就會自己鬆掉煞車，儀表跳「碰撞預防系統故障」，車子可能溜車。
原本的做法是每 7.3 秒放開 1 個訊息 (20 毫秒)，漏掉一次，下一次就是 14.6 秒，超過上限。這裡改成:

  1. 每 5 秒放開 2 個訊息 (40 毫秒)，從開始保持 (或上一次放開) 起算。
  2. 放開以後看煞車力道有沒有短暫下降，沒有就是 ESP 漏收，0.5 秒後再放一次，最多連續 5 次。
     這台車沒有回報煞車力道的話，每次都多放開一次當保險。
  3. 保持中煞車燈訊號亮過又熄掉，表示 ESP 已經放掉煞車: 馬上再放開、接上一次。

做法和數值來自 herizon1054/openpilot dp1.0-custom 的 auto_brake_hold.py (參考 Candy0707、AlexandreSato)，數值是用
COROLLA TSS2 的實車記錄量出來的。什麼時候開始、結束保持，沿用原本的條件 (carstate)，安全晶片規則也沒有更動。
"""
PERIOD = 252          # 訊息數 (每秒 50 個)，約 5 秒
CUT = 2               # 放開幾個訊息
VERIFY = 10           # 放開後 0.2 秒內要看到力道下降
RETRY = 25            # 沒看到: 0.5 秒後再放一次
MAX_RETRY = 5
DIP_N = 200.0         # [N] 至少下降這麼多才算 ESP 有收到
MIN_FORCE = 1000.0    # [N] 放開前力道低於這個就不檢查
REARM = 50            # 放開 1 秒後才開始看煞車燈訊號


class BrakeHoldRefresh:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.msgs = 0                 # 開始保持 / 上次放開以後送了幾個訊息
    self.cut_left = 0
    self.verify_left = 0
    self.ref_force = 0.0          # 放開前的力道
    self.dip_seen = False
    self.retries = 0
    self.lights_seen = False

  def _start_cut(self, force: float | None) -> None:
    self.ref_force = force if force is not None else 0.0
    self.dip_seen = False
    self.verify_left = 0
    self.cut_left = CUT

  def _check_dip(self, force_min: float) -> None:
    self.dip_seen = self.dip_seen or force_min <= self.ref_force - DIP_N

  def update(self, force: float | None, force_min: float, lights: bool) -> bool:
    """保持中，每送一個訊息前呼叫一次。force: 目前煞車力道 (None = 沒有這個訊息)，force_min: 上次呼叫以後的最小值，
    lights: 煞車燈訊號。回傳這個訊息要不要踩著煞車 (False = 放開)"""
    self.msgs += 1
    if self.cut_left == 0:
      if self.verify_left > 0:
        self._check_dip(force_min)
        self.verify_left -= 1
        if self.dip_seen:
          self.verify_left = 0
          self.retries = 0
        elif self.verify_left == 0 and self.ref_force >= MIN_FORCE and self.retries < MAX_RETRY:
          self.retries += 1
          self.msgs = PERIOD - RETRY
      elif force is None and self.retries == 1:                 # 沒辦法檢查: 半秒後固定再放一次
        self.retries = 2
        self.msgs = PERIOD - RETRY - 1
      self.lights_seen = self.lights_seen or lights
      dropped = self.lights_seen and not lights and self.msgs >= REARM
      if self.msgs < PERIOD and not dropped:
        return True
      if dropped:
        self.lights_seen = False                # 等煞車燈再亮起，才會再補一次
      self._start_cut(force)
    else:
      self._check_dip(force_min)
    self.cut_left -= 1
    if self.cut_left == 0:
      self.msgs = 0
      self.verify_left = VERIFY if force is not None else 0
      if force is None:
        self.retries = 1 if self.retries != 2 else 0
    return False
