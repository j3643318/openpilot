"""
雷達視線受阻的提示 (T.O.P)

Toyota 的雷達會自己回報狀態 (STATUS_MSG，由 opendbc_top 的 radar_interface.py 讀出來):
  status         0 沒有輸出 (啟動中；美國以外的車停住時也可能是 0)、1 正常、3 故障 (原廠會跳「雷達髒污」並停用跟車)
  preFault       不是 0 表示視線開始被擋住 (下雨、泥水、標誌髒了)，比 status 變成 3 更早
  invalidCounter 視線被擋住時會一直增加

這裡只做兩件事: 在行駛中確定視線受阻時提示駕駛、把每一趟看到的狀態加總起來附在 T.O.P 記錄頁。
不當成錯誤、不會因此解除系統，也不參與任何控制。上游的做法是狀態一異常就解除；
但美國以外的車停住時狀態可能就是 0，照抄的話每次停車都可能解除，所以先只提示，等看過這台車的實際數字再決定。
"""
from __future__ import annotations

MIN_V = 20 / 3.6       # [m/s] 車速高於這個才判斷 (停車、慢速時狀態可能本來就不是 1)
ON_TIME = 3.0          # [s] 連續異常這麼久才提示
OFF_TIME = 10.0        # [s] 連續正常這麼久才算恢復
NOTICE_TIME = 8.0      # [s] 每次提示在畫面上停留多久
AGAIN_TIME = 600.0     # [s] 一直沒恢復的話，每隔這麼久再提示一次
DATA_GAP = 1.0         # [s] 資料中斷超過這麼久就重新計時
OK, SOON, FAULT = 0, 1, 2


def new_stats() -> dict:
  return {"seen": False, "mv": [0.0] * 4, "st": [0.0] * 4, "pre": 0.0, "cnt_n": 0, "cnt_s": 0, "cnt_max": 0, "warn": 0}


class RadarHealthMonitor:
  def __init__(self):
    self.stats = new_stats()     # 交給 DriveStats 一起存檔 (鍵不會增減)
    self.level = OK
    self.notice = False
    self.t_prev: float | None = None
    self.bad_t = 0.0
    self.fault_t = 0.0
    self.good_t = 0.0
    self.notice_t = -1e9

  def update(self, t: float, v: float, seen: bool, status: int, pre_fault: int, counter: int) -> bool:
    """回傳現在要不要顯示提示"""
    dt = 0.0 if self.t_prev is None else t - self.t_prev
    self.t_prev = t
    if not 0.0 <= dt <= DATA_GAP:
      self.bad_t = self.fault_t = self.good_t = 0.0
      dt = 0.0
      if self.notice_t > t:
        self.notice_t = -1e9
    if not seen:
      self.notice = False
      return False

    s = self.stats
    s["seen"] = True
    moving = v >= MIN_V
    if moving:
      s["mv"][min(max(status, 0), 3)] += dt
      s["cnt_n"] += 1
      s["cnt_s"] += counter
      s["cnt_max"] = max(s["cnt_max"], counter)
      if pre_fault:
        s["pre"] += dt
    elif v < 0.3:
      s["st"][min(max(status, 0), 3)] += dt

    if moving:                       # 停下來的時候維持原本的判斷，不重新計時
      # status 3 也可能只是切到「定速不跟車」模式，所以一定要 preFault 也不正常才算視線受阻
      blocked = pre_fault != 0
      self.bad_t = self.bad_t + dt if blocked else 0.0
      self.fault_t = self.fault_t + dt if blocked and status == 3 else 0.0
      self.good_t = 0.0 if blocked else self.good_t + dt
      new = FAULT if self.fault_t >= ON_TIME else (max(self.level, SOON) if self.bad_t >= ON_TIME else self.level)
      if self.good_t >= OFF_TIME:
        new = OK
      if new > self.level or (new != OK and blocked and t - self.notice_t >= AGAIN_TIME):
        self.notice_t = t
        s["warn"] += 1
      self.level = new
    self.notice = self.level != OK and 0.0 <= t - self.notice_t < NOTICE_TIME
    return self.notice
