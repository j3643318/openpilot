"""
塞車時緩和加速 (T.O.P)

塞車時前車常常是「衝一下、馬上又煞」。原本的做法是前車一動就盡量跟上 (時速 10 公里以下，連 Eco 的加速上限都是 2.0)，
追上的時候前車已經在煞，只好跟著急煞。人在塞車時會估車陣的平均速度，慢慢跟、讓距離去吸收忽快忽慢。

這裡照同樣的想法: 記住前車最近的平均速度，自己已經跟車陣差不多快時就不再用力加速。

* 只會把「加速上限」調低，不改煞車、不改跟車距離、不改最低減速度，所以不會讓煞車變晚或變輕。
* 只在塞車時作用: 停紅燈超過幾秒後的起步、前車真的開走 (時速 35 以上)、或沒有前車時都不介入。
* 跟前車的距離拉得比平常多時逐步放開，避免落後太多。
"""
from __future__ import annotations
import numpy as np

AVG_TAU = 10.0                     # [s] 前車平均速度的時間常數
V_AVG_ON, V_AVG_OFF = 30 / 3.6, 36 / 3.6     # [m/s] 前車平均速度低於/高於這個: 進入/離開塞車
V_NOW_OFF = 35 / 3.6               # [m/s] 前車或自己現在的速度高於這個就離開塞車
CRAWL_TIME = 12.0                  # [s] 連續低速移動這麼久才算塞車
STOP_TIME = 4.0                    # [s] 停住超過這麼久，下一次起步當作紅燈起步，不介入
V_STOP = 0.3                       # [m/s]
DIFF_BP = [-1.0, 0.0, 1.5, 3.0]    # [m/s] 自己比車陣平均快多少
DIFF_V = [0.80, 0.60, 0.35, 0.20]  # [m/s2] 這時的加速上限
GAP_BP = [6.0, 16.0]               # [m] 比平常的跟車距離多出這麼多時，從開始放開到完全放開
GAP_T, GAP_STOP = 1.35, 5.0        # 平常的跟車距離 = GAP_T * 車速 + GAP_STOP (2 格)


class JamSmoother:
  def __init__(self, dt: float):
    self.dt = dt
    self.active = False
    self.reset()

  def reset(self) -> None:
    self.active = False
    self.v_avg: float | None = None
    self.crawl_t = 0.0
    self.stop_t = 0.0

  def update(self, max_accel: float, v_ego: float, has_lead: bool, d_rel: float, v_lead: float) -> float:
    """回傳新的加速上限，永遠不會比原本的高"""
    if not (has_lead and np.isfinite([v_ego, d_rel, v_lead]).all()):
      self.reset()
      return max_accel

    v_lead = max(v_lead, 0.0)
    self.v_avg = v_lead if self.v_avg is None else self.v_avg + (v_lead - self.v_avg) * self.dt / AVG_TAU

    self.stop_t = self.stop_t + self.dt if v_ego < V_STOP else 0.0
    if self.stop_t > STOP_TIME or max(v_ego, v_lead) > V_NOW_OFF:
      self.crawl_t = 0.0
    elif v_ego >= V_STOP:
      self.crawl_t += self.dt

    self.active = self.crawl_t >= CRAWL_TIME and self.v_avg < (V_AVG_OFF if self.active else V_AVG_ON)
    if not self.active:
      return max_accel

    cap = float(np.interp(v_ego - self.v_avg, DIFF_BP, DIFF_V))
    extra = d_rel - (GAP_T * v_ego + GAP_STOP)
    cap += (max(max_accel, cap) - cap) * float(np.interp(extra, GAP_BP, [0.0, 1.0]))
    return min(max_accel, cap)
