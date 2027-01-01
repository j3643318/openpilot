"""
前車急煞快反應 (T.O.P)

跟車距離的三種設定，除了距離不同，煞車反應的快慢也不同: 1 格最快、2 格普通、3 格最慢 (原版 1019 就是這樣，見 long_mpc 的 get_jerk_factor)。
3 格平常很舒服，但是有車切到很近的地方、前車又急煞的時候，距離已經不夠了還是慢慢煞。2027-01-01 21:05 的白色 Yaris 就是這種情況，
最後是駕駛自己踩煞車。

這裡的做法: 離前車比想要的距離近很多，而且正在快速接近它的時候，反應改成和 1 格一樣快。想要的跟車距離不變；平常跟車、
慢慢靠近、有車切進來但是車速差不多的時候，反應也幾乎不變。原本就是 1 格的不受影響。
"""
import numpy as np

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import COMFORT_BRAKE, LongitudinalMpc, get_jerk_factor, get_safe_obstacle_distance

FAST = 0.45                # 正在快速接近前車: 和 1 格一樣快
NORMAL = 1.0               # 距離太短，但是沒有在接近: 和 2 格一樣
CLOSING = [1.0, 3.0]       # [m/s] 接近前車的速度，到後面這個數字就全快。前車正在煞車的話，用 LOOK_AHEAD 秒以後的車速算
ROOM = [0.65, 0.85]        # 實際距離是想要的幾倍 (1 = 剛好是想要的距離): 近到前面這個數字就全快，比後面這個數字遠就不變
LOOK_AHEAD = 1.0           # [s]


def jerk_scale(v_ego: float, leads, personality, t_follow: float, stop_distance: float) -> float:
  """規劃器「怕頓挫」的程度要乘上幾倍: 1 = 照原本的設定，越小反應越快"""
  base = get_jerk_factor(personality)
  scale = 1.0
  for lead in leads:
    if not lead.status:
      continue
    v_lead = max(float(lead.vLead), 0.0)
    v_later = max(v_lead + min(float(lead.aLeadK), 0.0) * LOOK_AHEAD, 0.0)
    d_later = float(lead.dRel) + ((v_lead + v_later) / 2 - v_ego) * LOOK_AHEAD
    room = (d_later + v_later ** 2 / (2 * COMFORT_BRAKE)) / get_safe_obstacle_distance(v_ego, t_follow, stop_distance)    # 和規劃器用的算法一樣
    quick = min(float(np.interp(v_ego - v_later, CLOSING, [NORMAL, FAST])) / base, 1.0)
    scale = min(scale, float(np.interp(room, ROOM, [quick, 1.0])))
  return scale


class ReactiveMpc(LongitudinalMpc):
  """原本的規劃器，只多了 jerk_scale。不改 long_mpc.py，車上就不用重新產生求解程式"""
  jerk_scale = 1.0

  def set_cost_weights(self, cost_weights, constraint_cost_weights):
    w = list(cost_weights)
    w[4] *= self.jerk_scale      # 和上一次的計畫差多少
    w[5] *= self.jerk_scale      # 加減速變化得多快
    super().set_cost_weights(w, constraint_cost_weights)
