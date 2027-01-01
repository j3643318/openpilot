"""
雷達先認前車 (T.O.P)

原本的做法是「鏡頭先認出前車，再用雷達量距離」。隔壁車剛切進來、或自己剛換完車道的時候，鏡頭有時還認著更前面的車，
或把距離看遠了，這時雷達其實已經看到一台車在我的行進路線上。2027-01-01 21:04:59 白色 Yaris 切進來，過了約 2 秒車子才開始減速。

這裡的做法: 雷達看到一台往前走的車，已經在我的行進路線中間、連續一小段時間，又比目前認定的前車近，就把它當成第二台前車
(leadTwo)，讓原本的跟車邏輯提早保持距離。第一台前車 (leadOne) 不變。鏡頭認出它之後就自動交還給原本的做法。

只會讓車子多保持距離，不會讓車子加速。停著的東西 (護欄、人孔蓋、路邊停的車)、對向車、隔壁車道的車都不算。
"""
from __future__ import annotations

from datetime import datetime

from openpilot.selfdrive.controls.lib.cut_in_monitor import max_dist
from openpilot.selfdrive.controls.lib.cut_in_recorder import LOCAL_TZ

ON_TIME = 0.3              # [s] 連續這麼久都在路線中間才算
OFF_IN = 0.9               # [m] 離行進路線中心這麼近算在中間。隔壁車道的車離中心約 3 公尺，大車靠我這一側的車身也有 2 公尺
OFF_OUT = 1.2              # [m] 已經當成前車的，離開到這麼遠才放掉
LEAVE_T = 0.5              # [s] 和這麼久以前比，
LEAVE = 0.25               # [m] 往外移動了這麼多: 正在離開我的路線，不算
LEAVE_LANE = 0.1           # [m] 自己正在換車道 (打方向燈到關掉後 2 秒) 時只要這麼多就不算: 多半是要超過它，不能因為它減速
CLOSER = 3.0               # [m] 比目前認定的前車近這麼多才需要
CLOSER_OUT = 1.5           # [m] 已經當成前車的，差不到這麼多才放掉 (表示原本的做法也認到它了)
MIN_DIST = 4.0             # [m] 比這個還近的不看 (雷達在很近的地方常有雜訊)
FAR_DIST = 45.0            # [m] 比這個還遠的不看 (行進路線在遠處比較不準)
MIN_V_LEAD = 3.0           # [m/s] 對方自己往前走的速度至少這麼多
FASTER = 1.0               # [m/s] 對方比我快這麼多以上: 正在拉開，不需要
MIN_V_EGO = 5.0            # [m/s] 自己慢於這個車速時，用原本低速的做法
TURN_DEG = 60.0            # [度] 方向盤轉超過這麼多 (路口轉彎) 時，行進路線不準，不判斷

# 記錄 (附在 T.O.P 記錄頁，給 Claude 看這個做法準不準)
SAME_D = 3.0               # [m] 原本的做法認定的前車，距離和它差這麼少: 就是認到它了
WAIT = 1.5                 # [s] 放掉之後再等這麼久，看原本的做法有沒有認到它
MAX_EVENTS = 40


def leaving(h, t: float, limit: float) -> bool:
  """h: 這個目標最近的位置 [(時間, 離路線中心的左右距離)]。和 LEAVE_T 秒前比，是不是往外移動了 limit 公尺以上"""
  old = [abs(q[1]) for q in h if abs(t - q[0] - LEAVE_T) <= 0.1]
  new = [abs(q[1]) for q in h if t - q[0] <= 0.1]
  return bool(old and new) and sum(new) / len(new) - sum(old) / len(old) > limit


class PathLead:
  def __init__(self) -> None:
    self.tid = -1          # 目前當成第二台前車的雷達編號，沒有就是 -1
    self.events: list[list] = []      # 每一次 [時間, 幾秒, 離它幾公尺, 它的時速, 自己的時速, 原本的前車幾公尺 (沒有: None), 之後原本的做法有沒有認到它]
    self.ev: dict | None = None

  def update(self, t: float, v_ego: float, steer_deg: float, tracks: dict, offs: dict[int, float], hist: dict, lead_d: float | None,
             lead_id: int, changing_lane: bool = False) -> int:
    """
    tracks: 雷達目標 {編號: Track}、offs: 這一筆每個目標離行進路線中心的左右距離、hist: 每個目標最近的位置 {編號: [(時間, 左右距離)]}、
    lead_d / lead_id: 目前認定的前車 (沒有: None / -1)、changing_lane: 自己正在換車道 (剛打過方向燈)。回傳應該當成第二台前車的編號，沒有就是 -1
    """
    best = None
    if v_ego >= MIN_V_EGO and abs(steer_deg) <= TURN_DEG:
      limit = min(max_dist(v_ego), FAR_DIST)
      for tid, off in offs.items():
        tr = tracks.get(tid)
        h = hist.get(tid)
        if tr is None or not h or tid == lead_id or not tr.measured:
          continue
        mine = tid == self.tid
        if not MIN_DIST < tr.dRel < limit or not MIN_V_LEAD <= tr.vLead <= v_ego + FASTER:
          continue
        if lead_d is not None and tr.dRel > lead_d - (CLOSER_OUT if mine else CLOSER):
          continue
        if leaving(h, t, LEAVE_LANE if changing_lane else LEAVE):
          continue
        if mine:
          if abs(off) > OFF_OUT:
            continue
        elif t - h[0][0] < ON_TIME - 0.01 or max(abs(q[1]) for q in h if q[0] >= t - ON_TIME - 0.01) > OFF_IN:
          continue
        if best is None or tr.dRel < best[0]:
          best = (tr.dRel, tid)
    self.tid = best[1] if best is not None else -1
    self._record(t, v_ego, tracks, lead_d, lead_id)
    return self.tid

  def _record(self, t: float, v_ego: float, tracks: dict, lead_d: float | None, lead_id: int) -> None:
    e = self.ev
    if e is not None:
      if self.tid >= 0:
        e["end"], e["id"], e["d"] = t, self.tid, tracks[self.tid].dRel       # 雷達換了編號也算同一次
      elif e["id"] in tracks:
        e["d"] = tracks[e["id"]].dRel
      found = lead_id == e["id"] or (lead_d is not None and abs(lead_d - e["d"]) < SAME_D)
      if found or t - e["end"] > WAIT:
        if len(self.events) < MAX_EVENTS:
          self.events.append(e["row"][:1] + [round(e["end"] - e["t"], 1)] + e["row"][1:] + [int(found)])
        self.ev = None
    elif self.tid >= 0:
      tr = tracks[self.tid]
      self.ev = {"t": t, "end": t, "id": self.tid, "d": tr.dRel,
                 "row": [datetime.now(LOCAL_TZ).strftime("%H:%M:%S"), round(float(tr.dRel), 1), round(float(tr.vLead) * 3.6), round(v_ego * 3.6),
                         None if lead_d is None else round(float(lead_d), 1)]}
