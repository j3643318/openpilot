"""隔壁車方向燈背景試判斷: 用畫出來的車燈測試"""
import json
import math

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import side_lamp_monitor as M
from openpilot.selfdrive.controls.lib.side_lamp_monitor import LEFT, RIGHT, RADAR_TO_CAMERA, LampView, SideLampMonitor, lamp_status, own_move, read_lamps, \
                                                                  report_lines, store

W, H, STRIDE, UV = 1928, 1208, 2048, 2048 * 1216
AMBER, RED, WHITE = (255, 160, 20), (230, 40, 40), (240, 240, 240)
HOT_RED = (255, 159, 20)                      # 晚上過曝的紅色尾燈: 中心和方向燈一樣是橘黃色，只有光暈是紅的
GLOW = {AMBER: (165, 98, 30), HOT_RED: (160, 32, 25)}   # 晚上燈四周的光暈 (2026-12-31 晚上的影像量到的顏色)
rng = np.random.default_rng(1)


def yuv(rgb):
  r, g, b = rgb
  y = 0.299 * r + 0.587 * g + 0.114 * b
  return int(y), int(min(255, max(0, 128 + 0.564 * (b - y)))), int(min(255, max(0, 128 + 0.713 * (r - y))))


class Scene:
  def __init__(self, night=False, wide=False):
    self.base = np.empty(STRIDE * 1216 * 3 // 2, np.uint8)
    self.base[:UV] = 25 if night else 100
    self.base[UV:] = 128
    self.night = night
    self.view = LampView(W, H, STRIDE, UV)
    self.wide = LampView(W, H, STRIDE, UV, wide=True) if wide else None
    self.out = []
    self.mon = SideLampMonitor(self.view, self.out.append, self.wide)
    self.t = 100.0
    self.i = 0

  def frame(self, lamps, view=None):
    """lamps: (離車頭的前方距離, 左右, 高, 顏色[, 寬的一半, 高的一半])"""
    view = view or self.view
    buf = self.base.copy()
    lamps = list(lamps)
    halo = [(d, y, z, GLOW[rgb], *(size or (0.11, 0.06)), True) for d, y, z, rgb, *size in lamps if rgb in GLOW] if self.night else []
    first = next((i for i, x in enumerate(lamps) if x[3] in GLOW), 0)
    for d, y, z, rgb, *size in lamps[:first] + halo + lamps[first:]:     # 光暈畫在車身上面、燈的下面
      dist = d + RADAR_TO_CAMERA
      if dist < 0.5:
        continue
      u, v = view.cx - view.f * y / dist, view.cy + view.fv * (view.cam_h - z) / dist
      hw, hh = size[:2] or (0.11, 0.06)
      ru, rv = max(2, int(view.f * hw / dist)), max(2, int(view.fv * hh / dist))
      if len(size) > 2:
        pad = 2 if hw < 0.05 else 4 if view.wide else 12                      # 小反光幾乎沒有光暈
        ru, rv = ru + pad, rv + pad
      u0, u1, v0, v1 = (max(0, int(u - ru)) & ~1, min(W, int(u + ru)) & ~1, max(0, int(v - rv)) & ~1, min(H, int(v + rv)) & ~1)
      if u1 <= u0 or v1 <= v0:
        continue
      yy, cb, cr = yuv(rgb)
      buf[:UV].reshape(1216, STRIDE)[v0:v1, u0:u1] = yy
      uv = buf[UV:].reshape(-1, STRIDE)[v0 // 2:v1 // 2, u0:u1]
      uv[:, 0::2], uv[:, 1::2] = cb, cr
    return buf

  def run(self, secs, cars, lamps, **kw):
    """cars(t) -> 雷達點, lamps(t) -> 要畫的燈。t 從 0 開始。窄角、廣角輪流看，和車上一樣"""
    for k in range(int(secs * 20)):
      tt = k * 0.05
      self.t += 0.05
      self.mon.update_radar(self.t, cars(tt), **{a: (b(tt) if callable(b) else b) for a, b in kw.items()})
      self.i += 1
      if self.i % 2 == 0:
        self.mon.update_frame(self.t - 0.05, self.frame(lamps(tt)))
      elif self.wide is not None:
        self.mon.update_frame(self.t - 0.05, self.frame(lamps(tt), self.wide), True)
    return self.out

  def close(self):
    self.mon.finish_all()
    return self.out


def blink(t, start=0.0, period=0.7, duty=0.5):
  return t >= start and ((t - start) % period) < period * duty


def body(d, y, paint=(150, 152, 155)):
  """車身、後車窗、車牌、保險桿下緣"""
  return [(d, y, 0.95, paint, 0.9, 0.55), (d, y, 1.28, (30, 32, 35), 0.65, 0.17), (d, y, 0.78, (210, 210, 210), 0.2, 0.07), (d, y, 0.42, (35, 35, 35), 0.88, 0.1)]


def car_lamps(d, y, left=None, right=None, tail=True, paint=(150, 152, 155)):
  out = body(d, y, paint) + ([(d, y + 0.7, 0.9, RED), (d, y - 0.7, 0.9, RED)] if tail else [])
  if left:
    out.append((d, y + 0.75, 1.0, left))
  if right:
    out.append((d, y - 0.75, 1.0, right))
  return out


@pytest.mark.parametrize("night", [False, True])
@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("d", [9.0, 16.0, 28.0])
def test_near_signal(night, side, d):
  s = Scene(night)
  y = 3.4 * side
  on = lambda t: AMBER if blink(t, 1.0) else None
  s.run(5.0, lambda t: [(1, d, y, y, 20.0)], lambda t: car_lamps(d, y, **{"right" if side > 0 else "left": on(t)}))
  (e,) = s.close()
  assert e["type"] == "lamp" and e["lamp"] == "near" and e["side"] == ("L" if side > 0 else "R")
  assert e["n"] >= 5 and e["in"] is None and 0.6 <= e["ok"] <= 1.1
  json.dumps(e)


def test_away_and_hazard():
  s = Scene()
  s.run(4.0, lambda t: [(1, 15.0, 3.4, 3.4, 20.0)], lambda t: car_lamps(15.0, 3.4, left=AMBER if blink(t, 0.5) else None))
  assert s.close()[0]["lamp"] == "away"
  s = Scene()
  s.run(4.0, lambda t: [(1, 15.0, 3.4, 3.4, 20.0)], lambda t: car_lamps(15.0, 3.4, *([AMBER if blink(t, 0.5) else None] * 2)))
  assert s.close()[0]["lamp"] == "both"


@pytest.mark.parametrize("night", [False, True])
def test_not_a_signal(night):
  y, d = -3.4, 14.0
  cases = {
    "steady": lambda t: car_lamps(d, y, left=AMBER),
    "nothing": lambda t: car_lamps(d, y),
    "brake": lambda t: car_lamps(d, y) + ([(d, y + 0.7, 0.9, (255, 60, 50)), (d, y - 0.7, 0.9, (255, 60, 50))] if blink(t, 0.5, 0.8) else []),
    "white": lambda t: car_lamps(d, y, left=WHITE if blink(t, 0.5) else None),
    "too fast": lambda t: car_lamps(d, y, left=AMBER if blink(t, 0.5, 0.3) else None),
    "too slow": lambda t: car_lamps(d, y, left=AMBER if blink(t, 0.5, 1.6, 0.3) else None),
    "once": lambda t: car_lamps(d, y, left=AMBER if 1.0 < t < 1.35 else None),
    "guide lights on the barrier": lambda t: car_lamps(d, y) + ([(d, y + 0.75, 1.4, AMBER)] if blink(t, 0.5, 1.0) else []),
    "two red lamps running together": lambda t: car_lamps(d, y) + [(d, y + 0.75, 1.02, AMBER), (d, y + 0.75, 0.84, AMBER, 0.05, 0.05)]
                                                + ([(d, y + 0.75, 0.93, AMBER, 0.05, 0.08)] if blink(t, 0.5) else []),
    "posts passing by": lambda t: car_lamps(d, y) + ([(12.0 + 12.0 * (1.0 - (t % 1.0)), -3.0, 0.9, AMBER)] if t % 1.0 > 0.6 else []),
    "street lights": lambda t: car_lamps(d, y) + [(40.0, y * 3 + 4.0 * ((t * 1.4 + i) % 3.0), 2.0, AMBER) for i in range(3)],
  }
  for name, lamps in cases.items():
    s = Scene(night)
    s.run(6.0, lambda t: [(1, d, y, y, 20.0)], lamps)
    assert not [e for e in s.close() if e["type"] == "lamp"], name


def test_small_specks_at_night():
  s = Scene(True)
  d, y = 18.0, 3.4
  spots = [(float(rng.uniform(-1.6, 1.6)), float(rng.uniform(0.5, 1.2))) for _ in range(8)]
  s.run(40.0, lambda t: [(1, d, y, y, 20.0)],
        lambda t: car_lamps(d, y) + [(d, y + a, b, AMBER, 0.04, 0.02) for a, b in spots if rng.random() < 0.5])
  assert not [e for e in s.close() if e["type"] == "lamp"]


def test_red_lamp_sliding_over_the_picture_edge():
  """紅色尾燈過曝會變成橘色，在畫面邊緣滑進滑出看起來像在閃"""
  s = Scene(True)
  d = 5.0
  edge = s.view.cx / s.view.f * (d + RADAR_TO_CAMERA)
  y = lambda t: edge + 0.7 + 0.22 * math.sin(2 * math.pi * t / 0.8)
  s.run(8.0, lambda t: [(1, d, y(t), y(t), 20.0)], lambda t: [(d, y(t) - 0.7, 0.9, HOT_RED)])
  assert s.close() == []


def test_cut_in_after_signal():
  s = Scene()
  pos = lambda t: 3.4 if t < 2.5 else max(0.0, 3.4 - 1.2 * (t - 2.5))
  s.run(7.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t), right=AMBER if blink(t, 1.0) else None),
        alert=lambda t: (4.0 < t < 5.0, False), lead_id=1)
  (e,) = s.close()
  assert e["lamp"] == "near" and 3.2 < e["in"] < 3.9 and e["lead"] and e["min_off"] < 0.2
  assert 2.8 < e["alert"] < 3.2
  assert s.mon.stat["in"] == 1 and s.mon.stat["in_lamp"] == 1


def test_frame_that_goes_on_again_counts_from_the_first_time():
  """2027-01-01 19:15: 紅框斷開又亮，記錄寫方向燈早 3.2 秒，其實只早 1 秒"""
  s = Scene()
  pos = lambda t: 3.4 if t < 2.5 else max(0.0, 3.4 - 1.2 * (t - 2.5))
  s.run(7.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t), right=AMBER if blink(t, 1.0) else None),
        alert=lambda t: (3.0 < t < 3.8 or 4.3 < t < 5.5, False), lead_id=1)
  (e,) = s.close()
  assert 1.8 < e["alert"] < 2.2


def test_cut_in_without_signal():
  s = Scene()
  pos = lambda t: -3.4 if t < 2.0 else min(0.0, -3.4 + 1.2 * (t - 2.0))
  s.run(6.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t)), own=False)
  (e,) = s.close()
  assert e["type"] == "in_no_lamp" and e["side"] == "R" and e["seen"] > 3.0


def test_my_own_lane_change_is_not_a_cut_in():
  pos = lambda t: -3.4 if t < 2.0 else min(0.0, -3.4 + 1.2 * (t - 2.0))
  s = Scene()
  s.run(6.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t)), own=lambda t: 2.5 < t < 3.0)
  assert s.close() == [] and s.mon.stat["own"] == 1 and s.mon.stat["in"] == 0
  s = Scene()                                                 # 停車場裡慢慢靠過來的車
  s.run(6.0, lambda t: [(1, 15.0, pos(t), pos(t), 2.0)], lambda t: car_lamps(15.0, pos(t)))
  assert s.close() == []
  assert own_move(True, None, 0.0) and own_move(False, None, 0.2) and own_move(False, (-0.6, 2.6, 0.9, 0.9), 0.0)
  assert not own_move(False, None, 0.0) and not own_move(False, (-1.8, 1.4, 0.9, 0.9), 0.02)
  assert not own_move(False, (-0.6, 2.6, 0.1, 0.9), 0.0) and not own_move(False, (math.nan, 2.6, 0.9, 0.9), 0.0) and not own_move(False, (0.5, 0.9, 0.9, 0.9), 0.0)


@pytest.mark.parametrize("night", [False, True])
def test_radar_jumps_across_the_car(night):
  """雷達讀數在車尾左右跳，畫面裡的車沒動: 燈還是要對得上，而且左右不能弄反"""
  for near in (True, False):
    s = Scene(night)
    on = lambda t: AMBER if blink(t, 1.0) else None
    jump = lambda t: 3.4 + (0.45 if int(t / 0.6) % 2 else -0.45)
    s.run(6.0, lambda t: [(1, 14.0, jump(t), jump(t), 20.0)], lambda t: car_lamps(14.0, 3.4, **{"right" if near else "left": on(t)}))
    (e,) = s.close()
    assert e["lamp"] == ("near" if near else "away") and e["n"] >= 5


def test_sunlit_yellow_car():
  """黃色的車身在太陽下，燈暗的時候也是橘色的，只是沒那麼濃"""
  s = Scene()
  s.run(5.0, lambda t: [(1, 11.0, 3.4, 3.4, 20.0)], lambda t: car_lamps(11.0, 3.4, right=(255, 190, 30) if blink(t, 1.0) else (170, 120, 45), paint=(220, 180, 100)))
  (e,) = s.close()
  assert e["lamp"] == "near" and e["n"] >= 5


def test_lamp_that_never_goes_fully_dark():
  s = Scene()
  s.run(5.0, lambda t: [(1, 11.0, 3.4, 3.4, 20.0)],
        lambda t: car_lamps(11.0, 3.4) + [(11.0, 2.65, 1.0, AMBER, *((0.11, 0.06) if blink(t, 1.0) else (0.03, 0.02)))])
  (e,) = s.close()
  assert e["lamp"] == "near" and e["n"] >= 5


def test_signal_right_above_a_bright_tail_lamp():
  """晚上紅色尾燈過曝也是橘色的，方向燈緊鄰在上面，亮起來就連成一塊"""
  s = Scene(True)
  on = lambda t: 0.0 if not blink(t, 1.0) else 0.5 if not blink(t - 0.1, 1.0) else 1.0
  s.run(6.0, lambda t: [(1, 14.0, 3.4, 3.4, 20.0)],
        lambda t: [(14.0, 2.7, 0.86, HOT_RED, 0.08, 0.05)] + ([(14.0, 2.7, 0.99, AMBER, 0.16 * on(t), 0.09)] if on(t) else []))
  (e,) = s.close()
  assert e["lamp"] == "near" and e["n"] >= 5


@pytest.mark.parametrize("d", [12.0, 17.0, 26.0])
def test_signal_inside_a_bright_tail_lamp(d):
  """2026-12-31 20:00:48、20:09:55、21:35:20 漏掉的三台: 方向燈就在過曝的紅色尾燈裡面，亮起來整塊的亮度只多一點點，只有光暈變橘色"""
  y = -3.4
  tail = [(d, y + 0.7, 0.9, HOT_RED, 0.2, 0.09), (d, y - 0.7, 0.9, HOT_RED, 0.2, 0.09)]
  for side in (0.7, -0.7):
    s = Scene(True)
    s.run(6.0, lambda t: [(1, d, y, y, 20.0)], lambda t: body(d, y) + tail + ([(d, y + side, 0.84, AMBER, 0.16, 0.05)] if blink(t, 1.0) else []))
    (e,) = s.close()
    assert e["type"] == "lamp" and e["lamp"] == ("near" if side > 0 else "away") and e["n"] >= 6 and 0.6 <= e["ok"] <= 0.9, (d, side, e)
    # 之前的判斷 (只看亮度) 找不到
    s = Scene(True)
    s.mon.glows[0].step = lambda t, points: []
    s.run(6.0, lambda t: [(1, d, y, y, 20.0)], lambda t: body(d, y) + tail + ([(d, y + side, 0.84, AMBER, 0.16, 0.05)] if blink(t, 1.0) else []))
    assert not [e for e in s.close() if e["type"] == "lamp"]


def test_red_lights_that_flicker():
  """2026-12-31 19:59:04、21:34:02 誤判: 整條紅色 LED 尾燈，在畫面上忽明忽暗。煞車燈也是"""
  d, y = 20.0, -3.4
  for on in (lambda t: blink(t, 0.5), lambda t: rng.random() < 0.5, lambda t: blink(t, 0.5, 1.0, 0.4)):
    s = Scene(True)
    s.run(12.0, lambda t: [(1, d, y, y, 20.0)], lambda t: body(d, y) + [(d, y, 0.95, HOT_RED, 0.75, 0.04)] * on(t) + [(d, y + 0.7, 0.95, HOT_RED)])
    assert not [e for e in s.close() if e["type"] == "lamp"]
    s = Scene(True)
    s.run(12.0, lambda t: [(1, d, y, y, 20.0)], lambda t: body(d, y) + [(d, y + 0.7, 0.95, HOT_RED)] * on(t))
    assert not [e for e in s.close() if e["type"] == "lamp"]


def test_small_reflection_does_not_steal_the_lamp():
  """方向燈亮起來，旁邊的車身上也跟著出現小反光"""
  s = Scene(True)
  d, y = 16.0, -3.4
  s.run(6.0, lambda t: [(1, d, y, y, 20.0)], lambda t: [(d, y + 0.7, 0.9, HOT_RED, 0.2, 0.09)]
        + ([(d, y + 0.7, 0.84, AMBER, 0.16, 0.05), (d, y + 0.95, 1.0, AMBER, 0.02, 0.02)] if blink(t, 1.0) else []))
  (e,) = s.close()
  assert e["lamp"] == "near" and e["n"] >= 6


def test_glow_is_only_measured_at_night():
  for night in (False, True):
    s = Scene(night)
    view = s.view
    pts = view.find(s.frame([(15.0, 3.0, 0.9, AMBER), (15.0, -3.0, 0.9, HOT_RED), (30.0, 1.0, 1.9, AMBER)]))
    assert len(pts) == 3 and view.night() == night
    amber, red, high = (min(pts, key=lambda p: abs(p[0] - y / (d + RADAR_TO_CAMERA)))[4] for d, y in ((15.0, 3.0), (15.0, -3.0), (30.0, 1.0)))
    if night:
      assert amber > 2 * M.GLOW_MIN[0] and red < 0.1 * amber and high == 0.0      # 比地平線高的 (路燈) 不量
    else:
      assert amber == red == high == 0.0
  # 白天和黃昏之間切換不會留下舊的
  s.view.lum = 100.0
  assert s.mon.glows[0].step(1.0, pts) == [] and s.mon.glows[0].lit == []


def beside(t, d, y, on):
  """並行的車: 後照鏡和車尾的燈一起閃"""
  return [(d + 2.8, y - math.copysign(0.95, y), 0.95, AMBER, 0.06, 0.03), (d, y - math.copysign(0.75, y), 0.9, AMBER)] if on else []


@pytest.mark.parametrize("night", [False, True])
@pytest.mark.parametrize("side", [1, -1])
def test_wide_camera_sees_the_signal_first(night, side):
  """在旁邊就開始打燈，往前超之後雷達才抓到，再切進來"""
  s = Scene(night, wide=True)
  d = lambda t: -1.0 if t < 4.0 else -1.0 + 3.0 * (t - 4.0)
  y = lambda t: side * (3.2 if t < 8.0 else max(0.0, 3.2 - 1.5 * (t - 8.0)))
  s.run(12.0, lambda t: [(1, d(t), y(t), y(t), 22.0)] if d(t) > 3.0 else [], lambda t: beside(t, d(t), y(t), blink(t, 1.0)))
  out = s.close()
  lamp = [e for e in out if e["type"] == "lamp"]
  assert len(lamp) == 1 and len(out) == 1, out
  e = lamp[0]
  assert e["lamp"] == "near" and e["side"] == ("L" if side > 0 else "R") and e["beside"] > 2.0 and e["in"] is not None
  assert s.mon.stat["beside"] == 0
  json.dumps(e)


def test_beside_and_never_in_front():
  s = Scene(wide=True)
  s.run(8.0, lambda t: [], lambda t: beside(t, 0.0, 3.2, 1.0 < t < 4.0 and blink(t, 1.0)))
  (e,) = s.close()
  assert e["type"] == "beside" and e["side"] == "L" and e["n"] >= 3 and e["in"] is None and s.mon.stat["beside"] == 1
  assert 25 <= e["deg"][0] <= 70 and 1.5 < e["y"] < 3.0
  s = Scene(wide=True)                                        # 一直亮著的
  s.run(6.0, lambda t: [], lambda t: beside(t, 0.0, 3.2, True))
  assert s.close() == []


def test_wide_picture_without_wide_camera():
  s = Scene()
  s.run(3.0, lambda t: [], lambda t: beside(t, 0.0, 3.2, blink(t)))
  assert s.close() == [] and len(s.mon.blinks) == 1


def test_changing_sides_is_two_signals():
  s = Scene()
  s.run(8.0, lambda t: [(1, 12.0, -3.4, -3.4, 20.0)],
        lambda t: car_lamps(12.0, -3.4, right=AMBER if t < 3.6 and blink(t, 0.5) else None, left=AMBER if blink(t, 4.5) else None))
  a, b = s.close()
  assert (a["lamp"], b["lamp"]) == ("away", "near")


def test_radar_renumbers_the_car():
  s = Scene()
  s.run(5.0, lambda t: [(1 if t < 2.6 else 2, 15.0, 3.4, 3.4, 20.0)], lambda t: car_lamps(15.0, 3.4, right=AMBER if blink(t, 1.0) else None))
  (e,) = s.close()
  assert e["n"] >= 5


def test_two_radar_points_on_one_car():
  s = Scene()
  s.run(5.0, lambda t: [(1, 15.0, 3.4, 3.4, 20.0), (2, 17.0, 3.0, 3.0, 20.2)], lambda t: car_lamps(15.0, 3.4, right=AMBER if blink(t, 1.0) else None))
  assert len(s.close()) == 1


def test_lamp_belongs_to_the_closer_car():
  s = Scene()
  # 近的車在 9 公尺，它的右燈在畫面上剛好蓋在 30 公尺那台車的位置
  far_y = (3.4 - 0.75) / (9.0 + RADAR_TO_CAMERA) * (30.0 + RADAR_TO_CAMERA) + 0.7
  assert far_y < 9.0
  s.run(5.0, lambda t: [(1, 9.0, 3.4, 3.4, 20.0), (2, 30.0, far_y, 4.0, 22.0)], lambda t: car_lamps(9.0, 3.4, right=AMBER if blink(t, 1.0) else None))
  out = s.close()
  assert len(out) == 1 and out[0]["d"] == 9.0


@pytest.mark.parametrize("side", [1, -1])
def test_radar_point_far_from_the_middle_of_the_car(side):
  """雷達量到的點偏了 1.1 公尺 (2026-01-01 19:13 左轉的車): 晚上看畫面裡另一盞尾燈在哪一邊，左右不能弄反"""
  for near in (True, False):
    for shift in (1.1, -1.1):
      s = Scene(True)
      y = 3.4 * side
      inner = "right" if side > 0 else "left"
      outer = "left" if side > 0 else "right"
      s.run(5.0, lambda t: [(1, 14.0, y + shift, y + shift, 20.0)], lambda t: car_lamps(14.0, y, **{inner if near else outer: AMBER if blink(t, 1.0) else None}))
      out = s.close()
      assert all(e["lamp"] == ("near" if near else "away") for e in out), (near, shift, out)
      assert len(out) == 1 or abs(y + shift - (y + (-0.75 if near == (side > 0) else 0.75))) > M.SPOT_S[1]   # 偏太多的那一邊找不到是誰的


def test_lamp_of_a_farther_car_beside_a_nearer_one():
  """前面那台車的左燈從近的車右邊露出來 (2026-01-01 19:15): 算遠的那台，不是近的那台"""
  s = Scene(True)
  near_d, far_d, y = 12.0, 22.0, 3.4
  far_y = (y - 1.0) / (near_d + RADAR_TO_CAMERA) * (far_d + RADAR_TO_CAMERA) - 0.75       # 左燈在近的車右邊緣外面一點
  s.run(5.0, lambda t: [(1, near_d, y, y, 20.0), (2, far_d, far_y, far_y, 20.0)],
        lambda t: car_lamps(far_d, far_y, left=AMBER if blink(t, 1.0) else None) + car_lamps(near_d, y))
  out = s.close()
  assert len(out) == 1 and out[0]["d"] == far_d and out[0]["lamp"] == "away", out


def test_other_lamp():
  def ask(left, right, lamps, night=True, d=14.0, y=0.0):
    s = Scene(night)
    s.view.find(s.frame(lamps))
    a = lambda off: (y + off) / (d + RADAR_TO_CAMERA)
    up = (0.9 - s.view.cam_h) / (d + RADAR_TO_CAMERA)
    assert (s.view.other_lamp(a(0.75), up, d + RADAR_TO_CAMERA), s.view.other_lamp(a(-0.75), up, d + RADAR_TO_CAMERA)) == (left, right)
  glow = [(14.0, 0.0, 1.0, AMBER)]                            # 要有橘色的點才會往下看
  car = [(14.0, 0.75, 0.9, RED), (14.0, -0.75, 0.9, RED)]
  ask(LEFT, RIGHT, glow + car)
  ask(None, None, glow + car, night=False)                    # 白天照雷達的
  ask(None, None, glow)                                       # 沒有紅色的燈
  ask(None, None, glow + car + [(14.0, 2.0, 0.9, RED), (14.0, -2.0, 0.9, RED)])   # 兩邊都有，看不出來
  s = Scene(True)
  s.mon.update_frame(100.0, s.frame(glow + car))
  assert s.view.color is None and s.view.other_lamp(0.0, 0.0, 15.0) is None        # 畫面的記憶體處理完就要放掉
  for a, up, d in ((9.0, 9.0, 15.0), (-9.0, -9.0, 15.0), (0.0, 0.0, 500.0), (0.0, 0.0, 1.0)):
    s.view.find(s.frame(glow + car))
    s.view.other_lamp(a, up, d)


def test_faint_flash_on_the_other_side_is_not_this_car():
  """正在打燈的車，另一邊也有很小很暗的閃光 (後面別台車的燈): 不能變成往另一邊打燈或雙黃燈"""
  s = Scene(True)
  faint = lambda t: [(14.0, 3.4 + 0.75, 0.9, AMBER, 0.05, 0.03)] if blink(t, 3.0, 0.8) else []
  s.run(6.0, lambda t: [(1, 14.0, 3.4, 3.4, 20.0)], lambda t: car_lamps(14.0, 3.4, right=AMBER if blink(t, 1.0) else None) + faint(t))
  assert [e["lamp"] for e in s.close()] == ["near"]


def test_standing_at_a_red_light():
  """我停著等紅燈，橫向來的車轉進我前面: 不算切進來；看到的方向燈另外標記"""
  pos = lambda t: -3.4 if t < 2.0 else min(0.0, -3.4 + 1.2 * (t - 2.0))
  s = Scene()
  s.run(6.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t)), still=True)
  assert s.close() == [] and s.mon.stat["in"] == 0 and s.mon.stat["own"] == 1
  for still in (True, False):
    s = Scene()
    s.run(4.0, lambda t: [(1, 15.0, 3.4, 3.4, 20.0)], lambda t: car_lamps(15.0, 3.4, right=AMBER if blink(t, 0.5) else None), still=still)
    (e,) = s.close()
    assert e["still"] is still and ("我停著的時候看到 1 次" in M._counts([e])) is still and M._counts([e]).startswith(f"往我這邊打燈 {int(not still)} 次")
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls.side_lampd import standing
  assert standing(NS(velocity=NS(x=[0.1, 3.0]))) and not standing(NS(velocity=NS(x=[1.5]))) and not standing(NS(velocity=NS(x=[])))


def test_lamp_of_a_car_that_is_not_watched():
  """前車 (正前方，沒在看) 打燈，光落在隔壁遠一點那台車的小圖裡: 不能算在隔壁車身上"""
  s = Scene(True)
  y = 0.75 / (6.0 + RADAR_TO_CAMERA) * (14.0 + RADAR_TO_CAMERA) + 1.2
  s.run(5.0, lambda t: [(1, 6.0, 0.0, 0.0, 20.0), (2, 14.0, y, y, 20.0)], lambda t: car_lamps(14.0, y) + car_lamps(6.0, 0.0, left=AMBER if blink(t, 1.0) else None))
  assert [e for e in s.close() if e["type"] == "lamp"] == []
  # 沒有前車的話，同一個位置的燈就是隔壁車的
  s = Scene(True)
  s.run(5.0, lambda t: [(2, 14.0, y, y, 20.0)], lambda t: car_lamps(14.0, y, right=AMBER if blink(t, 1.0) else None))
  assert len(s.close()) == 1


def test_cars_that_are_not_watched():
  for pts in ([(1, 15.0, 3.4, 3.4, 0.0)], [(1, 15.0, 8.0, 8.0, 20.0)], [(1, 60.0, 3.4, 3.4, 20.0)], [(1, 15.0, 0.1, 0.1, 20.0)],
              [(1, math.nan, 3.4, 3.4, 20.0)], [(1, 15.0, math.inf, 3.4, 20.0)]):
    s = Scene()
    s.run(3.0, lambda t: pts, lambda t: car_lamps(15.0, 3.4, right=AMBER if blink(t) else None))
    assert s.close() == [] and not s.mon.cars


def test_garbage_never_crashes():
  s = Scene(wide=True)
  junk = [rng.integers(0, 256, s.base.size, dtype=np.uint8) for _ in range(4)]
  for i in range(3000):
    s.t += float(rng.choice([0.05, 0.05, 0.05, 0.3, 2.0, -1.0], p=[0.6, 0.2, 0.1, 0.05, 0.03, 0.02]))
    pts = [(int(rng.integers(0, 12)), float(rng.choice([rng.uniform(-5, 70), math.nan, 1e9, 1e-6])), float(rng.normal(0, 4)), float(rng.normal(0, 4)), float(rng.normal(10, 15)))
           for _ in range(int(rng.integers(0, 40)))]
    s.mon.update_radar(s.t, pts, int(rng.integers(-1, 12)), (bool(rng.random() < 0.2), bool(rng.random() < 0.2)), bool(rng.random() < 0.05))
    s.mon.update_frame(s.t + float(rng.normal(0, 0.1)), junk[i % 4] if i % 3 else s.frame([(8.0, float(rng.normal(0, 3)), 0.9, AMBER)]), bool(i % 2))
  s.close()
  for e in s.out:
    json.dumps(e, allow_nan=False)
  assert len(s.mon.cars) == 0


def test_view_geometry():
  v = LampView(W, H, STRIDE, UV)
  v.set_calib(math.radians(1.56), math.radians(-1.18))
  # 與今天影像量到的消失點相同 (小畫面 247, 145)
  assert abs(v.cx * 526 / W - 247) < 2.5 and abs(v.cy * 526 / W - 145) < 2.5
  assert LampView(1344, 760, 1344, 1344 * 760).f == pytest.approx(1141.5)
  with pytest.raises(ValueError):
    LampView(640, 480, 640, 640 * 480)
  w = LampView(W, H, STRIDE, UV, wide=True)
  assert w.cx == 964 and w.cy == 618 and w.f == 611


def test_too_much_orange_is_skipped():
  """隧道的鈉燈: 整片橘色"""
  v = LampView(W, H, STRIDE, UV)
  buf = np.full(STRIDE * 1216 * 3 // 2, 128, np.uint8)
  _, cb, cr = yuv(AMBER)
  buf[UV::2], buf[UV + 1::2] = cb, cr
  assert v.find(buf) == [] and v.busy == 1
  buf[UV:] = 128
  pts = rng.integers(0, W // 2, 900), rng.integers(v.r0, v.r1, 900)
  buf[UV + pts[1] * STRIDE + 2 * pts[0]], buf[UV + pts[1] * STRIDE + 2 * pts[0] + 1] = cb, cr
  assert v.find(buf) == [] and v.busy == 2


def test_log_file_and_report(tmp_path):
  base = str(tmp_path / "cutin_log.jsonl")
  p = M.lamp_log_path(base)
  assert report_lines(p, lamp_status(base))[-1] == "(還沒有記錄)"
  e = {"type": "lamp", "ts": "2026-12-30 20:00:00.0", "side": "L", "lamp": "near", "n": 4, "ok": 0.7, "in": 2.0, "alert": 1.9, "own": False, "ser": [1] * 45}
  for i in range(3000):
    store(p, {**e, "i": i})
  assert (tmp_path / "top_lamp_log.jsonl").stat().st_size <= M.MAX_BYTES + 1000
  assert read_lamps(p)[-1]["i"] == 2999
  with open(p, "a") as f:
    f.write("{broken\n\x00\n[1]\n")
  st = [{"start": "2026-12-30 19:00:00.0", "min": 60, "stat": {"cars": 2}}, {"off": "太慢"}, {}]
  store(p, {"type": "beside", "ts": "2026-12-30 20:01:00.0", "side": "R", "n": 5, "in": 6.0, "own": False})
  text = "\n".join(report_lines(p, st))
  assert "廣角看到旁邊打燈 1 次，其中切進來 1 次" in text
  assert "往我這邊打燈" in text and "1.2 秒" in text and "已停用: 太慢" in text


def test_report_lists_the_whole_trip(tmp_path):
  p = M.lamp_log_path(str(tmp_path / "cutin_log.jsonl"))
  e = {"type": "lamp", "side": "L", "lamp": "near", "n": 4, "ok": 0.7, "in": None, "alert": None, "own": False, "ser": [1] * 24}
  for i in range(50):
    store(p, {**e, "ts": f"2026-12-30 20:{i:02d}:00.0"})
  for i in range(130):
    store(p, {**e, "ts": f"2026-12-31 07:{i // 60:02d}:{i % 60:02d}.0", "lamp": "near" if i % 2 else "away"})
  st = [{"start": "2026-12-30 19:59:00.0", "min": 50}, {"start": "2026-12-31 06:59:00.0", "min": 50}, {"start": "2026-12-31 07:50:00.0", "min": 0.5}]
  lines = report_lines(p, st)
  rows = [json.loads(x) for x in lines if x.startswith("{")]
  assert len(rows) == 130 and rows[0]["ts"] == "07:00:00.0" and "in" not in rows[0] and "ser" not in rows[0] and "ser" not in rows[1]
  assert any("更早的 50 筆" in x for x in lines) and any("這一趟 2026-12-31 06:59:00.0 起 130 筆" in x for x in lines)
  assert sum(map(len, rows and [x for x in lines if x.startswith("{")])) < 130 * 200
  for junk in (None, [], [{}], [{"start": 5, "min": "x", "stat": [1]}]):
    assert len(report_lines(p, junk)) >= 180 or junk is None
  assert sum(x.startswith("{") for x in report_lines(p, st, limit=20)) == 20
