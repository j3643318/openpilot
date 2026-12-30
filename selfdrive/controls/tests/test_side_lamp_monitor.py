"""隔壁車方向燈背景試判斷: 用畫出來的車燈測試"""
import json
import math

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import side_lamp_monitor as M
from openpilot.selfdrive.controls.lib.side_lamp_monitor import LEFT, RIGHT, RADAR_TO_CAMERA, LampView, SideLampMonitor, lamp_status, read_lamps, report_lines, store

W, H, STRIDE, UV = 1928, 1208, 2048, 2048 * 1216
AMBER, RED, WHITE = (235, 150, 40), (230, 40, 40), (240, 240, 240)
rng = np.random.default_rng(1)


def yuv(rgb):
  r, g, b = rgb
  y = 0.299 * r + 0.587 * g + 0.114 * b
  return int(y), int(min(255, max(0, 128 + 0.564 * (b - y)))), int(min(255, max(0, 128 + 0.713 * (r - y))))


class Scene:
  def __init__(self, night=False):
    self.base = np.empty(STRIDE * 1216 * 3 // 2, np.uint8)
    self.base[:UV] = 25 if night else 100
    self.base[UV:] = 128
    self.view = LampView(W, H, STRIDE, UV)
    self.out = []
    self.mon = SideLampMonitor(self.view, self.out.append)
    self.t = 100.0
    self.i = 0

  def frame(self, lamps):
    """lamps: (前方距離, 左右, 高, 顏色)"""
    buf = self.base.copy()
    for d, y, z, rgb in lamps:
      dist = d + RADAR_TO_CAMERA
      u, v = self.view.cx - self.view.f * y / dist, self.view.cy + self.view.f * (self.view.cam_h - z) / dist
      ru, rv = max(2, int(self.view.f * 0.11 / dist)), max(2, int(self.view.f * 0.06 / dist))
      u0, u1, v0, v1 = (max(0, int(u - ru)) & ~1, min(W, int(u + ru)) & ~1, max(0, int(v - rv)) & ~1, min(H, int(v + rv)) & ~1)
      if u1 <= u0 or v1 <= v0:
        continue
      yy, cb, cr = yuv(rgb)
      buf[:UV].reshape(1216, STRIDE)[v0:v1, u0:u1] = yy
      uv = buf[UV:].reshape(-1, STRIDE)[v0 // 2:v1 // 2, u0:u1]
      uv[:, 0::2], uv[:, 1::2] = cb, cr
    return buf

  def run(self, secs, cars, lamps, **kw):
    """cars(t) -> 雷達點, lamps(t) -> 要畫的燈。t 從 0 開始"""
    for k in range(int(secs * 20)):
      tt = k * 0.05
      self.t += 0.05
      self.mon.update_radar(self.t, cars(tt), **{a: (b(tt) if callable(b) else b) for a, b in kw.items()})
      self.i += 1
      if self.i % 2 == 0:
        self.mon.update_frame(self.t - 0.05, self.frame(lamps(tt)))
    return self.out

  def close(self):
    self.mon.finish_all()
    return self.out


def blink(t, start=0.0, period=0.7, duty=0.5):
  return t >= start and ((t - start) % period) < period * duty


def car_lamps(d, y, left=None, right=None, tail=True):
  out = [(d, y + 0.7, 0.9, RED), (d, y - 0.7, 0.9, RED)] if tail else []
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
    "street lights": lambda t: car_lamps(d, y) + [(40.0, y * 3 + 4.0 * ((t * 1.4 + i) % 3.0), 2.0, AMBER) for i in range(3)],
  }
  for name, lamps in cases.items():
    s = Scene(night)
    s.run(6.0, lambda t: [(1, d, y, y, 20.0)], lamps)
    assert not [e for e in s.close() if e["type"] == "lamp"], name


def test_noise_is_not_a_signal():
  s = Scene(True)
  d, y = 18.0, 3.4
  spots = [(float(rng.uniform(-1.6, 1.6)), float(rng.uniform(0.5, 1.7))) for _ in range(12)]
  s.run(40.0, lambda t: [(1, d, y, y, 20.0)],
        lambda t: car_lamps(d, y) + [(d, y + a + float(rng.normal(0, 0.2)), b + float(rng.normal(0, 0.1)), AMBER) for a, b in spots if rng.random() < 0.5])
  assert len([e for e in s.close() if e["type"] == "lamp"]) <= 1


def test_cut_in_after_signal():
  s = Scene()
  pos = lambda t: 3.4 if t < 2.5 else max(0.0, 3.4 - 1.2 * (t - 2.5))
  s.run(7.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t), right=AMBER if blink(t, 1.0) else None),
        alert=lambda t: (4.0 < t < 5.0, False), lead_id=1)
  (e,) = s.close()
  assert e["lamp"] == "near" and 3.2 < e["in"] < 3.9 and e["lead"] and e["min_off"] < 0.2
  assert 2.8 < e["alert"] < 3.2
  assert s.mon.stat["in"] == 1 and s.mon.stat["in_lamp"] == 1


def test_cut_in_without_signal():
  s = Scene()
  pos = lambda t: -3.4 if t < 2.0 else min(0.0, -3.4 + 1.2 * (t - 2.0))
  s.run(6.0, lambda t: [(1, 15.0, pos(t), pos(t), 20.0)], lambda t: car_lamps(15.0, pos(t)), lane_change=False)
  (e,) = s.close()
  assert e["type"] == "in_no_lamp" and e["side"] == "R" and e["seen"] > 3.0 and not e["own"]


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


def test_cars_that_are_not_watched():
  for pts in ([(1, 15.0, 3.4, 3.4, 0.0)], [(1, 15.0, 8.0, 8.0, 20.0)], [(1, 60.0, 3.4, 3.4, 20.0)], [(1, 15.0, 0.1, 0.1, 20.0)],
              [(1, math.nan, 3.4, 3.4, 20.0)], [(1, 15.0, math.inf, 3.4, 20.0)]):
    s = Scene()
    s.run(3.0, lambda t: pts, lambda t: car_lamps(15.0, 3.4, right=AMBER if blink(t) else None))
    assert s.close() == [] and not s.mon.cars


def test_garbage_never_crashes():
  s = Scene()
  junk = [rng.integers(0, 256, s.base.size, dtype=np.uint8) for _ in range(4)]
  for i in range(3000):
    s.t += float(rng.choice([0.05, 0.05, 0.05, 0.3, 2.0, -1.0], p=[0.6, 0.2, 0.1, 0.05, 0.03, 0.02]))
    pts = [(int(rng.integers(0, 12)), float(rng.choice([rng.uniform(-5, 70), math.nan, 1e9, 1e-6])), float(rng.normal(0, 4)), float(rng.normal(0, 4)), float(rng.normal(10, 15)))
           for _ in range(int(rng.integers(0, 40)))]
    s.mon.update_radar(s.t, pts, int(rng.integers(-1, 12)), (bool(rng.random() < 0.2), bool(rng.random() < 0.2)), bool(rng.random() < 0.05))
    s.mon.update_frame(s.t + float(rng.normal(0, 0.1)), junk[i % 4])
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
  text = "\n".join(report_lines(p, [{"start": "a", "min": 3, "stat": {"cars": 2}}, {"off": "太慢"}, {}]))
  assert "往我這邊打燈" in text and "1.2 秒" in text and "已停用: 太慢" in text
