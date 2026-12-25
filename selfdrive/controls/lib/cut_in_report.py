"""
車機內建網頁 http://車機IP:8082/topdata 顯示的文字報告：目前設定、系統學到的數值、最近的切入記錄。
整頁是純文字，方便在手機上全選複製。
"""
import json
import time

from cereal import car, log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.cut_in_recorder import read_events, log_path


def _settings(params) -> list[str]:
  def b(key):
    return "開" if params.get_bool(key) else "關"
  def kph(key, default="60"):
    v = (params.get(key, encoding="utf8") or default)
    return "不限" if key == "CutInSoundMaxSpeed" and v.isdigit() and int(v) > 100 else v + " km/h"
  return [
    f"切入紅框: {b('CutInAlert')}",
    f"切入提示音: {b('CutInSound')}  車速: {kph('CutInSoundMaxSpeed')}",
    f"切入提早減速: {b('CutInBrake')}  車速: {kph('CutInMaxSpeed')}",
    f"前車起步提醒: {b('LeadDepartAlert')}  NNFF: {b('NNFF')}  車種: {params.get('CarModel', encoding='utf8') or '(自動)'}",
  ]


def _learned(params) -> list[str]:
  out = []
  try:
    raw = params.get("CarParamsPersistent") or params.get("CarParamsCache")
    if raw:
      with car.CarParams.from_bytes(raw) as m:
        tune = ""
        if m.lateralTuning.which() == "torque":
          tune = f"  扭力係數 {m.lateralTuning.torque.latAccelFactor:.3f}  摩擦 {m.lateralTuning.torque.friction:.3f}"
        out.append(f"原廠設定: {m.carFingerprint}  轉向比 {m.steerRatio:.2f}{tune}")
  except Exception as e:
    out.append(f"原廠設定: 讀不到 ({type(e).__name__})")
  try:
    raw = params.get("LiveParameters")
    if raw:
      d = json.loads(raw)
      out.append(f"轉向參數: 轉向比 {d['steerRatio']:.2f}  抓地係數 {d['stiffnessFactor']:.2f}  方向盤中心偏移 {d['angleOffsetAverageDeg']:.2f} 度")
    else:
      out.append("轉向參數: 還沒有資料")
  except Exception as e:
    out.append(f"轉向參數: 讀不到 ({type(e).__name__})")
  try:
    raw = params.get("LiveTorqueParameters")
    if raw:
      with log.Event.from_bytes(raw) as m:
        t = m.liveTorqueParameters
        out.append(f"方向盤扭力: {'已採用' if t.liveValid else '資料還不夠，尚未採用'}  扭力係數 {t.latAccelFactorFiltered:.3f}  摩擦 {t.frictionCoefficientFiltered:.3f}"
                   f"  已收集 {t.totalBucketPoints:.0f} 筆 (需要 4000)  這台車有使用學習值: {'是' if t.useParams else '否'}")
    else:
      out.append("方向盤扭力: 還沒有資料")
  except Exception as e:
    out.append(f"方向盤扭力: 讀不到 ({type(e).__name__})")
  try:
    raw = params.get("CalibrationParams")
    if raw:
      with log.Event.from_bytes(raw) as m:
        c = m.liveCalibration
        rpy = [round(float(v) * 57.2958, 2) for v in c.rpyCalib]
        out.append(f"鏡頭校正: 狀態 {c.calStatus}  進度 {c.calPerc}%  角度(度) {rpy}  有效段數 {c.validBlocks}")
    else:
      out.append("鏡頭校正: 還沒有資料")
  except Exception as e:
    out.append(f"鏡頭校正: 讀不到 ({type(e).__name__})")
  return out


def _event_line(i: int, e: dict) -> str:
  cfg = e.get("cfg", {})
  if e.get("type") == "cut_in":
    side = "左" if e.get("side") == "L" else "右"
    pred = "2秒後" if e.get("idx") == 1 else "4秒後"
    p = e.get("p", [0, 0, 0])
    return (f"#{i} {e.get('ts', '')} 切入 {side} {e.get('kph')}km/h 依據{pred}預測 把握[現在 {p[0]} / 2秒 {p[1]} / 4秒 {p[2]}] "
            f"前方{e.get('x')}m 偏{e.get('y')}m 持續{e.get('dur')}s 之後成為前車:{'是' if e.get('became_lead') else '否'} "
            f"提示音:{'有' if e.get('snd') and cfg.get('sound') else '無'} 提早減速:{'有介入' if e.get('sub') else '無'}")
  if e.get("type") == "new_lead_no_alert":
    ld, pv = e.get("lead", [0, 0, 0]), e.get("prev", [0, 0, 0])
    return f"#{i} {e.get('ts', '')} 可能漏報 {e.get('kph')}km/h 前車突然變成前方{ld[1]}m 偏{ld[2]}m (原本 把握{pv[0]} 前方{pv[1]}m)"
  return f"#{i} {e.get('ts', '')} {e.get('type')}"


def build_report(path: str | None = None, limit: int = 120) -> str:
  params = Params()
  events = read_events(path, limit)
  cut = [e for e in events if e.get("type") == "cut_in"]
  hit = sum(1 for e in cut if e.get("became_lead"))
  miss = sum(1 for e in events if e.get("type") == "new_lead_no_alert")
  lines = ["T.O.P 記錄  " + time.strftime("%Y-%m-%d %H:%M:%S"), "(全選複製這一頁的文字貼給 Claude 就可以)", "", "== 設定 =="]
  lines += _settings(params)
  lines += ["", "== 系統學到的數值 =="] + _learned(params)
  lines += ["", f"== 切入記錄 (最近 {len(events)} 筆) ==",
            f"切入提醒 {len(cut)} 次，其中之後真的成為前車 {hit} 次、沒有成為前車 {len(cut) - hit} 次；可能漏報 {miss} 次"]
  lines += [_event_line(i + 1, e) for i, e in enumerate(events)] or ["(還沒有記錄)"]
  lines += ["", "== 原始資料 =="] + [json.dumps(e, ensure_ascii=False, separators=(",", ":")) for e in events]
  lines += ["", "記錄檔: " + (path or log_path())]
  return "\n".join(lines) + "\n"
