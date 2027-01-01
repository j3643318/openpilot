"""
車機內建網頁 http://車機IP:8082/topdata 顯示的文字報告：目前設定、系統學到的數值、最近的切入記錄。
整頁是純文字，方便在手機上全選複製。
"""
import json

from cereal import car, log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.cut_in_monitor import R_AWAY_DIST, R_AWAY_V, max_dist
from openpilot.selfdrive.controls.lib.cut_in_recorder import SIDE_MIN_EGO, now_str, read_events, read_status, log_path
from openpilot.selfdrive.controls.lib.traffic_light_monitor import light_log_path, report_lines as light_report_lines
from openpilot.selfdrive.controls.lib.side_lamp_monitor import lamp_log_path, lamp_status, report_lines as lamp_report_lines
from openpilot.selfdrive.controls.lib.drive_stats import report_lines as drive_report_lines, stats_path
from openpilot.selfdrive.controls.lib.long_recorder import long_log_path, report_lines as long_report_lines


def _settings(params) -> list[str]:
  def b(key):
    return "開" if params.get_bool(key) else "關"
  def text(key, default=""):
    v = params.get(key)
    if isinstance(v, bytes):
      v = v.decode("utf8", errors="replace")
    return default if v is None or v == "" else str(v)
  brake = b('CutInBrake')
  if params.get_bool('CutInBrake'):
    brake += " (行車畫面按鈕: " + ("開" if params.get_bool('CutInBrakeOn') else "暫停") + ")"
  return [
    f"切入紅框: {b('CutInAlert')}",
    f"切入提示音: {b('CutInSound')}",
    f"切入提早減速: {brake}  車速: {text('CutInMaxSpeed', '60')} km/h",
    f"前車起步提醒: {b('LeadDepartAlert')}  NNFF: {b('NNFF')}  車種: {text('CarModel', '(自動)')}",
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
    raw = params.get("LiveParametersV2")   # 0.10 起改存這一個 (舊的 LiveParameters 會被系統刪掉)
    old = None if raw else params.get("LiveParameters")
    if raw:
      with log.Event.from_bytes(raw) as m:
        d = m.liveParameters
        out.append(f"轉向參數: 轉向比 {d.steerRatio:.2f}  抓地係數 {d.stiffnessFactor:.2f}  方向盤中心偏移 {d.angleOffsetAverageDeg:.2f} 度")
    elif old:
      d = old if isinstance(old, dict) else json.loads(old)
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
        nnff = params.get_bool("NNFF")
        state = "資料還不夠" if not t.liveValid else ("NNFF 開著，不採用學習值 (用 NNFF 自己的模型)" if nnff else "已採用")
        out.append(f"方向盤扭力: {state}  目前使用 扭力係數 {t.latAccelFactorFiltered:.3f}  摩擦 {t.frictionCoefficientFiltered:.3f}"
                   + (f"  這台車實際量到 扭力係數 {t.latAccelFactorRaw:.3f}  摩擦 {t.frictionCoefficientRaw:.3f}  偏移 {t.latAccelOffsetRaw:.3f}"
                      if t.latAccelFactorRaw else "  (實際量到的數值還沒算出來)") +
                   f"  已收集 {t.totalBucketPoints:.0f} 筆 (需要 4000，時速 54 以上、系統在轉方向盤時才會收集)")
    else:
      out.append("方向盤扭力: 還沒有資料")
  except Exception as e:
    out.append(f"方向盤扭力: 讀不到 ({type(e).__name__})")
  try:
    raw = params.get("LiveDelay")
    if raw:
      with log.Event.from_bytes(raw) as m:
        d = m.liveDelay
        if params.get_bool("DisableLagLearning"):
          out.append(f"轉向延遲: 這個版本預設不學習，固定用 {d.lateralDelay:.3f} 秒 (所以狀態一直是 {d.status}、有效段數 {d.validBlocks}，這是正常的)")
        else:
          out.append(f"轉向延遲: 狀態 {d.status}  採用值 {d.lateralDelay:.3f} 秒  估計值 {d.lateralDelayEstimate:.3f} 秒  有效段數 {d.validBlocks}  進度 {d.calPerc}% (時速 80 以上才會估計)")
    else:
      out.append("轉向延遲: 還沒有資料")
  except Exception as e:
    out.append(f"轉向延遲: 讀不到 ({type(e).__name__})")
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


def _radar_status(path: str | None) -> list[str]:
  st = read_status(path)
  if not st:
    return ["雷達狀態: 還沒有資料 (行駛 20 秒以上才會有)"]
  return [f"雷達狀態 ({st.get('ts', '')}, {st.get('kph', 0)} km/h): 目前 {st.get('radar_now', 0)} 個目標、最近 20 秒最多 {st.get('radar_max', 0)} 個"
          f"  行進路線資料 {st.get('path_pct', 0)}%  雷達版判斷: {'正常' if st.get('radar_check_ok') else '已停用'}"
          f"  開機後提醒 {st.get('alerts', 0)} 次 (雷達 {st.get('radar_alerts', 0)} 次)"]


def _out_of_range(e: dict) -> str:
  """「雷達看到實際切入」這一筆如果本來就不在提醒範圍，回傳原因；在範圍內回傳空字串。舊記錄沒有這個欄位，所以每次用記錄裡的數字重算"""
  try:
    v_ego, d, v_lead = float(e.get("kph", 0)) / 3.6, float(e.get("d", 0)), float(e.get("v", 0))
  except (TypeError, ValueError):
    return ""
  if v_ego < SIDE_MIN_EGO:
    return "車速太低"
  if d >= max_dist(v_ego):
    return "太遠"
  if v_lead - v_ego > R_AWAY_V and d > R_AWAY_DIST:
    return "對方比我快，正在拉開"
  return ""


def _miss_away(e: dict) -> bool:
  """「可能漏報」這一筆的新前車是不是比我快、正在拉開 (這種本來就不提醒)"""
  try:
    return e.get("vrel") is not None and float(e["vrel"]) > R_AWAY_V and float(e.get("lead", [0, 0, 0])[1]) > R_AWAY_DIST
  except (TypeError, ValueError, IndexError):
    return False


def _event_line(i: int, e: dict) -> str:
  cfg = e.get("cfg", {})
  kind = e.get("type")
  if kind == "cut_in":
    side = "左" if e.get("side") == "L" else "右"
    tail = (f"持續{e.get('dur')}s 之後成為前車:{'是' if e.get('became_lead') else '否'} "
            f"提示音:{'有' if e.get('snd') and cfg.get('sound') else '無'} 提早減速:{'有介入' if e.get('sub') else '無'}")
    if e.get("src") == "r":
      r = e.get("r", {})
      return (f"#{i} {e.get('ts', '')} 切入 {side} {e.get('kph')}km/h 依據雷達 目標{r.get('id')} 前方{r.get('d')}m "
              f"離中心{abs(r.get('off', 0))}m 每秒靠近{r.get('lv')}m {tail}")
    pred = "2秒後" if e.get("idx") == 1 else "4秒後"
    p = e.get("p", [0, 0, 0])
    return (f"#{i} {e.get('ts', '')} 切入 {side} {e.get('kph')}km/h 依據鏡頭{pred}預測 把握[現在 {p[0]} / 2秒 {p[1]} / 4秒 {p[2]}] "
            f"前方{e.get('x')}m 偏{e.get('y')}m {tail}")
  if kind == "side_lead":
    side = "左" if e.get("side") == "L" else "右"
    return (f"#{i} {e.get('ts', '')} 雷達看到實際切入 {side} {e.get('kph')}km/h 目標{e.get('id')} 前方{e.get('d')}m "
            f"{e.get('dt')}秒前還在離中心{abs(e.get('from', 0))}m 當時有提醒:{'有' if e.get('alerted') else '沒有'}"
            f"{' (不在提醒範圍: ' + _out_of_range(e) + ')' if _out_of_range(e) else ''}"
            f"{' (自己有打方向燈)' if e.get('blinker') else ''}")
  if kind == "new_lead_no_alert":
    ld, pv = e.get("lead", [0, 0, 0]), e.get("prev", [0, 0, 0])
    return (f"#{i} {e.get('ts', '')} 可能漏報 {e.get('kph')}km/h 鏡頭突然認出前車 前方{ld[1]}m 偏{ld[2]}m (原本 把握{pv[0]} 前方{pv[1]}m)"
            f"{' (對方比我快，正在拉開: 不算漏報)' if _miss_away(e) else ''}"
            f"{' (自己有打方向燈)' if e.get('blinker') else ''}")
  return f"#{i} {e.get('ts', '')} {kind}"


MISS_RAW = 8   # 「在提醒範圍內卻沒提醒」的實際切入，最近這麼多筆連同事件前的雷達資料一起列


def _pick_raw(events: list[dict], raw: int) -> list[dict]:
  """
  原始資料優先列切入提醒 (查誤報) 和範圍內沒提醒到的實際切入 (查漏報)，這兩種附事件前的雷達資料；
  剩下的名額才給其他記錄，不附雷達資料，頁面才不會太長。順序不變
  """
  if raw <= 0:
    return []
  miss = [i for i, e in enumerate(events) if e.get("type") == "side_lead" and not e.get("alerted") and not e.get("blinker") and not _out_of_range(e)]
  full = set(miss[-min(MISS_RAW, raw):])
  cut = [i for i, e in enumerate(events) if e.get("type") == "cut_in"]
  left = raw - len(full)
  full.update(cut[-left:] if left > 0 else [])
  rest = [i for i, e in enumerate(events) if e.get("type") != "cut_in" and i not in full]
  left = raw - len(full)
  idx = full | set(rest[-left:] if left > 0 else [])
  return [e if i in full else {k: v for k, v in e.items() if k != "hist"} for i, e in ((i, events[i]) for i in sorted(idx))]


def build_report(path: str | None = None, limit: int = 150, raw: int = 40) -> str:
  """raw: 原始資料列最近幾筆 (每筆含事件前幾秒的資料，比較長)。網頁上少列一點，下載檔列多一點"""
  params = Params()
  events = read_events(path, limit)
  cut = [e for e in events if e.get("type") == "cut_in"]
  by_radar = sum(1 for e in cut if e.get("src") == "r")
  hit = sum(1 for e in cut if e.get("became_lead"))
  real_all = [e for e in events if e.get("type") == "side_lead" and not e.get("blinker")]
  real = [e for e in real_all if not _out_of_range(e)]
  real_alerted = sum(1 for e in real if e.get("alerted"))
  miss = sum(1 for e in events if e.get("type") == "new_lead_no_alert" and not e.get("blinker") and not _miss_away(e))
  today = now_str()[:10]
  t_cut = [e for e in cut if str(e.get("ts", "")).startswith(today)]
  t_real = [e for e in real if str(e.get("ts", "")).startswith(today)]
  lines = ["T.O.P 記錄  " + now_str() + " (台灣時間)", "(全選複製這一頁的文字貼給 Claude 就可以；資料多的時候請改用「下載 T.O.P 記錄檔」)",
           "", "== 設定 =="]
  lines += _settings(params)
  lines += _radar_status(path)
  lines += ["", "== 系統學到的數值 =="] + _learned(params)
  lines += ["", "== 行車平順度 (最近 6 趟，新的在前) =="] + drive_report_lines(stats_path(path))
  lines += ["", "== 踩油門、踩煞車、重煞和停車前後的數據 (新的在前) =="] + long_report_lines(long_log_path(path), 12 if raw < 40 else 40)
  lines += ["", "== 紅綠燈背景試判斷 =="] + light_report_lines(light_log_path(path))
  lines += ["", "== 隔壁車方向燈背景試判斷 =="] + lamp_report_lines(lamp_log_path(path), lamp_status(path))
  lines += ["", f"== 切入記錄 (最近 {len(events)} 筆) ==",
            f"切入提醒 {len(cut)} 次 (雷達 {by_radar} 次、鏡頭 {len(cut) - by_radar} 次)，其中之後真的成為前車 {hit} 次、沒有成為前車 {len(cut) - hit} 次",
            f"提醒範圍內雷達看到的實際切入 {len(real)} 次，其中有提醒 {real_alerted} 次、沒提醒 {len(real) - real_alerted} 次；"
            f"另有 {len(real_all) - len(real)} 次不在提醒範圍 (太遠、對方比我快正在拉開、或車速太低)；"
            f"鏡頭突然認出前車 (可能漏報) {miss} 次 (自己打方向燈、對方比我快正在拉開的不計)",
            f"其中今天 ({today[5:]}): 切入提醒 {len(t_cut)} 次 (成為前車 {sum(1 for e in t_cut if e.get('became_lead'))} 次、"
            f"沒有 {sum(1 for e in t_cut if not e.get('became_lead'))} 次)；範圍內實際切入 {len(t_real)} 次 "
            f"(有提醒 {sum(1 for e in t_real if e.get('alerted'))} 次、沒提醒 {sum(1 for e in t_real if not e.get('alerted'))} 次)"]
  lines += [_event_line(i + 1, e) for i, e in enumerate(events)] or ["(還沒有記錄)"]
  shown = _pick_raw(events, raw)[::-1]   # 新的在前: 手機複製到後面被截掉的話，少的是舊的
  lines += ["", f"== 原始資料 ({len(shown)} 筆，切入提醒和漏報優先，新的在前) =="] + [json.dumps(e, ensure_ascii=False, separators=(",", ":")) for e in shown]
  lines += ["", "記錄檔: " + (path or log_path())]
  return "\n".join(lines) + "\n"
