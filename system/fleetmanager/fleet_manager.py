#!/usr/bin/env python3
# otisserv - Copyright (c) 2019-, Rick Lan, dragonpilot community, and a number of other of contributors.
# Fleet Manager - [actuallylemoncurd](https://github.com/actuallylemoncurd), [AlexandreSato](https://github.com/alexandreSato), [ntegan1](https://github.com/ntegan1), [royjr](https://github.com/royjr), and [sunnyhaibin] (https://github.com/sunnypilot)
# Almost everything else - ChatGPT
# dirty PR pusher - mike8643
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
import io
import os
import secrets
import threading
import zipfile
from datetime import timedelta
from flask import Flask, render_template, Response, request, send_file, send_from_directory
from openpilot.common.realtime import set_core_affinity
import openpilot.system.fleetmanager.helpers as fleet
from openpilot.system.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
import traceback

app = Flask(__name__)
PREVIEW_LOCK = threading.Lock()

@app.route("/")
def home_page():
  return render_template("index.html")

@app.route("/topdata")
def top_data():
  # plain text: current settings, the values the system has learned, and the recent cut-in records
  from openpilot.selfdrive.controls.lib.cut_in_report import build_report
  # the page lists the raw data of the latest events only (easier to copy on a phone), the downloaded file has all of it
  download = bool(request.args.get("download"))
  headers = {"Content-Disposition": "attachment; filename=top_data.txt"} if download else {}
  return Response(build_report(raw=150 if download else 16), mimetype="text/plain", headers=headers)

@app.errorhandler(500)
def internal_error(exception):
  print('500 error caught')
  tberror = traceback.format_exc()
  return render_template("error.html", error=tberror)

@app.route("/footage/full/<cameratype>/<route>")
def full(cameratype, route):
  chunk_size = 1024 * 512  # 5KiB
  file_name = cameratype + (".ts" if cameratype == "qcamera" else ".hevc")
  vidlist = "|".join(Paths.log_root() + "/" + segment + "/" + file_name for segment in fleet.segments_in_route(route))

  def generate_buffered_stream():
    with fleet.ffmpeg_mp4_concat_wrap_process_builder(vidlist, cameratype, chunk_size) as process:
      for chunk in iter(lambda: process.stdout.read(chunk_size), b""):
        yield bytes(chunk)
  return Response(generate_buffered_stream(), status=200, mimetype='video/mp4')


@app.route("/footage/<cameratype>/<segment>")
def fcamera(cameratype, segment):
  if not fleet.is_valid_segment(segment):
    return render_template("error.html", error="invalid segment")
  file_name = Paths.log_root() + "/" + segment + "/" + cameratype + (".ts" if cameratype == "qcamera" else ".hevc")
  data = fleet.ffmpeg_mp4_wrap_process_builder(file_name).stdout.read()
  # iPhone (Safari) only plays a video when the server can send it in parts
  return send_file(io.BytesIO(data), mimetype='video/mp4', conditional=True)


@app.route("/footage/log/<segment>")
def driving_log(segment):
  """The full driving log of one minute (speed, pedals, radar, what the system asked for). Packed in a zip so that a phone can pass it on"""
  if not fleet.is_valid_segment(segment):
    return render_template("error.html", error="invalid segment")
  for name in ("rlog.zst", "rlog.bz2", "rlog"):
    path = os.path.join(Paths.log_root(), segment, name)
    if os.path.isfile(path):
      data = io.BytesIO()
      with zipfile.ZipFile(data, "w", zipfile.ZIP_STORED) as z:
        z.write(path, segment + "-" + name)
      data.seek(0)
      return send_file(data, mimetype="application/zip", as_attachment=True, download_name=segment + "-rlog.zip")
  return render_template("error.html", error="這一分鐘沒有行車數據")


def segment_label(start, segment):
  num = segment.split("--")[2]
  if start is None or not num.isdigit():
    return segment
  return f"第 {int(num) + 1} 分鐘 (約 {(start + timedelta(minutes=int(num))).strftime('%H:%M')})"


@app.route("/footage/<route>")
def route(route):
  if len(route) != 20:
    return render_template("error.html", error="route not found")

  if str(request.query_string) == "b''":
    query_segment = "0"
    query_type = "qcamera"
  else:
    query_segment = (str(request.query_string).split(","))[0][2:]
    query_type = (str(request.query_string).split(","))[1][:-1]

  start = fleet.route_starts().get(route)
  links = ""
  segments = ""
  for segment in fleet.segments_in_route(route):
    links += "<a href='"+route+"?"+segment.split("--")[2]+","+query_type+"'>"+segment_label(start, segment)+"</a><br>"
    segments += "'"+segment+"',"
  return render_template("route.html", route=route, query_type=query_type, links=links, segments=segments, query_segment=query_segment,
                         started=start.strftime("%m/%d %H:%M") if start else "")


@app.route("/footage/")
@app.route("/footage")
def footage():
  # the preview pictures are made when the browser asks for each one (find_previewgif), so the list opens right away
  route_paths = fleet.all_routes()
  gifs = [route_path + "--0/preview.gif" for route_path in route_paths]
  starts = fleet.route_starts()
  titles = [starts[r].strftime("%Y-%m-%d %H:%M") + " 出發" if r in starts else r for r in route_paths]
  zipped = zip(route_paths, gifs, titles, strict=True)
  return render_template("footage.html", zipped=zipped)

@app.route("/about")
def about():
  return render_template("about.html")


@app.route("/error_logs")
def error_logs():
  rows = fleet.list_file(fleet.ERROR_LOGS_PATH)
  if not rows:
    return render_template("error.html", error="no error logs found at:<br><br>" + fleet.ERROR_LOGS_PATH)
  return render_template("error_logs.html", rows=rows)


@app.route("/error_logs/<file_name>")
def open_error_log(file_name):
  f = open(fleet.ERROR_LOGS_PATH + file_name)
  error = f.read()
  return render_template("error_log.html", file_name=file_name, file_content=error)

@app.route("/previewgif/<path:file_path>", methods=['GET'])
def find_previewgif(file_path):
  directory = Paths.log_root()
  segment = file_path.split("/")[0]
  if file_path != segment + "/preview.gif" or not fleet.is_valid_segment(segment):
    return Response("not found", status=404)
  folder = os.path.join(directory, segment)
  with PREVIEW_LOCK:   # one at a time, this also runs while driving
    fleet.video_to_img(os.path.join(folder, "qcamera.ts"), os.path.join(folder, "preview.gif"))
  return send_from_directory(directory, file_path)


def main():
  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    cloudlog.exception("fleet_manager: failed to set core affinity")
  app.secret_key = secrets.token_hex(32)
  app.run(host="0.0.0.0", port=8082)


if __name__ == '__main__':
  main()
