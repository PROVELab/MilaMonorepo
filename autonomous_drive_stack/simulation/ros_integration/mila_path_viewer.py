#!/usr/bin/env python3
"""Read-only browser viewer for the Mila Isaac Sim ROS 2 demo."""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import threading
import time


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw(orientation):
    q = orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Telemetry:
    def __init__(self):
        self.lock = threading.Lock()
        self.path = None
        self.grid = None
        self.grid_version = 0
        self.pose = None
        self.truth = None
        self.controller = None
        self.warning = None
        self.trail = deque(maxlen=2500)

    def on_path(self, message):
        if message.header.frame_id != "world":
            return
        points = [[p.pose.position.x, p.pose.position.y] for p in message.poses]
        if any(not all(map(math.isfinite, point)) for point in points):
            return
        with self.lock:
            self.path = {"points": points, "stamp": stamp(message.header), "at": time.monotonic()}

    def on_grid(self, message):
        if message.header.frame_id != "world":
            return
        info = message.info
        if not (info.width > 0 and info.height > 0 and info.resolution > 0 and
                info.width * info.height == len(message.data)):
            return
        origin = info.origin.position
        angle = yaw(info.origin.orientation)
        if not all(map(math.isfinite, (info.resolution, origin.x, origin.y, angle))):
            return
        grid = {
            "width": info.width, "height": info.height, "resolution": info.resolution,
            "x": origin.x, "y": origin.y, "yaw": angle, "cells": list(message.data),
        }
        with self.lock:
            self.grid_version += 1
            grid["version"] = self.grid_version
            self.grid = grid

    def on_pose(self, message, ground_truth=False):
        if message.header.frame_id != "world":
            return
        p, q = message.pose.position, message.pose.orientation
        if not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w))):
            return
        pose = {"x": p.x, "y": p.y, "yaw": yaw(q), "stamp": stamp(message.header),
                "at": time.monotonic()}
        with self.lock:
            if ground_truth:
                previous = self.truth
                pose["speed"] = None
                if previous is not None:
                    dt = pose["stamp"] - previous["stamp"]
                    if dt == 0:
                        return
                    if 0 < dt <= 0.5:
                        pose["speed"] = math.hypot(p.x - previous["x"], p.y - previous["y"]) / dt
                self.truth = pose
                return

            previous = self.pose
            if previous is not None and pose["stamp"] < previous["stamp"] - 0.5:
                self.trail.clear()
                self.path = self.grid = self.warning = None
            elif previous is not None and pose["stamp"] <= previous["stamp"]:
                return
            self.pose = pose
            if not self.trail or math.hypot(p.x - self.trail[-1][0], p.y - self.trail[-1][1]) >= 0.03:
                self.trail.append((p.x, p.y))

    def on_log(self, message):
        name = message.name
        if name == "isaac_pure_pursuit":
            with self.lock:
                self.controller = {"text": message.msg, "at": time.monotonic()}
        elif name == "moving_planner_probe" and message.level >= 30:
            with self.lock:
                self.warning = {"text": message.msg, "at": time.monotonic()}

    def snapshot(self):
        def with_age(value, now):
            return None if value is None else {**value, "age": now - value["at"]}

        with self.lock:
            now = time.monotonic()
            return {
                "path": with_age(self.path, now), "grid": self.grid,
                "pose": with_age(self.pose, now), "truth": with_age(self.truth, now),
                "controller": with_age(self.controller, now), "warning": with_age(self.warning, now),
                "trail": list(self.trail),
            }


PAGE = r'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Mila · Pure pursuit</title>
<style>
:root {
  color-scheme: dark; font-family: "Segoe UI", system-ui, sans-serif;
  background: #0d141c; color: #edf4f8; font-synthesis: none;
}
* { box-sizing: border-box; }
body { margin: 0; }
.shell { min-height: 100vh; max-width: 1600px; margin: auto; padding: clamp(15px,3.5vw,44px); }
header { display: flex; justify-content: space-between; gap: 18px; align-items: center; margin-bottom: 22px; flex-wrap: wrap; }
h1 { margin: 0; font-size: clamp(27px,4vw,46px); line-height: 1.05; letter-spacing: -.055em; }
.sub { margin: 8px 0 0; color: #91a7b9; font-size: 14px; }
.actions { display: flex; gap: 8px; flex-wrap: wrap; }
button { padding: 9px 13px; border-radius: 7px; border: 1px solid #3b5669; background: #162633;
  color: #e7f2f8; font: inherit; font-size: 13px; cursor: pointer; font-weight: 600; }
button:hover { background: #253b4c; }
button:focus-visible { outline: 2px solid #56e1e3; outline-offset: 3px; }
button:disabled { opacity: .55; cursor: default; }
#recording { min-height: 1.2em; margin: 0 0 10px; color: #ffd497; font-size: 13px; }
main { display: grid; grid-template-columns: minmax(0, 1fr) minmax(200px, 250px); gap: 14px; }
.view { position: relative; min-width: 0; height: min(68vh, 660px); min-height: 330px;
  overflow: hidden; border: 1px solid #293e50; border-radius: 13px; background: #111d28; }
canvas { display: block; width: 100%; height: 100%; }
#frame { position: absolute; top: 12px; left: 12px; pointer-events: none; color: #b6c7d2;
  background: #0d1721e8; padding: 5px 8px; border-radius: 5px; font: 12px ui-monospace, monospace; }
aside { display: flex; gap: 11px; flex-direction: column; }
section { background: #141f2b; border: 1px solid #283b4d; border-radius: 11px; padding: 13px; }
h2 { margin: 0 0 7px; font-size: 11px; color: #a6bac8; letter-spacing: .08em; text-transform: uppercase; }
p { margin: 0; }
#status { color: #6ae5df; font-weight: 700; font-size: 18px; }
#status.warn { color: #ffd497; }
#speed { font-size: 24px; letter-spacing: -.035em; font-variant-numeric: tabular-nums; }
.small { font-size: 13px; line-height: 1.4; overflow-wrap: anywhere; }
.muted { color: #91a7b9; }
.key { display: flex; gap: 11px 20px; flex-wrap: wrap; margin: 13px 0 0; color: #afc1cd; font-size: 13px; }
.mark { display: inline-block; width: 13px; height: 8px; border-radius: 2px; margin-right: 6px; }
.path { background: #4ce3e0; } .trace { background: #f8c56f; }
.car { background: #f3f9ff; } .obstacle { background: #d87173; }
[hidden] { display: none !important; }
@media (max-width: 760px) {
  main { grid-template-columns: 1fr; }
  aside { display: grid; grid-template-columns: repeat(2, minmax(0,1fr)); }
  .view { height: 54vh; min-height: 275px; }
}
</style>
</head>
<body>
<div class="shell">
<header>
  <div><h1>Mila pure pursuit</h1><p class="sub">Isaac Sim · Live planning and vehicle pose</p></div>
  <div class="actions"><button id="view-mode" type="button" aria-pressed="false">Show full map</button>
    <button id="record" type="button">Record screen</button></div>
</header>
<p id="recording" role="status" hidden></p>
<main>
  <div>
    <div class="view"><canvas id="map" aria-label="Top-down occupancy grid with the planned path and vehicle trace"></canvas>
      <div id="frame">world · metres</div></div>
    <div class="key">
      <span><i class="mark path"></i>Planned path</span>
      <span><i class="mark trace"></i>Estimate trail</span>
      <span><i class="mark car"></i>Vehicle heading</span>
      <span><i class="mark obstacle"></i>Occupied</span>
    </div>
  </div>
  <aside>
    <section><h2>Planner</h2><p id="status" role="status">Waiting for path</p><p id="detail" class="small muted"></p></section>
    <section><h2>Sim speed</h2><p id="speed">—</p><p id="sim-time" class="small muted"></p></section>
    <section><h2>Controller</h2><p id="controller" class="small muted">Waiting for pursuit log</p></section>
    <section id="warning-panel" hidden><h2>Latest planner warning</h2>
      <p id="warning" class="small"></p><p id="warning-age" class="small muted"></p></section>
  </aside>
</main>
</div>
<script>
"use strict";
const get = id => document.getElementById(id);
const canvas = get("map");
const ctx = canvas.getContext("2d");
const raster = document.createElement("canvas");
let rasterVersion = null;
let fullMap = false;
let state = null;

function drawGrid(grid, toPixel, scale) {
  if (rasterVersion !== grid.version) {
    raster.width = grid.width;
    raster.height = grid.height;
    const context = raster.getContext("2d");
    const img = context.createImageData(grid.width, grid.height);
    for (let i = 0; i < grid.cells.length; ++i) {
      const row = Math.floor(i / grid.width);
      const offset = ((grid.height - 1 - row) * grid.width + i % grid.width) * 4;
      const value = grid.cells[i];
      const color = value < 0 ? [19, 31, 44] : value >= 50 ? [200, 99, 103] : [38, 59, 75];
      img.data.set([...color, 255], offset);
    }
    context.putImageData(img, 0, 0);
    rasterVersion = grid.version;
  }
  const [x, y] = toPixel([grid.x, grid.y]);
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-grid.yaw);
  ctx.imageSmoothingEnabled = false;
  const pitch = grid.resolution * scale;
  ctx.drawImage(raster, 0, -grid.height * pitch, grid.width * pitch, grid.height * pitch);
  ctx.restore();
}

function gridCorners(grid) {
  const width = grid.width * grid.resolution;
  const height = grid.height * grid.resolution;
  const c = Math.cos(grid.yaw), s = Math.sin(grid.yaw);
  return [[0,0], [width,0], [0,height], [width,height]].map(
    ([x,y]) => [grid.x + c*x - s*y, grid.y + s*x + c*y]);
}

function line(points, map, color, width) {
  if (points.length < 2) return;
  ctx.beginPath();
  points.forEach((point, i) => {
    const [x, y] = map(point);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  ctx.stroke();
}

function render() {
  const w = canvas.clientWidth, h = canvas.clientHeight, dpi = window.devicePixelRatio || 1;
  if (!w || !h) return;
  const pixelWidth = Math.round(w * dpi), pixelHeight = Math.round(h * dpi);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
  ctx.fillStyle = "#111d28";
  ctx.fillRect(0, 0, w, h);
  if (!state) return;
  const { path, pose, grid, trail } = state;
  const planned = path && path.age <= 1.5 ? path.points : [];
  const trace = trail || [];
  const route = [...trace, ...planned];
  if (pose) route.push([pose.x, pose.y]);
  const whole = grid && (fullMap || route.length === 0);
  const bounds = whole ? gridCorners(grid) : route;
  if (bounds.length === 0) return;
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const [x, y] of bounds) {
    minX = Math.min(minX, x); maxX = Math.max(maxX, x);
    minY = Math.min(minY, y); maxY = Math.max(maxY, y);
  }
  const spanX = Math.max(whole ? 1 : 12, maxX - minX + 3);
  const spanY = Math.max(whole ? 1 : 10, maxY - minY + 3);
  const scale = Math.min(w / spanX, h / spanY);
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const map = ([x,y]) => [w / 2 + (x-cx)*scale, h / 2 - (y-cy)*scale];
  if (grid) drawGrid(grid, map, scale);
  line(trace, map, "#f8c56f", 2.5);
  line(planned, map, "#4ce3e0", 3.5);
  if (planned.length > 0) {
    const [x, y] = map(planned[planned.length - 1]);
    ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI * 2);
    ctx.lineWidth = 2; ctx.strokeStyle = "#4ce3e0"; ctx.stroke();
  }
  if (pose) {
    const [x, y] = map([pose.x, pose.y]);
    ctx.save(); ctx.translate(x, y); ctx.rotate(-pose.yaw);
    ctx.beginPath(); ctx.moveTo(11,0); ctx.lineTo(-7,-6); ctx.lineTo(-4,0); ctx.lineTo(-7,6);
    ctx.closePath(); ctx.fillStyle = pose.age <= .6 ? "#f3f9ff" : "#91a7b9";
    ctx.fill(); ctx.strokeStyle = "#0d141c"; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.restore();
  }
  const barMetres = scale > 38 ? 1 : scale > 9 ? 2 : 5;
  const barWidth = scale * barMetres;
  ctx.fillStyle = "#0d1721e8";
  ctx.fillRect(11, h - 45, barWidth + 20, 33);
  ctx.fillStyle = "#dbe8ef";
  ctx.fillRect(21, h - 24, barWidth, 2);
  ctx.font = "11px ui-monospace, monospace";
  ctx.fillText(barMetres + " m", 21, h - 29);
}

function updateText() {
  const { path, pose, truth, controller, warning } = state;
  const status = get("status");
  let text = "Waiting for path";
  let active = false;
  if (path) {
    if (path.age > 1.5) text = "Path data stale";
    else if (path.points.length > 1) { text = path.points.length + " path poses"; active = true; }
    else if (path.points.length === 1) { text = "Goal tolerance reached"; active = true; }
    else text = "No usable path";
  }
  status.textContent = text;
  status.classList.toggle("warn", !active);
  get("detail").textContent = pose
    ? (pose.age > .6 ? "Estimated pose stale" : "Estimated pose live")
    : "Waiting for localization";
  get("speed").textContent = truth && truth.age < 1 && truth.speed !== null
    ? truth.speed.toFixed(2) + " m/s" : "—";
  get("sim-time").textContent = pose ? "Sim time " + pose.stamp.toFixed(1) + " s" : "";
  get("controller").textContent = controller
    ? controller.text + (controller.age > 2 ? " · Last log " + controller.age.toFixed(1) + " s ago" : "")
    : "Waiting for pursuit log";
  get("warning-panel").hidden = !warning;
  if (warning) {
    get("warning").textContent = warning.text;
    get("warning-age").textContent = warning.age.toFixed(1) + " s ago";
  }
}

async function poll() {
  try {
    const response = await fetch("/api/state", { cache: "no-store" });
    if (!response.ok) throw new Error("state unavailable");
    state = await response.json();
    updateText();
    render();
  } catch {
    get("status").textContent = "Viewer disconnected";
    get("status").classList.add("warn");
    get("detail").textContent = "Waiting for the viewer server";
    get("speed").textContent = "—";
  }
  setTimeout(poll, 250);
}

get("view-mode").addEventListener("click", event => {
  fullMap = !fullMap;
  event.currentTarget.textContent = fullMap ? "Zoom to drive" : "Show full map";
  event.currentTarget.setAttribute("aria-pressed", String(fullMap));
  render();
});
window.addEventListener("resize", render);

const recordButton = get("record");
const recordingStatus = get("recording");
let recorder = null;
if (!navigator.mediaDevices?.getDisplayMedia || !window.MediaRecorder) {
  recordButton.disabled = true;
  recordButton.title = "Screen recording requires a supporting browser on the forwarded localhost URL.";
}
recordButton.addEventListener("click", async () => {
  if (recorder?.state === "recording") {
    recorder.stop();
    return;
  }
  let stream;
  recordButton.disabled = true;
  try {
    stream = await navigator.mediaDevices.getDisplayMedia({ video: { frameRate: 30 }, audio: false });
    const chunks = [];
    const mimeType = ["video/webm;codecs=vp8", "video/webm", "video/mp4"]
      .find(type => MediaRecorder.isTypeSupported(type));
    const instance = new MediaRecorder(stream, mimeType ? { mimeType } : {});
    recorder = instance;
    instance.ondataavailable = event => { if (event.data.size) chunks.push(event.data); };
    instance.onstop = () => {
      stream.getTracks().forEach(track => track.stop());
      if (chunks.length > 0) {
        const type = instance.mimeType || "video/webm";
        const link = document.createElement("a");
        link.href = URL.createObjectURL(new Blob(chunks, { type }));
        link.download = "mila-isaac-drive." + (type.startsWith("video/mp4") ? "mp4" : "webm");
        link.click();
        setTimeout(() => URL.revokeObjectURL(link.href), 30000);
      }
      recorder = null;
      recordButton.textContent = "Record screen";
      recordingStatus.textContent = chunks.length ? "Video download started." : "No video was captured.";
    };
    for (const track of stream.getVideoTracks()) {
      track.addEventListener("ended", () => { if (instance.state === "recording") instance.stop(); });
    }
    instance.start(1000);
    recordButton.textContent = "Stop recording";
    recordingStatus.textContent = "Recording your selected screen. Stop to download the video.";
    recordingStatus.hidden = false;
  } catch (error) {
    if (stream) stream.getTracks().forEach(track => track.stop());
    recorder = null;
    recordingStatus.textContent = "Screen capture did not start: " + error.message;
    recordingStatus.hidden = false;
  } finally {
    recordButton.disabled = false;
  }
});

poll();
</script>
</body>
</html>
'''.encode("utf-8")


def make_server(telemetry, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                payload, content_type = PAGE, "text/html; charset=utf-8"
            elif self.path == "/api/state":
                payload = json.dumps(telemetry.snapshot(), separators=(",", ":"), allow_nan=False).encode()
                content_type = "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy",
                             "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    args = parser.parse_args()

    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import OccupancyGrid, Path
        from rcl_interfaces.msg import Log
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import qos_profile_sensor_data
    except ImportError as error:
        parser.exit(1, f"Run from the Mila ROS Pixi environment: {error}\n")

    telemetry = Telemetry()
    try:
        server = make_server(telemetry, args.port)
    except OSError as error:
        parser.exit(1, f"Cannot start the viewer on port {args.port}: {error}\n")

    rclpy.init()
    node = rclpy.create_node("mila_path_viewer")
    node.create_subscription(Path, "/planner/moving_path", telemetry.on_path, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, "/planner/world_occupancy",
                             telemetry.on_grid, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, "/localization/pose", telemetry.on_pose,
                             qos_profile_sensor_data)
    node.create_subscription(PoseStamped, "/ground_truth/pose",
                             lambda msg: telemetry.on_pose(msg, ground_truth=True),
                             qos_profile_sensor_data)
    node.create_subscription(Log, "/rosout", telemetry.on_log, qos_profile_sensor_data)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(f"Mila path viewer on http://127.0.0.1:{server.server_port}", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
