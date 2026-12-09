#!/usr/bin/env python3
"""Serve the latest live Path-Creation object grid as a canvas visualization."""

from __future__ import annotations

import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Live object grid</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf2f7;color:#172b40;font:14px system-ui,sans-serif}
main{max-width:1200px;margin:24px auto;padding:0 16px}h1{font-size:25px;margin:0 0 6px}
p{line-height:1.5;margin:8px 0}section{background:white;border:1px solid #dbe2ea;border-radius:10px;padding:16px;margin-top:14px}
#map{display:block;width:100%;height:clamp(310px,55vw,570px)}.controls{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
#status{font-weight:700}.note,#meta{font-size:12px;color:#475569}.legend{display:flex;gap:16px;flex-wrap:wrap;margin-top:12px}
.swatch{display:inline-block;width:12px;height:12px;vertical-align:-1px;margin-right:5px}
</style></head><body><main><h1>Live Path-Creation object grid</h1>
<p>Latest fused-object footprint state. This page keeps only the newest ROS grid update; it does not read or replay files.</p>
<section><div class="controls"><label><input id="grid" type="checkbox" checked> Cell grid</label></div>
<p id="status">Waiting for <code>/path_creation/object_grid</code>…</p><p id="meta"></p></section>
<section><canvas id="map" aria-label="Top-down live object occupancy grid"></canvas>
<div class="legend"><span><i class="swatch" style="background:#e5e7eb"></i>No current fused object</span>
<span><i class="swatch" style="background:#2563eb"></i>Fused object footprint</span>
<span><i class="swatch" style="background:#059669"></i>Planned path</span>
<span><i class="swatch" style="background:#16a34a"></i>Current local goal</span>
<span><i class="swatch" style="background:#f59e0b"></i>LiDAR origin (0, 0)</span>
<span><i class="swatch" style="background:#7c3aed"></i>Vehicle forward</span></div>
<p id="waypoint" class="note">Next waypoint: waiting for <code>/path_creation/goal_ouster</code>…</p>
<p class="note">Gray is not verified free space; it means only that no object is present in the latest fusion message.</p></section>
</main><script>
const $=id=>document.getElementById(id), canvas=$('map'), ctx=canvas.getContext('2d');
let state=null, lastSequence=-1;
function draw(){
  const box=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;
  canvas.width=Math.round(box.width*dpr);canvas.height=Math.round(box.height*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);
  const w=box.width,h=box.height;ctx.clearRect(0,0,w,h);ctx.fillStyle='#f8fafc';ctx.fillRect(0,0,w,h);
  if(!state){ctx.fillStyle='#64748b';ctx.font='15px system-ui';ctx.textAlign='center';ctx.fillText('Waiting for a live object-grid update…',w/2,h/2);return;}
  const g=state.grid,pad=45,mapW=g.width*g.resolution,mapH=g.height*g.resolution;
  const scale=Math.min((w-2*pad)/mapW,(h-2*pad)/mapH),ox=(w-mapW*scale)/2,oy=(h+mapH*scale)/2;
  const X=x=>ox+(x-g.x)*scale,Y=y=>oy-(y-g.y)*scale;
  for(let row=0;row<g.height;row++)for(let col=0;col<g.width;col++){
    const v=g.cells[row*g.width+col];ctx.fillStyle=v>=50?'#2563eb':v<0?'#b8c4d4':'#e5e7eb';
    ctx.fillRect(X(g.x+col*g.resolution),Y(g.y+(row+1)*g.resolution),g.resolution*scale+.3,g.resolution*scale+.3);
  }
  if($('grid').checked){ctx.beginPath();ctx.strokeStyle='#cbd5e1';ctx.lineWidth=.5;
    for(let col=0;col<=g.width;col++){const x=X(g.x+col*g.resolution);ctx.moveTo(x,Y(g.y));ctx.lineTo(x,Y(g.y+mapH));}
    for(let row=0;row<=g.height;row++){const y=Y(g.y+row*g.resolution);ctx.moveTo(X(g.x),y);ctx.lineTo(X(g.x+mapW),y);}ctx.stroke();}
  if(state.path&&state.path.length){ctx.beginPath();ctx.strokeStyle='#059669';ctx.lineWidth=3;ctx.lineJoin='round';
    state.path.forEach((p,i)=>{if(i)ctx.lineTo(X(p[0]),Y(p[1]));else ctx.moveTo(X(p[0]),Y(p[1]));});ctx.stroke();}
  if(state.goal){ctx.fillStyle='#16a34a';ctx.beginPath();ctx.arc(X(state.goal[0]),Y(state.goal[1]),6,0,2*Math.PI);ctx.fill();ctx.fillStyle='#14532d';ctx.font='12px system-ui';ctx.textAlign='left';ctx.fillText('Goal',X(state.goal[0])+8,Y(state.goal[1])-8);}
  if(0>=g.x&&0<=g.x+mapW&&0>=g.y&&0<=g.y+mapH){ctx.strokeStyle='#f59e0b';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(X(0)-6,Y(0));ctx.lineTo(X(0)+6,Y(0));ctx.moveTo(X(0),Y(0)-6);ctx.lineTo(X(0),Y(0)+6);ctx.stroke();ctx.fillStyle='#92400e';ctx.font='12px system-ui';ctx.textAlign='left';ctx.fillText('LiDAR',X(0)+8,Y(0)-8);}
  if(Number.isFinite(state.vehicle_yaw)&&0>=g.x&&0<=g.x+mapW&&0>=g.y&&0<=g.y+mapH){ctx.save();ctx.translate(X(0),Y(0));ctx.rotate(-state.vehicle_yaw);ctx.fillStyle='#7c3aed';ctx.beginPath();ctx.moveTo(18,0);ctx.lineTo(-8,-7);ctx.lineTo(-3,0);ctx.lineTo(-8,7);ctx.closePath();ctx.fill();ctx.restore();ctx.fillStyle='#5b21b6';ctx.font='12px system-ui';ctx.textAlign='left';ctx.fillText('Forward',X(0)+10*Math.cos(state.vehicle_yaw),Y(0)-10*Math.sin(state.vehicle_yaw)-10);}
  ctx.fillStyle='#475569';ctx.font='11px system-ui';ctx.textAlign='center';const step=Math.max(1,Math.ceil(mapW/10));
  for(let x=Math.ceil(g.x/step)*step;x<=g.x+mapW;x+=step)ctx.fillText(x+' m',X(x),oy+20);
  ctx.textAlign='right';for(let y=Math.ceil(g.y/step)*step;y<=g.y+mapH;y+=step)ctx.fillText(y+' m',ox-7,Y(y)+4);
}
function show(s){state=s;const g=s.grid,objects=g.cells.filter(v=>v>=50).length,points=(s.path||[]).length;$('status').textContent='Live update '+s.sequence+' · '+objects+' occupied cells · '+points+' path points';$('status').style.color='#047857';$('meta').textContent=`Frame ${s.frame||'(none)'} · stamp ${s.stamp.sec}.${String(s.stamp.nanosec).padStart(9,'0')} · ${g.width}×${g.height} cells at ${g.resolution} m`;if(s.goal){$('waypoint').textContent=`Next waypoint relative to LiDAR: x ${s.goal[0].toFixed(2)} m, y ${s.goal[1].toFixed(2)} m${s.goal[0]>=g.x&&s.goal[0]<=g.x+g.width*g.resolution&&s.goal[1]>=g.y&&s.goal[1]<=g.y+g.height*g.resolution?'':' (outside displayed grid)'}`;}else if(s.goal_frame){$('waypoint').textContent=`Next waypoint is in ${s.goal_frame}, but the displayed grid is in ${s.frame}; it cannot be drawn.`;}else{$('waypoint').textContent='Next waypoint: none received yet.';}draw();}
async function refresh(){try{const response=await fetch('/state',{cache:'no-store'});const s=await response.json();if(s.ready&&s.sequence!==lastSequence){lastSequence=s.sequence;show(s);}}catch(_){$('status').textContent='Viewer cannot reach its live state endpoint.';$('status').style.color='#b91c1c';}finally{setTimeout(refresh,250);}}
$('grid').onchange=draw;window.addEventListener('resize',draw);draw();refresh();
</script></body></html>"""


class ObjectGridViewer(Node):
    def __init__(self) -> None:
        super().__init__("path_creation_object_grid_viewer")
        topic = self.declare_parameter("grid_topic", "/path_creation/object_grid").value
        path_topic = self.declare_parameter("path_topic", "/path_creation/path").value
        goal_topic = self.declare_parameter("goal_topic", "/path_creation/goal_ouster").value
        self.port = int(self.declare_parameter("port", 8766).value)
        self.vehicle_yaw = float(self.declare_parameter("vehicle_yaw_rad", 0.0).value)
        self._state: dict[str, object] | None = None
        self._grid: dict[str, object] | None = None
        self._path_frame = ""
        self._path: list[list[float]] = []
        self._goal_frame = ""
        self._goal: list[float] | None = None
        self._sequence = 0
        self._lock = threading.Lock()
        self.create_subscription(OccupancyGrid, topic, self.on_grid, 10)
        self.create_subscription(Path, path_topic, self.on_path, 10)
        self.create_subscription(PoseStamped, goal_topic, self.on_goal, 10)
        self.get_logger().info(f"Waiting for {topic}, {path_topic}; browser viewer will use port {self.port}")

    def on_grid(self, message: OccupancyGrid) -> None:
        width, height = int(message.info.width), int(message.info.height)
        if width <= 0 or height <= 0 or len(message.data) != width * height:
            self.get_logger().warn("Ignoring malformed occupancy grid", throttle_duration_sec=5.0)
            return
        grid: dict[str, object] = {
            "frame": message.header.frame_id,
            "stamp": {"sec": message.header.stamp.sec, "nanosec": message.header.stamp.nanosec},
            "grid": {
                "width": width,
                "height": height,
                "resolution": message.info.resolution,
                "x": message.info.origin.position.x,
                "y": message.info.origin.position.y,
                "cells": [int(cell) for cell in message.data],
            },
        }
        with self._lock:
            self._grid = grid
            self._refresh_state()

    def on_path(self, message: Path) -> None:
        points = [[float(p.pose.position.x), float(p.pose.position.y)] for p in message.poses
                  if all(map(lambda v: v == v and abs(v) != float("inf"),
                             (p.pose.position.x, p.pose.position.y)))]
        with self._lock:
            self._path_frame = message.header.frame_id
            self._path = points
            self._refresh_state()

    def on_goal(self, message: PoseStamped) -> None:
        x, y = message.pose.position.x, message.pose.position.y
        with self._lock:
            self._goal_frame = message.header.frame_id
            self._goal = [float(x), float(y)] if all(map(lambda v: v == v and abs(v) != float("inf"), (x, y))) else None
            self._refresh_state()

    def _refresh_state(self) -> None:
        if self._grid is None:
            return
        self._sequence += 1
        state = {"ready": True, "sequence": self._sequence, "vehicle_yaw": self.vehicle_yaw, **self._grid}
        frame = str(self._grid["frame"])
        state["path"] = self._path if self._path_frame == frame else []
        state["goal"] = self._goal if self._goal_frame == frame else None
        state["goal_frame"] = self._goal_frame
        self._state = state

    def state_json(self) -> bytes:
        with self._lock:
            state = self._state or {"ready": False}
        return json.dumps(state, separators=(",", ":")).encode("utf-8")


def make_handler(viewer: ObjectGridViewer):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format: str, *_args: object) -> None:
            pass

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path == "/":
                body = PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/state":
                body = viewer.state_json()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_error(404)

    return Handler


def main() -> None:
    rclpy.init()
    viewer = ObjectGridViewer()
    spin = threading.Thread(target=rclpy.spin, args=(viewer,), daemon=True)
    spin.start()
    server = ThreadingHTTPServer(("0.0.0.0", viewer.port), make_handler(viewer))
    print(f"Live object-grid viewer: http://0.0.0.0:{viewer.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        viewer.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
