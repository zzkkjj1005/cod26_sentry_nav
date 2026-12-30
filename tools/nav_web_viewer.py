#!/usr/bin/env python3
"""Lightweight live web visualizer for Livox Mid-360, LIO Odometry, and Obstacle Stop Zone."""
import http.server
import json
import math
import socketserver
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry

PORT = 8090
X_MIN, X_MAX, Y_HALF, Z_MIN, Z_MAX = 0.45, 1.10, 0.32, 0.02, 0.90

state_lock = threading.Lock()
state = {
    "ts": 0.0,
    "pts": [],       # [[x, y, z], ...] in livox_frame
    "obs_cnt": 0,
    "min_obs_x": None,
    "odom": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 0.0},
    "quads": {"+X": 0, "-X": 0, "+Y": 0, "-Y": 0},
}

HTML = r"""<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>Sentry LiDAR &amp; Nav Live View</title>
<style>
  body { margin: 0; background: #0f172a; color: #e2e8f0; font-family: system-ui, sans-serif; display: flex; flex-direction: column; align-items: center; }
  header { width: 100%; max-width: 960px; padding: 10px 16px; display: flex; justify-content: space-between; align-items: center; box-sizing: border-box; }
  .badge { padding: 4px 10px; border-radius: 6px; font-weight: 700; font-size: 14px; }
  .ok { background: #14532d; color: #86efac; }
  .alert { background: #7f1d1d; color: #fca5a5; }
  canvas { background: #020617; border: 1px solid #334155; border-radius: 8px; max-width: 96vw; }
  .info { width: 100%; max-width: 960px; padding: 8px 16px; font-size: 13px; color: #94a3b8; display: flex; gap: 20px; flex-wrap: wrap; box-sizing: border-box; }
  .legend span { margin-right: 14px; }
</style>
</head>
<body>
<header>
  <div><b>哨兵雷达实时俯视图 (livox_frame)</b> &nbsp;|&nbsp; <span style="color:#f87171">红箭头 = +X 正前方</span> &nbsp; <span style="color:#4ade80">绿箭头 = +Y 左侧</span></div>
  <div id="status" class="badge ok">连接中...</div>
</header>
<canvas id="cv" width="800" height="800"></canvas>
<div class="info">
  <div id="odom">Odometry: --</div>
  <div id="quads">近距(0.38~1.2m)四向点数: --</div>
  <div class="legend">
    <span style="color:#38bdf8">● 有效高度点云 (z: 0.02~0.90m)</span>
    <span style="color:#ef4444">● 避障框内障碍点</span>
    <span style="color:#475569">● 其他高度点云</span>
  </div>
</div>
<script>
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const statusEl = document.getElementById('status');
const odomEl = document.getElementById('odom');
const quadsEl = document.getElementById('quads');

// Map robot +X -> UP on screen, +Y -> LEFT on screen (standard top-down driving view)
const RANGE_M = 3.5;
const CX = cv.width / 2, CY = cv.height / 2;
const SCALE = (cv.width / 2) / RANGE_M;
function toPx(x, y) { return [CX - y * SCALE, CY - x * SCALE]; }

function draw(d) {
  ctx.clearRect(0, 0, cv.width, cv.height);

  // Range rings (0.5m, 1m, 2m, 3m)
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  ctx.font = '12px monospace';
  ctx.fillStyle = '#475569';
  for (const r of [0.5, 1.0, 2.0, 3.0]) {
    ctx.beginPath();
    ctx.arc(CX, CY, r * SCALE, 0, Math.PI * 2);
    ctx.stroke();
    ctx.fillText(r.toFixed(1) + 'm', CX + 4, CY - r * SCALE + 12);
  }
  // Crosshair
  ctx.beginPath(); ctx.moveTo(0, CY); ctx.lineTo(cv.width, CY); ctx.moveTo(CX, 0); ctx.lineTo(CX, cv.height); ctx.stroke();

  // Robot chassis circle (r=0.30m)
  ctx.strokeStyle = '#64748b';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(CX, CY, 0.30 * SCALE, 0, Math.PI * 2);
  ctx.stroke();

  // Forward obstacle stop box: x in [0.45, 1.10], y in [-0.32, 0.32]
  const blocked = d.obs_cnt >= 20;
  const [bx1, by1] = toPx(1.10, 0.32);
  const [bx2, by2] = toPx(0.45, -0.32);
  ctx.fillStyle = blocked ? 'rgba(239,68,68,0.22)' : 'rgba(234,179,8,0.10)';
  ctx.strokeStyle = blocked ? '#ef4444' : '#eab308';
  ctx.lineWidth = 2;
  ctx.fillRect(bx1, by1, bx2 - bx1, by2 - by1);
  ctx.strokeRect(bx1, by1, bx2 - bx1, by2 - by1);

  // Points
  for (const p of d.pts) {
    const [x, y, z] = p;
    const [px, py] = toPx(x, y);
    if (px < 0 || px >= cv.width || py < 0 || py >= cv.height) continue;
    const inZ = (z >= 0.02 && z <= 0.90);
    const inBox = inZ && x >= 0.45 && x <= 1.10 && Math.abs(y) <= 0.32;
    ctx.fillStyle = inBox ? '#ef4444' : (inZ ? '#38bdf8' : '#334155');
    ctx.fillRect(px - 1.5, py - 1.5, inBox ? 4 : 2.5, inBox ? 4 : 2.5);
  }

  // +X forward arrow (RED, pointing UP)
  const [fx, fy] = toPx(0.75, 0);
  ctx.strokeStyle = '#f87171'; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(CX, CY); ctx.lineTo(fx, fy); ctx.stroke();
  ctx.fillStyle = '#f87171'; ctx.font = 'bold 14px sans-serif';
  ctx.fillText('+X 正前方 (车头)', fx + 8, fy + 4);

  // +Y left arrow (GREEN, pointing LEFT)
  const [lx, ly] = toPx(0, 0.75);
  ctx.strokeStyle = '#4ade80'; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(CX, CY); ctx.lineTo(lx, ly); ctx.stroke();
  ctx.fillStyle = '#4ade80';
  ctx.fillText('+Y 左侧', lx - 55, ly - 8);

  // Direction labels around edge
  ctx.fillStyle = '#94a3b8'; ctx.font = 'bold 13px sans-serif';
  ctx.fillText('后方 (-X)', CX - 30, cv.height - 10);
  ctx.fillText('右侧 (-Y)', cv.width - 75, CY - 8);

  if (blocked) {
    statusEl.className = 'badge alert';
    statusEl.textContent = `前方有障碍! ${d.min_obs_x.toFixed(2)}m (${d.obs_cnt} 点)`;
  } else {
    statusEl.className = 'badge ok';
    statusEl.textContent = `前方畅通 (${d.obs_cnt} 点)`;
  }
  const o = d.odom;
  odomEl.textContent = `Odometry: x=${o.x.toFixed(3)}m, y=${o.y.toFixed(3)}m, z=${o.z.toFixed(3)}m, yaw=${o.yaw_deg.toFixed(1)}°`;
  const q = d.quads;
  quadsEl.textContent = `近距(0.38~1.2m)四向点数: +X=${q['+X']}  -X=${q['-X']}  +Y(左)=${q['+Y']}  -Y(右)=${q['-Y']}`;
}

async function poll() {
  try {
    const r = await fetch('/data');
    const d = await r.json();
    draw(d);
  } catch (e) {
    statusEl.className = 'badge alert';
    statusEl.textContent = '断开连接';
  }
  setTimeout(poll, 100);
}
poll();
</script>
</body>
</html>
"""

class WebVisualizerNode(Node):
    def __init__(self):
        super().__init__('nav_web_viewer')
        self.last_pub = 0.0
        self.create_subscription(PointCloud2, '/livox/lidar', self.pc_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/Odometry', self.odom_cb, 10)

    def odom_cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with state_lock:
            state["odom"] = {"x": p.x, "y": p.y, "z": p.z, "yaw_deg": math.degrees(yaw)}

    def pc_cb(self, msg):
        now = time.time()
        if now - self.last_pub < 0.09:
            return
        self.last_pub = now
        pts = []
        obs_cnt = 0
        min_x = 99.0
        quads = {"+X": 0, "-X": 0, "+Y": 0, "-Y": 0}
        idx = 0
        for x, y, z in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
            idx += 1
            in_z = (Z_MIN <= z <= Z_MAX)
            if in_z:
                r = math.hypot(x, y)
                if 0.38 <= r <= 1.20:
                    if abs(x) >= abs(y):
                        quads["+X" if x >= 0 else "-X"] += 1
                    else:
                        quads["+Y" if y >= 0 else "-Y"] += 1
                if X_MIN <= x <= X_MAX and abs(y) <= Y_HALF:
                    obs_cnt += 1
                    if x < min_x:
                        min_x = x
            # Subsample to ~2000 points for smooth browser rendering
            if abs(x) <= 3.6 and abs(y) <= 3.6 and (idx % 3 == 0 or (in_z and X_MIN <= x <= X_MAX and abs(y) <= Y_HALF)):
                pts.append([round(float(x), 3), round(float(y), 3), round(float(z), 3)])
        with state_lock:
            state["ts"] = now
            state["pts"] = pts
            state["obs_cnt"] = obs_cnt
            state["min_obs_x"] = round(float(min_x), 3) if obs_cnt > 0 else None
            state["quads"] = quads

class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return
    def do_GET(self):
        if self.path == '/' or self.path.startswith('/index'):
            body = HTML.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/data':
            with state_lock:
                body = json.dumps(state).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

class ReusableTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True

def main():
    rclpy.init()
    node = WebVisualizerNode()
    srv = ReusableTCPServer(('0.0.0.0', PORT), Handler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    print(f"Web viewer listening on http://0.0.0.0:{PORT}", flush=True)
    try:
        rclpy.spin(node)
    finally:
        srv.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
