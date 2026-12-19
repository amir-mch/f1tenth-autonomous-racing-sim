#!/usr/bin/env python3
"""
Mobile Web Teleop & Live SLAM Mapping Server for F1TENTH (2D & 3D Simulators).

Features:
- Serves a responsive, zero-CDN mobile touch controller UI over HTTP + WebSocket.
- Publishes AckermannDriveStamped commands on /controller at 20 Hz with F1TENTH
  speed/steering clamping and a 0.5 s deadman watchdog.
- Subscribes to /odom and /ego_racecar/odom for live speed and pose telemetry.
- Subscribes to /map (OccupancyGrid) to stream a live PNG map preview (/api/map.png)
  and save standard ROS 2 .pgm + .yaml maps (/api/save_map) into maps/slam_maps/.
"""

import argparse
import io
import json
import math
import os
import re
import socket
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
from PIL import Image as PILImage
from PIL import ImageDraw
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse, Response

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    ROS2_AVAILABLE = True
except Exception:
    ROS2_AVAILABLE = False
    Node = object

F1TENTH_MAX_SPEED_MPS = 25.0
F1TENTH_MIN_SPEED_MPS = -8.0
F1TENTH_MAX_STEER_RAD = 0.4189
DEFAULT_MAX_SPEED_MPS = 10.0
DEADMAN_TIMEOUT_SEC = 1.2
PUBLISH_RATE_HZ = 30.0
MAPS_OUT_DIR = Path(__file__).resolve().parent.parent / "maps" / "slam_maps"


def get_lan_ips():
    """Returns physical Wi-Fi/Ethernet LAN IPv4 addresses (excluding VPN/Docker/loopback)."""
    ips = []
    excluded_ifaces = ("lo", "docker", "br-", "veth", "wg", "tun", "tap", "virbr")
    try:
        out = subprocess.check_output(["ip", "-4", "-o", "addr", "show"], text=True, timeout=2.0)
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 4:
                iface = parts[1]
                ip = parts[3].split("/")[0]
                if any(iface.startswith(p) for p in excluded_ifaces):
                    continue
                if not ip.startswith("127.") and ip not in ips:
                    ips.append((iface, ip))
        ips.sort(key=lambda item: (0 if item[0].startswith(("wl", "en", "eth")) else 1, 0 if item[1].startswith("192.168.") else 1))
        if ips:
            return [ip for _, ip in ips]
    except Exception:
        pass

    fallback = []
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, timeout=2.0)
        for token in out.split():
            if "." in token and not token.startswith("127.") and not token.startswith("172.17."):
                if token not in fallback:
                    fallback.append(token)
    except Exception:
        pass
    fallback.sort(key=lambda ip: (0 if ip.startswith("192.168.") else 1, ip))
    return fallback or ["127.0.0.1"]


def clamp_drive_command(throttle_norm, steer_norm, max_speed_mps):
    """Maps normalized [-1, 1] touch inputs to F1TENTH speed (m/s) and steering (rad)."""
    max_spd = max(0.5, min(F1TENTH_MAX_SPEED_MPS, float(max_speed_mps)))
    t = max(-1.0, min(1.0, float(throttle_norm)))
    s = max(-1.0, min(1.0, float(steer_norm)))

    if abs(t) < 0.03:
        speed_mps = 0.0
    elif t > 0.0:
        speed_mps = t * max_spd
    else:
        speed_mps = max(F1TENTH_MIN_SPEED_MPS, t * min(max_spd, abs(F1TENTH_MIN_SPEED_MPS)))

    steer_rad = 0.0 if abs(s) < 0.02 else s * F1TENTH_MAX_STEER_RAD
    return speed_mps, steer_rad


def render_occupancy_grid_png(grid_data, width, height, resolution, origin_x, origin_y, robot_pose=None):
    """Converts a ROS 2 OccupancyGrid int8 array into an RGB PNG bytes object."""
    arr = np.asarray(grid_data, dtype=np.int16).reshape((height, width))
    rgb = np.full((height, width, 3), [30, 41, 59], dtype=np.uint8)  # Unknown: slate

    free_mask = (arr >= 0) & (arr < 25)
    occ_mask = arr >= 65
    uncertain_mask = (arr >= 25) & (arr < 65)

    rgb[free_mask] = [241, 245, 249]
    rgb[uncertain_mask] = [148, 163, 184]
    rgb[occ_mask] = [15, 23, 42]

    # Flip vertically so +Y points upward in standard image orientation
    rgb = np.flipud(rgb)

    scale = 1
    if max(width, height) < 420:
        scale = max(1, min(4, 480 // max(width, height, 1)))
    img = PILImage.fromarray(rgb, mode="RGB")
    if scale > 1:
        img = img.resize((width * scale, height * scale), PILImage.NEAREST)

    if robot_pose is not None and resolution > 0:
        rx, ry, ryaw = robot_pose
        px = int(((rx - origin_x) / resolution) * scale)
        py = int((height - 1 - ((ry - origin_y) / resolution)) * scale)
        if 0 <= px < img.width and 0 <= py < img.height:
            draw = ImageDraw.Draw(img)
            r = max(4, scale * 2)
            draw.ellipse((px - r, py - r, px + r, py + r), fill=(16, 185, 129), outline=(255, 255, 255))
            hx = int(px + (r * 2.4) * math.cos(ryaw))
            hy = int(py - (r * 2.4) * math.sin(ryaw))
            draw.line((px, py, hx, hy), fill=(250, 204, 21), width=max(2, scale))

    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def save_occupancy_grid_files(grid_data, width, height, resolution, origin_x, origin_y, out_dir, map_name):
    """Saves a ROS 2 OccupancyGrid as standard .pgm + .yaml files compatible with nav2_map_server."""
    safe_name = re.sub(r"[^a-zA-Z0-9_-]", "_", map_name.strip()) or f"slam_map_{int(time.time())}"
    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)

    arr = np.asarray(grid_data, dtype=np.int16).reshape((height, width))
    pgm = np.full((height, width), 205, dtype=np.uint8)  # unknown
    pgm[arr >= 65] = 0                                   # occupied
    pgm[(arr >= 0) & (arr < 25)] = 254                   # free
    pgm[(arr >= 25) & (arr < 65)] = 128                  # uncertain
    pgm = np.flipud(pgm)

    pgm_file = out_path / f"{safe_name}.pgm"
    yaml_file = out_path / f"{safe_name}.yaml"

    PILImage.fromarray(pgm, mode="L").save(str(pgm_file))
    yaml_content = (
        f"image: {safe_name}.pgm\n"
        f"mode: trinary\n"
        f"resolution: {float(resolution):.6f}\n"
        f"origin: [{float(origin_x):.6f}, {float(origin_y):.6f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n"
    )
    yaml_file.write_text(yaml_content, encoding="utf-8")
    return str(pgm_file), str(yaml_file)


class TeleopSlamState:
    """Thread-safe shared state between FastAPI WebSocket handlers and ROS 2 node."""

    def __init__(self):
        self.lock = threading.Lock()
        self.target_speed_mps = 0.0
        self.target_steer_rad = 0.0
        self.max_speed_mps = DEFAULT_MAX_SPEED_MPS
        self.last_cmd_time = 0.0
        self.active_clients = 0

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_speed_mps = 0.0
        self.last_odom_time = 0.0

        self.latest_map = None  # dict with data, width, height, resolution, origin_x, origin_y, stamp
        self.latest_map_png = None

    def set_drive(self, throttle_norm, steer_norm, max_speed_mps=None):
        with self.lock:
            if max_speed_mps is not None:
                self.max_speed_mps = max(0.5, min(F1TENTH_MAX_SPEED_MPS, float(max_speed_mps)))
            spd, str_rad = clamp_drive_command(throttle_norm, steer_norm, self.max_speed_mps)
            self.target_speed_mps = spd
            self.target_steer_rad = str_rad
            self.last_cmd_time = time.time()
            return spd, str_rad

    def stop(self):
        with self.lock:
            self.target_speed_mps = 0.0
            self.target_steer_rad = 0.0
            self.last_cmd_time = 0.0

    def snapshot(self):
        with self.lock:
            now = time.time()
            cmd_alive = (now - self.last_cmd_time) < DEADMAN_TIMEOUT_SEC
            spd = self.target_speed_mps if cmd_alive else 0.0
            str_rad = self.target_steer_rad if cmd_alive else 0.0
            return {
                "target_speed_mps": spd,
                "target_steer_rad": str_rad,
                "max_speed_mps": self.max_speed_mps,
                "cmd_alive": cmd_alive,
                "odom_x": self.odom_x,
                "odom_y": self.odom_y,
                "odom_yaw": self.odom_yaw,
                "odom_speed_mps": self.odom_speed_mps,
                "odom_connected": (now - self.last_odom_time) < 2.0,
                "has_map": self.latest_map is not None,
                "map_width": self.latest_map["width"] if self.latest_map else 0,
                "map_height": self.latest_map["height"] if self.latest_map else 0,
                "active_clients": self.active_clients,
            }


class WebTeleopSlamNode(Node):
    """ROS 2 node publishing /controller and subscribing to /odom, /ego_racecar/odom, and /map."""

    def __init__(self, state: TeleopSlamState):
        super().__init__("web_teleop_slam_server")
        self.state = state
        self.ctrl_pub = self.create_publisher(AckermannDriveStamped, "/controller", 10)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(Odometry, "/ego_racecar/odom", self._odom_cb, 10)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, map_qos)

        self._was_driving = False
        self.timer = self.create_timer(1.0 / PUBLISH_RATE_HZ, self._publish_loop)

    def _odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        with self.state.lock:
            self.state.odom_x = float(msg.pose.pose.position.x)
            self.state.odom_y = float(msg.pose.pose.position.y)
            self.state.odom_yaw = yaw
            self.state.odom_speed_mps = float(msg.twist.twist.linear.x)
            self.state.last_odom_time = time.time()

    def _map_cb(self, msg: OccupancyGrid):
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)

        with self.state.lock:
            pose = (self.state.odom_x, self.state.odom_y, self.state.odom_yaw)
            self.state.latest_map = {
                "data": list(msg.data),
                "width": w,
                "height": h,
                "resolution": res,
                "origin_x": ox,
                "origin_y": oy,
                "stamp": time.time(),
            }
        png_bytes = render_occupancy_grid_png(msg.data, w, h, res, ox, oy, robot_pose=pose)
        with self.state.lock:
            self.state.latest_map_png = png_bytes

    def _publish_loop(self):
        snap = self.state.snapshot()
        spd = snap["target_speed_mps"]
        steer = snap["target_steer_rad"]
        is_moving = abs(spd) > 1e-3 or abs(steer) > 1e-3 or snap["cmd_alive"]

        if is_moving or self._was_driving:
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.drive.speed = float(spd)
            msg.drive.steering_angle = float(steer)
            self.ctrl_pub.publish(msg)
            self._was_driving = is_moving


MOBILE_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
<title>F1TENTH Racing Pad</title>
<style>
  :root {
    --bg: #070b14;
    --panel: #111827;
    --border: #1f2937;
    --text: #f8fafc;
    --muted: #94a3b8;
    --cyan: #38bdf8;
    --green: #10b981;
    --red: #ef4444;
    --amber: #f59e0b;
  }
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; -webkit-touch-callout: none; touch-action: none; }
  html, body {
    margin: 0; padding: 0; width: 100%; height: 100dvh; overflow: hidden;
    background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
  }
  .shell {
    display: flex; flex-direction: column; justify-content: space-between;
    max-width: 760px; margin: 0 auto; height: 100dvh; padding: 10px 12px 14px; gap: 10px;
  }
  .hud {
    display: flex; align-items: center; justify-content: space-between; gap: 6px;
    background: var(--panel); border: 1px solid var(--border); border-radius: 10px;
    padding: 6px 10px; flex-shrink: 0; flex-wrap: wrap;
  }
  .brand { display: flex; align-items: center; gap: 6px; }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--amber); }
  .dot.ok { background: var(--green); box-shadow: 0 0 8px var(--green); }
  .speed-readout { font-size: 15px; font-weight: 800; font-variant-numeric: tabular-nums; color: var(--cyan); }
  .speed-sub { font-size: 11px; color: var(--muted); margin-left: 4px; }
  .hud-actions { display: flex; align-items: center; gap: 5px; flex-wrap: wrap; }
  .pill-btn {
    border: 1px solid var(--border); background: #1e293b; color: var(--text);
    border-radius: 7px; padding: 4px 8px; font-size: 11px; font-weight: 700; cursor: pointer;
  }
  .pill-btn.active { background: var(--cyan); color: #082f49; border-color: var(--cyan); }
  .pill-btn.save { background: rgba(16,185,129,0.18); color: var(--green); border-color: rgba(16,185,129,0.5); }
  .pill-btn.stop { background: var(--red); color: #fff; border-color: var(--red); }
  .drive-deck {
    display: flex; align-items: flex-end; justify-content: space-between;
    gap: 14px; margin-top: auto; padding-bottom: 6px;
  }
  @media (max-width: 540px) and (orientation: portrait) {
    .drive-deck { flex-direction: column; align-items: stretch; gap: 12px; }
  }
  .steer-cluster {
    display: flex; flex-direction: column; gap: 8px; flex: 1; max-width: 300px;
  }
  .steer-zone {
    position: relative; height: 52px; background: var(--panel); border: 1.5px solid var(--border);
    border-radius: 999px; display: flex; align-items: center; justify-content: center; overflow: hidden;
  }
  .steer-track {
    width: 82%; height: 6px; border-radius: 999px; background: #0f172a;
    border: 1px solid #334155; position: relative; pointer-events: none;
  }
  .steer-center {
    position: absolute; left: 50%; top: -5px; width: 2px; height: 16px; background: #475569; transform: translateX(-50%);
  }
  .steer-thumb {
    position: absolute; left: 50%; top: 50%; width: 42px; height: 42px; border-radius: 50%;
    background: radial-gradient(circle at 30% 30%, #38bdf8, #0284c7);
    border: 2px solid #e0f2fe; box-shadow: 0 0 12px rgba(56,189,248,0.45);
    transform: translate(-50%, -50%); pointer-events: none;
  }
  .steer-btns {
    display: flex; gap: 10px; justify-content: center;
  }
  .steer-btn {
    width: 76px; height: 46px; border-radius: 12px; border: 1.5px solid var(--border);
    background: var(--panel); color: var(--cyan); font-size: 18px; font-weight: 800;
    display: flex; align-items: center; justify-content: center;
  }
  .steer-btn.pressed { background: rgba(56,189,248,0.28); border-color: var(--cyan); color: #fff; transform: scale(0.96); }
  .pedals {
    display: flex; gap: 10px; justify-content: flex-end; flex-shrink: 0;
  }
  .pedal {
    width: 96px; height: 76px; border-radius: 14px; border: 1.5px solid var(--border); background: var(--panel);
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    gap: 2px; font-weight: 800; font-size: 14px; letter-spacing: 0.04em;
    transition: transform 0.05s ease, background 0.08s ease;
  }
  .pedal small { font-size: 9px; font-weight: 600; color: var(--muted); }
  .pedal.brake { border-color: rgba(239,68,68,0.45); color: #fca5a5; }
  .pedal.brake.pressed { background: rgba(239,68,68,0.32); border-color: var(--red); color: #fff; transform: scale(0.96); }
  .pedal.gas { border-color: rgba(16,185,129,0.45); color: #6ee7b7; }
  .pedal.gas.pressed { background: rgba(16,185,129,0.32); border-color: var(--green); color: #fff; transform: scale(0.96); }
  .toast {
    position: fixed; bottom: 14px; left: 50%; transform: translateX(-50%);
    background: #0f172a; border: 1px solid var(--cyan); color: var(--text);
    padding: 6px 14px; border-radius: 999px; font-size: 12px; display: none; z-index: 20;
  }
</style>
</head>
<body>
<div class="shell">
  <div class="hud">
    <div class="brand">
      <div id="connDot" class="dot"></div>
      <div>
        <span id="spdMps" class="speed-readout">0.0 m/s</span>
        <span id="spdKmh" class="speed-sub">0 km/h</span>
      </div>
    </div>
    <div class="hud-actions">
      <button class="pill-btn" data-spd="5" onclick="setPreset(5, this)">5 m/s</button>
      <button class="pill-btn active" data-spd="10" onclick="setPreset(10, this)">10 m/s</button>
      <button class="pill-btn" data-spd="18" onclick="setPreset(18, this)">18 m/s</button>
      <button class="pill-btn" data-spd="25" onclick="setPreset(25, this)">25 m/s</button>
      <button class="pill-btn save" onclick="saveMap()">Save Map</button>
      <button class="pill-btn stop" onclick="emergencyStop()">STOP</button>
    </div>
  </div>

  <div class="drive-deck">
    <div class="steer-cluster">
      <div id="steerZone" class="steer-zone">
        <div class="steer-track"><div class="steer-center"></div></div>
        <div id="steerThumb" class="steer-thumb"></div>
      </div>
      <div class="steer-btns">
        <div id="btnLeft" class="steer-btn">&larr;</div>
        <div id="btnRight" class="steer-btn">&rarr;</div>
      </div>
    </div>

    <div class="pedals">
      <div id="brakePedal" class="pedal brake">
        <span>BRAKE</span>
        <small>REV</small>
      </div>
      <div id="gasPedal" class="pedal gas">
        <span>GAS</span>
        <small>DRIVE</small>
      </div>
    </div>
  </div>
</div>
<div id="toast" class="toast"></div>

<script>
  let ws = null;
  let steerNorm = 0.0;
  let throttleNorm = 0.0;
  let maxSpeed = 10.0;
  let gasHeld = false;
  let brakeHeld = false;
  const keys = new Set();

  function showToast(msg) {
    const t = document.getElementById('toast');
    t.textContent = msg;
    t.style.display = 'block';
    setTimeout(() => { t.style.display = 'none'; }, 2400);
  }

  function connectWS() {
    const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
    ws = new WebSocket(proto + location.host + '/ws');
    const dot = document.getElementById('connDot');
    ws.onopen = () => { dot.className = 'dot ok'; };
    ws.onclose = () => { dot.className = 'dot'; setTimeout(connectWS, 800); };
    ws.onmessage = (ev) => {
      try {
        const d = JSON.parse(ev.data);
        const mps = d.odom_speed_mps || 0.0;
        document.getElementById('spdMps').textContent = mps.toFixed(1) + ' m/s';
        document.getElementById('spdKmh').textContent = Math.round(mps * 3.6) + ' km/h';
      } catch (e) {}
    };
  }
  connectWS();

  function sendControl() {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ throttle: throttleNorm, steer: steerNorm, max_speed: maxSpeed }));
    }
  }
  setInterval(sendControl, 33);

  function setPreset(spd, btn) {
    maxSpeed = spd;
    document.querySelectorAll('.pill-btn[data-spd]').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    sendControl();
  }

  function syncThrottle() {
    throttleNorm = (gasHeld ? 1.0 : 0.0) - (brakeHeld ? 1.0 : 0.0);
    document.getElementById('gasPedal').classList.toggle('pressed', gasHeld);
    document.getElementById('brakePedal').classList.toggle('pressed', brakeHeld);
    sendControl();
  }

  function bindPedal(elId, isGas) {
    const el = document.getElementById(elId);
    const activeIds = new Set();
    const setState = (on) => {
      if (isGas) gasHeld = on; else brakeHeld = on;
      syncThrottle();
    };
    el.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      activeIds.add(e.pointerId);
      el.setPointerCapture(e.pointerId);
      setState(true);
    });
    const release = (e) => {
      if (activeIds.delete(e.pointerId) && activeIds.size === 0) setState(false);
    };
    el.addEventListener('pointerup', release);
    el.addEventListener('pointercancel', release);
  }
  bindPedal('gasPedal', true);
  bindPedal('brakePedal', false);

  const steerZone = document.getElementById('steerZone');
  const steerThumb = document.getElementById('steerThumb');
  let steerPtr = null;

  function updateSteer(clientX, immediate) {
    const r = steerZone.getBoundingClientRect();
    const nx = Math.max(-1, Math.min(1, ((clientX - r.left) / r.width) * 2 - 1));
    steerNorm = -nx;
    steerThumb.style.left = (50 + nx * 38) + '%';
    if (immediate) sendControl();
  }

  function resetSteer() {
    steerPtr = null;
    steerNorm = 0.0;
    steerThumb.style.left = '50%';
    sendControl();
  }

  steerZone.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    steerPtr = e.pointerId;
    steerZone.setPointerCapture(e.pointerId);
    updateSteer(e.clientX, true);
  });
  steerZone.addEventListener('pointermove', (e) => {
    if (e.pointerId === steerPtr) { e.preventDefault(); updateSteer(e.clientX, false); }
  });
  steerZone.addEventListener('pointerup', (e) => { if (e.pointerId === steerPtr) resetSteer(); });
  steerZone.addEventListener('pointercancel', (e) => { if (e.pointerId === steerPtr) resetSteer(); });

  function bindSteerButton(elId, dir) {
    const el = document.getElementById(elId);
    const activeIds = new Set();
    const setBtn = (on) => {
      el.classList.toggle('pressed', on);
      steerNorm = on ? dir : 0.0;
      steerThumb.style.left = (50 - steerNorm * 38) + '%';
      sendControl();
    };
    el.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      activeIds.add(e.pointerId);
      el.setPointerCapture(e.pointerId);
      setBtn(true);
    });
    const release = (e) => {
      if (activeIds.delete(e.pointerId) && activeIds.size === 0) setBtn(false);
    };
    el.addEventListener('pointerup', release);
    el.addEventListener('pointercancel', release);
  }
  bindSteerButton('btnLeft', 1.0);
  bindSteerButton('btnRight', -1.0);

  function emergencyStop() {
    gasHeld = false;
    brakeHeld = false;
    throttleNorm = 0.0;
    resetSteer();
    syncThrottle();
  }

  function updateKeyboard() {
    gasHeld = keys.has('KeyW') || keys.has('ArrowUp');
    brakeHeld = keys.has('KeyS') || keys.has('ArrowDown');
    let s = 0.0;
    if (keys.has('KeyA') || keys.has('ArrowLeft')) s += 1.0;
    if (keys.has('KeyD') || keys.has('ArrowRight')) s -= 1.0;
    if (keys.has('Space')) { gasHeld = false; brakeHeld = false; s = 0.0; }
    steerNorm = s;
    steerThumb.style.left = (50 - s * 38) + '%';
    syncThrottle();
  }

  window.addEventListener('keydown', (e) => {
    if (['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','ArrowLeft','ArrowRight','Space'].includes(e.code)) {
      e.preventDefault();
      keys.add(e.code);
      updateKeyboard();
    }
  });
  window.addEventListener('keyup', (e) => {
    if (keys.delete(e.code)) updateKeyboard();
  });

  async function saveMap() {
    const name = 'slam_map_' + Math.floor(Date.now() / 1000);
    try {
      const res = await fetch('/api/save_map', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({name})
      });
      const data = await res.json();
      showToast(res.ok ? ('Saved: ' + data.yaml.split('/').pop()) : (data.error || 'No map yet'));
    } catch (e) {
      showToast('Save failed');
    }
  }
</script>
</body>
</html>
"""


def create_app(state: TeleopSlamState) -> FastAPI:
    """Builds the FastAPI application for mobile teleop and live SLAM map access."""
    app = FastAPI(title="F1TENTH Web Teleop & SLAM")

    @app.get("/", response_class=HTMLResponse)
    async def index():
        return HTMLResponse(MOBILE_HTML)

    @app.get("/api/status")
    async def api_status():
        return JSONResponse(state.snapshot())

    @app.get("/api/map.png")
    async def api_map_png():
        with state.lock:
            png_bytes = state.latest_map_png
        if png_bytes is None:
            placeholder = PILImage.new("RGB", (320, 180), color=(15, 23, 42))
            draw = ImageDraw.Draw(placeholder)
            draw.text((70, 80), "Waiting for /map...", fill=(148, 163, 184))
            buf = io.BytesIO()
            placeholder.save(buf, format="PNG")
            png_bytes = buf.getvalue()
        return Response(content=png_bytes, media_type="image/png", headers={"Cache-Control": "no-store"})

    @app.post("/api/save_map")
    async def api_save_map(payload: dict):
        with state.lock:
            m = state.latest_map
        if m is None:
            return JSONResponse({"error": "No /map data received yet. Drive the robot in SLAM mode first."}, status_code=400)
        map_name = str(payload.get("name", "f1tenth_slam_map"))
        pgm_path, yaml_path = save_occupancy_grid_files(
            m["data"], m["width"], m["height"], m["resolution"],
            m["origin_x"], m["origin_y"], MAPS_OUT_DIR, map_name,
        )
        return JSONResponse({"ok": True, "pgm": pgm_path, "yaml": yaml_path})

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket):
        await websocket.accept()
        with state.lock:
            state.active_clients += 1
        last_reply = 0.0
        try:
            while True:
                raw = await websocket.receive_text()
                data = json.loads(raw)
                state.set_drive(
                    data.get("throttle", 0.0),
                    data.get("steer", 0.0),
                    data.get("max_speed"),
                )
                now = time.time()
                if (now - last_reply) >= 0.2:
                    last_reply = now
                    await websocket.send_text(json.dumps(state.snapshot()))
        except WebSocketDisconnect:
            pass
        except Exception:
            pass
        finally:
            with state.lock:
                state.active_clients = max(0, state.active_clients - 1)
                if state.active_clients == 0:
                    state.target_speed_mps = 0.0
                    state.target_steer_rad = 0.0
                    state.last_cmd_time = 0.0

    return app


def main():
    parser = argparse.ArgumentParser(description="F1TENTH Mobile Web Teleop & Live SLAM Map Server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP/WebSocket port (default: 8080)")
    args = parser.parse_args()

    state = TeleopSlamState()
    ros_thread = None

    if ROS2_AVAILABLE:
        rclpy.init()
        ros_node = WebTeleopSlamNode(state)
        ros_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
        ros_thread.start()
    else:
        print("[WEB TELEOP] Warning: rclpy not available; running UI server without ROS 2 transport.")

    lan_ips = get_lan_ips()
    print("=" * 70, flush=True)
    print("📱 F1TENTH MOBILE WEB TELEOP & SLAM SERVER ONLINE", flush=True)
    for ip in lan_ips:
        print(f"   Open on phone: http://{ip}:{args.port}", flush=True)
    print(f"   Local browser: http://127.0.0.1:{args.port}", flush=True)
    print("=" * 70, flush=True)

    app = create_app(state)
    try:
        uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
    finally:
        state.stop()
        if ROS2_AVAILABLE and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
