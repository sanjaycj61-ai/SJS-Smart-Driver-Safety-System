"""
Driver_Safety_Car_AUTO_IP.py
Drowsiness detector (ESP32-CAM stream) + phone/laptop car control bridge.

Install:
  python -m pip install -r requirements.txt

Run:
  python Driver_Safety_Car_AUTO_IP.py
  python Driver_Safety_Car_AUTO_IP.py --esp32 http://192.168.x.x --car http://192.168.x.y

Environment variables:
  SAFETY_TOKEN   shared secret; must match TOKEN in both .ino files
  CAR_GPS_PIN    password for the phone page (random if not set)
  FLASK_SECRET   Flask secret key (random if not set)
"""

import argparse
import datetime
import http.client
import os
import secrets
import socket
import threading
import time
import traceback
import urllib.request
from functools import wraps

import cv2
import mediapipe as mp
import numpy as np
import requests
from flask import Flask, Response, jsonify, request
from flask_socketio import SocketIO
from scipy.spatial import distance as dist

# ─── Shared token (must match the .ino files) ───────────────────────────────
TOKEN = os.environ.get("SAFETY_TOKEN", "").strip()
if not TOKEN:
    raise RuntimeError("Set SAFETY_TOKEN in your environment before starting the server.")

# ─── CLI args ────────────────────────────────────────────────────────────────
parser = argparse.ArgumentParser()
parser.add_argument("--esp32", default="",
                    help="ESP32-CAM base URL, e.g. http://192.168.43.144 (omit for auto-discovery)")
parser.add_argument("--car", default="",
                    help="ESP32 car base URL, e.g. http://10.77.243.123 (omit for auto-discovery)")
parser.add_argument("--ear-thresh", type=float, default=0.22,
                    help="EAR below this = eye closed (default 0.22)")
parser.add_argument("--mar-thresh", type=float, default=0.6,
                    help="MAR above this = mouth open (default 0.6)")
parser.add_argument("--consec-frames", type=int, default=9,
                    help="Consecutive closed-eye frames before DROWSY (default 9)")
parser.add_argument("--yawn-frames", type=int, default=15,
                    help="Consecutive open-mouth frames before YAWN (default 15)")
parser.add_argument("--snapshots-dir", default="snapshots",
                    help="Directory for alert snapshots (default ./snapshots)")
parser.add_argument("--flip", action="store_true",
                    help="Flip the camera image vertically (only if your camera is mounted upside down)")
args = parser.parse_args()

EAR_THRESH = args.ear_thresh
MAR_THRESH = args.mar_thresh
EYE_CONSEC = args.consec_frames
YAWN_CONSEC = args.yawn_frames
SNAP_DIR = args.snapshots_dir
FLIP = args.flip
os.makedirs(SNAP_DIR, exist_ok=True)

# ─── Device addresses (auto-discovered unless given on the command line) ────
ESP32_URL = ""   # camera base URL
STREAM_URL = ""  # camera MJPEG stream
CAR_URL = ""     # car base URL


def discover_devices(wait_seconds=5):
    found = {}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", 0))
    sock.settimeout(0.35)
    until = time.monotonic() + wait_seconds
    try:
        while time.monotonic() < until:
            try:
                sock.sendto(b"SAFETY_DISCOVER", ("255.255.255.255", 4210))
            except OSError:
                pass
            for _ in range(5):
                try:
                    msg, addr = sock.recvfrom(200)
                except OSError:  # includes socket.timeout
                    break
                if msg.startswith(b"SAFETY_CAM:"):
                    found["CAM"] = addr[0]
                elif msg.startswith(b"SAFETY_CAR:"):
                    found["CAR"] = addr[0]
            if len(found) == 2:
                break
    finally:
        sock.close()
    return found


def update_addresses():
    """Resolve camera and car addresses. Command-line values win over discovery."""
    global ESP32_URL, STREAM_URL, CAR_URL
    cam_arg = args.esp32.strip().rstrip("/")
    car_arg = args.car.strip().rstrip("/")
    found = {}
    if not cam_arg or not car_arg:
        found = discover_devices(5)
    cam_ip = cam_arg or (("http://" + found["CAM"]) if found.get("CAM") else "")
    car_ip = car_arg or (("http://" + found["CAR"]) if found.get("CAR") else "")
    ESP32_URL = cam_ip
    STREAM_URL = (ESP32_URL + ":81/stream") if ESP32_URL else ""
    CAR_URL = car_ip
    print("[AUTO IP] Camera:", ESP32_URL or "not found")
    print("[AUTO IP] Car:   ", CAR_URL or "not found")
    return bool(ESP32_URL)


# ─── MediaPipe landmark indices (FaceMesh 478-point model) ──────────────────
L_EYE = [362, 385, 387, 263, 373, 380]
R_EYE = [33, 160, 158, 133, 153, 144]
MOUTH_VERT = [13, 14]      # inner upper/lower lip (MAR vertical)
MOUTH_HORIZ = [78, 308]    # mouth corners (MAR horizontal)

# ─── Flask / SocketIO ───────────────────────────────────────────────────────
app = Flask(__name__)
app.config["SECRET_KEY"] = os.environ.get("FLASK_SECRET") or secrets.token_hex(16)
sio = SocketIO(app, async_mode="threading")

DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>Drowsiness Detector</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0f0f12; color: #e0e0e0; font-family: 'Segoe UI', sans-serif; min-height: 100vh; }
  header { background: #1a1a22; border-bottom: 2px solid #e84040; padding: 14px 24px;
           display: flex; align-items: center; gap: 12px; }
  header h1 { font-size: 1.3rem; font-weight: 600; }
  header span { font-size: 0.78rem; color: #888; margin-left: auto; }
  .layout { display: grid; grid-template-columns: minmax(0, 500px) 340px; gap: 16px; padding: 16px; }
  .video-card { background: #1a1a22; border-radius: 10px; overflow: hidden; }
  .video-card img { width: 100%; max-width: 500px; height: auto; display: block; }
  @media (max-width: 900px) { .layout { grid-template-columns: 1fr; } }
  .sidebar { display: flex; flex-direction: column; gap: 14px; }
  .card { background: #1a1a22; border-radius: 10px; padding: 16px; }
  .card h2 { font-size: 0.85rem; color: #888; text-transform: uppercase; letter-spacing: 1px; margin-bottom: 12px; }
  .alert-banner { border-radius: 8px; padding: 12px 16px; font-size: 1rem; font-weight: 600; text-align: center; }
  .alert-ok     { background: #1b3a2a; color: #4ade80; border: 1px solid #2d6b45; }
  .alert-drowsy { background: #3a1b1b; color: #f87171; border: 1px solid #6b2d2d; animation: pulse 0.8s ease-in-out infinite; }
  .alert-yawn   { background: #3a2e1b; color: #fbbf24; border: 1px solid #6b5a2d; }
  @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.7; } }
  .metric { display: flex; justify-content: space-between; padding: 8px 0; border-bottom: 1px solid #2a2a35; }
  .metric label { font-size: 0.85rem; color: #aaa; }
  .metric value { font-weight: 600; font-variant-numeric: tabular-nums; }
  .bar-wrap { background: #2a2a35; border-radius: 4px; height: 6px; margin-top: 4px; overflow: hidden; }
  .bar-fill { height: 100%; border-radius: 4px; transition: width 0.2s, background 0.3s; }
  .snap-list { max-height: 180px; overflow-y: auto; }
  .snap-item { font-size: 0.78rem; color: #aaa; padding: 4px 0; border-bottom: 1px solid #2a2a35; }
  .conn-dot { width: 8px; height: 8px; border-radius: 50%; display: inline-block; background: #4ade80; margin-right: 6px; }
  .conn-dot.off { background: #f87171; }
</style>
</head>
<body>
<header>
  <span id="conn-dot" class="conn-dot off"></span>
  <h1>Drowsiness Detector</h1>
  <span id="time-label">--:--:--</span>
</header>
<div class="layout">
  <div class="video-card"><img id="feed" src="/video_feed" alt="Live feed"></div>
  <div class="sidebar">
    <div class="card">
      <h2>Status</h2>
      <div id="alert-banner" class="alert-banner alert-ok">ALERT: OK</div>
    </div>
    <div class="card">
      <h2>Metrics</h2>
      <div class="metric"><label>EAR (eyes)</label><value id="ear-val">--</value></div>
      <div class="bar-wrap"><div id="ear-bar" class="bar-fill" style="width:0%;background:#4ade80"></div></div>
      <div class="metric" style="margin-top:10px"><label>MAR (mouth)</label><value id="mar-val">--</value></div>
      <div class="bar-wrap"><div id="mar-bar" class="bar-fill" style="width:0%;background:#fbbf24"></div></div>
      <div class="metric" style="margin-top:10px"><label>Closed-eye frames</label><value id="eye-frames">0</value></div>
      <div class="metric"><label>Yawn frames</label><value id="yawn-frames">0</value></div>
      <div class="metric"><label>Drowsy events</label><value id="drowsy-count">0</value></div>
      <div class="metric"><label>Yawn events</label><value id="yawn-count">0</value></div>
      <div class="metric"><label>Session time</label><value id="session-time">0s</value></div>
    </div>
    <div class="card">
      <h2>Phone GPS / Alert Location</h2>
      <div id="gps-info" style="font-size:0.85rem;line-height:1.7">Waiting for phone GPS…</div>
      <a id="gps-map" target="_blank" rel="noopener noreferrer" style="color:#6dd3ff;display:none">Open current location in Google Maps</a>
      <div id="gps-alerts" style="font-size:0.8rem;margin-top:10px"></div>
    </div>
    <div class="card">
      <h2>Snapshots</h2>
      <div id="snap-list" class="snap-list"><p style="color:#555;font-size:0.8rem">No snapshots yet.</p></div>
    </div>
  </div>
</div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/socket.io/4.6.1/socket.io.min.js"></script>
<script>
  const EAR_T = __EAR_THRESH__;
  const MAR_T = __MAR_THRESH__;
  const socket = io();
  const banner = document.getElementById('alert-banner');
  const connDot = document.getElementById('conn-dot');
  const sessionStart = Date.now();

  socket.on('connect', () => connDot.classList.remove('off'));
  socket.on('disconnect', () => connDot.classList.add('off'));

  socket.on('stats', (d) => {
    document.getElementById('ear-val').textContent = d.ear.toFixed(3);
    document.getElementById('mar-val').textContent = d.mar.toFixed(3);
    document.getElementById('eye-frames').textContent = d.eye_frames;
    document.getElementById('yawn-frames').textContent = d.yawn_frames;
    document.getElementById('drowsy-count').textContent = d.drowsy_events;
    document.getElementById('yawn-count').textContent = d.yawn_events;

    const earBar = document.getElementById('ear-bar');
    earBar.style.width = Math.min(100, (d.ear / 0.5) * 100) + '%';
    earBar.style.background = d.ear < EAR_T ? '#f87171' : '#4ade80';

    const marBar = document.getElementById('mar-bar');
    marBar.style.width = Math.min(100, d.mar * 100) + '%';
    marBar.style.background = d.mar > MAR_T ? '#f87171' : '#fbbf24';

    if (d.alert === 'DROWSY') {
      banner.textContent = '⚠ DROWSY ALERT';
      banner.className = 'alert-banner alert-drowsy';
    } else if (d.alert === 'NO FACE') {
      banner.textContent = 'NO FACE DETECTED';
      banner.className = 'alert-banner alert-yawn';
    } else if (d.alert === 'YAWN') {
      banner.textContent = '😮 YAWN DETECTED';
      banner.className = 'alert-banner alert-yawn';
    } else {
      banner.textContent = '✓ ALERT: OK';
      banner.className = 'alert-banner alert-ok';
    }
  });

  socket.on('snapshot', (d) => {
    const list = document.getElementById('snap-list');
    if (list.querySelector('p')) list.innerHTML = '';
    const item = document.createElement('div');
    item.className = 'snap-item';
    item.textContent = d.filename + ' (' + d.reason + ')';
    list.prepend(item);
  });

  async function refreshGps() {
    try {
      const d = await (await fetch('/gps_status', {cache: 'no-store'})).json();
      const el = document.getElementById('gps-info');
      const a = document.getElementById('gps-map');
      if (d.gps) {
        const age = Math.round(Date.now() / 1000 - d.gps.ts);
        el.textContent = `Phone location: ${d.gps.lat.toFixed(6)}, ${d.gps.lon.toFixed(6)} | Accuracy ±${Math.round(d.gps.accuracy)}m | Updated ${age}s ago`;
        a.href = `https://www.google.com/maps?q=${d.gps.lat},${d.gps.lon}`;
        a.style.display = 'inline';
      } else {
        el.textContent = 'Waiting for phone location permission and GPS updates…';
        a.style.display = 'none';
      }
      document.getElementById('gps-alerts').textContent = (d.alerts || []).slice(-3).reverse()
        .map(x => `${x.time}: ${x.reason} @ ${x.lat.toFixed(6)}, ${x.lon.toFixed(6)}`).join(' | ');
    } catch (e) {}
  }
  setInterval(refreshGps, 2000);
  refreshGps();

  setInterval(() => {
    document.getElementById('time-label').textContent = new Date().toLocaleTimeString();
    const elapsed = Math.floor((Date.now() - sessionStart) / 1000);
    document.getElementById('session-time').textContent = elapsed + 's';
  }, 1000);
</script>
</body>
</html>
""".replace("__EAR_THRESH__", str(EAR_THRESH)).replace("__MAR_THRESH__", str(MAR_THRESH))

# ─── Shared state ────────────────────────────────────────────────────────────
state = {
    "ear": 0.0,
    "mar": 0.0,
    "eye_frames": 0,
    "yawn_frames": 0,
    "drowsy_events": 0,
    "yawn_events": 0,
    "alert": "OK",          # "OK" | "DROWSY" | "YAWN" | "NO FACE"
    "frame": None,          # latest annotated JPEG bytes
    "lock": threading.Lock(),
    "camera": "Connecting",
    "face_detected": False,
    "gps": None,
    "gps_alerts": [],
}

# Detection flags that must survive a stream restart (so a drowsy car lock is never orphaned).
DET = {"in_drowsy": False, "in_yawn": False, "drowsy_events": 0, "yawn_events": 0}


# ─── Car / camera commands ───────────────────────────────────────────────────
_eye_lock = threading.Lock()
_eye_desired = None          # last requested eye-alert state (True/False)
_eye_sender_running = False


def _send_eye_state(on: bool) -> bool:
    """Send the eye state to the camera and the car. True only if every configured target accepted it."""
    value = "on" if on else "off"
    ok = True
    if ESP32_URL:
        try:
            r = requests.get(ESP32_URL + "/alert", params={"state": value, "token": TOKEN}, timeout=1.5)
            ok = ok and r.status_code == 200
            print(f"[EYE ALERT] CAM {value}: HTTP {r.status_code}")
        except requests.RequestException as e:
            ok = False
            print(f"[EYE ALERT] CAM request failed: {e}")
    if CAR_URL:
        try:
            r = requests.get(CAR_URL + "/eye", params={"state": value, "token": TOKEN}, timeout=1.5)
            ok = ok and r.status_code == 200
            print(f"[EYE ALERT] CAR {value}: HTTP {r.status_code}")
        except requests.RequestException as e:
            ok = False
            print(f"[EYE ALERT] CAR request failed: {e}")
    return ok


def _eye_sender():
    """Keep retrying until the latest requested eye state is acknowledged."""
    global _eye_sender_running
    acked = None
    while True:
        with _eye_lock:
            want = _eye_desired
            if want is None or want == acked:
                _eye_sender_running = False
                return
        if _send_eye_state(want):
            acked = want
        else:
            time.sleep(1.0)


def request_eye_alert(on: bool):
    """Request a new eye-alert state. Retries in the background until both devices confirm it."""
    global _eye_desired, _eye_sender_running
    with _eye_lock:
        _eye_desired = on
        if _eye_sender_running:
            return
        _eye_sender_running = True
    threading.Thread(target=_eye_sender, daemon=True).start()


def car_get(path, timeout=1.2, **params):
    return requests.get(CAR_URL + path, params={"token": TOKEN, **params}, timeout=timeout)


# ─── Snapshots ───────────────────────────────────────────────────────────────
def save_snapshot(frame, reason):
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    filename = f"{reason}_{ts}.jpg"
    path = os.path.join(SNAP_DIR, filename)
    cv2.imwrite(path, frame)
    sio.emit("snapshot", {"filename": filename, "path": path, "reason": reason})
    print(f"[SNAP] Saved {path}")


# ─── Geometry helpers ────────────────────────────────────────────────────────
def _pts(landmarks, indices, iw, ih):
    return np.array([(landmarks[i].x * iw, landmarks[i].y * ih) for i in indices], dtype=np.float32)


def eye_aspect_ratio(eye_pts):
    """EAR = (|p2-p6| + |p3-p5|) / (2 * |p1-p4|)"""
    A = dist.euclidean(eye_pts[1], eye_pts[5])
    B = dist.euclidean(eye_pts[2], eye_pts[4])
    C = dist.euclidean(eye_pts[0], eye_pts[3])
    return (A + B) / (2.0 * C + 1e-6)


def mouth_aspect_ratio(mouth_vert_pts, mouth_horiz_pts):
    vert = dist.euclidean(mouth_vert_pts[0], mouth_vert_pts[1])
    horiz = dist.euclidean(mouth_horiz_pts[0], mouth_horiz_pts[1])
    return vert / (horiz + 1e-6)


# ─── Camera stream ───────────────────────────────────────────────────────────
def mjpeg_frames(url):
    """Yield decoded BGR frames from an MJPEG HTTP stream. Raises on any stream failure."""
    resp = urllib.request.urlopen(url, timeout=10)
    try:
        buf = b""
        while True:
            chunk = resp.read(4096)
            if not chunk:
                raise ConnectionError("stream ended")
            buf += chunk
            if len(buf) > 2_000_000:
                buf = buf[-100_000:]
            while True:
                start = buf.find(b"\xff\xd8")
                if start < 0:
                    buf = buf[-1:] if buf.endswith(b"\xff") else b""
                    break
                end = buf.find(b"\xff\xd9", start + 2)
                if end < 0:
                    buf = buf[start:]
                    break
                jpg = buf[start:end + 2]
                buf = buf[end + 2:]
                if len(jpg) < 100:
                    continue
                frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is not None and frame.size:
                    yield frame
    finally:
        resp.close()


def set_camera_status(value, face=False):
    with state["lock"]:
        state["camera"] = value
        state["face_detected"] = face


# ─── Detection ───────────────────────────────────────────────────────────────
def detection_session():
    """One continuous run over the camera stream. Any exception ends the session."""
    face_mesh = mp.solutions.face_mesh.FaceMesh(
        max_num_faces=1,
        refine_landmarks=True,
        min_detection_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    eye_counter = 0
    yawn_counter = 0
    closed_since = None
    try:
        for frame in mjpeg_frames(STREAM_URL):
            set_camera_status("Connected")
            if FLIP:
                frame = cv2.flip(frame, 0)

            ih, iw = frame.shape[:2]
            results = face_mesh.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            annotated = frame.copy()
            ear = 0.0
            mar = 0.0
            alert = "OK"
            new_drowsy = False
            new_yawn = False

            if results.multi_face_landmarks:
                lm = results.multi_face_landmarks[0].landmark
                left_eye = _pts(lm, L_EYE, iw, ih)
                right_eye = _pts(lm, R_EYE, iw, ih)
                ear = (eye_aspect_ratio(left_eye) + eye_aspect_ratio(right_eye)) / 2.0
                mar = mouth_aspect_ratio(_pts(lm, MOUTH_VERT, iw, ih), _pts(lm, MOUTH_HORIZ, iw, ih))

                if ear < EAR_THRESH:
                    if eye_counter == 0:
                        closed_since = time.monotonic()
                    eye_counter += 1
                else:
                    eye_counter = 0
                    closed_since = None
                    if DET["in_drowsy"]:
                        DET["in_drowsy"] = False
                        request_eye_alert(False)

                if mar > MAR_THRESH:
                    yawn_counter += 1
                else:
                    yawn_counter = 0
                    DET["in_yawn"] = False

                if eye_counter >= EYE_CONSEC:
                    alert = "DROWSY"
                    if not DET["in_drowsy"]:
                        DET["in_drowsy"] = True
                        DET["drowsy_events"] += 1
                        new_drowsy = True
                        request_eye_alert(True)
                        print(f"[ALERT] DROWSY — EAR={ear:.3f}")
                elif yawn_counter >= YAWN_CONSEC:
                    alert = "YAWN"
                    if not DET["in_yawn"]:
                        DET["in_yawn"] = True
                        DET["yawn_events"] += 1
                        new_yawn = True
                        print(f"[ALERT] YAWN — MAR={mar:.3f}")

                eye_color = (0, 0, 255) if alert == "DROWSY" else (0, 255, 0)
                cv2.polylines(annotated, [left_eye.astype(int)], True, eye_color, 1)
                cv2.polylines(annotated, [right_eye.astype(int)], True, eye_color, 1)
            else:
                # No face: do not treat missing landmarks as closed eyes.
                eye_counter = 0
                yawn_counter = 0
                closed_since = None
                alert = "DROWSY" if DET["in_drowsy"] else "NO FACE"

            # HUD
            overlay = annotated.copy()
            cv2.rectangle(overlay, (0, 0), (iw, 70), (0, 0, 0), -1)
            cv2.addWeighted(overlay, 0.55, annotated, 0.45, 0, annotated)
            if alert == "DROWSY":
                bar_color, label_txt = (0, 0, 200), "DROWSY ALERT"
            elif alert == "YAWN":
                bar_color, label_txt = (0, 130, 220), "YAWN DETECTED"
            elif alert == "NO FACE":
                bar_color, label_txt = (100, 100, 100), "NO FACE DETECTED"
            else:
                bar_color, label_txt = (0, 140, 70), "ALERT: OK"
            cv2.rectangle(annotated, (0, 0), (iw, 28), bar_color, -1)
            cv2.putText(annotated, label_txt, (8, 20), cv2.FONT_HERSHEY_DUPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(annotated, f"EAR:{ear:.3f}  Closed frames:{eye_counter}", (8, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 255, 200), 1, cv2.LINE_AA)
            cv2.putText(annotated, f"MAR:{mar:.3f}  Yawn frames:{yawn_counter}", (8, 66),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 230, 255), 1, cv2.LINE_AA)
            if alert == "DROWSY" and closed_since is not None:
                secs = time.monotonic() - closed_since
                cv2.putText(annotated, f"EYES CLOSED {secs:.1f}s", (max(0, iw - 220), 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 100, 255), 2, cv2.LINE_AA)

            # Snapshot after the overlays are drawn, so the saved image shows them.
            if new_drowsy:
                record_gps_alert("DROWSY")
                save_snapshot(annotated, "DROWSY")
            if new_yawn:
                save_snapshot(annotated, "YAWN")

            ok, jpeg = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                continue

            with state["lock"]:
                state.update({
                    "ear": ear,
                    "mar": mar,
                    "eye_frames": eye_counter,
                    "yawn_frames": yawn_counter,
                    "drowsy_events": DET["drowsy_events"],
                    "yawn_events": DET["yawn_events"],
                    "alert": alert,
                    "frame": jpeg.tobytes(),
                    "face_detected": bool(results.multi_face_landmarks),
                })

            sio.emit("stats", {
                "ear": ear, "mar": mar,
                "eye_frames": eye_counter, "yawn_frames": yawn_counter,
                "drowsy_events": DET["drowsy_events"], "yawn_events": DET["yawn_events"],
                "alert": alert,
            })
    finally:
        face_mesh.close()


def detection_loop():
    """Runs forever. Any error restarts the session instead of silently killing the thread."""
    while True:
        try:
            if not STREAM_URL:
                update_addresses()
                time.sleep(1)
                continue
            set_camera_status("Connecting")
            detection_session()
        except Exception as exc:
            print(f"[DETECT] {type(exc).__name__}: {exc}; retrying in 2 seconds")
            if not isinstance(exc, (OSError, ConnectionError, TimeoutError, ValueError, http.client.HTTPException)):
                traceback.print_exc()
            set_camera_status("Disconnected")
            update_addresses()
            time.sleep(2)


# ─── GPS ─────────────────────────────────────────────────────────────────────
def record_gps_alert(reason):
    with state["lock"]:
        gps = state["gps"]
        if not gps or time.time() - gps["ts"] > 45:
            print(f"[GPS ALERT] {reason}: no fresh phone location")
            return
        state["gps_alerts"].append({
            "reason": reason, "lat": gps["lat"], "lon": gps["lon"], "accuracy": gps["accuracy"],
            "time": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        })
        state["gps_alerts"] = state["gps_alerts"][-30:]


# ─── Laptop dashboard (port 5001, localhost only) ───────────────────────────
@app.route("/")
def index():
    return Response(DASHBOARD_HTML, mimetype="text/html")


@app.route("/status")
def status():
    with state["lock"]:
        return jsonify({k: v for k, v in state.items() if k not in ("frame", "lock")})


@app.route("/video_feed")
def video_feed():
    def gen():
        while True:
            with state["lock"]:
                frame = state["frame"]
            if frame:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
            time.sleep(0.033)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/gps_status")
def gps_status():
    with state["lock"]:
        return jsonify({"gps": state["gps"], "alerts": state["gps_alerts"]})


# ─── Phone control app (port 5002, reached through the HTTPS tunnel) ────────
phone_app = Flask("phone_control")
PHONE_PIN = os.environ.get("CAR_GPS_PIN") or secrets.token_urlsafe(12)


def phone_auth(fn):
    @wraps(fn)
    def wrapped(*a, **kw):
        auth = request.authorization
        if not auth or not secrets.compare_digest(auth.password or "", PHONE_PIN):
            return Response("Login required. Password is shown in the Python window.", status=401,
                            headers={"WWW-Authenticate": 'Basic realm="Driver Safety Car"',
                                     "Cache-Control": "no-store"})
        return fn(*a, **kw)
    return wrapped


PHONE_HTML = r"""<!doctype html><html lang="en"><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Driver Safety Car - Control</title><style>
*{box-sizing:border-box}body{font-family:Arial,sans-serif;background:#101824;color:#fff;margin:0;padding:16px;max-width:650px;margin:auto}
section{background:#202e40;border-radius:12px;padding:16px;margin-bottom:14px}h1{font-size:23px}
button{background:#2879bc;border:0;border-radius:9px;color:#fff;font-size:17px;min-height:49px;min-width:92px;margin:4px;touch-action:none}
button:active{background:#45b5ed}#stop{background:#d23737}input{padding:12px;font-size:17px;max-width:190px}
#gpsStatus,#carStatus{line-height:1.6;white-space:pre-wrap}a{color:#75d8ff}
.sim-road{position:relative;overflow:hidden;height:255px;border:3px solid #536576;border-radius:14px;background:linear-gradient(90deg,#24523a 0 16%,#353c46 16% 84%,#24523a 84% 100%);margin-top:12px}
.sim-road:before,.sim-road:after{content:"";position:absolute;top:0;bottom:0;width:3px;background:#f3e5a1;opacity:.8}
.sim-road:before{left:19%}.sim-road:after{right:19%}
.sim-lines{position:absolute;left:49%;top:-130px;height:520px;width:6px;background:repeating-linear-gradient(to bottom,#fff 0 35px,transparent 35px 68px);opacity:.9}
.sim-road.moving .sim-lines{animation:roadmove .55s linear infinite}
.sim-road.reverse .sim-lines{animation-direction:reverse}
@keyframes roadmove{to{transform:translateY(68px)}}
.sim-car{position:absolute;left:50%;top:51%;transform:translate(-50%,-50%);transition:transform .18s ease;width:54px;height:104px;border:3px solid #8fd4ff;border-radius:16px 16px 13px 13px;background:linear-gradient(#2595ed 0 25%,#0a4b87 25% 73%,#2384d5 73%);box-shadow:0 5px 14px #0009;z-index:2}
.sim-car.left{transform:translate(-50%,-50%) rotate(-25deg)}.sim-car.right{transform:translate(-50%,-50%) rotate(25deg)}
.sim-car.backward{transform:translate(-50%,-50%) rotate(180deg)}
.sim-label{position:absolute;top:10px;left:10px;right:10px;z-index:3;text-align:center;background:#101824e6;padding:7px;border-radius:7px;font-size:13px;font-weight:bold}
.sim-foot{font-size:12px;color:#b7c4d1;margin:8px 0 0}
</style></head><body><h1>🚗 Driver Safety Car</h1>
<section><h2>📍 Live Phone GPS</h2><button id="gpsStart">Allow &amp; Start GPS</button><button id="gpsStop">Stop GPS</button>
<div id="gpsStatus">GPS not started. Tap Allow &amp; Start GPS.</div><a id="map" target="_blank" rel="noopener" hidden>View on Google Maps</a></section>
<section><h2>🚨 Safety status</h2><div id="carStatus">Connecting…</div><div id="alerts"></div></section>
<section><h2>🎮 Car control</h2><div style="text-align:center">
<button data-dir="forward">▲ Forward</button><br>
<button data-dir="left">◀ Left</button><button id="stop">■ STOP</button><button data-dir="right">Right ▶</button><br>
<button data-dir="backward">▼ Backward</button></div>
<p id="msg"></p><div id="unlock" hidden><input id="pw" type="password" placeholder="Restart password" inputmode="numeric"><button id="unlockBtn">Unlock</button></div></section>
<section><h2>🚘 Car simulator</h2>
<div class="sim-road" id="simRoad"><div class="sim-lines"></div><div class="sim-label" id="simLabel">STOPPED</div><div class="sim-car" id="simCar"></div></div>
<p class="sim-foot">Shows only commands the car accepted (HTTP 200). It does not measure real wheel motion.</p></section>
<p style="font-size:13px;color:#b7c4d1">Phone GPS is not the car's position. Keep this page open. Test motors with wheels raised.</p>
<script>
const $=id=>document.getElementById(id);
let watch=null,held=null,timer=null,busy=false,queued=null,simDirection='stop',simLocked=true,simOnline=false,simLastCommand=0;
function simRender(d,label){
  simDirection=d;
  const road=$('simRoad'),car=$('simCar');
  road.classList.toggle('moving',d!=='stop');road.classList.toggle('reverse',d==='backward');
  car.className='sim-car'+(d==='left'?' left':d==='right'?' right':d==='backward'?' backward':'');
  $('simLabel').textContent=label||(d==='stop'?'■ STOPPED':'● '+d.toUpperCase());
}
function simStatus(data){
  simOnline=true;
  simLocked=Boolean(data.locked);
  if(simLocked)simRender('stop',data.alcohol_alert?'🚨 ALCOHOL - LOCKED':data.eye_alert?'🚨 DROWSINESS - LOCKED':'🔒 PASSWORD REQUIRED');
  else if(simDirection==='stop')simRender('stop','■ READY - STOPPED');
}
function simLost(){simOnline=false;simLocked=true;simRender('stop','⚠ CAR OFFLINE')}
function gpsMessage(t){$('gpsStatus').textContent=t}
$('gpsStart').onclick=()=>{
  if(!navigator.geolocation){gpsMessage('Geolocation unavailable in this browser.');return}
  if(!window.isSecureContext){gpsMessage('GPS requires HTTPS on the phone.');return}
  if(watch!==null)navigator.geolocation.clearWatch(watch);
  gpsMessage('Requesting location permission…');
  watch=navigator.geolocation.watchPosition(async p=>{
    const d={lat:p.coords.latitude,lon:p.coords.longitude,accuracy:p.coords.accuracy};
    gpsMessage(`GPS active: ${d.lat.toFixed(6)}, ${d.lon.toFixed(6)}\nAccuracy ±${Math.round(d.accuracy)}m`);
    $('map').href=`https://www.google.com/maps?q=${d.lat},${d.lon}`;$('map').hidden=false;
    try{await fetch('/gps',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(d)})}
    catch(e){gpsMessage('GPS received but upload to laptop failed.')}
  },e=>gpsMessage('GPS error: '+e.message),{enableHighAccuracy:true,maximumAge:2000,timeout:15000});
};
$('gpsStop').onclick=()=>{if(watch!==null)navigator.geolocation.clearWatch(watch);watch=null;gpsMessage('GPS sharing stopped.');};
async function pump(){
  if(busy||!queued)return;busy=true;
  while(queued){
    const job=queued;queued=null;
    try{
      const r=await fetch('/cmd/'+job,{cache:'no-store'});
      if(r.status===423){simRender('stop','🔒 LOCKED - STOPPED');$('msg').textContent='Car is locked. Check the safety status.';continue}
      if(!r.ok){simRender('stop','⚠ COMMAND FAILED');$('msg').textContent='Car command failed: HTTP '+r.status;continue}
      if(job==='stop'){simRender('stop','■ STOPPED');continue}
      simLastCommand=Date.now();simRender(job);
    }catch(e){simLost();$('msg').textContent='Car command failed: '+e.message}
  }
  busy=false;
}
function cmd(d){queued=d;pump()}
function endMove(){held=null;if(timer)clearInterval(timer);timer=null;simRender('stop','■ STOPPED');cmd('stop')}
function startMove(d){endMove();held=d;cmd(d);timer=setInterval(()=>{if(held)cmd(held)},180)}
document.querySelectorAll('[data-dir]').forEach(b=>{
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);startMove(b.dataset.dir)});
  b.addEventListener('pointerup',endMove);b.addEventListener('pointercancel',endMove);b.addEventListener('lostpointercapture',endMove);
});
$('stop').onclick=endMove;
window.addEventListener('blur',endMove);
document.addEventListener('visibilitychange',()=>{if(document.hidden)endMove()});
window.addEventListener('pagehide',()=>{navigator.sendBeacon('/cmd/stop')});
$('unlockBtn').onclick=async()=>{
  const body=new URLSearchParams({password:$('pw').value});
  const r=await fetch('/unlock',{method:'POST',body});
  $('msg').textContent=await r.text();refresh();
};
async function refresh(){
  try{
    const r=await fetch('/car_status',{cache:'no-store'});
    if(!r.ok)throw Error('Car unavailable');
    const d=await r.json();
    $('carStatus').textContent=d.status+'\nMQ-3: '+d.mq+' | Drive: '+d.drive+' | Eye alert: '+(d.eye_alert?'ON':'OFF');
    $('unlock').hidden=!d.password_required;
    simStatus(d);
  }catch(e){$('carStatus').textContent='Car connection unavailable. Check car Wi-Fi.';simLost()}
  try{
    const d=await(await fetch('/phone_status',{cache:'no-store'})).json();
    $('alerts').textContent=d.alerts.slice(-3).reverse().map(x=>`${x.time}: ${x.reason} at ${x.lat.toFixed(6)}, ${x.lon.toFixed(6)}`).join(' | ');
  }catch(e){}
}
setInterval(refresh,1200);
setInterval(()=>{if(simDirection!=='stop'&&Date.now()-simLastCommand>850)simRender('stop','■ STOPPED - COMMAND TIMEOUT')},150);
refresh();
</script></body></html>"""


@phone_app.after_request
def no_cache(r):
    r.headers["Cache-Control"] = "no-store"
    return r


@phone_app.route("/")
@phone_auth
def phone_index():
    return Response(PHONE_HTML, mimetype="text/html")


@phone_app.route("/gps", methods=["POST"])
@phone_auth
def phone_gps():
    data = request.get_json(silent=True) or {}
    try:
        lat = float(data["lat"])
        lon = float(data["lon"])
        accuracy = float(data["accuracy"])
        if not (-90 <= lat <= 90 and -180 <= lon <= 180 and 0 <= accuracy <= 100000):
            raise ValueError()
    except (KeyError, ValueError, TypeError):
        return jsonify({"error": "Invalid GPS coordinates"}), 400
    with state["lock"]:
        state["gps"] = {"lat": lat, "lon": lon, "accuracy": accuracy, "ts": time.time()}
    return jsonify({"ok": True})


@phone_app.route("/phone_status")
@phone_auth
def phone_status():
    with state["lock"]:
        return jsonify({"alerts": state["gps_alerts"]})


@phone_app.route("/car_status")
@phone_auth
def phone_car_status():
    if not CAR_URL:
        return jsonify({"error": "Car not discovered"}), 503
    try:
        r = car_get("/status", timeout=1.5)
        return Response(r.content, status=r.status_code, content_type="application/json")
    except requests.RequestException:
        return jsonify({"error": "Car offline"}), 503


@phone_app.route("/cmd/<direction>", methods=["GET", "POST"])
@phone_auth
def phone_cmd(direction):
    if direction not in ("forward", "backward", "left", "right", "stop"):
        return "Unknown direction", 400
    if not CAR_URL:
        return "Car not discovered", 503
    try:
        r = car_get("/" + direction, timeout=1.2)
        return Response(r.text, status=r.status_code, content_type="text/plain")
    except requests.RequestException:
        return "Car offline", 503


@phone_app.route("/unlock", methods=["POST"])
@phone_auth
def phone_unlock():
    if not CAR_URL:
        return "Car not discovered", 503
    try:
        r = requests.post(CAR_URL + "/unlock",
                          data={"password": request.form.get("password", ""), "token": TOKEN},
                          timeout=2)
        return Response(r.text, status=r.status_code, content_type="text/plain")
    except requests.RequestException:
        return "Car offline", 503


# ─── Alcohol monitor: logs a phone-GPS record when the car reports alcohol ───
def alcohol_monitor():
    last = False
    while True:
        if CAR_URL:
            try:
                r = car_get("/status", timeout=1.5)
                r.raise_for_status()
                current = bool(r.json().get("alcohol_alert"))
                if current and not last:
                    record_gps_alert("ALCOHOL")
                last = current
            except (requests.RequestException, ValueError):
                pass
        time.sleep(1.0)


# ─── Entry point ─────────────────────────────────────────────────────────────
if __name__ == "__main__":
    update_addresses()
    print(f"[CONFIG] Camera     : {ESP32_URL or 'NOT SET'}")
    print(f"[CONFIG] Car        : {CAR_URL or 'NOT SET (car control disabled)'}")
    print(f"[CONFIG] EAR thresh : {EAR_THRESH}")
    print(f"[CONFIG] MAR thresh : {MAR_THRESH}")
    print(f"[CONFIG] Closed frames: {EYE_CONSEC}   Yawn frames: {YAWN_CONSEC}")
    print(f"[CONFIG] Flip image : {FLIP}")
    print(f"[CONFIG] Snapshots  : {SNAP_DIR}/")
    if TOKEN == DEFAULT_TOKEN:
        print("[INFO] Using the default token. Set SAFETY_TOKEN and the same value in both .ino files for anything beyond a private hotspot.")
    print()
    print("[WEB] Dashboard   → http://127.0.0.1:5001")
    print("[PHONE] Control   → http://127.0.0.1:5002  (tunnel this port only)")
    print("[PHONE] Username  : driver (any username works)")
    print("[PHONE] Password  :", PHONE_PIN)
    print()

    threading.Thread(target=detection_loop, daemon=True).start()
    threading.Thread(target=alcohol_monitor, daemon=True).start()
    threading.Thread(
        target=lambda: phone_app.run(host="127.0.0.1", port=5002, debug=False, use_reloader=False),
        daemon=True,
    ).start()

    sio.run(app, host="127.0.0.1", port=5001, debug=False, allow_unsafe_werkzeug=True)
