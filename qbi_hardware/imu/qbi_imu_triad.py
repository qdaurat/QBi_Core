#!/usr/bin/env python3
"""Live 3D view of the IMU: the robot's body triad as the BNO085 sees it.

    python3 -m qbi_hardware.imu.qbi_imu_triad            # then open http://<pi>:8082
    python3 -m qbi_hardware.imu.qbi_imu_triad --port 9000 --no-zero-yaw

The Pi is headless, so this serves a page (stdlib only, like
qbi_vision/webstream.py) and streams the attitude to it over Server-Sent
Events at ~30 Hz. The page draws, in the robot's REP-103 frame
(+x forward, +y LEFT, +z up):

  * the body box, nose marked, rotated by roll/pitch/yaw;
  * the body triad: X red (forward), Y green (left), Z blue (up);
  * the measured acceleration (yellow): at rest it is the reaction to
    gravity, so it must point straight UP in the world whatever the
    attitude -- if it leans, the attitude and the accelerometer disagree;
  * the heading (body X flattened onto the ground).

Expected signs: nose DOWN -> pitch +, LEFT side UP -> roll +, turning
LEFT -> yaw +. Toggle "raw" to see the sensor's own angles without the
`--level` mounting offsets. Drag to orbit, wheel to zoom. Ctrl+C to stop.
"""

import argparse
import json
import math
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .bno085 import BNO085, DEFAULT_ADDRESS, DEFAULT_BUS

DEFAULT_PORT = 8082
STREAM_HZ = 30.0


def build_parser():
    p = argparse.ArgumentParser(
        description="Serve a live 3D view of the IMU attitude.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--port", type=int, default=DEFAULT_PORT,
                   help=f"HTTP port (default {DEFAULT_PORT})")
    p.add_argument("--host", default="0.0.0.0",
                   help="interface to listen on (default all)")
    p.add_argument("--address", type=lambda s: int(s, 0), default=DEFAULT_ADDRESS,
                   help="I2C address (default 0x4b)")
    p.add_argument("--bus", type=int, default=DEFAULT_BUS,
                   help=f"I2C bus number (default {DEFAULT_BUS})")
    p.add_argument("--no-zero-yaw", action="store_true",
                   help="keep the sensor's own heading instead of starting at yaw 0")
    return p


def sample_payload(imu):
    """One JSON-ready frame for the page."""
    s = imu.sample()
    roll_off, pitch_off = imu.mounting_offsets
    stats = imu.stats
    return {
        "roll": s.roll, "pitch": s.pitch, "yaw": s.yaw,
        "roll_off": roll_off, "pitch_off": pitch_off,
        "accel": list(s.accel),
        "gyro_dps": [math.degrees(g) for g in s.gyro],
        "quat": list(s.quaternion),
        "age_ms": (time.monotonic() - s.timestamp) * 1000.0,
        "samples": stats["samples"], "errors": stats["errors"],
        "calibrated": imu.calibrated,
    }


def make_handler(imu, stop_event):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                body = PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/stream":
                self._stream()
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path == "/zero_yaw":
                imu.zero_yaw()
                self.send_response(204)
                self.end_headers()
            else:
                self.send_error(404)

        def _stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            period = 1.0 / STREAM_HZ
            try:
                while not stop_event.is_set():
                    data = json.dumps(sample_payload(imu))
                    self.wfile.write(f"data: {data}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(period)
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def main(argv=None):
    args = build_parser().parse_args(argv)

    imu = BNO085(address=args.address, bus=args.bus)
    if not imu.available:
        print("No IMU found -- check `i2cdetect -y 1` for 4a/4b.")
        return 1
    if not imu.calibrated:
        print("Note: no mounting calibration yet; angles are the sensor's own. "
              "Run qbi_imu_view --level with the robot standing flat.")
    imu.start()

    # Wait for the first real sample so zeroing the yaw uses it.
    deadline = time.monotonic() + 2.0
    while imu.stats["samples"] == 0 and time.monotonic() < deadline:
        time.sleep(0.02)
    if not args.no_zero_yaw:
        time.sleep(0.3)   # let the fusion settle a little first
        imu.zero_yaw()

    stop_event = threading.Event()
    httpd = ThreadingHTTPServer((args.host, args.port), make_handler(imu, stop_event))
    httpd.daemon_threads = True

    def shutdown(*_):
        stop_event.set()
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    print(f"IMU triad view: http://<this-pi>:{args.port}/   (Ctrl+C to stop)")
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()
        imu.stop()
    return 0


PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<title>QBi IMU triad</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  :root { color-scheme: dark; }
  body { margin:0; background:#111418; color:#d8dde3;
         font:14px/1.4 system-ui, sans-serif; display:flex; height:100vh; }
  #view { flex:1; position:relative; }
  canvas { width:100%; height:100%; display:block; cursor:grab; }
  aside { width:290px; padding:16px; background:#181c22; overflow:auto;
          border-left:1px solid #262c34; }
  h1 { font-size:16px; margin:0 0 12px; }
  .big { font:600 26px/1.1 ui-monospace, monospace; }
  .row { display:flex; justify-content:space-between; align-items:baseline;
         margin:6px 0; }
  .lbl { color:#8a94a0; }
  .mono { font-family:ui-monospace, monospace; }
  .x { color:#ff5a5a; } .y { color:#4fd67a; } .z { color:#5aa0ff; }
  .g { color:#f2c94c; }
  button, label.tog { background:#262c34; color:#d8dde3; border:1px solid #39414c;
           border-radius:6px; padding:6px 10px; cursor:pointer; font:inherit; }
  button:hover { background:#2f3640; }
  .hint { color:#8a94a0; font-size:12px; margin-top:14px; }
  .hint b { color:#d8dde3; font-weight:600; }
  #status { font-size:12px; }
  .bar { height:6px; background:#262c34; border-radius:3px; position:relative; margin:2px 0 8px; }
  .bar i { position:absolute; top:0; bottom:0; left:50%; background:#5aa0ff; border-radius:3px; }
  hr { border:0; border-top:1px solid #262c34; margin:12px 0; }
</style></head>
<body>
<div id="view"><canvas id="c"></canvas></div>
<aside>
  <h1>QBi IMU triad</h1>
  <div id="status" class="lbl">connecting...</div>
  <hr>
  <div class="row"><span class="lbl">roll <span class="x">(about X)</span></span><span class="big" id="roll">--</span></div>
  <div class="bar"><i id="rollbar"></i></div>
  <div class="row"><span class="lbl">pitch <span class="y">(about Y)</span></span><span class="big" id="pitch">--</span></div>
  <div class="bar"><i id="pitchbar"></i></div>
  <div class="row"><span class="lbl">yaw <span class="z">(about Z)</span></span><span class="big" id="yaw">--</span></div>
  <div class="bar"><i id="yawbar"></i></div>
  <hr>
  <div class="row"><span class="lbl g">accel m/s&sup2;</span><span class="mono" id="acc">--</span></div>
  <div class="row"><span class="lbl">|accel|</span><span class="mono" id="accn">--</span></div>
  <div class="row"><span class="lbl">gyro &deg;/s</span><span class="mono" id="gyr">--</span></div>
  <div class="row"><span class="lbl">mounting offset</span><span class="mono" id="off">--</span></div>
  <hr>
  <div class="row">
    <label class="tog"><input type="checkbox" id="raw"> raw (no --level offsets)</label>
  </div>
  <div class="row">
    <button id="zero">zero yaw</button>
    <button id="reset">reset view</button>
  </div>
  <div class="hint">
    Frame is REP-103: <b class="x">X forward</b>, <b class="y">Y left</b>, <b class="z">Z up</b>.<br>
    Expected: nose <b>down</b> &rarr; pitch <b>+</b>; left side <b>up</b> &rarr; roll <b>+</b>;
    turn <b>left</b> &rarr; yaw <b>+</b>.<br>
    The <b class="g">yellow</b> accel arrow should point straight up when the robot is still,
    whatever its tilt. If it leans, the attitude and accelerometer disagree.<br>
    Drag to orbit, wheel to zoom.
  </div>
</aside>
<script>
"use strict";
const cv = document.getElementById("c"), ctx = cv.getContext("2d");
const $ = id => document.getElementById(id);
const D2R = Math.PI / 180;
let st = null, lastMsg = 0, rate = 0, nMsgs = 0, rateT0 = performance.now();
const VIEW0 = { az: 215, el: 22, dist: 7.5 };
let view = { ...VIEW0 };

// ---- data ---------------------------------------------------------------
function connect() {
  const es = new EventSource("/stream");
  es.onmessage = e => { st = JSON.parse(e.data); lastMsg = performance.now(); nMsgs++; };
  es.onerror = () => { $("status").textContent = "disconnected -- retrying..."; };
}
connect();
$("zero").onclick = () => fetch("/zero_yaw", { method: "POST" });
$("reset").onclick = () => { view = { ...VIEW0 }; };

// ---- math ---------------------------------------------------------------
// R = Rz(yaw) * Ry(pitch) * Rx(roll): body -> world, ZYX like bno085.py.
function rotMat(r, p, y) {
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p),
        cy = Math.cos(y), sy = Math.sin(y);
  return [
    [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
    [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
    [-sp,   cp*sr,            cp*cr],
  ];
}
const mul = (R, v) => [R[0][0]*v[0]+R[0][1]*v[1]+R[0][2]*v[2],
                       R[1][0]*v[0]+R[1][1]*v[1]+R[1][2]*v[2],
                       R[2][0]*v[0]+R[2][1]*v[1]+R[2][2]*v[2]];
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];

// Camera on a sphere around the origin, looking at it. A viewer facing the
// robot's front sees its left (+y) on their right, so right = (-sin az, cos az, 0).
function camera() {
  const az = view.az * D2R, el = view.el * D2R;
  const d = [Math.cos(el)*Math.cos(az), Math.cos(el)*Math.sin(az), Math.sin(el)];
  const right = [-Math.sin(az), Math.cos(az), 0];
  const up = [-Math.sin(el)*Math.cos(az), -Math.sin(el)*Math.sin(az), Math.cos(el)];
  return { d, right, up };
}
let cam, W, H, F;
function proj(p) {
  const depth = dot(p, cam.d);              // toward the viewer = positive
  const s = F / (view.dist - depth);
  return [W/2 + dot(p, cam.right) * s, H/2 - dot(p, cam.up) * s, depth];
}

// ---- drawing ------------------------------------------------------------
function line(a, b, color, width, dash) {
  const A = proj(a), B = proj(b);
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash || []);
  ctx.beginPath(); ctx.moveTo(A[0], A[1]); ctx.lineTo(B[0], B[1]); ctx.stroke();
  ctx.setLineDash([]);
}
function arrow(from, vec, color, width, label) {
  const to = [from[0]+vec[0], from[1]+vec[1], from[2]+vec[2]];
  const A = proj(from), B = proj(to);
  const dx = B[0]-A[0], dy = B[1]-A[1], L = Math.hypot(dx, dy);
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width;
  ctx.beginPath(); ctx.moveTo(A[0], A[1]); ctx.lineTo(B[0], B[1]); ctx.stroke();
  if (L > 4) {
    const ux = dx/L, uy = dy/L, h = Math.min(16, L*0.35), w = h*0.5;
    ctx.beginPath(); ctx.moveTo(B[0], B[1]);
    ctx.lineTo(B[0]-ux*h-uy*w, B[1]-uy*h+ux*w);
    ctx.lineTo(B[0]-ux*h+uy*w, B[1]-uy*h-ux*w);
    ctx.closePath(); ctx.fill();
  }
  if (label) {
    const ex = L > 0 ? dx/L : 0, ey = L > 0 ? dy/L : 0;
    ctx.font = "600 14px system-ui, sans-serif";
    ctx.fillText(label, B[0] + ex*10 - 6, B[1] + ey*10 + 5);
  }
}

// Body box in body coordinates: length 2.4 (x), width 1.3 (y), height 0.5 (z).
const BL = 1.2, BW = 0.65, BH = 0.25;
const corners = [];
for (const x of [-BL, BL]) for (const y of [-BW, BW]) for (const z of [-BH, BH]) corners.push([x, y, z]);
const idx = (x, y, z) => (x > 0 ? 4 : 0) + (y > 0 ? 2 : 0) + (z > 0 ? 1 : 0);
const faces = [
  { v: [idx(1,-1,-1), idx(1,1,-1), idx(1,1,1), idx(1,-1,1)], fill: "rgba(255,90,90,0.55)", name: "front" },
  { v: [idx(-1,-1,-1), idx(-1,-1,1), idx(-1,1,1), idx(-1,1,-1)], fill: "rgba(120,130,145,0.35)" },
  { v: [idx(-1,1,-1), idx(-1,1,1), idx(1,1,1), idx(1,1,-1)], fill: "rgba(79,214,122,0.30)", name: "left" },
  { v: [idx(-1,-1,-1), idx(1,-1,-1), idx(1,-1,1), idx(-1,-1,1)], fill: "rgba(120,130,145,0.30)" },
  { v: [idx(-1,-1,1), idx(1,-1,1), idx(1,1,1), idx(-1,1,1)], fill: "rgba(90,160,255,0.28)", name: "top" },
  { v: [idx(-1,-1,-1), idx(-1,1,-1), idx(1,1,-1), idx(1,-1,-1)], fill: "rgba(120,130,145,0.25)" },
];
const LEGS = [[BL*0.8, BW], [BL*0.8, -BW], [-BL*0.8, BW], [-BL*0.8, -BW]];
const GROUND = -1.25;

function draw() {
  const dpr = window.devicePixelRatio || 1;
  const rect = cv.getBoundingClientRect();
  if (cv.width !== rect.width*dpr || cv.height !== rect.height*dpr) {
    cv.width = rect.width*dpr; cv.height = rect.height*dpr;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  W = rect.width; H = rect.height; F = Math.min(W, H) * 1.1;
  cam = camera();
  ctx.clearRect(0, 0, W, H);

  // Ground grid and world axes.
  for (let i = -4; i <= 4; i++) {
    line([i*0.5, -2, GROUND], [i*0.5, 2, GROUND], "#232a33", 1);
    line([-2, i*0.5, GROUND], [2, i*0.5, GROUND], "#232a33", 1);
  }
  line([0,0,GROUND], [2.4,0,GROUND], "rgba(255,90,90,0.35)", 1.5, [6,5]);
  line([0,0,GROUND], [0,2.4,GROUND], "rgba(79,214,122,0.35)", 1.5, [6,5]);
  ctx.font = "12px system-ui"; ctx.fillStyle = "#5a6470";
  let p = proj([2.55,0,GROUND]); ctx.fillText("world +x", p[0], p[1]);
  p = proj([0,2.55,GROUND]); ctx.fillText("world +y", p[0], p[1]);

  if (!st) { requestAnimationFrame(draw); return; }

  const raw = $("raw").checked;
  const r = st.roll + (raw ? st.roll_off : 0);
  const pt = st.pitch + (raw ? st.pitch_off : 0);
  const y = st.yaw;
  const R = rotMat(r*D2R, pt*D2R, y*D2R);
  const wc = corners.map(c => mul(R, c));

  // Heading: body X flattened onto the ground.
  const fx = mul(R, [1,0,0]), hl = Math.hypot(fx[0], fx[1]);
  if (hl > 1e-3) arrow([0,0,GROUND], [fx[0]/hl*1.6, fx[1]/hl*1.6, 0], "rgba(255,90,90,0.6)", 2, "heading");

  // Shadow of the box on the ground.
  const shadowIdx = [idx(-1,-1,-1), idx(1,-1,-1), idx(1,1,-1), idx(-1,1,-1)];
  ctx.fillStyle = "rgba(0,0,0,0.35)"; ctx.beginPath();
  shadowIdx.forEach((k, i) => { const q = proj([wc[k][0], wc[k][1], GROUND]); i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
  ctx.closePath(); ctx.fill();

  // Legs (hip straight down in body frame).
  for (const [lx, ly] of LEGS) line(mul(R, [lx, ly, -BH]), mul(R, [lx, ly, -BH-0.75]), "#6b7684", 4);

  // Faces back-to-front.
  const order = faces.map(f => ({ f, depth: f.v.reduce((s, k) => s + dot(wc[k], cam.d), 0) / 4 }))
                     .sort((a, b) => a.depth - b.depth);
  for (const { f } of order) {
    ctx.fillStyle = f.fill; ctx.strokeStyle = "rgba(220,225,230,0.55)"; ctx.lineWidth = 1.2;
    ctx.beginPath();
    f.v.forEach((k, i) => { const q = proj(wc[k]); i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
    ctx.closePath(); ctx.fill(); ctx.stroke();
  }

  // Body triad.
  arrow([0,0,0], mul(R, [2.0,0,0]), "#ff5a5a", 4, "X fwd");
  arrow([0,0,0], mul(R, [0,1.5,0]), "#4fd67a", 4, "Y left");
  arrow([0,0,0], mul(R, [0,0,1.5]), "#5aa0ff", 4, "Z up");

  // Measured acceleration rotated into the world (1 g = 1.5 units).
  const a = mul(R, st.accel).map(v => v / 9.81 * 1.5);
  arrow([0,0,0], a, "#f2c94c", 2.5, "accel");

  // Panel.
  const fmt = v => (v >= 0 ? "+" : "") + v.toFixed(1) + "°";
  $("roll").textContent = fmt(r); $("pitch").textContent = fmt(pt); $("yaw").textContent = fmt(y);
  const bar = (el, v, span) => { const f = Math.max(-1, Math.min(1, v/span));
    el.style.left = (f < 0 ? 50 + f*50 : 50) + "%"; el.style.width = Math.abs(f)*50 + "%"; };
  bar($("rollbar"), r, 45); bar($("pitchbar"), pt, 45); bar($("yawbar"), y, 180);
  $("acc").innerHTML = st.accel.map(v => v.toFixed(2)).join(" ");
  $("accn").textContent = Math.hypot(...st.accel).toFixed(2);
  $("gyr").textContent = st.gyro_dps.map(v => v.toFixed(1)).join(" ");
  $("off").textContent = st.calibrated
      ? `roll ${st.roll_off.toFixed(2)}  pitch ${st.pitch_off.toFixed(2)}` : "not calibrated";

  const now = performance.now();
  if (now - rateT0 > 1000) { rate = nMsgs * 1000 / (now - rateT0); nMsgs = 0; rateT0 = now; }
  const stale = now - lastMsg > 1000;
  $("status").innerHTML = stale ? "<span style='color:#ff5a5a'>no data for " +
      ((now-lastMsg)/1000).toFixed(1) + " s</span>"
    : `live &middot; ${rate.toFixed(0)} Hz &middot; ${st.samples} samples, ${st.errors} errors` +
      (raw ? " &middot; <b>RAW</b>" : "");

  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);

// ---- orbit --------------------------------------------------------------
let drag = null;
cv.addEventListener("pointerdown", e => { drag = { x: e.clientX, y: e.clientY, az: view.az, el: view.el };
  cv.setPointerCapture(e.pointerId); cv.style.cursor = "grabbing"; });
cv.addEventListener("pointermove", e => { if (!drag) return;
  view.az = drag.az - (e.clientX - drag.x) * 0.4;
  view.el = Math.max(-80, Math.min(85, drag.el + (e.clientY - drag.y) * 0.3)); });
cv.addEventListener("pointerup", () => { drag = null; cv.style.cursor = "grab"; });
cv.addEventListener("wheel", e => { e.preventDefault();
  view.dist = Math.max(4, Math.min(20, view.dist * (1 + Math.sign(e.deltaY) * 0.08))); }, { passive: false });
</script>
</body></html>
"""


if __name__ == "__main__":
    sys.exit(main())
