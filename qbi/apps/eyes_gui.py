#!/usr/bin/env python3
"""Browser page to try the eyes: every mood, every gesture, and a pad to
make them look anywhere.

    python3 -m qbi.apps.eyes_gui            # then open http://<pi>:8084
    python3 -m qbi.apps.eyes_gui --port 8090
    python3 -m qbi.apps.eyes_gui --no-start # only talk to eyes already running

It sends the same one-line commands any behavior sends (qbi.eyes.EyesClient),
so what works here works from code. If no eyes are running it starts
`python3 -m qbi.apps.eyes` itself, and stops it again on exit (the
panels then switch off). Eyes that were already running are left alone.

The look pad is drawn as you FACE the robot: right on the pad = your right
= the robot's LEFT = +x, the eyes' own convention. No login: anyone who can
reach the port can change the eyes (nothing here can move the robot).
"""

import argparse
import json
import math
import socket
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from qbi.eyes.command_link import EyesClient, eyes_running, start_eyes, stop_eyes
from qbi.eyes.gestures import GESTURES
from qbi.eyes.moods import MOODS

DEFAULT_PORT = 8084


def command_for(request):
    """The eyes command for one request from the page, or None if it is
    not one the eyes understand. request: {"mood": name} | {"gesture": name}
    | {"look": [x, y]} | {"center": true}."""
    if not isinstance(request, dict):
        return None
    if request.get("mood") in MOODS:
        return request["mood"]
    if request.get("gesture") in GESTURES:
        return request["gesture"]
    if request.get("center"):
        return "center"
    look = request.get("look")
    if isinstance(look, (list, tuple)) and len(look) == 2:
        try:
            x, y = (float(v) for v in look)
        except (TypeError, ValueError):
            return None
        if math.isfinite(x) and math.isfinite(y):   # min/max would hide a NaN
            x, y = (max(-1.0, min(1.0, v)) for v in (x, y))
            return f"look {x:.2f} {y:.2f}"
    return None


PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>QBi eyes</title>
<style>
 body{font-family:system-ui,sans-serif;margin:16px;background:#111;color:#eee;max-width:720px}
 h2{font-size:15px;margin:18px 0 8px;color:#aaa;text-transform:uppercase;letter-spacing:.05em}
 button{font-size:15px;padding:10px 14px;margin:4px;border-radius:8px;border:1px solid #444;
        background:#222;color:#eee;cursor:pointer}
 button:hover{background:#333} button.on{background:#2b5;border-color:#2b5;color:#000}
 #pad{width:300px;height:200px;background:#1b1b1b;border:1px solid #444;border-radius:8px;
      position:relative;touch-action:none;cursor:crosshair}
 #dot{width:18px;height:18px;border-radius:50%;background:#eee;position:absolute;
      transform:translate(-50%,-50%);left:50%;top:50%;pointer-events:none}
 .lbl{position:absolute;font-size:11px;color:#777} #status{font-size:13px;color:#aaa;margin-top:10px}
 .bad{color:#f66!important}
</style></head><body>
<h1 style="font-size:20px">QBi eyes</h1>
<h2>Mood (stays until changed)</h2><div id="moods"></div>
<h2>Gesture (plays once)</h2><div id="gestures"></div>
<h2>Look (drag; drawn as you face the robot)</h2>
<div id="pad"><div id="dot"></div>
 <span class="lbl" style="left:6px;top:90px">your left<br>(robot's right)</span>
 <span class="lbl" style="right:6px;top:90px;text-align:right">your right<br>(robot's left)</span>
 <span class="lbl" style="left:135px;top:4px">up</span><span class="lbl" style="left:128px;bottom:4px">down</span>
</div>
<button id="center">center</button>
<div id="status">ready</div>
<script>
const MOODS = %MOODS%, GESTURES = %GESTURES%;
const st = document.getElementById("status");
async function send(req, label){
  try{
    const r = await fetch("/api/cmd",{method:"POST",body:JSON.stringify(req)});
    const j = await r.json();
    st.textContent = j.ok ? "sent: " + j.command : "not sent: " + j.error;
    st.className = j.ok ? "" : "bad";
    return j.ok;
  }catch(e){ st.textContent = "no answer from the robot"; st.className="bad"; return false; }
}
function buttons(id, names, key){
  const box = document.getElementById(id);
  for(const n of names){
    const b = document.createElement("button"); b.textContent = n.replace(/_/g," ");
    b.onclick = async () => {
      const ok = await send({[key]: n});
      if(ok && key==="mood"){ for(const o of box.children) o.classList.remove("on"); b.classList.add("on"); }
    };
    box.appendChild(b);
  }
}
buttons("moods", MOODS, "mood"); buttons("gestures", GESTURES, "gesture");
const pad = document.getElementById("pad"), dot = document.getElementById("dot");
let dragging = false, last = 0, pending = null;
function aim(ev){
  const r = pad.getBoundingClientRect();
  const fx = Math.min(1, Math.max(0, (ev.clientX - r.left) / r.width));
  const fy = Math.min(1, Math.max(0, (ev.clientY - r.top) / r.height));
  dot.style.left = (fx*100) + "%"; dot.style.top = (fy*100) + "%";
  pending = [ +(2*fx-1).toFixed(2), +(1-2*fy).toFixed(2) ];
  const now = Date.now();
  if(now - last > 80){ last = now; send({look: pending}); pending = null; }
}
pad.onpointerdown = e => { dragging = true; pad.setPointerCapture(e.pointerId); aim(e); };
pad.onpointermove = e => { if(dragging) aim(e); };
pad.onpointerup = e => { dragging = false; if(pending) send({look: pending}); };
document.getElementById("center").onclick = () => {
  dot.style.left = "50%"; dot.style.top = "50%"; send({center: true}); };
</script></body></html>"""


def page():
    return (PAGE.replace("%MOODS%", json.dumps(list(MOODS)))
                .replace("%GESTURES%", json.dumps(list(GESTURES))))


def make_handler(client):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _reply(self, code, body, kind="application/json"):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._reply(200, page(), "text/html; charset=utf-8")
            else:
                self._reply(404, '{"error": "not found"}')

        def do_POST(self):
            if self.path != "/api/cmd":
                return self._reply(404, '{"error": "not found"}')
            try:
                n = int(self.headers.get("Content-Length", 0))
                request = json.loads(self.rfile.read(min(n, 4096)) or b"null")
            except (ValueError, json.JSONDecodeError):
                request = None
            line = command_for(request)
            if line is None:
                out = {"ok": False, "error": "not an eyes command"}
            elif client.send(line):
                out = {"ok": True, "command": line}
            else:
                out = {"ok": False, "error": "the eyes are not running"}
            self._reply(200, json.dumps(out))
    return Handler


def build_parser():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--no-start", action="store_true",
                   help="do not start the eyes if none are running")
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    eyes = None
    if not eyes_running():
        if args.no_start:
            print("No eyes running; the page will say so until they are "
                  "(python3 -m qbi.apps.eyes).")
        else:
            print("Starting the eyes: python3 -m qbi.apps.eyes")
            eyes = start_eyes()
            if eyes is None:
                print("The eyes did not start (see above); the page will "
                      "say they are not running.")
    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(EyesClient()))
    print(f"Eyes page: http://{socket.gethostname()}.local:{args.port}  "
          f"(or http://<robot ip>:{args.port})  -- Ctrl+C to stop")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        stop_eyes(eyes)                         # only eyes we started
    return 0


if __name__ == "__main__":
    sys.exit(main())
