#!/usr/bin/env python3
"""Leg poser: pick a leg pose in the browser, check it, then EXECUTE it.

    python3 qbi_hq/qbi_leg_poser.py                        # simulated servos
    python3 qbi_hq/qbi_leg_poser.py --hardware --legs FL   # the real FL leg

then open  http://<pi>:8083  (e.g. http://10.1.10.208:8083) on your laptop.

Nothing moves while you plan: drag the foot, click a preset or nudge a
joint, and the page shows the leg as it is (grey) and as planned (blue),
with each joint's angle against its range. EXECUTE moves the leg's three
joints together over "move time"; a plan with any joint out of range cannot
be executed. RELAX turns torque off (the leg drops). Ctrl-C in the terminal
stops the server and relaxes every servo.

Foot dragging and the presets switch on per leg only when its calibration
puts zero where the IK expects it (knee straight, thigh straight down);
until then the page works in joints-only mode and says why.

Without --hardware it runs on a simulated bus, so the page can be tried with
the robot off. Ranges come from qbi_hq/leg_calibration/<LEG>.json minus
--margin (default 5 deg), exactly as in qbi_jog_joint.py. Saved poses go to
qbi_hq/poses.json.

No login: anyone on the network who can reach the port can move the leg.
"""

import argparse
import json
import socket
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import qbi_robot_parameters as params  # noqa: E402
from qbi_hq.pose_session import PoseSession, SimDriver  # noqa: E402
from qbi_hq.qbi_jog_joint import load_limits  # noqa: E402

HERE = Path(__file__).resolve().parent
PAGE = HERE / "leg_poser.html"
DEFAULT_PORT = 8083


def make_handler(session):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):      # keep the terminal quiet
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._send(200, session.state())
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self):
            try:
                length = int(self.headers.get("Content-Length", 0))
                req = json.loads(self.rfile.read(length) or b"{}")
                self._send(200, self._route(req))
            except (ValueError, KeyError, TypeError, IndexError) as exc:
                self._send(400, {"ok": False, "error": f"bad request: {exc}"})

        def _route(self, req):
            leg = req.get("leg")
            if self.path == "/api/plan":
                if req.get("foot") is not None:
                    return session.plan_from_foot(leg, req["foot"])
                return session.plan_from_joints(leg, req["joints"])
            if self.path == "/api/execute":
                if req.get("plans") is not None:       # several legs at once
                    return session.execute_many(
                        {int(k): v for k, v in req["plans"].items()},
                        req.get("seconds", 1.5))
                return session.execute(leg, req["joints"], req.get("seconds", 1.5))
            if self.path == "/api/relax":
                return session.relax()
            if self.path == "/api/resume":
                return session.resume()
            if self.path == "/api/pose/save":
                return session.save_pose(req["name"], leg, req["joints"])
            if self.path == "/api/pose/delete":
                return session.delete_pose(req["name"])
            raise KeyError(self.path)

    return Handler


def local_addresses():
    addrs = set()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))     # no packet is sent
            addrs.add(s.getsockname()[0])
    except OSError:
        pass
    return sorted(addrs) or ["<this machine>"]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (default: simulated)")
    p.add_argument("--legs", nargs="+", choices=params.LEG_NAMES,
                   default=list(params.LEG_NAMES),
                   help="only power these legs (default: all that answer)")
    p.add_argument("--margin", type=float, default=5.0,
                   help="stay this many degrees inside each measured stop (default 5)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--poses", default=str(HERE / "poses.json"))
    p.add_argument("--serial-port", default=params.SERIAL_PORT)
    args = p.parse_args(argv)

    limits = load_limits(args.margin)

    def serve(driver):
        session = PoseSession(driver, limits, args.legs, args.poses, args.hardware)
        if not session.jog.active:
            print("Nothing to pose: no servo on the chosen legs answered.")
            return 1
        session.jog.write()                    # hold the powered joints where they are
        silent = [params.JOINT_NAMES[i] for i in range(12) if not session.jog.answered[i]]
        if silent:
            print("No reply (left limp): " + ", ".join(silent))
        session.start_polling()
        server = ThreadingHTTPServer((args.host, args.port), make_handler(session))
        mode = "REAL servos" if args.hardware else "SIMULATED servos (add --hardware for real)"
        print(f"Leg poser on {mode}.")
        for a in local_addresses():
            print(f"  open  http://{a}:{args.port}")
        print("Ctrl-C to stop" + (" (relaxes every servo: the robot drops)."
                                  if args.hardware else "."))
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            session.stop()
            server.server_close()
        return 0

    if not args.hardware:
        return serve(SimDriver(limits))
    from qbi_hardware.servo_driver import ServoDriver
    with ServoDriver(port=args.serial_port) as driver:
        rc = serve(driver)
        print("Relaxing all servos (the robot drops).")
    return rc


if __name__ == "__main__":
    sys.exit(main())
