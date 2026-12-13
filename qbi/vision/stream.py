"""Minimal MJPEG-over-HTTP server for watching frames from another machine.

The Pi is normally headless over SSH, so cv2.imshow has nowhere to draw.
This serves whatever frame was last published to any browser on the LAN.

Uses only the standard library -- no Flask -- so viewing a camera feed never
pulls a web framework into the robot's dependency set.
"""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

DEFAULT_PORT = 8080
BOUNDARY = "qbiframe"
# Channel name used when a caller doesn't ask for one -- keeps the
# single-image API unchanged for the camera and behaviour streams.
DEFAULT_CHANNEL = "view"


class MJPEGServer:
    """Serves the most recently published frame as an MJPEG stream.

        server = MJPEGServer()
        server.start()
        server.publish(frame)   # call as often as you like
        server.stop()
    """

    def __init__(self, port=DEFAULT_PORT, title="QBi", quality=80,
                 host="0.0.0.0", channels=None):
        self.port = port
        self.host = host
        self.title = title
        self.quality = quality
        # Named panels shown side by side on the index page, each its own
        # independent stream. None keeps the original single-image behaviour;
        # the servo-effort plots use one channel per leg so the browser shows
        # four separate views rather than one stitched image.
        self.channels = list(channels) if channels else [DEFAULT_CHANNEL]

        self._jpeg = {name: None for name in self.channels}
        self._frame_id = {name: 0 for name in self.channels}
        self._lock = threading.Condition()
        self._httpd = None
        self._thread = None
        self._clients = 0

    # -- publishing --------------------------------------------------------

    def publish(self, frame, channel=DEFAULT_CHANNEL):
        """Make `frame` the current image for `channel`. Encoding is skipped
        when nobody is watching, so an unattended run costs nothing."""
        if self._clients == 0 or channel not in self._jpeg:
            return
        ok, buf = cv2.imencode(".jpg", frame,
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if not ok:
            return
        with self._lock:
            self._jpeg[channel] = buf.tobytes()
            self._frame_id[channel] += 1
            self._lock.notify_all()

    def _wait_for_frame(self, channel, last_id, timeout=5.0):
        with self._lock:
            if self._frame_id.get(channel, 0) == last_id:
                self._lock.wait(timeout)
            return self._jpeg.get(channel), self._frame_id.get(channel, 0)

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    self._serve_page()
                elif path.endswith("/stream.mjpg"):
                    name = path[1:-len("/stream.mjpg")] or DEFAULT_CHANNEL
                    if name in server._jpeg:
                        self._serve_stream(name)
                    else:
                        self.send_error(404)
                else:
                    self.send_error(404)

            def _serve_page(self):
                panels = "\n".join(
                    f'<figure><figcaption>{name}</figcaption>'
                    f'<img src="/{name}/stream.mjpg" alt="{name}"></figure>'
                    for name in server.channels)
                body = _PAGE.format(title=server.title, panels=panels).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _serve_stream(self, channel=DEFAULT_CHANNEL):
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type",
                                 f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.end_headers()

                server._clients += 1
                last_id = -1
                try:
                    while True:
                        jpeg, last_id = server._wait_for_frame(channel, last_id)
                        if jpeg is None:
                            time.sleep(0.05)
                            continue
                        self.wfile.write(f"--{BOUNDARY}\r\n".encode())
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Content-Length", str(len(jpeg)))
                        self.end_headers()
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass  # viewer closed the tab
                finally:
                    server._clients -= 1

            def log_message(self, *args):
                pass  # keep the console clean for robot output

        self._httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        self._httpd.daemon_threads = True
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        if self._httpd:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, tb):
        self.stop()
        return False

    @property
    def viewers(self):
        return self._clients


_PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>{title}</title>
<style>
  body {{ margin:0; background:#111; color:#eee;
         font:14px system-ui,sans-serif; text-align:center; }}
  h1 {{ font-size:15px; font-weight:500; padding:10px; margin:0; opacity:.7; }}
  main {{ display:flex; flex-wrap:wrap; justify-content:center; gap:6px; }}
  figure {{ margin:0; }}
  figcaption {{ font-size:12px; opacity:.6; padding:2px; }}
  img {{ max-width:100%; height:auto; }}
</style></head>
<body><h1>{title}</h1><main>
{panels}
</main></body></html>
"""
