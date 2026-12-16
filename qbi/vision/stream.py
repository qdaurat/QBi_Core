"""Minimal MJPEG-over-HTTP server for watching frames from another machine.

The Pi runs headless over SSH, so cv2.imshow has nowhere to draw; this
serves the last published frame to any browser on the LAN. Standard library
only, so a camera view never pulls a web framework onto the robot.
"""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

BOUNDARY = "qbiframe"
JPEG_QUALITY = 80


class MJPEGServer:
    """Serves the most recently published frame as an MJPEG stream.

        server = MJPEGServer(port=8080, title="QBi")
        server.start()
        server.publish(frame)   # as often as you like
        server.stop()
    """

    def __init__(self, port=8080, title="QBi"):
        self.port = port
        self.title = title
        self._jpeg = None
        self._frame_id = 0
        self._lock = threading.Condition()
        self._httpd = None
        self._thread = None
        self._clients = 0

    def publish(self, frame):
        """Make `frame` the current image. Skips the JPEG encode when nobody
        is watching, so an unattended run costs nothing."""
        if self._clients == 0:
            return
        ok, buf = cv2.imencode(".jpg", frame,
                               [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
        if not ok:
            return
        with self._lock:
            self._jpeg = buf.tobytes()
            self._frame_id += 1
            self._lock.notify_all()

    def _wait_for_frame(self, last_id, timeout=5.0):
        with self._lock:
            if self._frame_id == last_id:
                self._lock.wait(timeout)
            return self._jpeg, self._frame_id

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    self._serve_page()
                elif path.endswith("/stream.mjpg"):    # also /view/stream.mjpg
                    self._serve_stream()
                else:
                    self.send_error(404)

            def _serve_page(self):
                body = _PAGE.format(title=server.title).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _serve_stream(self):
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
                        jpeg, last_id = server._wait_for_frame(last_id)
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
                pass  # keep the console for robot output

        self._httpd = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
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


_PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>{title}</title>
<style>
  body {{ margin:0; background:#111; color:#eee;
         font:14px system-ui,sans-serif; text-align:center; }}
  h1 {{ font-size:15px; font-weight:500; padding:10px; margin:0; opacity:.7; }}
  img {{ max-width:100%; height:auto; }}
</style></head>
<body><h1>{title}</h1>
<img src="/stream.mjpg" alt="{title}">
</body></html>
"""
