import argparse
import json
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from signal import SIGTERM, signal
from struct import Struct
from urllib.parse import parse_qs, urlsplit

from camera import VIEWS, Kinect

DIST = Path(__file__).resolve().parent / "dist"
HEADER = Struct("<B3xIQ")
KINDS = {
    "status": 0,
    "rgb": 1,
    "depth": 2,
    "ir": 3,
    "changed": 4,
}


class ViewerHandler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIST, **kwargs)

    def send_json(self, status, data):
        body = json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.headers.get("Host") != self.server.authority:
            self.send_error(403)
            return
        url = urlsplit(self.path)
        if url.path == "/api/views":
            self.send_json(200, VIEWS)
            return
        if url.path != "/api/stream-v2":
            super().do_GET()
            return
        self.send_stream(url, select=False)

    def do_POST(self):
        if (
            self.headers.get("Host") != self.server.authority
            or self.headers.get("Origin") != f"http://{self.server.authority}"
        ):
            self.send_error(403)
            return
        url = urlsplit(self.path)
        if url.path != "/api/stream-v2":
            self.send_response(410)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        self.send_stream(url, select=True)

    def send_stream(self, url, select):
        view = parse_qs(url.query).get("view", [None])[0]
        if view not in VIEWS:
            self.send_error(400)
            return
        if VIEWS[view]["reason"]:
            self.send_json(422, VIEWS[view])
            return
        if select:
            self.server.camera.select(view)
        if view != self.server.camera.view:
            self.send_error(409)
            return
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Cache-Control", "no-store, no-transform")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Connection", "close")
        self.end_headers()
        try:
            for kind, received_ns, data in self.server.camera.subscribe(view):
                self.wfile.write(HEADER.pack(KINDS[kind], len(data), received_ns))
                if data:
                    self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            return

    def log_request(self, code="-", size="-"):
        if str(code) not in {"200", "304", "410"}:
            super().log_request(code, size)


def stop_server(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="Preview Xbox 360 Kinect cameras")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    if not (DIST / "index.html").is_file():
        parser.exit(1, "Build the viewer first with npm ci && npm run build\n")
    try:
        camera = Kinect()
    except (OSError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    with ThreadingHTTPServer(("127.0.0.1", args.port), ViewerHandler) as server:
        server.camera = camera
        signal(SIGTERM, stop_server)
        server.authority = f"127.0.0.1:{server.server_port}"
        camera.worker.start()
        print(f"Kinect viewer: http://{server.authority}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            camera.close()


if __name__ == "__main__":
    main()
