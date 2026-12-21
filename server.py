import argparse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from signal import SIGTERM, signal
from time import monotonic_ns
from urllib.parse import parse_qs, quote, urlsplit

from camera import Kinect, VIDEO_FORMATS

DIST = Path(__file__).resolve().parent / "dist"


class ViewerHandler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIST, **kwargs)

    def do_GET(self):
        if self.headers.get("Host") != self.server.authority:
            self.send_error(403)
            return
        url = urlsplit(self.path)
        if url.path != "/api/frame":
            super().do_GET()
            return
        try:
            after = int(parse_qs(url.query).get("after", ["0"])[0])
        except ValueError:
            self.send_error(400)
            return
        frame, status = self.server.camera.read(after)
        if frame is None:
            self.respond(204, {"X-Camera-Status": quote(status)})
            return
        self.respond(
            200,
            {
                "Content-Type": "application/octet-stream",
                "X-Camera-Mode": frame.mode,
                "X-Frame-Sequence": str(frame.sequence),
                "X-Frame-Width": str(frame.width),
                "X-Frame-Height": str(frame.height),
            },
            frame.pixels,
        )

    def do_POST(self):
        if (
            self.headers.get("Host") != self.server.authority
            or self.headers.get("Origin") != f"http://{self.server.authority}"
        ):
            self.send_error(403)
            return
        mode = self.path.removeprefix("/api/mode/")
        if self.path != f"/api/mode/{mode}" or mode not in VIDEO_FORMATS:
            self.send_error(404)
            return
        self.server.camera.select(mode)
        self.respond(204)

    def respond(self, code, headers=None, body=b""):
        self.send_response(code)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Capture-Instance", self.server.capture_instance)
        for name, value in (headers or {}).items():
            self.send_header(name, value)
        if code != 204:
            self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body:
            self.wfile.write(body)

    def log_request(self, code="-", size="-"):
        if str(code) not in {"200", "204", "304"}:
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
        parser.exit(1, f"Install libfreenect with brew install libfreenect ({error})\n")
    with ThreadingHTTPServer(("127.0.0.1", args.port), ViewerHandler) as server:
        server.camera = camera
        server.capture_instance = str(monotonic_ns())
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
