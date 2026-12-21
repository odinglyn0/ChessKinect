from dataclasses import dataclass
from multiprocessing import get_context
from multiprocessing.connection import wait
from signal import SIGINT, SIG_IGN, signal
from threading import Condition, Event, Thread
from time import monotonic

from kinect import DRIVER_PATH, UsbCamera

STREAMS = {"dual": ("rgb", "depth"), "rgb": ("rgb",), "ir": ("ir",)}
LIVE = {"dual": "dual", "rgb": "rgb", "ir": "ir", "pair": "ir", "pair-rgb": "rgb"}
HELD = {"pair": "rgb", "pair-rgb": "ir"}
TARGETS = (None, *STREAMS)
STALL_SECONDS = 6


@dataclass(frozen=True)
class Frame:
    mode: str
    received_ns: int
    pixels: bytes


class Kinect:
    def __init__(self):
        if not DRIVER_PATH.is_file():
            raise OSError("Build the capture library with python3 build_driver.py")
        self.process_context = get_context("spawn")
        self.condition = Condition()
        self.stopped = Event()
        self.view = "dual"
        self.target = self.process_context.Value("i", TARGETS.index(self.view))
        self.frames = {}
        self.revision = 0
        self.status = "Connecting to Kinect"
        self.worker = Thread(target=self.capture, name="kinect", daemon=True)

    def publish(self):
        self.revision += 1
        self.condition.notify_all()

    def set_target(self):
        held = HELD.get(self.view)
        target = held if held and held not in self.frames else LIVE[self.view]
        self.target.value = TARGETS.index(target)

    def select(self, view):
        with self.condition:
            if self.view == view:
                return
            held = HELD.get(view)
            self.frames = {held: self.frames[held]} if held in self.frames else {}
            self.view = view
            self.status = "Switching cameras"
            self.set_target()
            self.publish()

    def subscribe(self, view):
        revision = -1
        seen = {}
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.revision != revision)
                if self.stopped.is_set():
                    return
                if self.view != view:
                    break
                revision = self.revision
                status = self.status
                frames = self.frames.copy()
            if not frames:
                yield "status", 0, status.encode()
            for mode, frame in frames.items():
                if seen.get(mode) is frame:
                    continue
                kind = f"held-{mode}" if mode == HELD.get(view) else mode
                yield kind, frame.received_ns, frame.pixels
            seen = frames
        yield "changed", 0, b""

    def close(self):
        self.stopped.set()
        with self.condition:
            self.target.value = 0
            self.publish()
        self.worker.join(timeout=3)

    def capture(self):
        while not self.stopped.is_set():
            try:
                self.capture_attempt()
            except (EOFError, OSError, RuntimeError) as error:
                if self.stopped.is_set():
                    return
                with self.condition:
                    self.frames.clear()
                    self.status = (
                        str(error) or "Camera connection interrupted. Reconnecting…"
                    )
                    self.set_target()
                    self.publish()
                self.stopped.wait(1)

    def capture_attempt(self):
        source, sink = self.process_context.Pipe(duplex=False)
        process = self.process_context.Process(
            target=capture_device, args=(sink, self.target), daemon=True
        )
        process.start()
        sink.close()
        active = None
        try:
            while not self.stopped.is_set():
                target = TARGETS[self.target.value]
                if not target:
                    return
                if target != active:
                    active = target
                    deadlines = {
                        mode: monotonic() + STALL_SECONDS for mode in STREAMS[active]
                    }
                remaining = min(deadlines.values()) - monotonic()
                if remaining <= 0 or not wait([source], timeout=remaining):
                    raise RuntimeError("Kinect stopped responding. Reconnecting…")
                message = source.recv()
                if isinstance(message, str):
                    raise RuntimeError(message)
                capture, mode, received_ns = message
                pixels = source.recv_bytes()
                if capture == active:
                    deadlines[mode] = monotonic() + STALL_SECONDS
                with self.condition:
                    if capture != TARGETS[self.target.value]:
                        continue
                    self.frames[mode] = Frame(mode, received_ns, pixels)
                    if mode == HELD.get(self.view):
                        self.set_target()
                    self.publish()
        finally:
            source.close()
            process.join(timeout=0.4)
            if process.is_alive():
                process.terminate()
                process.join(timeout=0.5)
            if process.is_alive():
                process.kill()
                process.join()
            process.close()


def capture_device(sink, target):
    signal(SIGINT, SIG_IGN)
    try:
        with UsbCamera() as camera:
            active = None
            while requested := TARGETS[target.value]:
                if requested != active:
                    camera.configure(STREAMS[requested][0], requested == "dual")
                    active = requested
                mode, _, _, pixels, received_ns = camera.receive()
                sink.send((active, mode, received_ns))
                sink.send_bytes(pixels)
    except (EOFError, BrokenPipeError):
        pass
    except (OSError, RuntimeError) as error:
        try:
            sink.send(str(error))
        except OSError:
            pass
    finally:
        sink.close()
