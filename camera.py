import ctypes as C
from dataclasses import dataclass
from multiprocessing import get_context
from pathlib import Path
from signal import SIGINT, SIG_IGN, signal
import shutil
import subprocess
from threading import Condition, Event, Thread
from time import monotonic

VIDEO_FORMATS = {"rgb": 0, "ir": 2}
MEDIUM_RESOLUTION = 1
CAMERA_SUBDEVICE = 2
VIDEO_CALLBACK = C.CFUNCTYPE(None, C.c_void_p, C.c_void_p, C.c_uint32)


class FrameMode(C.Structure):
    _fields_ = [
        ("reserved", C.c_uint32),
        ("resolution", C.c_int),
        ("format", C.c_int),
        ("bytes", C.c_int32),
        ("width", C.c_int16),
        ("height", C.c_int16),
        ("data_bits", C.c_int8),
        ("padding_bits", C.c_int8),
        ("fps", C.c_int8),
        ("valid", C.c_int8),
    ]


class Timeval(C.Structure):
    _fields_ = [("seconds", C.c_long), ("microseconds", C.c_int32)]


def library_path():
    local = Path(__file__).resolve().parent / ".driver/libfreenect.dylib"
    if local.is_file():
        return local
    brew = shutil.which("brew") or "/opt/homebrew/bin/brew"
    result = subprocess.run(
        [brew, "--prefix", "libfreenect"], capture_output=True, text=True
    )
    path = Path(result.stdout.strip()) / "lib/libfreenect.dylib"
    if result.returncode or not path.is_file():
        raise OSError("libfreenect.dylib is unavailable")
    return path


def load_library(path):
    library = C.CDLL(str(path))
    pointer = C.c_void_p
    signatures = {
        "init": (C.c_int, C.POINTER(pointer), pointer),
        "shutdown": (C.c_int, pointer),
        "select_subdevices": (None, pointer, C.c_int),
        "num_devices": (C.c_int, pointer),
        "open_device": (C.c_int, pointer, C.POINTER(pointer), C.c_int),
        "close_device": (C.c_int, pointer),
        "find_video_mode": (FrameMode, C.c_int, C.c_int),
        "get_current_video_mode": (FrameMode, pointer),
        "set_video_mode": (C.c_int, pointer, FrameMode),
        "set_video_callback": (None, pointer, VIDEO_CALLBACK),
        "start_video": (C.c_int, pointer),
        "stop_video": (C.c_int, pointer),
        "process_events_timeout": (C.c_int, pointer, C.POINTER(Timeval)),
    }
    for name, (return_type, *argument_types) in signatures.items():
        function = getattr(library, f"freenect_{name}")
        function.restype = return_type
        function.argtypes = argument_types
    return library


def require_success(result, action):
    if result < 0:
        raise RuntimeError(f"{action} ({result})")


@dataclass(frozen=True)
class Frame:
    sequence: int
    mode: str
    width: int
    height: int
    pixels: bytes


class Kinect:
    def __init__(self):
        self.library = library_path()
        self.process_context = get_context("spawn")
        self.condition = Condition()
        self.stopped = Event()
        self.mode = "rgb"
        self.frame = None
        self.sequence = 0
        self.status = "Connecting to Kinect"
        self.worker = Thread(target=self.capture, name="kinect", daemon=True)

    def select(self, mode):
        with self.condition:
            if self.mode != mode:
                self.mode = mode
                self.frame = None
                self.status = f"Switching to {mode.upper()}"

    def read(self, after):
        with self.condition:
            self.condition.wait_for(
                lambda: self.stopped.is_set()
                or (self.frame is not None and self.frame.sequence > after),
                timeout=0.25,
            )
            if self.frame is not None and self.frame.sequence > after:
                return self.frame, self.status
            return None, self.status

    def close(self):
        self.stopped.set()
        with self.condition:
            self.condition.notify_all()
        self.worker.join(timeout=3)

    def capture(self):
        while not self.stopped.is_set():
            try:
                self.capture_attempt()
            except (EOFError, OSError, RuntimeError) as error:
                with self.condition:
                    self.frame = None
                    self.status = (
                        str(error) or "Camera connection interrupted. Reconnecting…"
                    )
                self.stopped.wait(1)

    def capture_attempt(self):
        with self.condition:
            requested = self.mode
        connection, child = self.process_context.Pipe()
        process = self.process_context.Process(
            target=capture_device,
            args=(self.library, child, requested),
            daemon=True,
        )
        process.start()
        child.close()
        deadline = monotonic() + 6
        try:
            while not self.stopped.is_set():
                with self.condition:
                    current = self.mode
                if current != requested:
                    connection.send(current)
                    requested = current
                    deadline = monotonic() + 6
                if connection.poll(0.05):
                    event = connection.recv()
                    if isinstance(event, str):
                        raise RuntimeError(event)
                    mode, width, height, pixels = event
                    if mode == requested:
                        deadline = monotonic() + 6
                    with self.condition:
                        if mode == self.mode:
                            self.status = f"Waiting for {mode.upper()} video"
                            self.sequence += 1
                            self.frame = Frame(
                                self.sequence, mode, width, height, pixels
                            )
                            self.condition.notify_all()
                if monotonic() > deadline:
                    raise RuntimeError("Kinect stopped responding. Reconnecting…")
        finally:
            try:
                connection.send(None)
            except OSError:
                pass
            connection.close()
            process.join(timeout=0.25)
            if process.is_alive():
                process.terminate()
                process.join(timeout=0.5)
            if process.is_alive():
                process.kill()
                process.join()
            process.close()


def capture_device(path, connection, requested):
    signal(SIGINT, SIG_IGN)
    context = C.c_void_p()
    device = C.c_void_p()
    running = False
    active = None
    failed = False
    timeout = Timeval(0, 40_000)

    @VIDEO_CALLBACK
    def on_frame(_device, pixels, _timestamp):
        nonlocal failed
        if active is not None and not failed:
            try:
                connection.send(
                    (
                        active,
                        config.width,
                        config.height,
                        C.string_at(pixels, config.bytes),
                    )
                )
            except OSError:
                failed = True

    try:
        lib = load_library(path)
        require_success(
            lib.freenect_init(C.byref(context), None), "Cannot initialize libfreenect"
        )
        lib.freenect_select_subdevices(context, CAMERA_SUBDEVICE)
        if lib.freenect_num_devices(context) < 1:
            raise RuntimeError("Kinect unavailable. Check USB and adapter power.")
        require_success(
            lib.freenect_open_device(context, C.byref(device), 0),
            "Cannot open the Kinect camera",
        )
        lib.freenect_set_video_callback(device, on_frame)
        config = lib.freenect_get_current_video_mode(device)
        while requested is not None and not failed:
            if active != requested:
                if running:
                    active = None
                    running = False
                    require_success(
                        lib.freenect_stop_video(device), "Cannot stop Kinect video"
                    )
                video_format = VIDEO_FORMATS[requested]
                if config.format != video_format:
                    config = lib.freenect_find_video_mode(
                        MEDIUM_RESOLUTION, video_format
                    )
                    if not config.valid:
                        raise RuntimeError(
                            f"Kinect does not support {requested.upper()} video"
                        )
                    require_success(
                        lib.freenect_set_video_mode(device, config),
                        "Cannot set Kinect video mode",
                    )
                require_success(
                    lib.freenect_start_video(device),
                    f"Cannot start {requested.upper()} video",
                )
                running = True
                active = requested
            require_success(
                lib.freenect_process_events_timeout(context, C.byref(timeout)),
                "Kinect USB connection interrupted",
            )
            while connection.poll():
                requested = connection.recv()
    except (EOFError, BrokenPipeError):
        pass
    except (OSError, RuntimeError) as error:
        connection.send(str(error))
    finally:
        active = None
        if running:
            lib.freenect_stop_video(device)
        if device:
            lib.freenect_close_device(device)
        if context:
            lib.freenect_shutdown(context)
        connection.close()
