import ctypes as C
from pathlib import Path

DRIVER_PATH = Path(__file__).resolve().parent / ".driver/libkinect_usb.dylib"
FRAME_MODES = {"rgb": (0, 640, 480, 3), "ir": (1, 640, 488, 1)}
OUTPUT_FORMATS = {
    format_id: (mode, width, height, channels)
    for mode, (format_id, width, height, channels) in FRAME_MODES.items()
}
OUTPUT_FORMATS[2] = ("depth", 640, 480, 1)


class UsbCamera:
    def __init__(self, path=DRIVER_PATH):
        self.library = C.CDLL(str(path))
        self.handle = C.c_void_p()
        self.mode = None
        self.depth_enabled = False
        self.buffer = C.create_string_buffer(640 * 480 * 3)
        self.frame_format = C.c_int()
        self.received_ns = C.c_uint64()
        pointer = C.c_void_p
        signatures = {
            "open": (C.c_int, C.POINTER(pointer)),
            "close": (C.c_int, pointer),
            "set_mode": (C.c_int, pointer, C.c_int),
            "set_depth": (C.c_int, pointer, C.c_int),
            "receive": (
                C.c_int,
                pointer,
                pointer,
                C.c_size_t,
                C.POINTER(C.c_int),
                C.POINTER(C.c_uint64),
            ),
            "error_name": (C.c_char_p, C.c_int),
        }
        for name, (return_type, *argument_types) in signatures.items():
            function = getattr(self.library, f"kinect_{name}")
            function.restype = return_type
            function.argtypes = argument_types

    def __enter__(self):
        result = self.library.kinect_open(C.byref(self.handle))
        if result < 0:
            self.__exit__(None, None, None)
            self.require_success(result, "Cannot open the Kinect camera")
        return self

    def __exit__(self, *_):
        self.library.kinect_close(self.handle)
        self.handle = C.c_void_p()
        self.mode = None
        self.depth_enabled = False

    def require_success(self, result, action):
        if result < 0:
            detail = self.library.kinect_error_name(result).decode()
            raise RuntimeError(f"{action} ({detail})")

    @staticmethod
    def unsupported_reason(feeds):
        requested = set(feeds)
        video = requested.intersection(FRAME_MODES)
        if len(video) > 1:
            return (
                "RGB and raw IR share the Kinect’s video channel. "
                "Only one can run at a time."
            )
        if len(requested) != len(feeds) or not video:
            return "Select one video feed and optional depth."
        if requested - video - {"depth"}:
            return "Unknown camera feed."
        return None

    def configure_streams(self, feeds):
        reason = self.unsupported_reason(feeds)
        if reason:
            raise ValueError(reason)
        video = next(mode for mode in feeds if mode in FRAME_MODES)
        self.configure(video, "depth" in feeds)

    def configure(self, mode, depth_enabled):
        format_id = FRAME_MODES[mode][0]
        if depth_enabled != self.depth_enabled:
            self.require_success(
                self.library.kinect_set_depth(self.handle, depth_enabled),
                "Cannot configure the depth stream",
            )
            self.depth_enabled = depth_enabled
        if mode != self.mode:
            self.require_success(
                self.library.kinect_set_mode(self.handle, format_id),
                f"Cannot start {mode.upper()} video",
            )
            self.mode = mode

    def receive(self):
        size = self.library.kinect_receive(
            self.handle,
            self.buffer,
            len(self.buffer),
            C.byref(self.frame_format),
            C.byref(self.received_ns),
        )
        self.require_success(size, "Kinect USB connection interrupted")
        mode, width, height, channels = OUTPUT_FORMATS[self.frame_format.value]
        if size != width * height * channels:
            raise RuntimeError("Unexpected Kinect frame size")
        return mode, width, height, self.buffer[:size], self.received_ns.value

    def read(self, mode):
        self.configure(mode, False)
        _, width, height, pixels, _ = self.receive()
        return width, height, pixels
