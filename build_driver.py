from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parent
DESTINATION = ROOT / ".driver"


def main():
    usb = Path(
        subprocess.check_output(["brew", "--prefix", "libusb"], text=True).strip()
    )
    DESTINATION.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=DESTINATION) as temporary:
        library = Path(temporary) / "libkinect_usb.dylib"
        subprocess.run(
            [
                "cc",
                "-dynamiclib",
                "-std=c11",
                "-O2",
                "-Wall",
                "-Wextra",
                "-I",
                usb / "include/libusb-1.0",
                ROOT / "kinect_usb.c",
                usb / "lib/libusb-1.0.dylib",
                "-o",
                library,
            ],
            check=True,
        )
        library.replace(DESTINATION / library.name)


if __name__ == "__main__":
    main()
