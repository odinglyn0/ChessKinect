import argparse
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parent
DESTINATION = ROOT / ".driver"


def main():
    parser = argparse.ArgumentParser(description="Build the Kinect USB capture library")
    parser.add_argument(
        "--tools", action="store_true", help="Also build the USB routing inspector"
    )
    args = parser.parse_args()
    usb = Path(
        subprocess.check_output(["brew", "--prefix", "libusb"], text=True).strip()
    )
    targets = [("libkinect_usb.dylib", "kinect_usb.c", ["-dynamiclib"])]
    if args.tools:
        targets.append(("route_trace", "tools/route_trace.c", []))
    DESTINATION.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=DESTINATION) as temporary:
        for name, source, options in targets:
            output = Path(temporary) / name
            subprocess.run(
                [
                    "cc",
                    *options,
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-I",
                    usb / "include/libusb-1.0",
                    ROOT / source,
                    usb / "lib/libusb-1.0.dylib",
                    "-o",
                    output,
                ],
                check=True,
            )
        for name, _, _ in targets:
            (Path(temporary) / name).replace(DESTINATION / name)


if __name__ == "__main__":
    main()
