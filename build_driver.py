import hashlib
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

VERSION = "0.7.5"
ARCHIVE_SHA256 = "3c668053db726206a8c3a92e92e91ef7a64407968f422b9c4b828d0fd234c866"
DESTINATION = Path(__file__).resolve().parent / ".driver"


def patch_camera_replies(file):
    source = file.read_text()
    poll = "\tdo {\n\t\tactual_len = fnusb_control"
    retry = "\t\tusleep(1);\n\t} while ((actual_len == 0) || (actual_len == 0x200));"
    failure = 'FN_ERROR("send_cmd: Input control transfer failed (%d)\\n", res);\n\t\treturn res;'
    for original, replacement in (
        (
            poll,
            "\tunsigned int attempts = 0;\n\tdo {\n\t\tusleep(20000);\n\t\tactual_len = fnusb_control",
        ),
        (
            retry,
            "\t} while ((actual_len == 0 || actual_len == 0x200) && ++attempts < 25);",
        ),
        (
            "if (actual_len < (int)sizeof(*rhdr))",
            "if (actual_len == 0x200 || actual_len < (int)sizeof(*rhdr))",
        ),
        (
            failure,
            'FN_ERROR("send_cmd: Input control transfer failed (%d)\\n", actual_len);\n\t\treturn actual_len < 0 ? actual_len : -1;',
        ),
    ):
        if source.count(original) != 1:
            raise RuntimeError("Unexpected libfreenect source")
        source = source.replace(original, replacement)
    file.write_text(source)


def main():
    usb = Path(
        subprocess.check_output(["brew", "--prefix", "libusb"], text=True).strip()
    )
    DESTINATION.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=DESTINATION) as temporary:
        work = Path(temporary)
        archive = work / "libfreenect.tar.gz"
        subprocess.run(
            [
                "curl",
                "-fsSL",
                f"https://codeload.github.com/OpenKinect/libfreenect/tar.gz/refs/tags/v{VERSION}",
                "-o",
                archive,
            ],
            check=True,
        )
        if hashlib.sha256(archive.read_bytes()).hexdigest() != ARCHIVE_SHA256:
            raise RuntimeError("Unexpected libfreenect archive checksum")
        subprocess.run(["tar", "-xzf", archive, "-C", work], check=True)
        source = work / f"libfreenect-{VERSION}"
        patch_camera_replies(source / "src/flags.c")
        library = work / "libfreenect.dylib"
        sources = (
            "core",
            "tilt",
            "cameras",
            "flags",
            "usb_libusb10",
            "registration",
            "audio",
            "loader",
        )
        subprocess.run(
            [
                "cc",
                "-dynamiclib",
                "-O2",
                "-I",
                "include",
                "-I",
                usb / "include/libusb-1.0",
                *(f"src/{name}.c" for name in sources),
                usb / "lib/libusb-1.0.dylib",
                "-o",
                library,
            ],
            cwd=source,
            check=True,
        )
        library.replace(DESTINATION / library.name)


if __name__ == "__main__":
    main()
