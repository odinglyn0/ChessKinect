import argparse
from pathlib import Path
from struct import unpack


def decode_call(program, location):
    low, arg, high, call = program[location : location + 4]
    if (low >> 8, high >> 8, arg >> 4, call) != (0x2D, 0x3D, 0xA64, 0xA7D0):
        raise ValueError(f"Unrecognized call at word {location:#x}")
    return (high & 255) << 8 | (low & 255), arg & 15


def inspect_outputs(program, video, depth):
    enable = None
    for label, start in (("RGB", video + 70), ("IR", video + 195), ("depth", depth + 71)):
        words = program[start : start + 5]
        if len(words) != 5 or words[-1] != 0xA7D0 or 0xA651 not in words[:4]:
            raise ValueError(f"Unknown output call for {label}")
        values = {word >> 8: word & 255 for word in words[:4]}
        if values.keys() != {0x2D, 0x3D, 0xA6}:
            raise ValueError(f"Unknown output arguments for {label}")
        slots = [word & 15 for word in words[:4] if word >> 4 == 0xA64]
        target = values[0x3D] << 8 | values[0x2D]
        if len(slots) != 1 or enable not in (None, target):
            raise ValueError("Unrecognized output dispatch")
        enable = target
        print(f"  {label} call={start + 4:#06x} output={slots[0]} helper={enable:#06x}")
    if program[enable : enable + 4] != (0xB916, 0xA142, 0x6F6C, 0x480A):
        raise ValueError("Unknown output bounds check")
    print(f"  output index compared with 2 at {enable + 1:#06x}")


def inspect_commands(data):
    base = 0x1E0
    if len(data) < base + 25 * 5:
        raise ValueError("Incomplete host command table")
    for opcode, size in ((2, 1), (5, 0), (6, 1), (16, 3), (19, 1), (20, 2)):
        offset = base + opcode * 5
        if not data[offset] or data[offset + 1] != size:
            raise ValueError("Unknown host command table")
    for opcode, name in ((6, "set mode"), (20, "read AHB"), (24, "execute file")):
        offset = base + opcode * 5
        entry = " ".join(f"{word:04x}" for word in data[offset : offset + 5])
        print(f"  {name} opcode={opcode} data={offset:#06x} entry={entry}")


def inspect(path):
    raw = path.read_bytes()
    if len(raw) < 12 or len(raw) % 2:
        raise ValueError("Invalid application length")
    words = unpack(f"<{len(raw) // 2}H", raw)
    kind, build, version, data_size, last_word, revision = words[:6]
    if kind != 6 or revision != 1 or len(words) != 6 + data_size + last_word + 1:
        raise ValueError("Unknown application layout")
    data = words[6 : 6 + data_size]
    program = words[6 + data_size :]
    if "Xbox NUI Camera".encode("utf-16le") not in raw or len(data) < 73 * 5 + 18:
        raise ValueError("Unrecognized camera data")
    video, depth, extra = (data[18 + 5 * selector] for selector in (5, 6, 7))
    if max(video, depth, extra) + 96 >= len(program):
        raise ValueError("Invalid stream table")
    print(f"{path.name} version={version >> 8:02x}.{version & 255:02x}.{build:04x}")
    print(f"  program starts at byte {12 + 2 * data_size:#x}")
    for selector, start in ((5, video), (6, depth), (7, extra)):
        print(f"  selector {selector:#04x} entry={start:#06x}")
    if (
        program[video + 8] != 0xA151
        or program[video + 11 : video + 16] != (0x4025, 0xA151, 0x4905, 0xA153, 0x4102)
        or program[video + 16] != 0x004E
        or program[depth + 10] != 0xA150
        or program[depth + 13 : depth + 15] != (0x4102, 0x0062)
        or program[extra : extra + 2] != (0xA640, 0xBF01)
    ):
        raise ValueError("Unknown selector instructions, interpretation unavailable")
    for label, branch in (
        ("video 1", video + 11 + (program[video + 11] & 255)),
        ("video 3", video + 16 + program[video + 16]),
        ("depth nonzero", depth + 13 + (program[depth + 13] & 255)),
    ):
        target, argument = decode_call(program, branch)
        print(f"  {label} branch={branch:#06x} helper={target:#06x} argument={argument}")
    inspect_outputs(program, video, depth)
    inspect_commands(data)


def main():
    parser = argparse.ArgumentParser(description="Inspect known Kinect stream dispatch patterns")
    parser.add_argument("applications", type=Path, nargs="+")
    args = parser.parse_args()
    for path in args.applications:
        try:
            inspect(path)
        except (OSError, ValueError) as error:
            parser.exit(1, f"{path}: {error}\n")


if __name__ == "__main__":
    main()
