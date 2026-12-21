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


def inspect_modes(program, command, parameter):
    gate = program[command + 13 : command + 26]
    alternate = program[parameter + 5 : parameter + 14]
    if (
        gate[:8] != (0x240A, 0x3400, 0x8147, 0x4912, 0x2401, 0x8247, 0xA175, 0x480E)
        or gate[10:] != (0x8845, 0xBC47, 0x4009)
        or gate[8] >> 8 != 0x25
        or gate[9] != 0x3500
        or alternate[:5] != (0x8265, 0xA155, 0xA680, 0xBC45, 0x4805)
        or alternate[7:] != (0x8869, 0x410D)
        or alternate[5] >> 8 != 0x29
        or alternate[6] != 0x3900
    ):
        raise ValueError("Unrecognized mode checks")
    mask = gate[8] & 255
    if mask != (alternate[5] & 255):
        raise ValueError("Mode checks differ between command and parameter")
    rejection = command + 25 + (gate[-1] & 255)
    call = program[rejection : rejection + 5]
    if (
        len(call) != 5
        or call[0] >> 8 != 0x2D
        or call[1] != 0xBC49
        or call[2] >> 8 != 0x3D
        or call[3:] != (0xA650, 0xA7D0)
    ):
        raise ValueError("Unknown mode error call")
    reply = (call[2] & 255) << 8 | (call[0] & 255)
    wrapper = program[reply : reply + 15]
    if (
        len(wrapper) != 15
        or wrapper[:6] != (0xB916, 0x6F7C, 0xBC74, 0x6F9C, 0xBC95, 0x6F6C)
        or wrapper[6] >> 8 != 0x2D
        or wrapper[7] != 0xA655
        or wrapper[8] >> 8 != 0x3D
        or wrapper[9:12] != (0xA7D0, 0xBC47, 0xBC59)
        or wrapper[12:14] != (wrapper[6], wrapper[8])
        or wrapper[14] >> 12 != 1
    ):
        raise ValueError("Unknown mode error status")
    append_word = (wrapper[8] & 255) << 8 | (wrapper[6] & 255)
    delta = (wrapper[14] & 0xFFF) - (0x1000 if wrapper[14] & 0x800 else 0)
    if reply + 14 + 2 * delta != append_word:
        raise ValueError("Unexpected second reply word target")
    accepted = [mode for mode in range(5) if mask & (1 << mode)]
    print(f"  set mode and parameter 0 mask={mask:#04x} accepted={accepted}")
    if 2 not in accepted:
        print(f"  maintenance mode 2 rejected at {rejection:#06x} reply={reply:#06x} status=5 detail=0")


def inspect_commands(data, program):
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
    inspect_modes(program, data[base + 6 * 5], data[18])


def inspect_preset(words, previous):
    kind, build, version = words[:3]
    payload = words[3:]
    offset = 0
    records = []
    while offset < len(payload) and payload[offset] != 0xFFFF:
        if offset + 3 > len(payload):
            raise ValueError("Incomplete preset header")
        key, group, size = payload[offset : offset + 3]
        offset += 3
        if not size or offset + size > len(payload):
            raise ValueError("Invalid preset length")
        record = payload[offset : offset + size]
        if kind == 17:
            if size % 3:
                raise ValueError("Invalid processor table length")
            registers = record[::3]
            fields = [hex(item) for item in registers if 0x3C00 <= item < 0x3D00]
            records.append(f"  key={key:#06x} triples={size // 3} 0x3cxx={fields}")
        elif kind == 9:
            records.append(f"  default parameter ids={list(record[::2])}")
        else:
            records.append(f"  key={key:#06x} group={group:#06x} words={size}")
        offset += size
    if not records or offset == len(payload) or any(v != 0xFFFF for v in payload[offset:]):
        raise ValueError("Missing or invalid preset terminator")
    print(f"  type={kind} version={version >> 8:02x}.{version & 255:02x}.{build:04x}")
    if previous.get(kind) == payload:
        print("  identical payload to previous file of this type")
    else:
        print("\n".join(records))
    previous[kind] = payload


def inspect(path, previous):
    raw = path.read_bytes()
    if len(raw) < 12 or len(raw) % 2:
        raise ValueError("Invalid application length")
    words = unpack(f"<{len(raw) // 2}H", raw)
    if words[0] in (9, 10, 11, 17):
        print(path.name)
        inspect_preset(words, previous)
        return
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
    inspect_commands(data, program)


def main():
    parser = argparse.ArgumentParser(description="Inspect known Kinect stream dispatch patterns")
    parser.add_argument("files", type=Path, nargs="+")
    args = parser.parse_args()
    previous = {}
    for path in args.files:
        try:
            inspect(path, previous)
        except (OSError, ValueError) as error:
            parser.exit(1, f"{path}: {error}\n")


if __name__ == "__main__":
    main()
