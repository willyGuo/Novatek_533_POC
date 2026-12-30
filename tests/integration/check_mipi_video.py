"""Check packed active RGB888 from the MIPI receiver, without packet headers or padding."""
import argparse
from pathlib import Path


ROW_BYTES = 1280 * 3
HEIGHT = 480
PATTERN5 = b"".join(bytes(3) + bytes([x % 256]) * 3 for x in range(640))


def check_row(row, pattern5, number, y):
    # Check entire rows in bulk. Inspect individual triplets only on a mismatch.
    if pattern5 and row == PATTERN5:
        return
    if not pattern5 and all(row[c::6] == bytes(640) for c in range(3)):
        return
    for start in range(0, ROW_BYTES, 3 if pattern5 else 6):
        rgb = row[start:start + 3]
        want = PATTERN5[start:start + 3] if pattern5 else bytes(3)
        if rgb != want:
            pixel = start // 3 + 1
            raise ValueError(f"Frame {number}, row {y}, pixel {pixel} "
                             f"expected {want.hex(' ')}, received {rgb.hex(' ')}")


def check_capture(stream, pattern5):
    frames = 0
    while frame := stream.read(ROW_BYTES * HEIGHT):
        frames += 1
        if len(frame) != ROW_BYTES * HEIGHT:
            raise ValueError(f"Frame {frames} has {len(frame)} bytes, expected {ROW_BYTES * HEIGHT}")
        for y in range(HEIGHT):
            row = frame[y * ROW_BYTES:(y + 1) * ROW_BYTES]
            check_row(row, pattern5, frames, y + 1)
    if not frames:
        raise ValueError("Empty capture")
    return frames


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="One or more complete 1280x480 RGB888 frames")
    parser.add_argument("--pattern5", action="store_true", help="Also verify Test Pattern 5 on even pixels")
    args = parser.parse_args()
    try:
        with args.capture.open("rb") as capture:
            count = check_capture(capture, args.pattern5)
    except (OSError, ValueError) as error:
        parser.exit(1, f"FAIL {error}\n")
    scope = "black and Pattern 5 pixels" if args.pattern5 else "odd black pixels only"
    print(f"PASS {count} frame(s), checked {scope}")
