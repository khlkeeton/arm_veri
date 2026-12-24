#!/usr/bin/env python3
"""Convert a flat binary image into a Verilog $readmemh hex file.

Usage: bin2memh.py <input.bin> <output.hex> [total_words]

Each output line holds one 32-bit little-endian word (the Armv7-M memory model
is little-endian by default, spec §A3.3). The image is zero-padded to a
multiple of 4 bytes, and optionally to `total_words` words.
"""
import sys


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__.strip(), file=sys.stderr)
        return 2
    src, dst = sys.argv[1], sys.argv[2]
    total_words = int(sys.argv[3]) if len(sys.argv) > 3 else None

    with open(src, "rb") as f:
        data = f.read()

    pad = (-len(data)) % 4
    data += b"\x00" * pad

    words = [data[i] | (data[i + 1] << 8) | (data[i + 2] << 16) | (data[i + 3] << 24)
             for i in range(0, len(data), 4)]

    if total_words is not None:
        if len(words) > total_words:
            print(f"error: image ({len(words)} words) exceeds {total_words} words",
                  file=sys.stderr)
            return 1
        words += [0] * (total_words - len(words))

    with open(dst, "w") as f:
        for w in words:
            f.write(f"{w:08x}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())