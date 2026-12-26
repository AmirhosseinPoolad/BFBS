#!/usr/bin/env python3
"""Writes qpsk_rom.vh: the 16 different taps of the matched filter and the quarter wave of the carrier table."""
import math


def rrc(t, b=0.35):
    """Root raised cosine, t in symbols (never 0 or 1 / 4b on the grid used here)."""
    return (math.sin(math.pi * t * (1 - b)) + 4 * b * t * math.cos(math.pi * t * (1 + b))) / (math.pi * t * (1 - (4 * b * t) ** 2))


def taps():
    h = [rrc((k - 15.5) / 4) for k in range(16)]
    return [round(31000 * v / h[15]) for v in h]


def wave():
    a = [(i + 0.5) * math.pi / 512 for i in range(256)]
    return [(round(32767 * math.cos(x)), round(32767 * math.sin(x))) for x in a]


if __name__ == "__main__":
    with open("qpsk_rom.vh", "w") as f:
        f.write("// written by gen_rom.py; entry 0 is on the right\n")
        w = ["16'h%04x" % (v & 0xffff) for v in reversed(taps())]
        f.write("localparam logic [255:0] TAPS = {\n    " + ",\n    ".join(", ".join(w[i:i + 8]) for i in (0, 8)) + "};\n")
        w = ["30'h%08x" % (c << 15 | s) for c, s in reversed(wave())]
        f.write("localparam logic [7679:0] WAVE = {\n    " + ",\n    ".join(", ".join(w[i:i + 8]) for i in range(0, 256, 8)) + "};\n")
