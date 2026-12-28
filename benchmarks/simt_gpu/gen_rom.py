#!/usr/bin/env python3
"""Writes seed_rom.vh: 12 mantissa bits of 1/m (entries 0-255) and 1/sqrt(m) (entries 256-511) at the segment centre.

Address {op, odd exponent, mantissa[22:16]}. The reciprocal does not depend on the exponent bit. All results lie in
(1/2, 1), so the entry is round((2*r - 1) * 2^12)."""
import math

def entry(i):
    m = 1 + ((i & 127) + 0.5) / 128
    r = 1 / m if i < 256 else 1 / math.sqrt(m * 2 if i & 128 else m)
    return min(round((2 * r - 1) * 4096), 4095)

if __name__ == "__main__":
    with open("seed_rom.vh", "w") as f:
        f.write("// reciprocal and reciprocal square root seeds, written by gen_rom.py\n")
        for i in range(512):
            f.write(f"rom[{i}] = 12'd{entry(i)};\n")
