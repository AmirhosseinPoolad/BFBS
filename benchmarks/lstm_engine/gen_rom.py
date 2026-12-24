#!/usr/bin/env python3
"""Writes tanh_rom.vh: tanh(u) for u = i/64, i = 0..511, as {base Q0.18, step to the next entry}."""
import math

N = 512
base = [min(round(math.tanh(i / 64) * 2**18), 2**18 - 1) for i in range(N + 1)]
with open("tanh_rom.vh", "w") as f:
    f.write("// tanh table, written by gen_rom.py: {base[17:0], delta[12:0]} per 1/64 segment of 0 <= u < 8\n")
    for i in range(N):
        f.write(f"rom[{i}] = {{18'd{base[i]}, 13'd{base[i + 1] - base[i]}}};\n")
