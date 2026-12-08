#!/usr/bin/env python3
"""Writes rinv3_rom.vh: piecewise-linear table of g(f) = f^(-3/2) for f in [1,4).
Index {odd, k} (k = 9 mantissa bits): segment start f0 = 1 + k/512 (odd = 0) or 2 + 2k/512 (odd = 1).
Entry = {T0[25:0], T1[17:0]}: T0 = g(f0)*2^25, T1 = (g(f0) - g(f0 + w))*2^25 (rounded)."""
def g(f): return f ** -1.5
with open("rinv3_rom.vh", "w") as out:
    for odd in (0, 1):
        for k in range(512):
            w = (1 + odd) / 512; f0 = (1 + odd) * (1 + k / 512)
            t0 = round(g(f0) * 2**25); t1 = round((g(f0) - g(f0 + w)) * 2**25)
            assert t0 < 2**26 and 0 <= t1 < 2**18
            out.write(f"rom[{odd*512 + k}] = 44'h{(t0 << 18) | t1:011x};\n")
