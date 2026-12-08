#!/usr/bin/env python3
"""Piecewise-linear function tables for black_scholes (1024 segments each, {f0, slope}):
  ln_rom.vh   : ln(1 + k/1024)                   f0 Q8.24 (24 bit), slope Q8.24 (16 bit)
  sqrt_rom.vh : sqrt((1+odd)(1 + k/512)), k<512  f0 Q2.30 (32 bit), slope Q2.30 (24 bit)
  exp2_rom.vh : 2^(k/1024)                       f0 Q2.30 (32 bit), slope Q2.30 (24 bit)
  cdf_rom.vh  : Phi(k/128) (standard normal CDF) f0 Q1.31 (32 bit), slope Q1.31 (24 bit)"""
import math
def emit(name, f, xs, w, fb, sb):
    with open(name, "w") as o:
        for i, (a, b) in enumerate(xs):
            f0 = round(f(a) * 2**w); s = round(f(b) * 2**w) - f0
            assert 0 <= f0 < 2**fb and 0 <= s < 2**sb, (name, i, f0, s)
            o.write(f"rom[{i}] = {fb+sb}'h{(f0 << sb) | s:0{(fb+sb+3)//4}x};\n")
emit("ln_rom.vh", lambda x: math.log(x), [(1 + k/1024, 1 + (k+1)/1024) for k in range(1024)], 24, 24, 16)
emit("sqrt_rom.vh", math.sqrt, [((1+o)*(1 + k/512), (1+o)*(1 + (k+1)/512)) for o in (0, 1) for k in range(512)], 30, 32, 24)
emit("exp2_rom.vh", lambda x: 2**x, [(k/1024, (k+1)/1024) for k in range(1024)], 30, 32, 24)
Phi = lambda x: 0.5 * (1 + math.erf(x / math.sqrt(2)))
emit("cdf_rom.vh", Phi, [(k/128, (k+1)/128) for k in range(1024)], 31, 32, 24)
