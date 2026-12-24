#!/usr/bin/env python3
"""Coefficients of the compensation filter in cic_decimator.v, written to coef.hex.

31-tap linear-phase FIR at the CIC output rate, decimating by 2. Frequencies are relative to the CIC
output rate. Minimax design as a linear program: the passband 0 .. 0.2 follows the inverse of the CIC
droop (sin(pi f) / (pi f))^4 and the stopband 0.3 .. 0.5 is zero. 16-bit coefficients, sum 2^15.
"""
import os
import numpy as np
from scipy.optimize import linprog

HALF, FP, FS, WEIGHT = 15, 0.2, 0.3, 3.0       # stopband error counts WEIGHT times
droop = lambda f: np.sinc(f) ** 4

def basis(f):                                   # response of unit coefficient pairs, outermost first
    k = np.arange(HALF, -1, -1)
    b = 2 * np.cos(2 * np.pi * np.outer(f, k))
    b[:, -1] = 1.0
    return b

fp, fs = np.linspace(0, FP, 400), np.linspace(FS, 0.5, 400)
bp, bs = basis(fp) * droop(fp)[:, None], basis(fs)
one = lambda n, v: np.full((n, 1), v)
A = np.vstack([np.hstack([bp, one(400, -1)]), np.hstack([-bp, one(400, -1)]),
               np.hstack([bs, one(400, -1 / WEIGHT)]), np.hstack([-bs, one(400, -1 / WEIGHT)])])
b = np.concatenate([np.ones(400), -np.ones(400), np.zeros(800)])
unity = np.hstack([basis(np.zeros(1)), [[0.0]]])      # gain 1 at DC
r = linprog([0] * (HALF + 1) + [1], A, b, unity, [1.0], bounds=[(None, None)] * (HALF + 2), method="highs")
assert r.status == 0
c = np.round(r.x[:-1] * 2**15).astype(int)
c[-1] += 2**15 - (2 * c[:-1].sum() + c[-1])     # rounding residue, keeps the DC gain exact
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "coef.hex"), "w") as f:
    f.writelines(f"{int(v) & 0xFFFF:04x}\n" for v in c)
db = lambda x: 20 * np.log10(np.maximum(np.abs(x), 1e-9))
print("coefficients", c.tolist())
for R in (8, 256):
    cic = lambda f: (np.sin(np.pi * f + 1e-12) / (R * np.sin((np.pi * f + 1e-12) / R))) ** 4
    pb = db(basis(fp) @ c / 2**15 * cic(fp))
    print(f"R={R}: passband {pb.min():.4f} .. {pb.max():.4f} dB, without FIR {db(cic(FP)):.2f} dB at the edge,"
          f" stopband {db(basis(fs) @ c / 2**15).max():.1f} dB (FIR alone)")
