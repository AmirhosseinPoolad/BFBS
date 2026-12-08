#!/usr/bin/env python3
"""Reference vectors for fp32_fma: exact rational arithmetic (fractions.Fraction), single IEEE 754
rounding to binary32 in 4 modes, flags {NV,OF,UF,NX} with tininess before rounding.
Writes vectors.hex: one line per test 'a b c rm r flags'."""
import random, struct
from fractions import Fraction as F

QNAN = 0x7FC00000
def fields(x): return x >> 31, (x >> 23) & 0xFF, x & 0x7FFFFF
def is_nan(x): s, e, f = fields(x); return e == 255 and f != 0
def is_snan(x): return is_nan(x) and not (x >> 22) & 1
def is_inf(x): s, e, f = fields(x); return e == 255 and f == 0
def is_zero(x): return x & 0x7FFFFFFF == 0
def value(x):
    s, e, f = fields(x)
    v = F(f, 1 << 149) if e == 0 else F((1 << 23) | f) * F(2) ** (e - 150)
    return -v if s else v

def round32(x, rm):
    """x: nonzero Fraction. Returns (bits, of, uf, nx)."""
    s = 1 if x < 0 else 0; m = -x if s else x
    E = m.numerator.bit_length() - m.denominator.bit_length()
    if F(2) ** E > m: E -= 1
    if F(2) ** (E + 1) <= m: E += 1
    tiny = E < -126
    q = F(2) ** (-149 if tiny else E - 23)
    n = m / q; fl = n.numerator // n.denominator; rem = n - fl
    nx = rem != 0
    up = {0: rem > F(1, 2) or (rem == F(1, 2) and fl & 1),
          1: False, 2: nx and s == 1, 3: nx and s == 0}[rm]
    fl += up
    v = fl * q
    if v >= F(2) ** 128:
        big = rm == 1 or (rm == 2 and s == 0) or (rm == 3 and s == 1)
        return ((s << 31) | (0x7F7FFFFF if big else 0x7F800000)), 1, 0, 1
    if v < F(2) ** -126:
        bits = (s << 31) | fl                      # subnormal (or rounded to min normal: fl = 2^23)
    else:
        e = (v.numerator.bit_length() - v.denominator.bit_length())
        if F(2) ** e > v: e -= 1
        frac = v / F(2) ** e - 1
        bits = (s << 31) | ((e + 127) << 23) | int(frac * (1 << 23))
    return bits, 0, int(tiny and nx), int(nx)

def fma_ref(a, b, c, rm):
    sp = (a >> 31) ^ (b >> 31); sc = c >> 31
    inf_zero = (is_inf(a) or is_inf(b)) and (is_zero(a) or is_zero(b))
    if is_nan(a) or is_nan(b) or is_nan(c) or inf_zero or ((is_inf(a) or is_inf(b)) and is_inf(c) and sp != sc):
        nv = is_snan(a) or is_snan(b) or is_snan(c) or inf_zero or \
             (not (is_nan(a) or is_nan(b) or is_nan(c)) and (is_inf(a) or is_inf(b)) and is_inf(c) and sp != sc)
        return QNAN, int(nv) << 3
    if is_inf(a) or is_inf(b): return (sp << 31) | 0x7F800000, 0
    if is_inf(c): return (sc << 31) | 0x7F800000, 0
    x = value(a) * value(b) + value(c)
    if x == 0:
        if (is_zero(a) or is_zero(b)) and is_zero(c):
            sgn = sp if sp == sc else int(rm == 2)
        else: sgn = int(rm == 2)
        return sgn << 31, 0
    bits, of, uf, nx = round32(x, rm)
    return bits, (of << 2) | (uf << 1) | nx

def f2b(v): return struct.unpack(">I", struct.pack(">f", v))[0]
random.seed(11)
SPECIAL = [0, 0x80000000, 0x7F800000, 0xFF800000, 0x7FC00000, 0x7FA00000, 0xFFC00001, 1, 0x80000001,
           0x007FFFFF, 0x00800000, 0x7F7FFFFF, 0xFF7FFFFF, 0x3F800000, 0xBF800000, 0x00400000, 0x34000000]
def rnd_val():
    k = random.random()
    if k < 0.10: return random.choice(SPECIAL)
    if k < 0.25: return (random.getrandbits(1) << 31) | random.getrandbits(23)            # subnormal
    if k < 0.45: return (random.getrandbits(1) << 31) | (random.randint(100, 154) << 23) | random.getrandbits(23)
    if k < 0.55: return (random.getrandbits(1) << 31) | (random.choice([1, 2, 3, 250, 252, 254]) << 23) | random.getrandbits(23)
    return random.getrandbits(32)
lines = []
for i in range(30000):
    a, b, c = rnd_val(), rnd_val(), rnd_val()
    if i % 5 == 0:       # near-cancellation: c ~ -(a*b)
        a = (random.getrandbits(1) << 31) | (random.randint(60, 190) << 23) | random.getrandbits(23)
        b = (random.getrandbits(1) << 31) | (random.randint(60, 190) << 23) | random.getrandbits(23)
        p = value(a) * value(b)
        if F(2) ** -149 < abs(p) < F(2) ** 127:
            c, _ = fma_ref(a, b, 0, random.randint(0, 3)); c ^= 0x80000000
            c = (c + random.randint(-2, 2)) & 0xFFFFFFFF
    if i % 7 == 0:       # small product near the subnormal range
        a = (random.getrandbits(1) << 31) | (random.randint(40, 80) << 23) | random.getrandbits(23)
        b = (random.getrandbits(1) << 31) | (random.randint(40, 80) << 23) | random.getrandbits(23)
    rm = random.randint(0, 3)
    r, fl = fma_ref(a, b, c, rm)
    lines.append(f"{a:08x} {b:08x} {c:08x} {rm:x} {r:08x} {fl:x}")
open("vectors.hex", "w").write("\n".join(lines) + "\n")
# sanity: RNE result matches hardware float for simple cases where double rounding cannot occur
assert fma_ref(f2b(1.5), f2b(2.0), f2b(0.25), 0)[0] == f2b(3.25)
print(len(lines), "vectors")
