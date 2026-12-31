#!/usr/bin/env python3
"""Writes vectors.hex for tb_fp64_divsqrt: operations, expected results and flags.

The expected values come from exact integer arithmetic (integer division and integer square root with their remainders) and one
rounding routine. If the host is an x86 machine with glibc, every result and its flags are also compared with the
processor's own division and square root in the four rounding modes it has. check_table() proves the digit selection
of the design: for every step and every interval each digit keeps the residual inside its bounds.

usage: gen_vectors.py [seed]

A line is {op, rm, flags} (3 digits: op, rm, flags as 2 digits), a, b, result. The last line has op f and the number
of lines before it."""
import ctypes
import math
import platform
import random
import struct
import sys
from fractions import Fraction as Fr
from pathlib import Path

rnd = random.Random(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
NV, DZ, OF, UF, NX = 16, 8, 4, 2, 1
QNAN, INF, MAXF, SGN = 0x7ff8 << 48, 0x7ff << 52, (0x7ff << 52) - 1, 1 << 63


# ------------------------------------------------------------------ exact model
def split(x):
    """value of a finite number as integer * 2^exponent"""
    e, f = x >> 52 & 0x7ff, x & (1 << 52) - 1
    return (f | 1 << 52, e - 1075) if e else (f, -1074)


def round_to(num, exp, more, sign, rm, least):
    """num * 2^exp plus something below one unit if more; num has at least 55 bits. Returns integer, exponent, inexact"""
    cut = max(num.bit_length() - 53, least - exp)
    keep, rest, half = num >> cut, num & (1 << cut) - 1, 1 << cut - 1
    inexact = rest != 0 or more
    if rm == 1:
        up = False
    elif rm in (2, 3):
        up = inexact and sign == (rm == 2)
    else:
        up = rest > half or rest == half and (more or rm == 4 or keep & 1)
    return keep + up, exp + cut, inexact


def pack(num, exp, more, sign, rm):
    m, e, nx = round_to(num, exp, more, sign, rm, -1074)
    n, f, _ = round_to(num, exp, more, sign, rm, -10 ** 6)
    tiny = n.bit_length() + f <= -1022                              # after rounding, exponent without limit
    if m.bit_length() + e > 1024:
        away = rm in (0, 4, 5, 6, 7) or rm == 3 and not sign or rm == 2 and sign
        return sign << 63 | (INF if away else MAXF), OF | NX
    r = (m + (e + 1074 << 52)) if m >> 52 else m                    # m = 2^53 carries into the exponent
    return sign << 63 | r, (UF if tiny and nx else 0) | (NX if nx else 0)


def is_nan(x):
    return x & ~SGN > INF


def model(op, rm, a, b):
    snan = lambda x: is_nan(x) and not x >> 51 & 1
    s = a >> 63 ^ (0 if op else b >> 63)
    A, B = a & ~SGN, b & ~SGN
    if op:
        if is_nan(a):
            return QNAN, NV if snan(a) else 0
        if A == 0:
            return a, 0
        if s:
            return QNAN, NV
        if A == INF:
            return INF, 0
        m, e = split(A)
        k = 2 * ((170 - m.bit_length()) // 2) + (e & 1)
        r = math.isqrt(m << k)
        return pack(r, (e - k) // 2, r * r != m << k, 0, rm)
    if is_nan(a) or is_nan(b):
        return QNAN, NV if snan(a) or snan(b) else 0
    if A == B and A in (0, INF):
        return QNAN, NV
    if A == INF or B == 0:
        return s << 63 | INF, 0 if A == INF else DZ
    if A == 0 or B == INF:
        return s << 63, 0
    (m, e), (n, f) = split(A), split(B)
    r, rest = divmod(m << 170, n)
    return pack(r, e - f - 170, rest != 0, s, rm)


# ------------------------------------------------------------------ the host's floating-point unit
class Host:
    MODE = {0: 0, 1: 0xc00, 2: 0x400, 3: 0x800}

    def __init__(self):
        self.ok, self.n = False, 0
        if platform.machine() == "x86_64" and sys.platform == "linux":
            self.m = ctypes.CDLL("libm.so.6")
            self.m.sqrt.restype, self.m.sqrt.argtypes = ctypes.c_double, [ctypes.c_double]
            self.ok = True

    def check(self, op, rm, a, b, want):
        if not self.ok or rm not in self.MODE or not op and b & ~SGN == 0:      # python refuses x / 0
            return
        x, y = struct.unpack("<dd", struct.pack("<QQ", a, b))
        self.m.fesetround(self.MODE[rm])
        self.m.feclearexcept(0x3f)
        z = self.m.sqrt(x) if op else x / y
        f = self.m.fetestexcept(0x3f)
        self.m.fesetround(0)
        r = struct.unpack("<Q", struct.pack("<d", z))[0]
        flags = (NV if f & 1 else 0) | (DZ if f & 4 else 0) | (OF if f & 8 else 0) | (UF if f & 16 else 0) | (NX if f & 32 else 0)
        if is_nan(r):
            r = QNAN
        assert (r, flags) == want, (op, rm, hex(a), hex(b), hex(r), flags, want)
        self.n += 1


# ------------------------------------------------------------------ digit selection of the design
M2, M1 = (12, 14, 15, 16, 18, 20, 20, 24), (4, 4, 4, 4, 6, 6, 8, 8)
M0, MM = (-4, -6, -6, -6, -6, -8, -8, -8), (-13, -15, -16, -18, -20, -20, -22, -24)


def check_table():
    """least estimate for the digits 2, 1, 0, -1 in 1/16; estimate <= 4w < estimate + 1/8. s: divisor or partial root,
    t: 4^-(j+1) / 2 (0 for division). The bounds of w are -r s + r^2 t and r s + r^2 t with r = 2/3."""
    r = Fr(2, 3)
    low = lambda k, s, t: k * s + k * k * t - r * (s + 2 * k * t) + r * r * t
    high = lambda k, s, t: k * s + k * k * t + r * (s + 2 * k * t) + r * r * t

    def limits(s, t, pairs):
        for k, m in pairs:
            assert Fr(m, 16) >= low(k, s, t) and Fr(m + 1, 16) <= high(k - 1, s, t), (s, t, k, m)

    for i in range(8):                              # linear in s: the ends of an interval are enough
        for s in (Fr(8 + i, 16), Fr(9 + i, 16)):
            limits(s, 0, ((2, M2[i]), (1, M1[i]), (0, M0[i]), (-1, MM[i])))
    for j in range(28):
        u = Fr(1, 4 ** j)
        roots = [k * u for k in range(4 ** j // 2 if j else 1, 4 ** j + 1)] if j < 7 else \
            [x for i in range(9) for x in (Fr(8 + i, 16) - u, Fr(8 + i, 16), Fr(8 + i, 16) + u) if Fr(1, 2) <= x <= 1]
        for s in roots:
            p, n = int(s * 16) & 7, int((s - u) * 16) & 7
            n = 5 if j == 0 else n | 3 if j == 1 else n
            if s < 1:                               # at 1 the residual is never above 0
                limits(s, u / 8, ((2, M2[p]), (1, M1[p])))
            if s > Fr(1, 2):                        # at 1/2 never below 0
                limits(s, u / 8, ((0, M0[n]), (-1, MM[n])))


# ------------------------------------------------------------------ operations
ops, host = [], Host()


def add(op, a, b=0, modes=(0, 1, 2, 3, 4)):
    for rm in modes:
        want = model(op, rm, a, b)
        host.check(op, rm, a, b, want)
        ops.append((op, rm, a, b, *want))


def one():
    return (rnd.choice((0, 1, 2, 3, 4, rnd.randrange(8))),)


def num(e, f):
    return e << 52 | f & (1 << 52) - 1


def rand(lo=1, hi=2046):
    return rnd.getrandbits(1) << 63 | num(rnd.randint(lo, hi), frac())


def frac():
    f = rnd.getrandbits(52)
    k = rnd.randrange(8)
    if k == 0:                                      # few ones, few zeros
        f = sum(1 << rnd.randrange(52) for _ in range(3)) & (1 << 52) - 1
    elif k == 1:
        f = (1 << 52) - 1 & ~(1 << rnd.randrange(52))
    elif k == 2:
        f &= -1 << rnd.randrange(52)
    return f


check_table()
special = [0, 1, 2, 3, (1 << 51) - 1, 1 << 51, (1 << 52) - 1, 1 << 52, (1 << 52) + 1, num(1, -1), num(2, 0), num(1022, -1), num(1023, 0),
           num(1023, 1), num(1024, 0), num(1024, 1 << 51), num(2045, 7), num(2046, 0), num(2046, -1), INF, INF | 1,
           INF | (1 << 51) - 1, INF | 1 << 51, INF | (1 << 52) - 1]
special += [x | SGN for x in special]
for a in special:
    add(1, a, rnd.choice(special))
    for b in special:
        add(0, a, b, one() if a >> 63 or b >> 63 else (0, 1, 2, 3, 4))
for a in special[:20:3]:                            # b must not matter for the root
    for b in (0, INF, INF | 1, SGN | 5, QNAN):
        add(1, a, b, one())
for rm in range(8):
    add(0, num(1023, 0), num(1024, 1 << 51), (rm,))
    add(0, num(1023, 0), num(1024, 1 << 51) | SGN, (rm,))
    add(1, num(1024, 0), 0, (rm,))
    add(0, num(2046, -1), num(1022, 5), (rm,))
    add(0, num(2046, -1) | SGN, num(1022, 5), (rm,))
    add(0, 5, num(1024, 0), (rm,))                  # ties below the normal range: 2.5 and 1.5 units
    add(0, 3 | SGN, num(1024, 0), (rm,))
    add(0, 5 << 40, num(1024 + 41, 0), (rm,))

# random numbers of ordinary, extreme and mixed size
for _ in range(5000):
    add(0, rand(), rand(), one())
for _ in range(4000):
    add(0, rand(1000, 1046), rand(1000, 1046), one())
for _ in range(5000):
    add(1, rand() & ~SGN, 0, one())
# subnormal operands, every number of leading zeros
for z in range(52):
    f = lambda: 1 << 51 - z | rnd.getrandbits(52) & (1 << 51 - z) - 1
    for _ in range(3):
        add(1, f(), 0, one())
        add(0, f(), rand(900, 1100), one())
        add(0, rand(1, 60), f(), one())
        add(0, f(), f(), one())
        add(0, f(), 1 << rnd.randrange(52) | SGN, one())
# results around the ends of the range: every denormalising shift, overflow by one
for d in range(-60, 4):
    for _ in range(12):
        eb = rnd.randint(1100, 2000)
        add(0, num(eb - 1023 + d, frac()) | rnd.getrandbits(1) << 63 if 0 < eb - 1023 + d else num(1, frac()), num(eb, frac()), one())
for d in range(-3, 4):
    for _ in range(20):
        eb = rnd.randint(10, 1000)
        add(0, num(min(2046, 1023 + eb + d), frac()) | rnd.getrandbits(1) << 63, num(eb, frac()), one())
for _ in range(60):                                 # just below the least normal number: tiny or not after rounding
    b = num(rnd.randint(1100, 2000), rnd.getrandbits(52))
    q = Fr(*[(1 << 55) - rnd.randrange(1, 9), 1 << 55])
    n, f = split(b)
    a = int(q * n * 2 ** 12 + Fr(1, 2)) >> 12
    e = (b >> 52) - 1022
    add(0, num(e, a) if a >> 52 else num(e - 1, a << 1), b)
for k in range(4):
    add(0, num(1, -1 - k), num(1024, 0))
    add(0, num(1, -1 - k) | SGN, num(1024, 0))
# quotients at and next to representable numbers and midpoints
for _ in range(1500):
    n = 1 << 52 | frac()
    q = (1 << 52 | frac()) * 2 + rnd.getrandbits(1)
    a = q * n
    sh = a.bit_length() - 53
    a = (a >> sh) + rnd.randrange(2)
    if a >> 53:
        a >>= 1
    add(0, num(1023, a), num(rnd.randint(900, 1100), n), one())
for _ in range(300):                                # exact quotients
    x, y = rnd.getrandbits(26) | 1, rnd.getrandbits(26) | 1
    enc = lambda v: struct.unpack("<Q", struct.pack("<d", float(v)))[0]
    add(0, enc(x * y), enc(y), one())
    add(1, enc(x * x << 2 * rnd.randrange(5)), 0, one())
for _ in range(1500):                               # roots next to representable numbers and midpoints
    r = (1 << 52 | frac()) * 2 + rnd.getrandbits(1)
    x = r * r
    sh = x.bit_length() - 53
    x = (x >> sh) + rnd.randrange(2)
    if x >> 53:
        continue
    e = 1023 + 2 * rnd.randint(-300, 300) + (r * r).bit_length() - 107
    add(1, num(e, x), 0, one())
# borders of the digit selection: divisors at the ends of the intervals; roots that stay on a border for j digits and
# then come close to the limit of a digit (thirds and halves of its weight)
for i in range(8):
    for d in (0, 1, 2, -1, -2, 3):
        for _ in range(60):
            b = (8 + i << 49) + d + (1 << 52 if i == 0 and d < 0 else 0)
            add(0, rand(1000, 1046), num(1023, b), one())
for i in range(9):
    for j in range(2, 27):
        for part in (Fr(1, 3), Fr(2, 3), Fr(1, 6), Fr(5, 6), Fr(1, 2), Fr(-1, 3), Fr(-2, 3), Fr(-1, 6), Fr(-5, 6), Fr(0)):
            s = Fr(8 + i, 16) + part / 4 ** j
            if Fr(1, 2) <= s < 1:
                x = s * s                           # in [1/4, 1)
                e = 1021 if x < Fr(1, 2) else 1022
                x = int(x * 2 ** (1075 - e)) + rnd.randrange(-1, 2)
                if 1 << 52 <= x < 1 << 53:
                    add(1, num(e, x), 0, one())
# the same with many more divisors, at and near both ends of every interval
for i in range(9):
    for side in (1, -1):
        for k in range(350):
            b = (8 + i << 49) + side * (0 if k % 3 == 0 else rnd.getrandbits(12 if k % 3 == 1 else 34)) - (side < 0)
            if 1 << 52 <= b < 1 << 53:
                add(0, rand(1000, 1046), num(1023, b), one())
# divisors just below 13/16 with a residual at the limit between the digits 0 and -1 and the largest error of the estimate
for a, b in ((0xe076f585871d5, 0x9ffffffffffff), (0x112f66f8322db, 0x9ffffffffffff), (0xdb97343b630d4, 0x9ffffff90dc05),
             (0x80409f8ded307, 0x9fc7a2f8ca07f), (0xc5b12aed45bd5, 0x9ffffffffffff), (0x7b9ebd309a857, 0x9ffffff3e2d9c),
             (0x15beac4bc47d4, 0x9ffffffe52efc), (0x1bdbc49c0fd67, 0x9ffe7d51ee68a), (0x1bdf990e7e848, 0x9ffffffad621b),
             (0x3f42516712b84, 0x9cb99eac9be6a), (0xc5dbf81420eb2, 0x9ffffff760f81), (0x5501231bde626, 0x9ffffffffffff)):
    add(0, num(1023, a), num(1023, b), one())

head = f"{len(ops)} operations, {host.n} of them compared with the host"
with open(Path(__file__).with_name("vectors.hex"), "w") as f:
    for op, rm, a, b, r, fl in ops:
        f.write(f"{op:x}{rm:x}{fl:02x}{a:016x}{b:016x}{r:016x}\n")
    f.write(f"f000{len(ops):048x}\n")
print(head)
