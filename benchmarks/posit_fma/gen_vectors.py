#!/usr/bin/env python3
"""Vectors for tb_posit_fma.sv: vec<N>.hex, one operation per line, {op, a, b, c, r} with op = {neg_p, neg_c}.

The reference uses exact fractions. A posit is decoded with the formula of the Posit Standard (2022) on its bits as they
are, without taking the two's complement of negative ones first. The result is found by searching for the two
neighbours of the exact value and comparing it with the (N+1)-bit posit between them.
The last line has op = f and the number of operations before it.
"""
import random
from collections import Counter
from fractions import Fraction

NAR = None


def value(x, n):
    """Value of the n-bit posit with the bits x."""
    if x == 0:
        return Fraction(0)
    if x == 1 << (n - 1):
        return NAR
    bit = lambda i: (x >> i) & 1 if i >= 0 else 0
    s = bit(n - 1)
    i, r0 = n - 2, bit(n - 2)
    while i >= 0 and bit(i) == r0:
        i -= 1
    run = n - 2 - i
    r = run - 1 if r0 else -run
    e = 2 * bit(i - 1) + bit(i - 2)
    m = max(i - 2, 0)
    f = Fraction(x & ((1 << m) - 1), 1 << m)
    t = (1 - 2 * s) * (4 * r + e + s)
    return ((1 - 3 * s) + f) * (Fraction(1 << t) if t >= 0 else Fraction(1, 1 << -t))


def signed(x, n):
    return x - (1 << n) if x >> (n - 1) else x


def rounded(v, n):
    """Bits of the posit for the exact value v, and what kind of rounding it was."""
    if v == 0:
        return 0, "zero"
    mask, top = (1 << n) - 1, (1 << (n - 1)) - 1
    lo, hi = -top, top                                   # posits are ordered like their bits as signed numbers
    if v >= value(top, n):
        return top, "exact" if v == value(top, n) else "maxpos"
    if v <= value(-top & mask, n):
        return -top & mask, "exact" if v == value(-top & mask, n) else "maxpos"
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if value(mid & mask, n) <= v:
            lo = mid
        else:
            hi = mid
    if value(lo & mask, n) == v:
        return lo & mask, "exact"
    if lo == 0:
        return 1, "minpos"
    if hi == 0:
        return mask, "minpos"
    border = value((2 * lo + 1) & ((1 << (n + 1)) - 1), n + 1)
    if v == border:
        return (lo if lo % 2 == 0 else hi) & mask, "tie"
    return (lo if v < border else hi) & mask, "down" if v < border else "up"


class Set:
    def __init__(self, n, seed):
        self.n, self.rng, self.lines = n, random.Random(seed), []
        self.kinds, self.regimes, self.dist = Counter(), Counter(), Counter()

    def add(self, a, b, c, op=None):
        n = self.n
        mask = (1 << n) - 1
        a, b, c = a & mask, b & mask, c & mask
        op = self.rng.randrange(4) if op is None else op
        va, vb, vc = value(a, n), value(b, n), value(c, n)
        if va is NAR or vb is NAR or vc is NAR:
            r, kind = 1 << (n - 1), "nar"
        else:
            p = -va * vb if op & 2 else va * vb
            r, kind = rounded(p - vc if op & 1 else p + vc, n)
            if kind == "zero" and p != 0:
                kind = "cancelled"
        self.kinds[kind] += 1
        if kind in ("exact", "tie", "up", "down"):
            m = r if r < 1 << (n - 1) else (1 << n) - r
            self.regimes[(r >> (n - 1), len(format(m, "0%db" % (n - 1))) - len(format(m, "0%db" % (n - 1)).lstrip(format(m, "0%db" % (n - 1))[0])), (m >> (n - 2)) & 1)] += 1
        w = (n + 3) // 4
        self.lines.append("%x" % op + "".join("%0*x" % (w, x) for x in (a, b, c, r)))

    def pos(self, k=None, frac=None):
        """A positive posit with regime k and random or given low bits."""
        n = self.n
        k = self.rng.randint(2 - n, n - 2) if k is None else k
        s = ("1" * (k + 1) + "0") if k >= 0 else ("0" * -k + "1")
        s += format(self.rng.getrandbits(n), "0%db" % n) if frac is None else frac + "0" * n
        return int(s[:n - 1], 2)

    def any(self, k=None):
        x = self.pos(k)
        return -x if self.rng.getrandbits(1) else x

    def power(self, t, frac=False):
        """2^t, or a number from there up to 2^(t+1) with a random fraction"""
        f = format(self.rng.getrandbits(self.n), "0%db" % self.n) if frac else ""
        return self.pos(t >> 2, format(t & 3, "02b") + f)

    def write(self):
        n = self.n
        with open("vec%d.hex" % n, "w") as f:
            f.write("\n".join(self.lines) + "\nf%0*x\n" % (4 * ((n + 3) // 4), len(self.lines)))
        print(n, len(self.lines), dict(self.kinds))
        for k in ("nar", "zero", "cancelled", "exact", "tie", "up", "down", "maxpos", "minpos"):
            assert self.kinds[k] >= 5, (n, k)
        for s in (0, 1):                                 # every regime of the result, with both signs
            for run in range(1, n - 1):
                for one in (0, 1):
                    assert self.regimes[(s, run, one)], (n, s, run, one)


def build(n, seed, count):
    v = Set(n, seed)
    rng = v.rng
    nar = 1 << (n - 1)
    lim = 4 * (n - 2)
    one = 1 << (n - 2)
    sp = [0, nar, one, -one, 1, -1, nar - 1, 1 - nar, 2, nar - 2]
    for a in sp:
        for b in sp:
            for c in sp:
                v.add(a, b, c)
    # distances between product and addend over the whole range, products of both signs
    for d in range(-3 * lim, 3 * lim + 1):
        for _ in range(2 if n <= 32 else 1):
            p = rng.randint(max(-2 * lim, d - lim), min(2 * lim, d + lim))
            ta = rng.randint(max(-lim, p - lim), min(lim, p + lim))
            tb = p - ta
            m = [v.power(t, rng.randrange(4) > 0) for t in (ta, tb, ta + tb - d)]
            v.add(*[x if rng.getrandbits(1) else -x for x in m])
    # ties: an addend and half of its distance to the next posit, exactly, slightly more and slightly less
    for k in range(2 - n, n - 2):
        for _ in range(4 if n <= 32 else 2):
            u = v.pos(k)
            gap = value(2 * u + 1, n + 1) - value(u, n)
            t = gap.numerator.bit_length() - gap.denominator.bit_length()
            if Fraction(2) ** t != gap:
                continue
            for near in (0, 1, -1):
                ta = rng.randint(max(-lim, t - lim), min(lim, t + lim))
                a, b = v.power(ta) + near, v.power(t - ta)
                s, o = rng.choice((1, -1)), rng.choice((1, -1))
                v.add(o * a, b, s * u, 0)                # towards and away from the next posit
                v.add(b, s * o * a, s * u, 0)
    # products next to a border between two posits, with an addend far below them
    for _ in range(count // 8):
        a, b = v.any(rng.randint(-n // 2, n // 2)), v.power(rng.randint(-8, 8)) | one >> rng.randint(3, 5)
        v.add(a, b, rng.choice((0, 1, -1, v.any(rng.randint(2 - n, -n // 2)))))
    # cancellation: the addend is the rounded product or close to it
    for i in range(count // 6):
        a, b = v.any(rng.randint(-n // 3, n // 3)), v.any(rng.randint(-n // 3, n // 3))
        if i % 4 == 0:                                   # short fractions: the product is a posit
            a, b = a >> n // 2 + 3 << n // 2 + 3, b >> n // 2 + 3 << n // 2 + 3
            if a % (1 << n) in (0, nar) or b % (1 << n) in (0, nar):
                continue
        c, _ = rounded(value(a % (1 << n), n) * value(b % (1 << n), n), n)
        c += rng.choice((0, 0, 1, -1, 2, -3))
        op = rng.randrange(4)
        v.add(a, b, c if op in (1, 2) else -c, op)
    # results beyond and near maxpos and minpos
    for _ in range(count // 8):
        t = rng.choice((1, -1)) * rng.randint(lim - 10, lim + 6)
        ta = rng.randint(max(-lim, t - lim), min(lim, t + lim))
        a, b = v.power(ta) + rng.randint(-1, 1), v.power(t - ta) + rng.randint(-1, 1)
        v.add(a * rng.choice((1, -1)), b, rng.choice((0, 1, -1, 2, -2, nar - 1, 1 - nar, v.any())))
    # random regimes, and random bits
    while len(v.lines) < count:
        v.add(v.any(), v.any(), v.any())
        v.add(rng.getrandbits(n), rng.getrandbits(n), rng.getrandbits(n))
    rng.shuffle(v.lines)
    v.write()


if __name__ == "__main__":
    build(32, 32, 24000)
    build(13, 13, 6000)
    build(16, 16, 6000)
    build(64, 64, 8000)
