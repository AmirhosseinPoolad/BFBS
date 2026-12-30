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
        self.kinds, self.regimes, self.cases = Counter(), Counter(), Counter()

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
        print(n, len(self.lines), dict(self.kinds), dict(self.cases))
        for k in ("nar", "zero", "cancelled", "exact", "tie", "up", "down", "maxpos", "minpos"):
            assert self.kinds[k] >= 5, (n, k)
        for k in ("product", "larger addend", "addend", "one lost bit", "one far bit", "lost bits", "past a border", "close below"):
            assert self.cases[k] >= 40, (n, k, self.cases)
        for s in (0, 1):                                 # every regime of the result, with both signs
            for run in range(1, n - 1):
                for one in (0, 1):
                    assert self.regimes[(s, run, one)], (n, s, run, one)


def decisive(v, count):
    """Operations whose rounding hangs on one place of the exact sum. v.cases counts those where the result without
    that place is another posit."""
    n, rng = v.n, v.rng
    F = n - 5                                            # longest fraction
    val = lambda x: value(x % (1 << n), n)
    near = lambda x: rounded(x, n)[0]
    sign = lambda: rng.choice((1, -1))

    def factors(target, ta, tb):
        """Positive a = 2^ta 1.f and b = 2^tb 1.f with a * b = target, modulo 2^D, in units of 2^(ta + tb - 2F)"""
        D = F + rng.getrandbits(1)                       # places of the product below the last bit of the result
        A = 1 << F | rng.getrandbits(F) | 1
        B = target(D) * pow(A, -1, 1 << D) % (1 << D) | (1 << F if D == F else 0)
        if not B >> F:
            return None
        return [v.pos(t >> 2, format(t & 3, "02b") + format(x - (1 << F), "0%db" % F)) for t, x in ((ta, A), (tb, B))]

    def search(kind, want, make):
        """make() gives a, b, c (all positive), the sign of c, and what the sum is without the place in question."""
        found = 0
        for _ in range(200 * want):
            if found == want:
                break
            m = make()
            if m is None:
                continue
            a, b, c, sub, other = m
            if near(val(a) * val(b) + sub * val(c)) != near(other):
                found += 1
                sa, sb = sign(), sign()
                v.add(sa * a, sb * b, sa * sb * sub * c, 0)
        v.cases[kind] += found

    exps = lambda: (rng.randint(-4, 3), rng.randint(-4, 3))    # with these the fraction has F bits

    def product(i, larger):
        """Place i of the product: a border +- 2^i, as it is or subtracted from a larger addend"""
        ta, tb = exps()
        d = sign() << i
        ab = factors(lambda D: (1 << D - 1) + d, ta, tb)
        if ab is None:
            return None
        unit = Fraction(2) ** (ta + tb - 2 * F)
        c = v.power(ta + tb + rng.randint(1, 3), True) if larger else 0
        x = val(ab[0]) * val(ab[1]) - val(c)
        return ab[0], ab[1], c, -1, x - d * unit

    def addend(lose):
        """The addend and the product make a border. lose = 0: the lowest bit of the addend decides; 1, 2: the bits of
        the addend below the last place of the product do, one bit or several, the first of them 0"""
        ta, tb = exps() if lose != 1 else (3, rng.randint(1, 3))
        t = ta + tb - rng.randint(3, 2 * F)
        c = v.power(t, True)
        if rng.getrandbits(1) or lose == 1:              # zeros in the middle, the last bit 1
            z = rng.randint(1, F)
            c = c >> z << z | 1
        unit = Fraction(2) ** (ta + tb - 2 * F)
        x = val(c) / unit
        kept = x.numerator // x.denominator
        if (x == kept) == (lose > 0) or x - kept >= Fraction(1, 2):
            return None
        sub = sign()
        ab = factors(lambda D: (1 << D - 1) - sub * kept, ta, tb)
        if ab is None:
            return None
        less = kept if lose else kept & (kept - 1)
        return ab[0], ab[1], c, sub, val(ab[0]) * val(ab[1]) + sub * less * unit

    for i in range(F - 1):
        search("product", 6, lambda: product(i, False))
        search("larger addend", 6, lambda: product(i, True))
    search("addend", count, lambda: addend(0))
    search("one lost bit", count, lambda: addend(1))
    search("lost bits", count, lambda: addend(2))

    def far(tb):
        """One lost bit again, as far below the frame as it can be: b = 2^tb 1.f has z places less, the addend is
        2^z and its last bit"""
        z = F - max(n - 1 - (tb // 4 + 2) - 2, 0)
        if z >= F:
            return None
        ta = rng.randint(0, 3)
        unit = Fraction(2) ** (ta + tb - 2 * F)
        c = v.power(ta + tb + z - 2 * F) + 1
        x = val(c) / unit
        kept = x.numerator // x.denominator
        if x == kept or kept != 1 << z:
            return None
        sub, D = sign(), F + rng.getrandbits(1)
        B = 1 << F - z | rng.getrandbits(F - z) | 1
        A = ((1 << D - 1) - sub) * pow(B, -1, 1 << D) % (1 << D) | (1 << F if D == F else 0)
        if not A >> F:
            return None
        a = v.pos(0, format(ta, "02b") + format(A - (1 << F), "0%db" % F))
        b = v.pos(tb >> 2, format(tb & 3, "02b") + format(B - (1 << F - z), "0%db" % (F - z)))
        return a, b, c, sub, val(a) * val(b) + sub * kept * unit

    for tb in range(4 * F):
        search("one far bit", 6 if n <= 32 else 2, lambda: far(tb))

    def past(k, down):
        """The product is a border next to a posit of regime k, the addend is 2^-down of it"""
        border = value(2 * v.pos(k) + 1, n + 1)
        t = border.numerator.bit_length() - border.denominator.bit_length()
        t -= Fraction(2) ** t > border
        tb = rng.randint(max(-4, t - 4 * (n - 2)), min(3, t + 4 * (n - 2)))
        f = border / Fraction(2) ** t * (1 << F) - (1 << F)
        if f.denominator > 1:
            return None
        b = v.pos(tb >> 2, format(tb & 3, "02b") + format(f.numerator, "0%db" % F))
        c = v.power(max(t - down, -4 * (n - 2)))
        return v.power(t - tb), b, c, sign(), border

    for k in range(2 - n, n - 2):
        for down in range(1, F + 5) if n <= 32 else rng.sample(range(1, F + 5), 8):
            search("past a border", 1, lambda: past(k, down))
    # a product just below the last place of the addend, of the other sign: the leading one moves down by a place if the
    # addend is a power of two, and the product decides the last bit or only that the sum is not a border
    for _ in range(count):
        t = rng.randint(-3, 3)
        c = v.pos(t >> 2, format(t & 3, "02b") + format(rng.choice((0, 0, 1, rng.getrandbits(F))), "0%db" % F))
        s = t - F + rng.randint(-7, 0)
        ta = rng.randint(max(-4 * (n - 2), s - 3), 3)
        a, b = v.power(ta, True), v.power(s - ta, True)
        sa, sb, sc = sign(), sign(), rng.choice((1, 1, 1, -1))
        v.cases["close below"] += near(val(c) - val(a) * val(b)) != c
        v.add(sa * a, sb * b, -sc * sa * sb * c, 0)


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
    decisive(v, count // 50)
    # random regimes, and random bits
    end = max(count, len(v.lines) + count // 8)
    while len(v.lines) < end:
        v.add(v.any(), v.any(), v.any())
        v.add(rng.getrandbits(n), rng.getrandbits(n), rng.getrandbits(n))
    rng.shuffle(v.lines)
    v.write()


if __name__ == "__main__":
    build(32, 32, 28000)
    build(13, 13, 6000)
    build(16, 16, 6000)
    build(64, 64, 10000)
