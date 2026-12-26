#!/usr/bin/env python3
"""Vectors for tb_qpsk_rx: a QPSK transmitter with clock, carrier and phase error and noise, and an integer model of the receiver.

One record per line, {type, 60 bits}, hexadecimal:
  1  reset, then a run starts {decisions that may be wrong}
  2  register write {addr, data}          3  sample {q, i}
  4  expected symbol {lock, diff, quad, q, i}                     5  loops after that symbol {period, freq}
  6  transmitted quadrant difference for that symbol                         15 end, number of lines before it
Records 4 to 6 follow the sample that completes the symbol.
Run without arguments for the delivered vec.hex; an argument is another random seed.
"""
import copy
import math
import sys
import numpy as np
from gen_rom import rrc, taps, wave

HALF = taps()
FIR = np.array(HALF + HALF[::-1], dtype=np.int64)
QUARTER = wave()
seen = {}


def note(name, v, bits):
    """Range check of a signed word; keeps the extremes."""
    assert -(1 << bits - 1) <= v < 1 << bits - 1, (name, v)
    lo, hi = seen.get(name, (0, 0))
    seen[name] = (min(lo, v), max(hi, v))
    return v


def clamp(v, bits, name):
    top = (1 << bits - 1) - 1
    if v > top or v < -top - 1:
        seen[name + " limited " + ("high" if v > 0 else "low")] = 1
    return max(-top - 1, min(top, v))


def rounded(v, n):
    return (v + (1 << n - 1)) >> n


class Receiver:
    """Sample by sample; every quantity is a plain integer. Time is kept as one number in units of 2^-20 sample."""

    def __init__(self):
        self.gains(7, 4, 4, 4)
        self.old = [(0, 0)] * 32
        self.x = [(0, 0)] * 4                      # newest last
        self.wait = 0                              # time from the sample x[1] to the next interpolant
        self.is_symbol = True
        self.d = self.f = self.theta = self.et = self.level = 0
        self.before = self.mid = (0, 0)
        self.quad = None
        self.lock = False

    def gains(self, cki, ckp, tki, tkp):
        self.cki, self.ckp, self.tki, self.tkp = cki, ckp, tki, tkp

    def interpolate(self, a, b, c, d, mu):
        w2 = note("w2", d - c - b + a, 15)
        w1 = note("w1", 3 * c - d - b - a, 16)
        s = note("s", w1 + rounded(w2 * mu, 12), 16)
        return note("y", b + rounded(s * mu, 13), 16)

    def sample(self, i, q):
        self.old = [(i, q)] + self.old[:31]
        v = np.array(self.old, dtype=np.int64)
        acc = [note("acc", int(FIR @ v[:, r]), 30) for r in (0, 1)]
        self.x = self.x[1:] + [tuple(note("x", rounded(a, 14), 16) for a in acc)]
        if self.wait >= 1 << 20:
            self.wait -= 1 << 20
            return None
        mu = self.wait >> 8
        y = tuple(self.interpolate(*[p[r] for p in self.x], mu) for r in (0, 1))
        step = 2 << 20
        if self.is_symbol:
            self.d = clamp(self.d + (self.et << self.tki), 24, "D")
            step += clamp(self.et << self.tkp + 1, 20, "timing step")
        step += self.d >> 8
        self.wait += step - (1 << 20)
        out = self.symbol(y) if self.is_symbol else None
        if not self.is_symbol:
            self.mid = y
        self.is_symbol = not self.is_symbol
        return out

    def symbol(self, y):
        self.et = note("et", sum(m * (b - n) for m, b, n in zip(self.mid, self.before, y)) >> 16, 15)
        self.before = y
        n = self.theta >> 18
        c, s = QUARTER[n & 255]
        for _ in range(n >> 8):
            c, s = -s, c
        i = note("i", rounded(y[0] * c + y[1] * s, 15), 16)
        q = note("q", rounded(y[1] * c - y[0] * s, 15), 16)
        ec = note("ec", (q if i >= 0 else -q) - (i if q >= 0 else -i), 16)
        self.theta = (self.theta + (self.f >> 8) + (ec << self.ckp + 2)) % (1 << 28)
        self.f = clamp(self.f + (ec << self.cki), 32, "F")
        quad = (0 if i >= 0 else 1) if q >= 0 else (3 if i >= 0 else 2)
        diff = 0 if self.quad is None else (quad - self.quad) % 4
        self.quad = quad
        note("| |I| - |Q| |", abs(abs(i) - abs(q)), 17)
        note("level", self.level + abs(i) + abs(q) - 4 * abs(abs(i) - abs(q)), 22)
        self.level = max(0, min((1 << 20) - 1, self.level + abs(i) + abs(q) - 4 * abs(abs(i) - abs(q))))
        self.lock = self.level >= 3 << 18 or (self.lock and self.level >= 1 << 18)
        return i, q, quad, diff, self.lock, self.f >> 16, self.d >> 8


def pulse(t):
    """rrc for any array of t"""
    t = np.where(np.abs(t) < 1e-7, 1e-7, t)
    t = np.where(np.abs(np.abs(t) - 1 / 1.4) < 1e-7, 1 / 1.4 + 1e-7, t)
    return np.array([rrc(float(v)) for v in t.ravel()]).reshape(t.shape) / rrc(1e-7)


def transmit(rng, symbols, peak, ppm=0.0, turns=0.0, start=0.3, phase=0.1, ebn0=None):
    """12-bit samples of random quadrants. ppm: symbols come faster than one in 4 samples; turns: carrier offset per symbol."""
    quads = rng.integers(0, 4, symbols)
    val = np.exp(1j * math.pi / 4 * (1 + 2 * quads)) * math.sqrt(2) * peak
    n = int((symbols + 6) * 4 / (1 + ppm * 1e-6))
    t = np.arange(n) / 4 * (1 + ppm * 1e-6) - start - 4
    out = np.zeros(n, complex)
    for i in range(n):
        near = np.arange(max(0, math.ceil(t[i] - 6)), min(symbols, math.floor(t[i] + 6) + 1))
        if len(near):
            out[i] = (val[near] * pulse(t[i] - near)).sum()
    out *= np.exp(2j * math.pi * (phase + turns * t))
    if ebn0 is not None:
        # energy of a symbol: 2 peak^2 * sum of the squared pulse samples; two bits
        eb = peak**2 * float((pulse((np.arange(64) - 31.5) / 4)**2).sum())
        sigma = math.sqrt(eb / 10**(ebn0 / 10) / 2)
        out += sigma * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    clip = lambda v: np.clip(np.floor(v + 0.5), -2048, 2047).astype(int)
    return clip(out.real), clip(out.imag), quads


class Writer:
    def __init__(self):
        self.lines = []

    def put(self, kind, v=0):
        self.lines.append(kind << 60 | v)

    def run(self, name, si, sq, writes={}, quads=None, settle=None, errors=0):
        """writes: sample number -> list of (addr, data) before it. With quads the decisions are compared from symbol settle on."""
        rx = Receiver()
        self.put(1, errors)
        res, where = [], []
        for n, (i, q) in enumerate(zip(si, sq)):
            for a, d in writes.get(n, []):
                self.put(2, a << 16 | d & 0xffff)
                if a:
                    rx.f = ((d & 0xffff ^ 0x8000) - 0x8000) << 16
                else:
                    rx.gains(d >> 10 & 15, d >> 7 & 7, d >> 3 & 15, d & 7)
            self.put(3, (int(q) & 4095) << 12 | int(i) & 4095)
            r = rx.sample(int(i), int(q))
            if r:
                i_, q_, quad, diff, lock, f, d = r
                self.put(4, int(lock) << 36 | diff << 34 | quad << 32 | (q_ & 0xffff) << 16 | i_ & 0xffff)
                self.put(5, (d & 0xffff) << 16 | f & 0xffff)
                res.append(r)
                where.append(len(self.lines))
        if not res:
            return res
        text = ""
        if quads is not None:
            sent = np.diff(quads) % 4
            got = np.array([r[3] for r in res])
            best = min(range(-40, 40), key=lambda o: self.wrong(sent, got, settle, o)[0])
            bad, total, ins = self.wrong(sent, got, settle, best)
            assert bad <= errors, (name, bad, total)
            # the bench repeats the comparison: difference before each decision, inserted from the last line back
            for k, v in reversed(ins):
                self.lines.insert(where[k], 6 << 60 | int(v))
            text = f"{bad} of {total} differences wrong, "
        i, q = np.array([r[:2] for r in res[len(res) // 2:]]).T
        z = np.abs(i) + 1j * np.abs(q)
        text += f"EVM {np.sqrt(np.mean(np.abs(z - z.mean())**2)) / abs(z.mean()) * 100:.1f} % |z| {abs(z.mean()):.0f}, "
        on = [k for k, r in enumerate(res) if r[4]]
        text += f"lock from {on[0] if on else None}, end lock {int(res[-1][4])} freq {res[-1][5]} period {res[-1][6]}"
        print(f"{name}: {len(si)} samples, {len(res)} symbols, {text}")
        return res

    @staticmethod
    def wrong(sent, got, settle, offset):
        ins = [(k, sent[k - offset]) for k in range(settle, len(got)) if 0 <= k - offset < len(sent)]
        if len(ins) < (len(got) - settle) * 3 // 4:
            return 10**9, 0, ins
        return sum(got[k] != v for k, v in ins), len(ins), ins


def gains(cki=7, ckp=4, tki=4, tkp=4):
    return 0, cki << 10 | ckp << 7 | tki << 3 | tkp


def extremes(rng):
    """Samples that bring the filter output, the interpolator and the timing error close to their largest values."""
    sign = np.where(FIR >= 0, 1, -1)[::-1]
    full = lambda s: np.where(s > 0, 2047, -2048)
    out = [np.zeros((2, 5), int)]
    for a, b in ((1, 1), (-1, -1), (1, -1), (-1, 1)):
        out.append(np.stack([full(a * sign), full(b * sign)]))
    # sign patterns of the filter followed by the interpolator at several positions, and of the difference of two symbols
    for mu in (0.5, 0.25, 0.75):
        farrow = np.array([mu * (mu - 1) / 2, 1 - mu * (mu + 1) / 2 + mu, mu * (3 - mu) / 2 - mu + mu * mu, mu * (mu - 1) / 2])
        total = np.convolve(FIR[::-1], farrow)
        for shift in range(4):
            for a, b in ((1, 1), (-1, -1), (1, -1), (-1, 1)):
                p = np.where(total >= 0, 1, -1)
                out.append(np.stack([full(a * p), full(b * p)]))
                out.append(np.zeros((2, shift), int))
    for gap in (3, 4, 5):
        two = np.concatenate([FIR[::-1], np.zeros(gap)]) - np.concatenate([np.zeros(gap), FIR[::-1]])
        p = np.where(two >= 0, 1, -1)
        for a, b in ((1, 1), (-1, -1), (1, -1), (1, 1)):
            out.append(np.stack([full(a * p), full(b * p)]))
    # square waves with periods near two symbols
    for period in (6, 7, 8, 9, 10, 12, 16):
        n = np.arange(160)
        p = np.where((n // (period // 2)) % 2, 1, -1)
        out.append(np.stack([full(p), full(p if period % 4 else -p)]))
    return np.concatenate(out, axis=1)


def thresholds(rng):
    """Constant inputs with the loops nearly off, chosen by trial so that the lock level meets both thresholds exactly.
    Passes of the level: up over 3/4 with a value of 3/4 - 1 on the way, down with 1/4, up with 3/4, down with 1/4 - 1."""
    rx = Receiver()
    rx.gains(0, 0, 0, 0)
    out = []

    def hold(r, value, count, stop):
        """count samples; returns (samples used, levels after the symbols), ends early when stop(level)"""
        levels = []
        for n in range(count):
            if r.sample(*value):
                levels.append(r.level)
                if stop(r.level):
                    return n + 1, levels
        return count, levels

    for up, exact in ((1, (3 << 18) - 1), (0, 1 << 18), (1, 3 << 18), (0, (1 << 18) - 1)):
        limit = 3 << 18 if up else 1 << 18
        # closer in steps that get smaller; zeros empty the filter and leave the level alone
        for size, margin in ((600, 90000), (60, 9000), (10, 1500)):
            near = (lambda v: v > limit - margin) if up else (lambda v: v < limit + margin)
            for value, count in (((size, size) if up else (size, 0), 8000), ((0, 0), 40)):
                n, _ = hold(rx, value, count, near if value[0] else lambda v: False)
                out += [value] * n
        while True:
            t = copy.deepcopy(rx)
            a, b, c, d = (int(v) for v in rng.integers(2, 30, 4))
            first, second = ((a, a + b % 5), (c, c + d % 5)) if up else ((a, b % 3), (c, d % 3))
            count = int(rng.integers(4, 40))
            hold(t, first, count, lambda v: False)
            n, levels = hold(t, second, 400, lambda v: v >= limit + 200 if up else v < limit - 200)
            if exact in levels and (levels[-1] >= limit) == bool(up):
                break
        out += [first] * count + [second] * n
        rx = t
    return np.array(out).T


def one_axis(rail, a):
    """A full-scale symbol on an axis, with the lock level so far above 1/4 that this very symbol switches the lock off."""
    peak = np.zeros((32, 2), int)
    peak[:, rail] = np.where(a * FIR[::-1] >= 0, 2047, -2048)
    for shift in range(4):                         # one of the four puts the peak on a symbol
        for margin in range(50000, 300000, 25000):     # the symbols in front of the peak lower the level too
            rx = Receiver()
            rx.gains(0, 0, 0, 0)
            out = []
            hit = False

            def play(samples, stop=lambda: False):
                nonlocal hit
                for v in samples:
                    before = rx.lock, rx.level
                    r = rx.sample(int(v[0]), int(v[1]))
                    out.append(v)
                    if r and before[0] and not rx.lock:
                        # 2^14 less in the difference of the two magnitudes would leave it on
                        hit = abs(abs(r[0]) - abs(r[1])) >= 1 << 14 and rx.level + (4 << 14) >= 1 << 18
                    if stop():
                        break

            play([(600, 600)] * 1000, lambda: rx.level >= 3 << 18)
            play([(600, 0)] * 1000, lambda: rx.level < (1 << 18) + margin + 110000)
            play([(100, 0)] * 1000, lambda: rx.level < (1 << 18) + margin)
            play([(0, 0)] * (36 + shift))
            play(peak)
            play([(0, 0)] * 36)
            if hit:
                return np.array(out).T
    raise AssertionError((rail, a))


if __name__ == "__main__":
    rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 119)
    w = Writer()

    def signal(name, n, settle, writes={}, errors=0, **kw):
        si, sq, quads = transmit(rng, n, **kw)
        return w.run(name, si, sq, writes, quads, settle, errors)

    noise = rng.integers(-2048, 2048, (2, 400))
    w.run("short, for the resets", *noise[:, :120])                        # the bench relies on the order of the first two
    signal("clean", 700, 400, peak=1000)
    signal("fast clock", 900, 500, peak=1000, ppm=300, turns=0.002, start=0.8)
    signal("slow clock", 900, 500, peak=1000, ppm=-3000, turns=-0.002, start=0.55, phase=0.4)
    signal("noise 10 dB", 1000, 500, peak=700, ppm=100, turns=0.001, ebn0=10, errors=3)
    signal("clock +1.4 %", 1300, 1000, {0: [gains(tki=7, tkp=6)]}, peak=1000, ppm=14000)
    signal("clock -1.4 %", 1300, 1000, {0: [gains(tki=7, tkp=6)]}, peak=1000, ppm=-14000)
    signal("carrier +0.03", 700, 400, {0: [(1, 31000)]}, peak=1000, turns=0.03)
    signal("carrier -0.03", 700, 400, {0: [(1, -31000)]}, peak=1000, turns=-0.03, phase=0.7)
    signal("carrier moved by a write", 900, 10**6, {2000: [(1, 9000)]}, peak=1000)
    # lock is lost in noise and comes back
    si, sq, _ = transmit(rng, 500, peak=1400)
    ni, nq = np.clip(np.round(700 * rng.standard_normal((2, 1600))), -2048, 2047).astype(int)
    w.run("lock, noise, lock", np.concatenate([si, ni, si]), np.concatenate([sq, nq, sq]))
    # extremes with the loops nearly off, then with every gain, then with the largest ones: all limits
    e = extremes(rng)
    w.run("extremes, small gains", *e, {0: [gains(0, 0, 0, 0)]})
    w.run("extremes, large timing gains", *e, {0: [gains(0, 0, 15, 7)]})
    w.run("extremes, large gains", *e[:, ::-1], {0: [gains(15, 7, 8, 7)]})
    n = 3200
    kinds = np.repeat(rng.integers(0, 4, n // 40), 40)
    v = np.where(kinds == 0, rng.choice([-2048, 2047], (2, n)), np.where(kinds == 1, rng.integers(-2048, 2048, (2, n)),
        np.where(kinds == 2, rng.integers(-40, 40, (2, n)), np.repeat(rng.integers(-2048, 2048, (2, n // 8)), 8, axis=1))))
    writes = {k: [gains(*(int(rng.integers(m)) for m in (16, 8, 16, 8)))] for k in range(0, n, 25)}
    for k in range(12, n, 200):
        writes[k] = [(1, int(rng.choice([-32768, 32767, rng.integers(-32768, 32768)])))]
    w.run("random words and registers", *v, writes)
    res = w.run("lock thresholds", *thresholds(rng), {0: [gains(0, 0, 0, 0)]})
    assert sum(a[4] != b[4] for a, b in zip(res, res[1:])) == 4
    for rail, a in ((0, 1), (0, -1), (1, 1), (1, -1)):
        w.run(f"full scale on axis {rail}, sign {a}", *one_axis(rail, a), {0: [gains(0, 0, 0, 0)]})
    w.put(15, len(w.lines))
    with open("vec.hex", "w") as f:
        f.write("".join(f"{x:x}\n" for x in w.lines))
    print(len(w.lines), "lines, extreme values:", {k: (v if v == 1 else (int(v[0]), int(v[1]))) for k, v in seen.items()})
