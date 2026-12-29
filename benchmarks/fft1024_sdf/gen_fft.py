#!/usr/bin/env python3
"""gen_fft.py: frames and expected spectra for tb_fft1024_sdf.sv (n16.hex, n64.hex, n256.hex, n1024.hex).

A file is a list of 32-bit words: number of frames F, then per frame {tag, win, inv}, N*CH input words {im, re} and N*CH*2 output
words (re, im), channels of a beat next to each other, beats in natural order; at the end the word 0xfedcba98.

The expected values come from an integer model of the arithmetic only: the N-point transform is split into four transforms of a
quarter of the length (outputs 4k, 4k+2, 4k+1, 4k+3) until single points are left, with products rounded where the header of the
design says so. Every frame is also compared with the sum that defines the transform, in floating point."""

import cmath
import math
import random
import sys

FULL = 32768


def rnd(v, s):
    return (v + (1 << (s - 1))) >> s


def win(kind, n, N):
    c1, c2 = math.cos(2 * math.pi * n / N), math.cos(4 * math.pi * n / N)
    return [1.0, 0.5 - 0.5 * c1, 0.54 - 0.46 * c1, 0.42 - 0.5 * c1 + 0.08 * c2][kind]


def q(v, bits):
    return math.floor(v * (1 << bits) + 0.5)


peak = {}


def fits(v, bits, where):
    a = max(max(v[0], -v[0] - 1), max(v[1], -v[1] - 1))
    peak[where] = max(peak.get(where, 0), a / (1 << (bits - 1)))
    assert a < 1 << (bits - 1), "overflow in " + where


def split(x, inv, width, level):
    """x: list of (re, im); returns the transform in natural order"""
    M = len(x)
    if M == 1:
        return x
    h, out = M // 4, [None] * M
    s = 1 if inv else -1
    part = [[], [], [], []]
    for n in range(h):
        a, b, c, d = x[n], x[n + h], x[n + 2 * h], x[n + 3 * h]
        # terms with factors 1, r^m, r^2m, r^3m where r = s*j is a quarter turn and m = 0, 2, 1, 3
        rot = {0: lambda v: v, 1: lambda v: (-s * v[1], s * v[0]), 2: lambda v: (-v[0], -v[1]), 3: lambda v: (s * v[1], -s * v[0])}
        for p, m in enumerate((0, 2, 1, 3)):
            t = [a, rot[m % 4](b), rot[2 * m % 4](c), rot[3 * m % 4](d)]
            v = (sum(z[0] for z in t), sum(z[1] for z in t))
            fits(v, width + 2, "sum %d" % level)
            if h > 1:
                ang = 2 * math.pi * m * n / M
                wr, wi = q(math.cos(ang), 16), s * q(math.sin(ang), 16)
                v = (rnd(v[0] * wr - v[1] * wi, 16), rnd(v[0] * wi + v[1] * wr, 16))
                fits(v, width + 2 + (level == 0), "product %d" % level)
            part[p].append(v)
    for p, m in enumerate((0, 2, 1, 3)):
        out[m::4] = split(part[p], inv, width + 2 + (level == 0), level + 1)
    return out


def transform(x, inv, kind):
    N = len(x)
    y = []
    for n, v in enumerate(x):
        w = q(win(kind, n, N), 17)
        y.append((rnd(v[0] * w, 16), rnd(v[1] * w, 16)))
    return split(y, inv, 17, 0)


worst = {}


def compare(x, inv, kind, X, bins):
    """largest distance from the definition, in units of the last place, over the given bins"""
    N = len(x)
    s = 1 if inv else -1
    turn = [cmath.exp(s * 2j * math.pi * k / N) for k in range(N)]
    w = [win(kind, n, N) * complex(*x[n]) * 2 for n in range(N)]
    for k in bins:
        e = abs(sum(w[n] * turn[n * k % N] for n in range(N)) - complex(*X[k]))
        worst[N] = max(worst.get(N, 0), e)


def frames(N, CH, count, r):
    lim = lambda v: max(-FULL, min(FULL - 1, int(round(v))))
    corner = lambda z: (FULL - 1 if z.real > 0 else -FULL, FULL - 1 if z.imag > 0 else -FULL)
    out = []
    for f in range(count):
        kind, inv = f % 4, f // 4 % 2
        ch = []
        for c in range(CH):
            t = (f + 3 * c) % 10
            k = r.randrange(N)
            ph = cmath.exp(2j * math.pi * r.random())
            if t == 0:
                x = [(r.randrange(-FULL, FULL), r.randrange(-FULL, FULL)) for _ in range(N)]
            elif t == 1:                                                 # one sample
                x = [(0, 0)] * N
                x[k] = (r.randrange(-FULL, FULL), -FULL)
            elif t == 2:                                                 # a tone
                x = [(lim(z.real), lim(z.imag)) for z in (32000 * ph * cmath.exp(2j * math.pi * k * n / N) for n in range(N))]
            elif t == 3:
                x = [(-FULL, -FULL)] * N
            elif t == 4:                                                 # largest sum in bin k: every term near the same direction
                x = [corner(ph * cmath.exp((-1 if inv else 1) * 2j * math.pi * k * n / N)) for n in range(N)]
            elif t == 5:                                                 # small values: rounding
                x = [(r.randrange(-3, 4), r.randrange(-3, 4)) for _ in range(N)]
            elif t == 6:
                x = [(FULL - 1, FULL - 1) if n % 2 else (-FULL, -FULL) for n in range(N)]
            elif t == 7:                                                 # turned by an odd multiple of 45 degrees
                k = k * 4 % N + 1
                x = [corner(cmath.exp((-1 if inv else 1) * 2j * math.pi * (k * n / N + 0.125 * (n * 4 // N % 2)))) for n in range(N)]
            elif t == 8:                                                 # products with a fraction of exactly one half
                x = [(16384 * r.randrange(-2, 2), 16384 * r.randrange(-2, 2)) for _ in range(N)]
            else:                                                        # two tones between bins
                x = [(lim(z.real), lim(z.imag)) for z in (16000 * cmath.exp(2j * math.pi * (k + 0.4) * n / N) + 300 * ph * cmath.exp(
                    2j * math.pi * (k * 3 + 0.7) * n / N) for n in range(N))]
            ch.append(x)
        out.append((f * 7 % 16, kind, inv, ch))
    return out


def main():
    for N, CH, count, seed in ((16, 1, 80, 1), (64, 3, 40, 2), (256, 1, 20, 3), (1024, 2, 10, 4)):
        r = random.Random(seed)
        words = [count]
        for tag, kind, inv, ch in frames(N, CH, count, r):
            X = [transform(x, inv, kind) for x in ch]
            for x, y in zip(ch, X):
                compare(x, inv, kind, y, range(N) if N <= 64 else r.sample(range(N), 24))
            words.append(tag << 4 | kind << 1 | inv)
            words += [(x[n][1] & 0xffff) << 16 | x[n][0] & 0xffff for n in range(N) for x in ch]
            words += [y[n][i] & 0xffffffff for n in range(N) for y in X for i in (0, 1)]
        assert worst[N] < N, "model too far from the definition"
        words.append(0xfedcba98)
        with open("n%d.hex" % N, "w") as f:
            f.write("".join("%x\n" % w for w in words))
        print("N = %d: %d frames, %d words, largest error %.2f units of the last place" % (N, count, len(words), worst[N]))
        print("   part of the range used:", ", ".join("%s %.3f" % (k, peak[k]) for k in sorted(peak)))
        peak.clear()


if __name__ == "__main__":
    main()
