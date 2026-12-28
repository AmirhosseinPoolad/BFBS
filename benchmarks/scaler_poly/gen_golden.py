#!/usr/bin/env python3
"""Writes golden.hex: scaling cases with real interpolation kernels and their expected output.

The expected pixels are computed with exact rationals from the definition of the scaler. Each case
is also compared with a plain floating-point separable convolution (exact phase, unquantised kernel),
which bounds the error of the fixed-point formats; the bound is asserted below.

File: one 32-bit hex word per line. Word 0 = number of cases. Each case: in_w in_h out_w out_h,
hstep hinit vstep vinit, 64*4 H coefficients (phase major), 64*4 V coefficients, input pixels,
output pixels."""
import math, random
from fractions import Fraction as F

TAPS, PH, ONE = 4, 64, 1 << 14

def catmull(x, a=-0.5):
    x = abs(x)
    if x < 1: return (a + 2) * x**3 - (a + 3) * x**2 + 1
    if x < 2: return a * x**3 - 5 * a * x**2 + 8 * a * x - 4 * a
    return 0.0

def lanczos2(x):
    if x == 0: return 1.0
    if abs(x) >= 2: return 0.0
    return 2 * math.sin(math.pi * x) * math.sin(math.pi * x / 2) / (math.pi * x)**2

def tent2(x):                       # triangle of half width 2: a mild low pass for reductions
    return max(0.0, 1 - abs(x) / 2)

def weights(k, frac):
    w = [k(frac + 1 - t) for t in range(TAPS)]
    s = sum(w)
    return [v / s for v in w]

def quantise(k):
    """64 phases of integer weights, each phase summing to exactly 1.0"""
    out = []
    for p in range(PH):
        q = [round(v * ONE) for v in weights(k, p / PH)]
        q[max(range(TAPS), key=lambda i: abs(q[i]))] += ONE - sum(q)
        out.append(q)
    return out

def half_up(v): return math.floor(v + F(1, 2))
def clamp(v, lo, hi): return lo if v < lo else hi if v > hi else v

def axis(n_in, n_out, step, init):
    r = []
    for k in range(n_out):
        pos = F(init, 1 << 20) + k * F(step, 1 << 20)
        c = math.floor(pos)
        r.append(([clamp(c - 1 + t, 0, n_in - 1) for t in range(TAPS)], math.floor((pos - c) * PH)))
    return r

def scale(img, iw, ih, ow, oh, hs, hi, vs, vi, hc, vc):
    ax, ay = axis(iw, ow, hs, hi), axis(ih, oh, vs, vi)
    mid = [[[clamp(half_up(F(sum(hc[p][t] * img[y][ix[t]][c] for t in range(TAPS)), ONE) * 4), -8192, 8191)
             for c in range(3)] for ix, p in ax] for y in range(ih)]
    return [[[clamp(half_up(F(sum(vc[p][t] * mid[iy[t]][x][c] for t in range(TAPS)), 4 * ONE)), 0, 1023)
              for c in range(3)] for x in range(ow)] for iy, p in ay]

def scale_float(img, iw, ih, ow, oh, hk, vk):
    def tab(n_in, n_out, k):
        r = []
        for i in range(n_out):
            pos = (i + 0.5) * n_in / n_out - 0.5
            c = math.floor(pos)
            r.append(([clamp(c - 1 + t, 0, n_in - 1) for t in range(TAPS)], weights(k, pos - c)))
        return r
    ax, ay = tab(iw, ow, hk), tab(ih, oh, vk)
    mid = [[[sum(w[t] * img[y][ix[t]][c] for t in range(TAPS)) for c in range(3)] for ix, w in ax] for y in range(ih)]
    return [[[clamp(sum(w[t] * mid[iy[t]][x][c] for t in range(TAPS)), 0, 1023) for c in range(3)]
             for x in range(ow)] for iy, w in ay]

def picture(w, h, rng):             # gradient, disc and stripes: smooth areas and hard edges
    im = []
    for y in range(h):
        row = []
        for x in range(w):
            r = 1023 if (x - w / 2)**2 + (y - h / 2)**2 < (min(w, h) / 3)**2 else 0
            g = round(1023 * (x + y) / (w + h - 2))
            b = 1000 if (x // 3 + y // 3) % 2 else 20
            row.append([r, g, clamp(b + rng.randrange(-20, 24), 0, 1023)])
        im.append(row)
    return im

def main():
    rng = random.Random(62)
    cases = [  # iw ih ow oh  h-kernel v-kernel
        (12, 8, 24, 16, catmull, catmull),
        (24, 18, 16, 12, tent2, tent2),
        (20, 9, 13, 20, tent2, lanczos2),
        (9, 16, 25, 7, lanczos2, tent2)]
    words = [len(cases)]
    for iw, ih, ow, oh, hk, vk in cases:
        img = picture(iw, ih, rng)
        step = [((a << 20) + b // 2) // b for a, b in ((iw, ow), (ih, oh))]
        init = [(s - (1 << 20)) // 2 + (1 << 13) for s in step]     # centre aligned, phase to nearest
        hc, vc = quantise(hk), quantise(vk)
        out = scale(img, iw, ih, ow, oh, step[0], init[0], step[1], init[1], hc, vc)
        ref = scale_float(img, iw, ih, ow, oh, hk, vk)
        err = max(abs(out[y][x][c] - ref[y][x][c]) for y in range(oh) for x in range(ow) for c in range(3))
        print(f"{iw}x{ih} -> {ow}x{oh}: max difference to float {err:.2f} of 1023")
        assert err < 8              # 1/128 pixel phase error times the largest slope, both axes
        words += [iw, ih, ow, oh, step[0], init[0], step[1], init[1]]
        words += [q for p in hc for q in p] + [q for p in vc for q in p]
        words += [p[0] | p[1] << 10 | p[2] << 20 for im in (img, out) for row in im for p in row]
    with open("golden.hex", "w") as f:
        for w in words: f.write(f"{w & 0xffffffff:x}\n")
    print(len(words), "words")

if __name__ == "__main__":
    main()
