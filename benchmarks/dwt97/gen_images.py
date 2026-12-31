#!/usr/bin/env python3
"""Writes small.hex and full.hex, images and expected coefficients for tb_dwt97.

The expected values come from an integer model that transforms whole images, one row or column at a time, with
mirrored indices. Every result is also compared with a double-precision convolution of the image with the 9/7
analysis filters of JPEG 2000, which knows nothing of the lifting steps.

usage: gen_images.py [seed]

Hexadecimal words: per image  cols, rows, levels, flags (1: speed test, 2: reset test, 8: largest values), number of beats, then
the samples, then for every level its beats {out_lo_v, out_hi_v, out_lo, out_hi}, row by row, columns L0 H0 L1 H1 ..
A beat without any coefficient (it is not sent) is 0. A word ffffffff ends the file."""
import sys
from pathlib import Path
import numpy as np

DW, F = 12, 6
A, B, G, D = -1.586134342059924, -0.052980118572961, 0.882911075530934, 0.443506852043971
K = 1.230174104914001
rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
FULL = 1 << (DW - 1)


# ------------------------------------------------------------------ integer model
def mul(c, v, half=32768):
    return (round(c * 65536) * v + half) >> 16


def mirror(i, n):
    i = abs(i)
    return 2 * (n - 1) - i if i >= n else i


def lift(a, trace):
    """1-D transform of the columns of a, unscaled: even places low, odd places high"""
    a, n = a.copy(), len(a)
    for start, c in ((1, A), (0, B), (1, G), (0, D)):
        i = np.arange(start, n, 2)
        lo, hi = [mirror(k - 1, n) for k in i], [mirror(k + 1, n) for k in i]
        s = a[lo] + a[hi]
        a[i] += mul(c, s)
        trace.append(max(np.abs(a[i]).max(), np.abs(s).max() // 2))
    return a


def forward(img, levels):
    out, ll, trace = [], img.astype(np.int64) << F, []
    for _ in range(levels):
        t = lift(lift(ll.T, trace).T, trace)
        t[0::2, 0::2] = mul(1 / K ** 2, t[0::2, 0::2])
        t[1::2, 1::2] = mul(K ** 2, t[1::2, 1::2])
        out.append(t)
        ll = t[0::2, 0::2]
    assert max(trace) < 1 << (DW + 3 + F)           # no value leaves the DW+10 bits of the design
    peak[0] = max(peak[0], max(trace))
    return out


# ------------------------------------------------------------------ reference: convolution
H0 = [0.6029490182363579, 0.2668641184428723, -0.07822326652898785, -0.01686411844287495, 0.02674875741080976]
H1 = [1.115087052456994, -0.5912717631142470, -0.05754352622849957, 0.09127176311424948]


def filt(a, start, taps):
    n = len(a)
    r = []
    for k in range(start, n, 2):
        r.append(taps[0] * a[k] + sum(t * (a[mirror(mirror(k - j, n), n)] + a[mirror(mirror(k + j, n), n)])
                                      for j, t in enumerate(taps) if j))
    return np.array(r).reshape(len(r), *a.shape[1:])


def reference(img, levels):
    out, ll = [], img.astype(float)
    for _ in range(levels):
        t = np.zeros_like(ll)
        rows = np.zeros_like(ll)
        rows[:, 0::2] = filt(ll.T, 0, H0).T
        rows[:, 1::2] = filt(ll.T, 1, H1).T
        t[0::2] = filt(rows, 0, H0)
        t[1::2] = filt(rows, 1, H1)
        out.append(t)
        ll = t[0::2, 0::2]
    return out


# ------------------------------------------------------------------ images
def pattern_max(n, level, node, sign, part):
    """full-scale image that drives one node of the lifting network to its largest value: the signs of its impulse
    response. node 0..3: the row steps, 4..11: the column steps behind the low or the high output of the rows,
    12..23: the same for the sum of the two neighbours that a step multiplies"""
    def steps(m):                                   # rows: values after every step, then sums, as functions of the input
        x, r, q = np.eye(m), [], []
        for start, c in ((1, A), (0, B), (1, G), (0, D)):
            i = np.arange(start, m, 2)
            q.append(x[[mirror(k - 1, m) for k in i]] + x[[mirror(k + 1, m) for k in i]])
            x[i] += c * q[-1]
            r.append(x[i].copy())
        return r + q
    low, m = np.eye(n), n
    for _ in range(level):
        low = steps(m)[3] @ low / K
        m = len(low)
    st = [s @ low for s in steps(m)]
    mid = lambda s: s[int(np.abs(s).sum(1).argmax()) if part else len(s) // 2]
    node, s = node % 12, node // 12 * 4
    if node < 4:
        v, h = mid(low), mid(st[node + s])
    else:
        v, h = mid(st[node % 4 + s]), mid(st[3 if node < 8 else 2])
    p = np.outer(v, h) * sign
    return np.where(p >= 0, FULL - 1, -FULL)


def noise(h, w, amp=FULL):
    return rng.integers(-amp, amp, (h, w))


def smooth(h, w):
    y, x = np.mgrid[0:h, 0:w]
    s = 700 * np.sin(x / 17 + y / 11) + 500 * np.cos(y / 5 - x / 40) + 400 * ((x // 9 + y // 7) % 2) + rng.normal(0, 20, (h, w))
    return np.clip(np.rint(s), -FULL, FULL - 1).astype(int)


def ties(place):
    """3 x 3 image, one level, in which a product of one place lies halfway between two results, and rounding it down
    instead of up changes a coefficient. place 0..3: the row steps, 4..7: the column steps, 8: LL, 9: HH scaling"""
    def run(p, down):
        v, k = p << F, 0
        for axis in (1, 0):
            v = np.moveaxis(v, axis, 0).copy()
            for start, c in ((1, A), (0, B), (1, G), (0, D)):
                i = np.arange(start, 3, 2)
                v[i] += mul(c, v[[mirror(j - 1, 3) for j in i]] + v[[mirror(j + 1, 3) for j in i]], 32768 - (k == down))
                k += 1
            v = np.moveaxis(v, 0, axis)
        v[0::2, 0::2] = mul(1 / K ** 2, v[0::2, 0::2], 32768 - (down == 8))
        v[1::2, 1::2] = mul(K ** 2, v[1::2, 1::2], 32768 - (down == 9))
        return v
    while True:
        p = rng2.integers(-FULL, FULL, (3, 3, 50000))
        hit = np.nonzero((run(p, -1) != run(p, place)).any((0, 1)))[0]
        if len(hit):
            return p[:, :, hit[0]]


rng2 = np.random.default_rng(97)
tie_images = [ties(k) for k in range(10)]
words, stats, peak, worst = [], [0, 0], [0], [0.0]


def add(img, levels, flags=0):
    img = np.asarray(img)
    h, w = img.shape
    res = forward(img, levels)
    for a, b in zip(res, reference(img, levels)):
        worst[0] = max(worst[0], np.abs(a / 2 ** F - b).max())
    beats, mask = [], (1 << DW + 10) - 1
    for l, t in enumerate(res):
        for y in range(0, len(t), 2):
            for x in range(t.shape[1]):
                lv, hv = x % 2 == 1 or l == levels - 1, y + 1 < len(t)
                lo, hi = int(t[y, x]) & mask if lv else 0, int(t[y + 1, x]) & mask if hv else 0
                beats.append(lv << 45 | hv << 44 | lo << 22 | hi)
    words.extend([w, h, levels, flags, len(beats)])
    words.extend(int(v) & 0xfff for v in img.flat)
    words.extend(beats)
    stats[0] += 1
    stats[1] += h * w


def finish(name):
    words.append(0xffffffff)
    Path(__file__).with_name(name).write_text("".join(f"{x:x}\n" for x in words))
    print(f"{name}: {stats[0]} images, {stats[1]} samples, {len(words)} words; largest value {peak[0] / 2 ** F / FULL:.2f} times "
          f"full scale; largest difference to the convolution {worst[0]:.3f} of a sample step")
    words.clear()
    stats[:], peak[:], worst[:] = [0, 0], [0], [0.0]


# small.hex: up to 64 columns
for w, h, l in ((9, 7, 2), (10, 5, 3), (3, 2, 1), (17, 17, 5)):
    add(noise(h, w), l, 2)
for w in range(2, 13):                              # all small sizes
    for h in range(2, 13):
        add(noise(h, w), int(rng.integers(1, 1 + min(5, int(np.log2(min(w, h) - 1) + 1) if min(w, h) > 2 else 1))))
for l in range(1, 6):                               # the least size for every number of levels, both ways
    m = 2 ** (l - 1) + 1
    add(noise(m, m), l)
    add(noise(m, 64), l)
    add(noise(20 + l, m), l)
for v in (FULL - 1, -FULL):
    add(np.full((20, 33), v), 5)
y, x = np.mgrid[0:24, 0:24]
for s in (x, y, x + y):                             # the highest frequencies
    add(np.where(s % 2, FULL - 1, -FULL), 3)
for p in tie_images:
    add(p, 1)
for w, h in ((64, 36), (63, 40), (61, 33)):
    add(smooth(h, w), 5)
for w, h, l in ((64, 34, 5), (64, 20, 1), (63, 33, 3), (64, 33, 2), (48, 33, 5), (40, 34, 5), (32, 35, 5), (24, 64, 5), (17, 64, 5), (16, 64, 4), (16, 64, 1),
                (18, 63, 5), (19, 64, 3), (20, 50, 5), (23, 41, 2), (16, 33, 3)):         # speed
    add(noise(h, w), l, 1)
finish("small.hex")

# full.hex: the default size (the longer images of that size are made by the bench)
add(noise(17, 17), 5, 2)
add(noise(40, 17), 5)
add(smooth(17, 520), 5)
add(noise(47, 38), 4)
for level in (0, 1):                                # every node of the network at its largest value
    for node in range(12):
        for sign in (1, -1):
            n = (16, 24)[level]
            add(pattern_max(n, level, node, sign, level), level + 1, 8)
for node in range(12, 24):                           # the sums, at level 2, where most are largest
    for sign in (1, -1):
        add(pattern_max(24, 1, node, sign, 1), 2, 8)
add(noise(3, 2), 1)
for p in tie_images:
    add(p, 1)
finish("full.hex")
