#!/usr/bin/env python3
"""Reference model and test vectors for optical_flow.

Works on whole images from the formulas in the header of optical_flow.sv: no raster, no recurrences. Window sums are
differences of cumulative sums in 64-bit integers; brute() repeats single pixels with plain loops and Python integers.

Writes <case>.hex, one 32-bit word per line:
  number of frames, then per frame: cfg_eig_min, W*H pixels, and from the second frame on W*H results
  {eol, sof, ok, v[9:0], u[9:0]}; last word: number of words before it ^ 0xE0F0E0F0.
big.hex holds one checksum per line for the default size; the bench makes those pictures by itself (big_picture). The last
START_LINES checksums belong to the short run, whose two pictures are pictures 0 and 1 with parts exchanged.
"""
import os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else HERE


def smooth(p):
    """Binomial 3x3; the outermost pixels are not defined and left 0."""
    p = p.astype(np.int64)
    s = np.zeros_like(p)
    total = 0
    for dy, wy in ((-1, 1), (0, 2), (1, 1)):
        for dx, wx in ((-1, 1), (0, 2), (1, 1)):
            total = total + wx * wy * p[1 + dy:p.shape[0] - 1 + dy, 1 + dx:p.shape[1] - 1 + dx]
    s[1:-1, 1:-1] = (total + 4) >> 3
    return s


def box(a, r):
    """Sum over the (2r+1) x (2r+1) window around every pixel, 0 outside."""
    n = 2 * r + 1
    z = np.pad(a, ((r + 1, r), (r + 1, r))).cumsum(0).cumsum(1)
    return z[n:, n:] - z[:-n, n:] - z[n:, :-n] + z[:-n, :-n]


def flow(prev, cur, r, iters, tau, trace=None):
    h, w = prev.shape
    si, sj = smooth(prev), smooth(cur)
    yy, xx = np.mgrid[0:h, 0:w]
    inner = (xx >= 2) & (xx <= w - 3) & (yy >= 2) & (yy <= h - 3)
    gx, gy = np.zeros_like(si), np.zeros_like(si)
    gx[:, 1:-1] = si[:, 2:] - si[:, :-2]
    gy[1:-1, :] = si[2:, :] - si[:-2, :]
    u, v = np.zeros_like(si), np.zeros_like(si)
    ok = np.ones((h, w), dtype=bool)
    for k in range(iters):
        x0, y0 = xx + (u >> 6), yy + (v >> 6)
        fx, fy = u & 63, v & 63
        if k == 0:
            m, warped = inner, sj
        else:
            m = inner & (x0 >= 1) & (x0 + 1 <= w - 2) & (y0 >= 1) & (y0 + 1 <= h - 2)
            xa, ya = np.clip(x0, 0, w - 2), np.clip(y0, 0, h - 2)
            warped = ((64 - fy) * ((64 - fx) * sj[ya, xa] + fx * sj[ya, xa + 1])
                      + fy * ((64 - fx) * sj[ya + 1, xa] + fx * sj[ya + 1, xa + 1]) + 2048) >> 12
        a_, b_ = np.where(m, gx, 0), np.where(m, gy, 0)
        t_ = np.where(m, warped - si - ((gx * u + gy * v + 64) >> 7), 0)
        A, B, C, P, Q = (box(z, r) for z in (a_ * a_, a_ * b_, b_ * b_, a_ * t_, b_ * t_))
        P, Q = (P + 8) >> 4, (Q + 8) >> 4
        det = A * C - B * B
        good = (A >= tau) & (C >= tau) & ((A - tau) * (C - tau) >= B * B) & (det != 0)
        d = np.where(good, det, 1)
        new = []
        for num, was in ((B * Q - C * P, u), (B * P - A * Q, v)):
            # 128ths of a pixel, rounded down, then half up to 64ths; clipped first, which keeps the product in 64 bits
            mag = (np.minimum(4 * abs(num), d) * 1024 // d + 1) // 2
            new.append(np.where(good, np.sign(num) * np.minimum(mag, 511), was))
        if trace is not None:
            trace.append(dict(A=A, B=B, C=C, P=P, Q=Q, det=det, good=good, new=new, m=m, inner=inner, u=u, v=v, gt=t_))
        u, v = new
        ok = ok & good
    return u, v, ok


def brute(prev, cur, r, iters, tau, x, y, flows):
    """One pixel of the last iteration with loops; flows = (u, v) before that iteration."""
    h, w = prev.shape
    def s(p, a, b):
        return (sum(int(p[b + j][a + i]) * (2 - abs(i)) * (2 - abs(j)) for i in (-1, 0, 1) for j in (-1, 0, 1)) + 4) // 8
    A = B = C = P = Q = 0
    for b in range(max(y - r, 2), min(y + r, h - 3) + 1):
        for a in range(max(x - r, 2), min(x + r, w - 3) + 1):
            fu, fv = int(flows[0][b][a]), int(flows[1][b][a])
            ax, ay = a + fu // 64, b + fv // 64
            if iters > 1 and not (1 <= ax and ax + 1 <= w - 2 and 1 <= ay and ay + 1 <= h - 2):
                continue
            ex, ey = fu % 64, fv % 64
            if iters > 1:
                j = (s(cur, ax, ay) * (64 - ex) * (64 - ey) + s(cur, ax + 1, ay) * ex * (64 - ey)
                     + s(cur, ax, ay + 1) * (64 - ex) * ey + s(cur, ax + 1, ay + 1) * ex * ey + 2048) // 4096
            else:
                j = s(cur, a, b)
            gx = s(prev, a + 1, b) - s(prev, a - 1, b)
            gy = s(prev, a, b + 1) - s(prev, a, b - 1)
            gt = j - s(prev, a, b) - (gx * fu + gy * fv + 64) // 128
            A += gx * gx; B += gx * gy; C += gy * gy; P += gx * gt; Q += gy * gt
    P, Q = (P + 8) // 16, (Q + 8) // 16
    det = A * C - B * B
    if det == 0 or A < tau or C < tau or (A - tau) * (C - tau) < B * B:
        return int(flows[0][y][x]), int(flows[1][y][x]), False
    res = []
    for num in (B * Q - C * P, B * P - A * Q):
        q = (2 * 2048 * abs(num) + det) // (2 * det)               # 32*num/det pixels in 64ths, half up
        res.append((1 if num > 0 else -1) * min(q, 511))
    return res[0], res[1], True


def texture(rng, w, h, terms=14, lo=5.0, hi=16.0):
    """Sum of plane waves with periods lo..hi pixels; returns a function of the displacement."""
    th, per, ph = rng.uniform(0, 2 * np.pi, terms), rng.uniform(lo, hi, terms), rng.uniform(0, 2 * np.pi, terms)
    yy, xx = np.mgrid[0:h, 0:w].astype(float)
    def at(dx, dy):
        z = sum(np.cos(2 * np.pi / p * ((xx - dx) * np.cos(t) + (yy - dy) * np.sin(t)) + f) for t, p, f in zip(th, per, ph))
        return np.clip(np.rint(127.5 + z * 34), 0, 255).astype(np.int64)
    return at


def strongest(r):
    """Column pattern of 0/255 that makes the sum of gx*gx largest (all patterns of 2r+5 columns)."""
    n = 2 * r + 5
    bits = (np.arange(1 << n)[:, None] >> np.arange(n)) & 1
    g = bits[:, 4:] + 2 * bits[:, 3:-1] - 2 * bits[:, 1:-3] - bits[:, :-4]
    e = (g * g).sum(1)
    return bits[int(e.argmax())] * 255


def pictures(rng, w, h, r):
    """Frame list [(tau, picture)]; tau -1: the smaller eigenvalue of one pixel exactly, -2: one more than
    that, -3: the larger one exactly."""
    t1, t2 = texture(rng, w, h), texture(rng, w, h, lo=9, hi=24)
    noise = lambda: rng.integers(0, 256, (h, w))
    checks = lambda s: np.where(((np.mgrid[0:h, 0:w] // s).sum(0) & 1) == 1, 255, 0)
    yy, xx = np.mgrid[0:h, 0:w]
    pat = strongest(r)
    pat = np.resize(pat, w)
    mirror = lambda p: p[:, abs(xx[0] - w // 2)]                    # even about a column: no mixed term there
    slant = lambda k: np.where((2 * xx + yy + k) % 13 < 6, 250, 5) + rng.integers(0, 6, (h, w))
    across = lambda k: np.clip(mirror(np.tile(t2(k, 0)[h // 2], (h, 1))) + yy // 2, 0, 255)     # A much larger than C
    down = lambda k: np.clip(np.tile(t2(0, k)[:, w // 2:w // 2 + 1], (1, w)) + abs(xx - w // 2) // 2, 0, 255)
    cols, rows = np.tile(pat, (h, 1)), np.tile(np.resize(strongest(r), h)[:, None], (1, w))
    rough = lambda p: abs(p - rng.integers(0, 12, (h, w)))          # largest sums, but not along one direction only
    F = [(0, t1(0, 0)), (500, t1(0.5, 0.25)), (500, t1(1.8, -0.9)), (2000, t1(0.4, 0.6)), (0, t2(0, 0)),
         (1000, t2(2.6, 1.9)), (0, t2(-1.7, 5.1)), (0, noise()), (0, noise()), (1 << 20, noise()), (0, checks(5)),
         (0, np.roll(checks(5), 1, 1)), (0, cols), (0, 255 - cols), (100, rows), (0, 255 - rows), (0, np.full((h, w), 77)),
         (0, t1(0, 0)), ((1 << 26) - 1, mirror(t1(0, 0))), (-1, mirror(t1(0, 0.3))), (-2, mirror(t1(0, 0.5))), (0, np.full((h, w), 255)),
         (0, np.zeros((h, w), dtype=np.int64)), (0, noise() // 128 * 255), (0, noise() // 128 * 255), (1, checks(7)),
         (0, np.clip(8 * xx + 5 * yy, 0, 255)), (0, np.clip(8 * xx + 5 * yy + 30, 0, 255)), (0, t2(0, 0)), (0, t2(-3.5, -3.0)), (0, slant(0)), (0, slant(5)), (0, slant(1)), (0, slant(8)),
         (0, across(0)), (-3, across(0.4)), (0, down(0)), (-3, down(0.4)),
         (0, rough(cols)), (0, rough(255 - cols)), (0, rough(rows)), (0, rough(255 - rows))]
    for sign in (1, -1):                                            # brighter where the last one rises, or falls: largest gx*gt, gy*gt
        s = smooth(F[-1][1])
        F.append((0, np.where(sign * (np.roll(s, -1, 0) - np.roll(s, 1, 0)) > 0, 255, 0)))
        F.append((0, rough(cols)))
        s = smooth(F[-1][1])
        F.append((0, np.where(sign * (np.roll(s, -1, 1) - np.roll(s, 1, 1)) > 0, 255, 0)))
        F.append((0, rough(rows)))
    # diagonal stripes and the sign of their slope; chosen by a search at 40x32 with three iterations, where they give the largest
    # gx*u + gy*v (above 2048, the bound is about 2550)
    for p, k, s, sign in ((10, 4, -1, -1), (10, 8, 1, 1), (11, 1, 1, 1)):
        z = np.where((xx + s * yy + 4 * h + k) % p * 2 < p, 255, 0)
        F.append((0, abs(z - np.random.default_rng(0).integers(0, 8, (h, w)))))
        z = smooth(F[-1][1])
        z = np.roll(z, -1, 1) - np.roll(z, 1, 1) + s * (np.roll(z, -1, 0) - np.roll(z, 1, 0))
        F.append((0, np.where(sign * z > 0, 255, 0)))
    return F


def single_bits(w, h):
    """27 more frames: thresholds 0, 2^0, 2^1 .. 2^25, one bit each. The picture before the one with 2^k is noise of a strength that
    puts smaller eigenvalues of 3x3 windows on both sides of 2^k up to 2^17; the larger thresholds are above all of them."""
    rng = np.random.default_rng(77)
    F = []
    for k in range(27):
        a = max(1, round(1.5 * 2 ** (k / 2)))
        base = 0 if a > 64 else 100 + 3 * (k % 2)                   # weak pictures: a change of brightness makes the flow visible
        pic = base + rng.integers(0, a + 1, (h, w)) if a < 256 else 255 * rng.integers(0, 2, (h, w))
        F.append((0 if k == 0 else 1 << (k - 1), pic))
    return F


cover = {}


def write_case(name, w, h, r, iters, seed, bits=False):
    rng = np.random.default_rng(seed)
    F = pictures(rng, w, h, r)
    if bits:
        F += single_bits(w, h)
    words = [len(F)]
    st = cover.setdefault(name, dict.fromkeys(("sat", "out", "bad", "late", "edge", "neg8", "pos7", "maxA", "maxP", "maxT"), 0))
    for n, (tau, pic) in enumerate(F):
        if n:
            prev = F[n - 1][1]
            mark = None
            if tau < 0:
                tr = []
                flow(prev, pic, r, 1, 0, tr)
                A, B, C_ = (tr[0][q][h // 2, w // 2] for q in "ABC")
                assert B == 0 and min(A, C_) > 0 and (tau != -3 or (A > C_) == (n == 35))
                mark = tau == -1
                tau = int(max(A, C_)) if tau == -3 else int(min(A, C_)) + (tau == -2)
            tr = []
            u, v, ok = flow(prev, pic, r, iters, tau, tr)
            if bits and n > len(F) - 27:                             # the one bit of the threshold decides many pixels
                ok0 = flow(prev, pic, r, iters, 0)[2]
                assert tau == 1 << (n - len(F) + 26) and (ok0 & ~ok).sum() >= 8 and (tau > 1 << 16 or ok.sum() >= 4)
            if mark is not None:
                assert tr[0]["good"][h // 2, w // 2] == mark
                st["edge"] += 1
            for _ in range(12):
                x, y = int(rng.integers(w)), int(rng.integers(h))
                su, sv, g = brute(prev, pic, r, iters, tau, x, y, (tr[-1]["u"], tr[-1]["v"]))
                assert g == tr[-1]["good"][y, x] and (su, sv) == (tr[-1]["new"][0][y, x], tr[-1]["new"][1][y, x])
            for k, t in enumerate(tr):
                st["sat"] += int((abs(t["new"][0]) == 511).sum() + (abs(t["new"][1]) == 511).sum())
                st["out"] += int((t["inner"] & ~t["m"]).sum())
                st["bad"] += int((~t["good"]).sum())
                st["maxA"] = max(st["maxA"], int(t["A"].max()), int(t["C"].max()))
                st["maxT"] = max(st["maxT"], int((abs(t["gt"]) * (box(t["good"].astype(np.int64), r) > 0)).max()))
                st["maxP"] = max(st["maxP"], int(abs(t["P"]).max()), int(abs(t["Q"]).max()))
                if k:
                    st["late"] += int((~t["good"] & tr[0]["good"]).sum())
                    for q in ("u", "v"):
                        st["neg8"] += int((t["m"] & (t[q] >> 6 == -8)).sum())
                        st["pos7"] += int((t["m"] & (t[q] >> 6 == 7)).sum())
        words.append(tau)
        words += [int(p) for p in pic.ravel()]
        if n:
            yy, xx = np.mgrid[0:h, 0:w]
            res = ((xx == w - 1) << 22) | (((xx == 0) & (yy == 0)) << 21) | (ok.astype(np.int64) << 20) | ((v & 1023) << 10) | (u & 1023)
            words += [int(z) for z in res.ravel()]
    words.append(len(words) ^ 0xE0F0E0F0)
    assert name != "mid" or st["maxT"] > 2048
    assert st["edge"] == 4 and st["sat"] and st["bad"] and (iters == 1 or min(st["out"], st["late"], st["neg8"], st["pos7"]) > 0)
    with open(os.path.join(OUT, name + ".hex"), "w") as f:
        f.write("\n".join("%x" % z for z in words) + "\n")
    print(name, w, h, r, iters, "frames", len(F), "words", len(words), st)


def big_picture(w, h, f):
    yy, xx = np.mgrid[0:h, 0:w]
    tri = lambda p: np.where(p & 256, 511 - (p & 511), p & 511)
    a, b, c = xx * 23 + yy * 9 + f * 31, xx * 65536 - yy * 17 + xx * 5 + f * 22, xx * 7 + yy * 29 + 65536 - f * 40
    p = (tri(a) + tri(b) + 2 * tri(c)) >> 2
    p = np.where((yy >> 6) & 3 == 3, np.where(a & 256, 255, 0), p)
    return (p + ((xx * yy + xx * 7 + f * 3) & 3)).clip(0, 255)


START_LINES = 12


def write_big(w=1920, h=1080, r=7, iters=3, frames=3, tau=20000):
    pics = [big_picture(w, h, f) for f in range(frames)]
    words = [frames, tau]
    yy, xx = np.mgrid[0:h, 0:w]                                     # short run: flow to the lower left, to the upper right in the
    left = (xx < w // 2) | ((xx >= w - 120) & (yy >= 12))           # right half, and at the right edge both, above and below line 12
    pairs = [(pics[n - 1], pics[n]) for n in range(1, frames)] + [(np.where(left, pics[0], pics[1]), np.where(left, pics[1], pics[0]))]
    for n, (prev, cur) in enumerate(pairs, 1):
        u, v, ok = flow(prev, cur, r, iters, tau)
        yy, xx = np.mgrid[0:h, 0:w]
        res = ((xx == w - 1) << 22) | (((xx == 0) & (yy == 0)) << 21) | (ok.astype(np.int64) << 20) | ((v & 1023) << 10) | (u & 1023)
        s = np.zeros(h, dtype=np.uint64)
        for x in range(w):
            s = ((s * np.uint64(16777619)) & np.uint64(0xFFFFFFFF)) ^ res[:, x].astype(np.uint64)
        words += [int(z) for z in (s if n < frames else s[:START_LINES])]
        print("big frame", n, "ok %.2f" % ok.mean(), "u", u.min(), u.max(), "v", v.min(), v.max())
    words.append(len(words) ^ 0xE0F0E0F0)
    with open(os.path.join(OUT, "big.hex"), "w") as f:
        f.write("\n".join("%x" % z for z in words) + "\n")


def accuracy():
    """Known shifts of a smooth texture: the error must shrink with the iterations."""
    rng = np.random.default_rng(5)
    for dx, dy in ((0.5, 0.25), (-1.4, 0.8), (2.2, 1.9)):
        t = texture(rng, 160, 120, lo=12, hi=40)
        e = []
        for iters in (1, 2, 3):
            u, v, ok = flow(t(0, 0), t(dx, dy), 7, iters, 20000)
            c = (slice(16, -16), slice(16, -16))
            e.append(float(np.hypot(u[c] / 64 - dx, v[c] / 64 - dy)[ok[c]].mean()))
        print("shift (%.2f, %.2f): mean error in pixels after 1, 2, 3 iterations: %.3f %.3f %.3f" % (dx, dy, *e))
        assert e[2] < 0.05 and e[2] <= e[0] + 0.005


if __name__ == "__main__":
    accuracy()
    write_case("mid", 40, 32, 2, 3, 1)
    write_case("wide", 33, 27, 7, 2, 2)
    write_case("one", 16, 16, 1, 1, 3, bits=True)
    write_case("two", 16, 16, 1, 2, 6, bits=True)
    write_case("tiny", 16, 17, 1, 4, 5)
    write_big()
