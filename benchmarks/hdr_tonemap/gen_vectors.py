#!/usr/bin/env python3
"""Test vectors for hdr_tonemap: integer model of the function in the header of hdr_tonemap.sv, with direct sums over
each window, and a check of that model against the same filter in floating point.

usage: gen_vectors.py            writes small.hex (R = 2, MAXW = 64), one.hex and reset.hex (R = 1, MAXW = 16), mid.hex (R = 7, MAXW = 32),
                                 thin.hex (R = 1, MAXW = 4096), tall.hex (R = 16, MAXW = 16), full.hex (R = 16, MAXW = 4096)
Stops if a result differs by more than 0.8 of a step from the filter in floating point, or if no gain reaches both limits.
File: one 64-bit word per line, {tag[63:60], payload}:
  1 register write {addr[35:32], data[31:0]}      2 input pixel {rgb[47:0]}         3 result {eof, eol, rgb[29:0]}
  4 register to be read and compared {addr, data}, after the pixels before it
  5 generated picture {kind[59:56], seed[55:32], width[31:16], height[15:0]}, function picture()
  6 hash of a line of results, function line_hash()                                15 end, with the number of words before it
"""
import math, os, random, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

def rnd(x, s): return (x + (1 << (s - 1))) >> s          # shift right by s, to nearest, halves up

# ---- function tables: value at the start of a segment and step to the next one, interpolated and truncated ----
def srgb(x): return 12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055

class Table:
    def __init__(self, f, aw, fw, scale):
        self.t = [int(scale * f(i / 2 ** aw) + 0.5) for i in range(2 ** aw + 1)]
        self.fw = fw
    def __call__(self, x):
        i, f = x >> self.fw, x & ((1 << self.fw) - 1)
        d = self.t[i + 1] - self.t[i]
        return self.t[i] + (d * f >> self.fw) if d >= 0 else self.t[i] - (-d * f >> self.fw)

LOG  = Table(lambda x: math.log(1 + x) / math.log(2), 8, 7, 131072.0)
RCP  = Table(lambda x: 1 / (1 + x), 10, 13, 16777216.0)
EXP  = Table(lambda x: 2.0 ** x, 8, 6, 65536.0)
CODE = Table(srgb, 10, 6, 261888.0)

def log_lum(y):
    if y < 2: return 0
    e = y.bit_length() - 1
    return min(65535, e * 4096 + rnd(LOG((y << (15 - e)) & 32767), 5))

def ratio(v, d):                                          # v / d, Q1.15
    if d == 0: return 0
    s = d.bit_length() - 24                               # d = 1.x with 23 fractional bits, truncated
    m = d >> s if s >= 0 else d << -s
    n = v >> (s - 1) if s >= 1 else v << (1 - s)
    return rnd(n * RCP(m & 0x7FFFFF), 33)

class Settings:
    def __init__(self, **k):
        self.w = (13933, 46871, 4732); self.eps = 4096; self.kb = 8192; self.kd = 16384; self.anchor = self.target = 65535
        self.__dict__.update(k)
    def regs(self): return [*self.w, self.eps, self.kb, self.kd, self.anchor, self.target]

def boxes(H, W, R):
    for y in range(H):
        for x in range(W):
            yield y, x, slice(max(0, y - R), y + R + 1), slice(max(0, x - R), x + R + 1)

def tonemap(img, s, R, seen=None):
    """img: H x W x 3 integers. Returns the H x W x 3 result and L."""
    H, W, _ = img.shape
    I = img.astype(object)
    L = np.zeros((H, W), dtype=np.int64)
    for y in range(H):
        for x in range(W):
            L[y, x] = log_lum(min(65535, rnd(sum(int(c) * w for c, w in zip(I[y, x], s.w)), 16)))
    a = np.zeros((H, W), dtype=np.int64); b = np.zeros((H, W), dtype=np.int64)
    out = np.zeros((H, W, 3), dtype=np.int64)
    for y, x, ys, xs in boxes(H, W, R):
        k = L[ys, xs]; n = k.size; s1 = int(k.sum()); s2 = int((k * k).sum())
        v = n * s2 - s1 * s1
        a[y, x] = q = ratio(v, v + (s.eps * n * n << 10))
        b[y, x] = rnd((32768 - q) * rnd(s1 * (2 ** 25 // n), 22), 18)
    for y, x, ys, xs in boxes(H, W, R):
        n = a[ys, xs].size; r = 2 ** 25 // n; l = int(L[y, x])
        base = rnd(rnd(int(a[ys, xs].sum()) * r, 23) * l, 15) + rnd(int(b[ys, xs].sum()) * r, 23)
        g = rnd((base - 4 * s.anchor) * s.kb + (4 * l - base) * s.kd, 14) + 4 * s.target - 4 * l
        h = max(-2 ** 19, min(2 ** 19 - 1, g))
        if seen is not None: seen.append((g, base))
        m = EXP(h & 16383); e = h >> 14
        for c in range(3):
            p = int(I[y, x, c]) * m                       # 16 fractional bits
            lin = p << (e - 16) if e >= 16 else (((p << 1) >> (16 - e)) + 1) >> 1
            out[y, x, c] = rnd(CODE(min(65535, lin)), 8)
    return out, L

def tonemap_real(img, s, R):
    """The same filter in floating point, without any table or rounding of intermediate values except Y and the held values."""
    H, W, _ = img.shape
    Y = np.minimum(65535, np.floor(img.astype(float) @ np.array(s.w, float) / 65536 + 0.5))
    L = np.log2(np.maximum(Y, 1.0))
    def mean(z):                                          # by integral image
        c = np.zeros((H + 1, W + 1)); c[1:, 1:] = z.cumsum(0).cumsum(1)
        y0 = np.maximum(0, np.arange(H) - R); y1 = np.minimum(H, np.arange(H) + R + 1)
        x0 = np.maximum(0, np.arange(W) - R); x1 = np.minimum(W, np.arange(W) + R + 1)
        t = c[y1][:, x1] - c[y0][:, x1] - c[y1][:, x0] + c[y0][:, x0]
        return t / np.outer(y1 - y0, x1 - x0)
    m = mean(L); var = np.maximum(0.0, mean(L * L) - m * m); var[var < 1e-11] = 0.0
    e = s.eps / 16384
    a = np.where(var + e > 0, var / np.where(var + e > 0, var + e, 1), 0.0)
    base = mean(a) * L + mean((1 - a) * m)
    g = s.target / 4096 + s.kb / 16384 * (base - s.anchor / 4096) + s.kd / 16384 * (L - base) - L
    lin = np.minimum(65535.0, img * np.exp2(np.clip(g, -32, 32))[:, :, None])
    return 1023 * np.vectorize(srgb)(lin / 65536)

# ---- pictures that the bench generates by itself ----
def picture(kind, seed, W, H):
    img = np.zeros((H, W, 3), dtype=np.int64); s = seed
    for y in range(H):
        for x in range(W):
            s ^= (s << 13) & 0xFFFFFFFF; s ^= s >> 17; s ^= (s << 5) & 0xFFFFFFFF
            if kind == 0:   v = [(s >> k & 0xFFFF) >> (((x >> 5) + (y >> 3)) & 15) for k in (16, 0, 8)]
            elif kind == 1: v = [65535 if x >= W // 2 else 0] * 3
            else:           v = [65535] * 3
            img[y, x] = v
    return img

def line_hash(words):
    h = 0
    for w in words: h = ((h ^ w) * 16777619 + 1) & 0xFFFFFFFF
    return h

# ---- files ----
class File:
    def __init__(self, name, R, MAXW, seed):
        self.name, self.R, self.MAXW, self.words, self.now = name, R, MAXW, [], [0, 0] + Settings().regs()
        self.rng = random.Random(seed); self.frames = 0; self.err = 0.0; self.sq = self.cnt = 0; self.seen = []
    def put(self, tag, x): self.words.append(tag << 60 | x)
    def writes(self, W, H, s):
        new = [W, H] + s.regs()
        w = [(1, i << 32 | v) for i, v in enumerate(new) if v != self.now[i]]
        self.now = new; self.rng.shuffle(w)
        return w
    def add(self, frames):
        """frames: (image or (kind, seed, W, H), settings). The settings of a frame are written while the one before is sent."""
        for i, (f, s) in enumerate(frames):
            gen = isinstance(f, tuple); img = picture(*f) if gen else f
            H, W, _ = img.shape
            assert 1 <= W <= self.MAXW and 1 <= H <= 8191
            if i == 0:
                for w in self.writes(W, H, s): self.put(*w)
            out, L = tonemap(img, s, self.R, self.seen)
            e = np.abs(tonemap_real(img, s, self.R) - out)
            if getattr(s, "exact_only", False) is False:
                self.err = max(self.err, e.max()); self.sq += (e ** 2).sum(); self.cnt += e.size
            nxt = []
            if i + 1 < len(frames):
                g, t = frames[i + 1]; w = (g[2], g[3]) if isinstance(g, tuple) else (g.shape[1], g.shape[0])
                nxt = self.writes(*w, t)
            res = [[int(p[0]) << 20 | int(p[1]) << 10 | int(p[2]) | (x == W - 1) << 30 | (x == W - 1 and y == H - 1) << 31
                    for x, p in enumerate(l)] for y, l in enumerate(out)]
            if gen:
                self.put(5, f[0] << 56 | f[1] << 32 | W << 16 | H)
                for l in res: self.put(6, line_hash(l))
            else:
                at = sorted(self.rng.randrange(1, W * H + 1) for _ in nxt)
                for j, p in enumerate(img.reshape(-1, 3)):
                    while nxt and at[0] == j: self.put(*nxt.pop()); at.pop(0)
                    self.put(2, int(p[0]) << 32 | int(p[1]) << 16 | int(p[2]))
                for l in res:
                    for w in l: self.put(3, w)
            self.frames += 1; t = int(L.sum())
            if i % 2 == 0 or gen:
                for a, v in ((10, self.frames), (11, int(L.max()) << 16 | int(L.min())), (12, t & 0xFFFFFFFF), (13, t >> 32)):
                    self.put(4, a << 32 | v)
            for w in nxt: self.put(*w)
    def write(self):
        n = len(self.words); self.put(15, n)
        open(os.path.join(HERE, self.name), "w").write("".join("%016x\n" % w for w in self.words))
        g = [x[0] for x in self.seen]
        assert self.err <= 0.8, self.err
        if self.name == "small.hex": assert min(g) < -2**19 and max(g) >= 2**19
        print(f"{self.name}: {n} words, {self.frames} frames, gain {min(g)/16384:.2f}..{max(g)/16384:.2f}, "
              f"against floating point: largest difference {self.err:.3f}, rms {math.sqrt(self.sq/self.cnt):.3f} steps")

def scene(rng, W, H, lo=0.0, hi=16.0, noise=0.4):
    """Areas of different brightness with sharp edges, a gradient and noise, all in the logarithm; tinted."""
    cx, cy = rng.uniform(0, W), rng.uniform(0, H); k = rng.uniform(-1, 1); img = np.zeros((H, W, 3), dtype=np.int64)
    tint = [rng.uniform(0.3, 1) for _ in range(3)]; u, v = rng.uniform(lo, hi), rng.uniform(lo, hi)
    for y in range(H):
        for x in range(W):
            l = (u if (x - cx) + k * (y - cy) > 0 else v) + 1.5 * x / W + rng.gauss(0, noise)
            img[y, x] = [max(0, min(65535, int(2 ** l * t))) for t in tint]
    return img
def noise(rng, W, H, bits=None):
    return np.array([[[rng.getrandbits(16) >> (rng.randrange(17) if bits is None else 16 - bits) for _ in range(3)] for _ in range(W)] for _ in range(H)], dtype=np.int64)
def flat(W, H, v): return np.full((H, W, 3), v, dtype=np.int64)
def ramp(W, H, first, step):                              # grey values one after the other
    return np.array([[[min(65535, first + step * (y * W + x))] * 3 for x in range(W)] for y in range(H)], dtype=np.int64)
def halves(W, H, a, b):
    z = flat(W, H, a); z[:, W // 2:] = b
    return z
def grain(W, H, n):                                       # hardly any contrast: a depends on the last bits of the variance
    g = random.Random(n)
    return np.array([[[20000 + v, 14000 + v, 8000 + v] for v in (g.randrange(n + 1) for _ in range(W))] for _ in range(H)], dtype=np.int64)
S = Settings
def rand_set(g):
    p = lambda: g.choice((0, 1, 65535, g.getrandbits(16), g.getrandbits(16)))
    return S(w=(p(), p(), p()), eps=p(), kb=p(), kd=p(), anchor=p(), target=p())

def main():
    g = random.Random(138)
    f = File("small.hex", 2, 64, 1)
    f.add([(flat(1, 1, 1000), S()), (noise(g, 1, 7), S()), (noise(g, 7, 1), S()), (noise(g, 2, 2), S()), (noise(g, 4, 6), S(eps=0)),
           (scene(g, 23, 17), S()), (scene(g, 64, 9), S(eps=1638, kb=6554, kd=20000)), (flat(6, 7, 0), S(eps=0)), (flat(7, 6, 65535), S()),
           (halves(12, 8, 0, 65535), S(eps=65535)), (halves(12, 8, 65535, 1), S(eps=1, kb=65535, kd=65535, anchor=0, target=0)),
           (ramp(16, 16, 0, 1), S(kb=16384, kd=16384)), (ramp(16, 8, 65400, 1), S(kb=16384, kd=16384)), (ramp(32, 16, 0, 129), S(kb=0, kd=0)),
           (noise(g, 13, 11), S(w=(65535, 65535, 65535))), (noise(g, 13, 11), S(w=(0, 0, 0))), (noise(g, 9, 9), S(w=(21845, 21845, 21846))),
           (ramp(16, 16, 0, 1), S(kb=16384, kd=16384, anchor=0, target=65535)), (ramp(16, 16, 0, 257), S(kb=16384, kd=16384, target=0)),
           (halves(16, 5, 1, 65535), S(kb=65535, kd=0, anchor=65535, target=65535)), (halves(16, 5, 1, 65535), S(kb=65535, kd=0, anchor=0, target=65535))]
          + [(noise(g, g.randint(1, 20), g.randint(1, 14)), rand_set(g)) for _ in range(24)]
          + [(scene(g, 31, 14), S(eps=g.randrange(1, 9000), kb=g.randrange(3000, 16384), kd=g.randrange(8000, 30000), anchor=g.randrange(40000, 65536))) for _ in range(3)]
          + [(noise(g, 12, 9, 16), S(w=(65535, 65535, 65535), anchor=60000)), (scene(g, 20, 16), S(eps=65535)),
             (ramp(16, 16, 65280, 1), S(kb=16384, kd=16384, anchor=65534)),    # 2^G colour = 65535.5 less a little
             (scene(g, 20, 16, 4, 12), S(eps=65535, kb=16384, kd=0))]
          + [((0, 77, 64, 50), S()), ((2, 1, 64, 5), S())])
    f.write()
    f = File("one.hex", 1, 16, 2)
    f.add([(flat(1, 1, 7), S()), (noise(g, 2, 1), S()), (noise(g, 1, 2), S()), (noise(g, 3, 3), S(eps=50)), (scene(g, 16, 12), S()), (halves(8, 6, 0, 65535), S(eps=65535))]
          + [(noise(g, g.randint(1, 16), g.randint(1, 9)), rand_set(g)) for _ in range(12)]
          + [(grain(16, 12, 7), S(eps=0, kb=0, kd=65535, target=61000)), (grain(2, 96, 60), S(eps=1, kb=0, kd=65535, target=61000)),
             (grain(16, 12, 1500), S(eps=1, kb=0, kd=65535, target=61000))])
    f.write()
    f = File("reset.hex", 1, 16, 4)
    f.add([(noise(g, 5, 4), rand_set(g)), (scene(g, 7, 3), S(anchor=50000))])
    f.write()
    if "small" in sys.argv: return
    f = File("mid.hex", 7, 32, 5)
    f.add([(noise(g, 32, 17), S()), (scene(g, 15, 15), S(eps=700)), (noise(g, 3, 20), rand_set(g)), (halves(29, 16, 65535, 0), S(eps=65535))])
    f.write()
    f = File("thin.hex", 1, 4096, 6)
    f.add([(noise(g, 5, 3), S()), ((0, 4711, 4096, 5), S(eps=500)), ((1, 5, 4095, 2), S(eps=65535)), ((0, 99, 1, 8191), S(eps=100)), (scene(g, 40, 6), S())])
    f.write()
    f = File("tall.hex", 16, 16, 7)
    f.add([(noise(g, 1, 1), S()), (scene(g, 16, 50), S(eps=3000)), (noise(g, 7, 34), rand_set(g)), (noise(g, 16, 3), S())])
    f.write()
    f = File("full.hex", 16, 4096, 3)
    f.add([(scene(g, 45, 40), S()), (scene(g, 45, 40, 6, 13), S(eps=65535)), ((1, 5, 80, 72), S(eps=65535)), ((2, 5, 70, 70), S(kb=16384)), ((0, 1234567, 4096, 36), S(eps=1000)), ((2, 9, 4096, 2), S())])
    f.write()

if __name__ == "__main__": main()
