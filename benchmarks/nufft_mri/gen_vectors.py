#!/usr/bin/env python3
"""Writes the frames and expected images for tb_nufft_mri (in_*.hex, out_*.hex).

Two references. recon() works in integers with the number formats of the design and gives the expected pixels bit by bit; it handles the
grid as a whole array and knows nothing of banks, tiles or clocks. direct() is the plain sum over the samples in double precision, the
definition of the result; every image without saturation must agree with it within a limit that follows from window and word length."""
import math
import sys
import numpy as np
from gen_rom import tables, transform

WIN, TW, DEA = tables()
WIN = np.array(WIN, dtype=np.int64)
DEA = np.array(DEA, dtype=np.int64)
LIM = 2 ** 23 - 1
FEDGE = transform(64)
WINDOW_ERROR = 5e-3         # of a window of 4 cells: 0.244% per axis for a sample on a grid line, computed in floating point


def grid(G, frame, preset=0):
    """frame: list of (kx, ky, dcf, [(re, im) per coil]) in integers. Returns the grid [coil, part, y, x], flag and OR of magnitudes."""
    nc = len(frame[0][3])
    g = np.full((nc, 2, G, G), preset, dtype=np.int64)
    sat, seen = False, 0
    for kx, ky, dcf, data in frame:
        px = [((kx >> 10) - 1 + t) % G for t in range(4)]
        py = [((ky >> 10) - 1 + t) % G for t in range(4)]
        wx = (dcf * WIN[:, kx & 1023] + 256) >> 9
        w = (np.outer(WIN[:, ky & 1023], wx) + 65536) >> 17
        d = np.array(data, dtype=np.int64)[:, :, None, None]
        at = np.ix_(range(nc), range(2), py, px)
        new = g[at] + ((d * w + 2 ** 18) >> 19)
        lim = np.clip(new, -LIM, LIM)
        sat |= bool((new != lim).any())
        g[at] = lim
        seen |= int(np.bitwise_or.reduce(np.where(lim < 0, ~lim, lim), axis=None))
    return g, sat, seen


def recon(G, frame, info=None, preset=0):
    L = {16: 2, 64: 3, 256: 4}[G]
    N = G // 2
    g, sat, seen = grid(G, frame, preset)
    exp = 0
    trace = []
    high, low = [0] * 16, [0] * 16                             # range of the sums of two points and of all four
    for axis in (3, 2):
        for s in range(L - 1, -1, -1):
            room = 23 - seen.bit_length() if seen else 3
            up, down = max(room - 3, 0), max(3 - room, 0)
            exp += 3 - room
            trace.append(room)
            a = np.moveaxis(g, axis, 3) << up                 # split the axis into (high digits, digit s, low digits)
            q = 4 ** s
            a = a.reshape(a.shape[:3] + (G // (4 * q), 4, q))
            re, im = a[:, 0], a[:, 1]
            o = np.empty_like(a)
            for i in range(8):                                 # points d and d + 2, sum or difference, real or imaginary
                v = (re, im)[i & 1]
                v = v[..., i >> 2, :] + (1 - (i & 2)) * v[..., (i >> 2) + 2, :]
                high[i], low[i] = max(high[i], int(v.max())), min(low[i], int(v.min()))
            rot = [(1, 0), (0, 1), (-1, 0), (0, -1)]           # powers of j
            n = np.arange(q)
            for k in range(4):
                sr = sum(re[..., d, :] * rot[d * k % 4][0] - im[..., d, :] * rot[d * k % 4][1] for d in range(4))
                si = sum(re[..., d, :] * rot[d * k % 4][1] + im[..., d, :] * rot[d * k % 4][0] for d in range(4))
                for i, v in ((8 + 2 * k, sr), (9 + 2 * k, si)):
                    high[i], low[i] = max(high[i], int(v.max())), min(low[i], int(v.min()))
                f = [TW[(int(m) * k * (64 // q)) % 256] for m in n]
                c = np.array([x[0] for x in f], dtype=np.int64)
                t = np.array([x[1] for x in f], dtype=np.int64)
                half = 1 << (15 + down)
                o[:, 0, ..., k, :] = (sr * c - si * t + half) >> (16 + down)
                o[:, 1, ..., k, :] = (sr * t + si * c + half) >> (16 + down)
            assert np.abs(o).max() <= LIM
            seen = int(np.bitwise_or.reduce(np.where(o < 0, ~o, o), axis=None))
            g = np.moveaxis(o.reshape(o.shape[:3] + (G,)), 3, axis)
    rev = [int("".join(reversed([str((i // 4 ** d) % 4) for d in range(L - 1, -1, -1)])), 4) for i in range(G)]
    pos = [rev[n % G] for n in range(-N // 2, N // 2)]
    m = g[:, :, pos][:, :, :, pos]
    dea = DEA[::256 // G]
    w = (np.outer(dea, dea) + 65536) >> 17
    m = (m * w + 65536) >> 17
    p = (m * m).sum(axis=(0, 1))
    mag = np.array([[math.isqrt(int(v)) for v in row] for row in p], dtype=np.int64)
    assert mag.max() < 2 ** 24 and -32 <= exp < 32
    if info is not None:
        info.update(exp=exp, sat=sat, rooms=trace, top=int(mag.max()), high=high, low=low)
    return mag, exp, sat


def direct(G, frame):
    N = G // 2
    n = np.arange(-N // 2, N // 2)
    kx = np.array([f[0] for f in frame]) / 1024
    ky = np.array([f[1] for f in frame]) / 1024
    w = np.array([f[2] for f in frame]) / 65536
    d = np.array([f[3] for f in frame], dtype=float)
    ex = np.exp(2j * np.pi / G * np.outer(n, kx))
    ey = np.exp(2j * np.pi / G * np.outer(n, ky))
    p = np.zeros((N, N))
    for c in range(d.shape[1]):
        p += np.abs((ey * (w * (d[:, c, 0] + 1j * d[:, c, 1]))) @ ex.T) ** 2
    return np.sqrt(p)


class Set:
    """the frames of one configuration"""

    def __init__(self, tag, G, nc, seed):
        self.tag, self.G, self.nc = tag, G, nc
        self.rng = np.random.default_rng(seed)
        self.frames, self.names = [], []
        self.high, self.low, self.rooms = [0] * 16, [0] * 16, set()
        self.preset = {}                                       # frame number: value of every grid word before its first sample

    def add(self, name, frame):
        h = self.G * 512
        for kx, ky, dcf, data in frame:
            assert -h <= kx < h and -h <= ky < h and 0 <= dcf < 65536 and len(data) == self.nc
            assert all(-32768 <= v < 32768 for p in data for v in p)
        self.frames.append(frame)
        self.names.append(name)

    def data(self, amp=32767):
        return [tuple(int(v) for v in self.rng.integers(-amp, amp + 1, 2)) for _ in range(self.nc)]

    def pos(self):
        h = self.G * 512
        return tuple(int(v) for v in self.rng.integers(-h, h, 2))

    def noise(self, name, count, amp=32767, dcf=65535):
        self.add(name, [self.pos() + (int(self.rng.integers(0, dcf + 1)), self.data(amp)) for _ in range(count)])

    def one(self, coil, part, v):
        d = [[0, 0] for _ in range(self.nc)]
        d[coil][part] = v
        return [tuple(p) for p in d]

    def phantom(self, name, points, amp):
        """k-space of three discs seen by coils with different phase and linear sensitivity"""
        G, N = self.G, self.G // 2
        frame = []
        for kx, ky, w in points:
            data = []
            for c in range(self.nc):
                v = 0
                for x0, y0, r, a in ((0, 0, .42, 1.0), (.15, -.1, .12, -.6), (-.2, .15, .06, .8)):
                    q = 2 * math.pi * r * N * math.hypot(kx, ky) / G
                    disc = 1.0 if q < 1e-6 else 2 * float(bessel1(q)) / q
                    s = 0.6 + 0.4 * math.cos(math.pi / 2 * c) * x0 * 2 + 0.4 * math.sin(math.pi / 2 * c) * y0 * 2
                    v += a * r * r * s * disc * np.exp(-2j * math.pi * (kx * x0 + ky * y0) * N / G)
                v *= amp / .13 * np.exp(1j * c)
                data.append((max(-32768, min(32767, round(v.real))), max(-32768, min(32767, round(v.imag)))))
            frame.append((round(kx * 1024), round(ky * 1024), max(0, min(65535, round(w * 65536))), data))
        self.add(name, frame)

    def write(self, limit):
        N = self.G // 2
        lx = self.G.bit_length() + 9
        inp, out = [], []
        for name, f in zip(self.names, self.frames):
            info = {}
            pre = self.preset.get(len(out) // (N * N), 0)
            mag, exp, sat = recon(self.G, f, info, pre)
            self.high = [max(v) for v in zip(self.high, info["high"])]
            self.low = [min(v) for v in zip(self.low, info["low"])]
            self.rooms |= set(info["rooms"])
            err = 0.0
            if not sat and not pre:
                ref = direct(self.G, f)
                got = mag * 2.0 ** (exp - 5) / FEDGE ** 2
                # the first term is the window (aliasing), the second the rounding of the grid words, the third that of the magnitude
                tot = sum(x[2] / 65536 * math.sqrt(sum(a * a + b * b for a, b in x[3])) for x in f)
                allow = limit * tot + math.sqrt(len(f) * self.nc) * 0.25 + 2.0 ** (exp - 5) * 4
                err = float(np.abs(got - ref).max())
                assert err <= allow, (self.tag, name, err, allow, ref.max())
                err /= max(ref.max(), 1e-9)
            print("%s %2d %-26s %6d samples  exp %3d  sat %d  largest %8d  free bits %s  error/max %.1e"
                  % (self.tag, len(out) // (N * N), name, len(f), exp, sat, info["top"], info["rooms"], err))
            for i, (kx, ky, dcf, data) in enumerate(f):
                v = 0
                for re, im in reversed(data):
                    v = v << 32 | (im % 65536) << 16 | re % 65536
                v |= (dcf | (ky % 2 ** lx) << 16 | (kx % 2 ** lx) << (16 + lx) | (i == len(f) - 1) << (16 + 2 * lx)) << (32 * self.nc)
                inp.append(v)
            for i, m in enumerate(mag.flatten()):
                out.append((i == N * N - 1) << 31 | int(sat) << 30 | (exp % 64) << 24 | int(m))
        w = (32 * self.nc + 17 + 2 * lx + 3) // 4
        with open("in_%s.hex" % self.tag, "w") as fh:
            fh.write("".join("%0*x\n" % (w, v) for v in [len(inp), len(self.frames)] + inp))
        with open("out_%s.hex" % self.tag, "w") as fh:
            fh.write("".join("%08x\n" % v for v in out))


def bessel1(x):
    t = np.linspace(0, math.pi, 1201)
    y = np.cos(t - x * np.sin(t))
    return (y.sum() - (y[0] + y[-1]) / 2) / 1200


def radial(G, spokes, step=1.0):
    out = []
    for s in range(spokes):
        a = math.pi * s * 0.6180339887498949                    # golden angle
        for i in range(int(G / step)):
            r = -G / 2 + (i + 0.5) * step
            out.append((r * math.cos(a), r * math.sin(a), min(1.0, abs(r) * 2 / G * 0.9)))
    return out


def spiral(G, count, turns):
    out = []
    for i in range(count):
        r = (G / 2 - 0.01) * math.sqrt((i + 0.5) / count)
        a = 2 * math.pi * turns * r / (G / 2)
        out.append((r * math.cos(a), r * math.sin(a), 0.7))
    return out


def directed(s):
    G, nc, h = s.G, s.nc, s.G * 512
    full = [(32767, -32768)] * nc
    s.add("one sample at 0", [(0, 0, 65535, [(1000 * (c + 1), -500 * c) for c in range(nc)])])
    s.add("one sample at the corner", [(-h, -h, 40000, s.data())])
    s.add("one sample at the other", [(h - 1, h - 1, 65535, s.data())])
    s.add("edges", [(x, y, 30000 + 7 * i, s.data()) for i, (x, y) in enumerate(
        (x, y) for x in (-h, -h + 1, -h + 1023, -h + 1024, h - 1025, h - 1024, h - 1, 0, -1, -1024) for y in (-h, h - 1, 0, -1, 1023, -1023, 512))])
    # sums on their way: the same points again after 1 to 5 places, with others between
    f = []
    wrap = lambda v: (v + h) % (2 * h) - h
    for gap in range(1, 6):
        for rep in range(4):
            for i in range(gap):
                f.append((wrap(4096 * i + 300), wrap(700 + 4096 * (i // 4)), 50000, s.data(9000)))
    s.add("same points after 1 to 5", f)
    f = []
    for gap in range(1, 6):                                    # windows that share a column, a row or one point only
        for dx, dy in ((3072, 0), (0, 3072), (3072, 3072), (-3072, 3072), (4096, 0), (0, 4096), (1024, 2048)):
            f.append((100, -200, 60000, s.data(9000)))
            f += [(wrap(h - 5000 - 4096 * i), h - 5000, 60000, s.data(9000)) for i in range(gap - 1)]
            f.append((wrap(100 + dx), wrap(-200 + dy), 60000, s.data(9000)))
    s.add("windows that overlap", f)
    s.add("all samples zero", [s.pos() + (65535, [(0, 0)] * nc) for _ in range(5)])
    s.add("all weights zero", [s.pos() + (0, s.data()) for _ in range(5)])
    s.add("smallest sample", [(1024, 2048, 65535, s.one(nc - 1, 1, 1))])
    s.add("smallest negative", [(1024, 2048, 65535, s.one(0, 0, -1))])
    s.add("below the grid word", [(1024, 2048, 900, s.one(0, 0, 1))])
    for a in range(1, 16):                                      # every number of free bits
        s.noise("noise, %d bits" % a, 3, 2 ** a - 1)
    # the limit of the grid words, one part of one coil at a time: reached exactly; exceeded by one, then left again
    def step(dcf, v):
        w = (((dcf * int(WIN[1, 0]) + 256) >> 9) * int(WIN[1, 0]) + 65536) >> 17
        return (v * w + 2 ** 18) >> 19

    for c in range(nc):
        for part in range(2):
            for sign in (1, -1):
                for over in (0, 1):
                    f, left = [], (LIM + over) * sign
                    while abs(left) >= abs(step(65535, 32767 * sign)):
                        f.append((0, 0, 65535, s.one(c, part, 32767 * sign)))
                        left -= step(65535, 32767 * sign)
                    v = int(left / 33)                           # leaves a rest within reach of the small weight
                    f.append((0, 0, 65535, s.one(c, part, v)))
                    left -= step(65535, v)
                    v = next(x * sign for x in range(32768) if step(2048, x * sign) == left)
                    f.append((0, 0, 2048, s.one(c, part, v)))
                    if over:
                        f += [(0, 0, 65535, s.one(c, part, -sign * 32767))] * 3
                    s.add("limit c%d p%d %+d over %d" % (c, part, sign, over), f)
    s.noise("after a saturated frame", 20)


def full_scale(s):
    """every grid point at full scale with the phase that adds up at one pixel: largest growth in every pass"""
    G, nc = s.G, s.nc
    pts = [(-G // 4, -G // 4), (0, 0), (G // 4 - 1, G // 4 - 1), (3, -2), (-1, 1), (1, G // 4 - 2)]
    for n, (nx, ny) in enumerate(pts):
        for square in (0, 1):
            f = []
            for y in range(-G // 2, G // 2):
                for x in range(-G // 2, G // 2):
                    a = -2 * math.pi * (x * nx + y * ny) / G + (math.pi / 4 if square else 0.1)
                    d = (math.cos(a), math.sin(a))
                    if square:
                        d = tuple(1 if v >= 0 else -1 for v in d)
                    f.append((x * 1024, y * 1024, 65535, [(round(d[0] * 32767), round(d[1] * 32767))] * nc))
            s.add("full scale at (%d,%d) %d" % (nx, ny, square), f)


def lattices(s):
    """points 4 apart, each filled to just below the limit, with the phases that add up in one output of the first butterfly of each axis"""
    G, h = s.G, s.G // 2
    turn = [(1, 0), (0, 1), (-1, 0), (0, -1)]                  # powers of j
    pairs = [(k, l, 0, 0, 1, 1) for k in range(4) for l in range(4)]
    for k, l, x0, y0, sr, si in pairs + [(1, 2, 2, 2, -1, 1), (3, 1, 2, 0, 1, -1), (2, 3, 1, 2, -1, -1), (0, 0, 2, 2, -1, 1)]:
        f = []
        for d in range(4):
            for e in range(4):
                c, t = turn[-(d * k + e * l) % 4]
                x, y = (x0 + G // 4 * d + h) % G - h, (y0 + G // 4 * e + h) % G - h
                f += [(x * 1024, y * 1024, 65535, [(32767 * (sr * c - si * t), 32767 * (sr * t + si * c))] * s.nc)] * 8
        s.add("lattice, outputs %d %d" % (k, l), f)


def neighbours(s, seed):
    """samples 1, 2 and 3 places apart whose windows lie in tiles that differ in one bit of the column or row only, for every bit; the
    second round goes through the same tiles again in the other order, so that each one is also read back from the memory"""
    rng, h = np.random.default_rng(seed), s.G * 512
    top = s.G // 4 - 1                                         # largest tile number
    bx, by = top // 3, top - top // 3                          # 0101.. and 1010..
    f = []
    for turn in range(2):
        for axis in range(2):
            for k in range(top.bit_length()):
                pair = [(bx, by), (bx ^ (axis == 0) << k, by ^ (axis == 1) << k)]
                for place in (1, 2, 3):
                    others = [(top - bx, top - by), (top - bx, top - by ^ 1)][:place - 1]
                    for x, y in [pair[turn]] + others + [pair[1 - turn]]:
                        # position 1.5 cells into the tile: the four points of the window are its four columns or rows
                        data = [tuple(int(v) for v in rng.integers(-9000, 9001, 2)) for _ in range(s.nc)]
                        f.append(((4 * x + 1) * 1024 + 512, (4 * y + 1) * 1024 + 512, 65535, data))
    return [((x + h) % (2 * h) - h, (y + h) % (2 * h) - h, w, d) for x, y, w, d in f]


def main():
    which = sys.argv[1:] or ["a", "b", "c", "d", "e", "f"]
    if "a" in which:
        s = Set("a", 16, 4, 1)
        directed(s)
        full_scale(s)
        for i in range(12):
            s.noise("random %d" % i, int(s.rng.integers(1, 400)), int(2 ** s.rng.uniform(4, 15)) - 1)
        s.phantom("discs, radial", radial(16, 13), 20000)
        s.write(WINDOW_ERROR)
    if "b" in which:
        s = Set("b", 16, 1, 2)
        directed(s)
        s.phantom("discs, radial", radial(16, 26, 0.5), 30000)
        s.add("largest grid word 1", [(1024, 2048, 2200, [(1, 0)])])
        s.add("largest grid word 3", [(1024, 2048, 6000, [(0, 1)])])
        lattices(s)
        s.write(WINDOW_ERROR)
        # the butterfly at its largest shift: every sum of two and of four points needs its top bit, in both directions
        for i in range(16):
            assert min(s.high[i], -s.low[i]) > (2 ** 23 if i < 8 else 2 ** 24), (i, s.high[i], s.low[i])
        assert {0, 21, 22} <= s.rooms, s.rooms
    if "c" in which:
        s = Set("c", 64, 3, 3)
        s.phantom("discs, radial", radial(64, 50), 30000)
        s.phantom("discs, spiral", spiral(64, 2500, 16), 30000)
        s.noise("noise", 1500)
        s.noise("weak noise", 300, 40)
        s.add("corner", [(-32768, 32767, 65535, s.data()), (32767, -32768, 65535, s.data())])
        s.write(WINDOW_ERROR)
    if "d" in which:
        s = Set("d", 256, 4, 4)
        s.phantom("discs, 24 radial lines", radial(256, 24), 32000)
        s.noise("noise, neighbours", 1200)
        s.frames[1] += neighbours(s, 6)
        # 65536 samples or more would be needed for the largest exponents; the bench writes the grid instead
        s.preset[2] = 8000000
        s.add("full grid", [(0, 0, 65535, s.data(9000)), (5000, -70000, 65535, s.data(9000))])
        s.write(WINDOW_ERROR)
    if "e" in which:
        # for the ordinary run: one line of k-space along kx, four single samples and the pairs of neighbours; most rows of the grid stay
        # zero until the passes along y
        s = Set("e", 256, 4, 5)
        s.phantom("discs, one line", [(i - 127.75, 0.3, 0.9) for i in range(256)], 32000)
        s.frames[0] += [(x, y, 65535, s.data()) for x, y in ((-131072, -131072), (131071, 131071), (70000, 1023), (-70001, -1))]
        s.frames[0] += neighbours(s, 7)
        s.write(WINDOW_ERROR)
    if "f" in which:
        s = Set("f", 16, 2, 8)
        directed(s)
        s.phantom("discs, radial", radial(16, 26, 0.5), 30000)
        s.write(WINDOW_ERROR)


if __name__ == "__main__":
    main()
