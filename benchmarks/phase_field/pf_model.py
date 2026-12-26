"""Kobayashi's phase-field step on whole grids: Exact in the integers of the design, Real in double precision with atan2 and cos."""
import numpy as np

PF, TF, CF, MF = 22, 21, 16, 17         # fraction bits: phase, temperature, constants, table of m


def half_up(v, n):
    return (v + (1 << (n - 1))) >> n


def clip24(v):
    return np.clip(v, -(1 << 23), (1 << 23) - 1)


RECIP = [(2 * (1 << 26) + 512 + i) // (2 * (512 + i)) for i in range(513)]      # round(2^17 / (1 + i / 512))


def top_bit(v):
    """position of the leading one of positive integers below 2^50"""
    return np.frexp(v.astype(float))[1] - 1


class Exact:
    """c: dict of the integers cd, cr, ct, ck, ec, es; m: 512 pairs (value, difference)"""

    def __init__(self, c, m):
        self.c, self.m = c, np.array(m, np.int64)

    def direction(self, gx, gy):
        """cos 4a and sin 4a with 16 fraction bits"""
        big = np.abs(gx) | np.abs(gy)
        flat = big < 32
        up = 24 - top_bit(np.maximum(big, 1))
        x, y = (gx << up) >> 8, (gy << up) >> 8
        a, b, p = x * x, y * y, x * y
        g = np.maximum(a + b, 1)
        e = 35 - top_bit(g)
        g, a, p = g << e, (a << e) >> 11, (p << e) >> 11
        i, f = (g >> 26) & 511, (g >> 14) & 4095
        v = np.array(RECIP, np.int64)
        r = v[i] - half_up((v[i] - v[i + 1]) * f, 12)
        t = np.minimum(half_up(a * r, 24), 1 << 17)
        s = half_up(p * r, 24)
        c4 = 65536 - half_up(t * ((1 << 17) - t), 15)
        s4 = half_up(s * (2 * t - (1 << 17)), 16)
        return np.where(flat, 0, c4), np.where(flat, 0, s4)

    def flux(self, p):
        """on the corners between the cells"""
        c = self.c
        gx = p[:-1, 1:] - p[:-1, :-1] + p[1:, 1:] - p[1:, :-1]
        gy = p[1:, :-1] - p[:-1, :-1] + p[1:, 1:] - p[:-1, 1:]
        c4, s4 = self.direction(gx, gy)
        a = half_up(c['ec'] * c4 + c['es'] * s4, 16) + 65536
        b = half_up(c['es'] * c4 - c['ec'] * s4, 14)
        aa, ab = half_up(a * a, 16), half_up(a * b, 16)
        return half_up(aa * gx - ab * gy, 16), half_up(aa * gy + ab * gx, 16)

    def drive(self, t):
        i = np.clip(t + (1 << 20), 0, (1 << 22) - 1)
        k, f = i >> 13, i & 8191
        return (self.m[k, 0] << 5) + (self.m[k, 1] * f >> 8)

    def step(self, p, t):
        c = self.c
        jx, jy = self.flux(p)
        div = (jx[:-1, 1:] - jx[:-1, :-1] + jx[1:, 1:] - jx[1:, :-1]) + (jy[1:, :-1] - jy[:-1, :-1] + jy[1:, 1:] - jy[:-1, 1:])
        q, u = p[1:-1, 1:-1], t[1:-1, 1:-1]
        lap = t[1:-1, :-2] + t[1:-1, 2:] + t[:-2, 1:-1] + t[2:, 1:-1] - 4 * u
        w = q - (1 << 21) + self.drive(u)
        re = half_up(half_up(q * ((1 << 22) - q), 24) * w, 22)
        new = clip24(q + half_up(re * c['cr'] + half_up(div, 4) * c['cd'], 14))
        p2, t2 = p.copy(), t.copy()
        p2[1:-1, 1:-1] = new
        t2[1:-1, 1:-1] = clip24(u + half_up((new - q) * c['ck'] + 2 * lap * c['ct'], 17))
        return p2, t2

    def run(self, p, t, n):
        for _ in range(n):
            p, t = self.step(p, t)
        return p, t


class Real:
    """the same equations, real numbers; m is a function of T"""

    def __init__(self, c, m):
        self.c, self.m = c, m

    def step(self, p, t):
        c = self.c
        gx = (p[:-1, 1:] - p[:-1, :-1] + p[1:, 1:] - p[1:, :-1]) / 2
        gy = (p[1:, :-1] - p[:-1, :-1] + p[1:, 1:] - p[:-1, 1:]) / 2
        th = np.arctan2(gy, gx)
        a = 1 + c['ec'] * np.cos(4 * th) + c['es'] * np.sin(4 * th)
        b = 4 * (c['es'] * np.cos(4 * th) - c['ec'] * np.sin(4 * th))
        jx, jy = a * a * gx - a * b * gy, a * a * gy + a * b * gx
        div = ((jx[:, 1:] - jx[:, :-1])[1:] + (jx[:, 1:] - jx[:, :-1])[:-1] + (jy[1:] - jy[:-1])[:, 1:] + (jy[1:] - jy[:-1])[:, :-1]) / 2
        q, u = p[1:-1, 1:-1], t[1:-1, 1:-1]
        lap = t[1:-1, :-2] + t[1:-1, 2:] + t[:-2, 1:-1] + t[2:, 1:-1] - 4 * u
        d = c['cd'] * div + c['cr'] * q * (1 - q) * (q - 0.5 + self.m(u))
        p2, t2 = p.copy(), t.copy()
        p2[1:-1, 1:-1] += d
        t2[1:-1, 1:-1] += c['ct'] * lap + c['ck'] * d
        return p2, t2


def kobayashi_m(t):
    return 0.9 / np.pi * np.arctan(10 * (1 - t))


def table(f):
    v = np.rint(f(np.arange(513) / 256 - 0.5) * (1 << MF)).astype(np.int64)
    return [(int(v[k]), int(v[k + 1] - v[k])) for k in range(512)]


def constants(strength=0.04, turn=0.0, cd=0.037, cr=1 / 3, ct=1 / 9, ck=1.6):
    """of the crystal turned by `turn` (radians)"""
    r = dict(cd=cd, cr=cr, ct=ct, ck=ck, ec=strength * np.cos(4 * turn), es=strength * np.sin(4 * turn))
    return r, {k: int(np.rint(v * (1 << CF))) for k, v in r.items()}


def seed(rows, cols, radius):
    y, x = np.mgrid[0:rows, 0:cols]
    d = np.hypot(y - (rows - 1) / 2, x - (cols - 1) / 2)
    return 0.5 * (1 - np.tanh((d - radius) / 1.5)), np.zeros((rows, cols))


def to_int(p, t):
    return np.rint(p * (1 << PF)).astype(np.int64), np.rint(t * (1 << TF)).astype(np.int64)
