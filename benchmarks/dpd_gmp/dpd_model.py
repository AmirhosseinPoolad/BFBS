"""Integer model of the predistorter, from the definition of its output (no pipeline, no lanes)."""
import numpy as np

LIMIT = 32640
D_ADDR, COMMIT = 0x1010, 0x1020


def magnitude8(re, im):
    """floor(8 |x|), |x| limited to 32640"""
    p = 64 * np.minimum(re * re + im * im, LIMIT * LIMIT)
    r = np.floor(np.sqrt(p.astype(float))).astype(np.int64)
    r -= r * r > p
    r += (r + 1) * (r + 1) <= p
    assert np.all((r * r <= p) & ((r + 1) * (r + 1) > p))
    return r


class Page:
    def __init__(self, terms):
        self.f = np.zeros((terms, 256, 2), np.int64)    # knots, 16 fraction bits
        self.i, self.j, self.en = [0] * terms, [0] * terms, [0] * terms
        self.d = 1


class Dpd:
    """State between samples: two pages, the active one, the last 15 samples."""

    def __init__(self, terms):
        self.terms = terms
        self.pages = [Page(terms), Page(terms)]
        self.reset()

    def reset(self):
        self.active = 0
        for p in self.pages:
            p.en, p.d = [0] * self.terms, 1
        self.hist = np.zeros((15, 2), np.int64)

    def write(self, addr, data):
        p = self.pages[1 - self.active]
        if addr == COMMIT:
            self.active ^= 1
        elif addr == D_ADDR:
            p.d = data & 1
        else:
            t = addr & 15 if addr >> 12 else addr >> 8 & 15
            if t >= self.terms:
                return
            if addr >> 12:
                p.en[t], p.j[t], p.i[t] = data >> 8 & 1, data >> 4 & 15, data & 15
            else:
                p.f[t, addr & 255] = [s18(data), s18(data >> 18)]

    def run(self, x):
        """x: (n, 2) integers; returns (n, 2) outputs and n flags"""
        p = self.pages[self.active]
        n = len(x)
        z = np.concatenate([self.hist, x]).astype(np.int64)
        m = magnitude8(z[:, 0], z[:, 1])
        s = p.d * x.astype(np.int64) << 20              # 35 fraction bits
        for t in range(self.terms):
            if not p.en[t]:
                continue
            xs = z[15 - p.i[t]:][:n]
            ms = m[15 - p.j[t]:][:n]
            k, f = ms >> 10, ms & 1023
            a, b = p.f[t, k], p.f[t, np.minimum(k + 1, 255)]
            # 26 fraction bits to 20, half up
            g = (1024 * a + (b - a) * f[:, None] + 32) >> 6
            s[:, 0] += xs[:, 0] * g[:, 0] - xs[:, 1] * g[:, 1]
            s[:, 1] += xs[:, 0] * g[:, 1] + xs[:, 1] * g[:, 0]
        y = (s + (1 << 19)) >> 20
        c = np.clip(y, -32768, 32767)
        self.hist = z[-15:]
        return c, np.any(c != y, axis=1)


def s18(v):
    v &= 0x3FFFF
    return v - 0x40000 if v >> 17 else v
