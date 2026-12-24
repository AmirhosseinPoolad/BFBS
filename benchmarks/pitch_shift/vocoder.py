"""Reference models of the pitch shifter: Voice (integer, every bit) and FloatVoice (double precision)."""
import math
import numpy as np

MARG = {}                                   # largest use of each width, as a fraction of its range


def fits(name, v, bits):
    """v must fit a signed number of that many bits; remember how close it came."""
    m = max(int(np.max(v)) / (2 ** (bits - 1) - 1), int(np.min(v)) / -(2 ** (bits - 1)))
    MARG[name] = max(MARG.get(name, 0), m)
    assert m <= 1, (name, m)
    return v


def rnd(v, sh):
    return (v + (1 << (sh - 1))) >> sh if sh else v


def fft(re, im, inv, dw, div):
    """Radix-4 decimation in frequency over the last axis, by recursion on all four quarter-length transforms
    at once; div = number of leading steps that divide by 4."""
    n = re.shape[-1]
    if n == 1:
        return re, im
    name = "ifft step" if inv else "fft step"
    a = re.reshape(re.shape[:-1] + (4, n // 4))
    b = im.reshape(im.shape[:-1] + (4, n // 4))
    q = np.arange(n // 4)
    subs = []
    for r in range(4):
        yr = yi = 0
        for m in range(4):                  # times exp(-+ j pi/2 m r)
            t = (m * r) % 4 if not inv else (-m * r) % 4
            u, v = a[..., m, :], b[..., m, :]
            yr = yr + [u, v, -u, -v][t]
            yi = yi + [v, -u, -v, u][t]
        if div > 0:
            yr, yi = rnd(yr, 2), rnd(yi, 2)
        fits(name, yr, dw), fits(name, yi, dw)
        if r:
            ang = (1 if inv else -1) * 2 * np.pi * r * q / n
            wr = np.floor(65536 * np.cos(ang) + 0.5).astype(np.int64)
            wi = np.floor(65536 * np.sin(ang) + 0.5).astype(np.int64)
            yr, yi = rnd(yr * wr - yi * wi, 16), rnd(yr * wi + yi * wr, 16)
            fits(name + ", twiddled", yr, dw), fits(name + ", twiddled", yi, dw)
        subs.append((yr, yi))
    sr, si = fft(np.stack([v[0] for v in subs]), np.stack([v[1] for v in subs]), inv, dw, div - 1)
    # sub-transform r gives the bins 4k + r
    return tuple(np.moveaxis(v, 0, -1).reshape(re.shape) for v in (sr, si))


ATAN = [int(math.floor(math.atan(2.0 ** -i) / (2 * math.pi) * 2 ** 22 + 0.5)) for i in range(18)]


def polar(x, y, dw):
    """Vectoring CORDIC on arrays: magnitude * 1.64676 / 4 and phase in 2^-18 turns."""
    neg = x < 0
    x, y, z = np.where(neg, -x, x) * 4, np.where(neg, -y, y) * 4, np.where(neg, 1 << 21, 0)
    for i in range(18):
        s = np.where(y < 0, 1, -1)          # +1: turn up
        x, y, z = x - s * (y >> i), y + s * (x >> i), z - s * ATAN[i]
        fits("cordic", x, dw + 3), fits("cordic", y, dw + 3)
    return rnd(x, 4), (rnd(z, 4)) & 0x3FFFF


AMP = 2 ** 17 / np.prod([math.sqrt(1 + 4.0 ** -i) for i in range(18)])
SINE = np.floor(round(AMP) * np.sin(2 * np.pi * (np.arange(1024) + 0.5) / 4096) + 0.5).astype(np.int64)


def unit(ph):
    """A * (cos, sin) of a phase in 2^-18 turns."""
    q, i, d = ph >> 16, (ph >> 6) & 1023, (ph & 63) - 32
    s, c = int(SINE[i]), int(SINE[1023 - i])
    s, c = s + rnd(c * d * 201, 23), c - rnd(s * d * 201, 23)
    for _ in range(q):
        s, c = c, -s
    return c, s


class Voice:
    """One voice, one block at a time."""

    def __init__(self, n, osamp):
        self.n, self.os, self.hop = n, osamp, n // osamp
        self.s4 = round(math.log(n, 4))
        self.dw = 17 + 2 * self.s4
        c = 1 - np.cos(2 * np.pi * np.arange(n) / n)
        self.wa = np.floor(32768 * c + 0.5).astype(np.int64)
        self.ws = np.floor(c * 2 ** 17 / 3 + 0.5).astype(np.int64)
        self.merges = self.gaps = self.drops = self.second = 0
        self.restart()

    def restart(self):
        self.hist = np.zeros(self.n, np.int64)
        self.acc = np.zeros(self.n, np.int64)
        self.last = np.zeros(self.n // 2, np.int64)
        self.phase = [0] * (self.n // 2)

    def block(self, x, ratio, restart=False):
        """x: HOP samples. Returns HOP values (clip, sample)."""
        if restart:
            self.restart()
        n, m, hop = self.n, self.n // 2, self.hop
        ratio = min(max(ratio, 8192), 32768)
        self.hist = np.concatenate([self.hist[hop:], np.array(x, np.int64)])
        xr, xi = fft(rnd(self.hist * self.wa, 15), np.zeros(n, np.int64), False, self.dw - 1, 0)
        mag, ph = polar(xr[:m], xi[:m], self.dw - 1)
        centre = np.arange(m) * (2 ** 18 // self.os)
        dev = (ph - self.last - centre) & 0x3FFFF
        dev = np.where(dev >= 1 << 17, dev - (1 << 18), dev)
        self.last = ph
        adv = rnd((centre + dev) * ratio, 14)
        bins = {}
        for k in range(m):
            t = (k * ratio + 8192) >> 14
            if t >= m:
                self.drops += 1
                continue
            bins.setdefault(t, []).append((int(mag[k]), int(adv[k])))
        self.gaps += m - len(bins)
        yr, yi = np.zeros(n, np.int64), np.zeros(n, np.int64)
        for t, e in bins.items():
            assert len(e) <= 2
            self.merges += len(e) == 2
            total = sum(v[0] for v in e)
            fits("magnitude", total, self.dw - 2)
            lead = 1 if len(e) == 2 and e[1][0] > e[0][0] else 0
            self.second += lead
            self.phase[t] = (self.phase[t] + e[lead][1]) & 0x3FFFF
            c, s = unit(self.phase[t])
            yr[t], yi[t] = rnd(total * c, 15 + (t == 0)), rnd(total * s, 15 + (t == 0))
        fits("shifted bin", yr, self.dw), fits("shifted bin", yi, self.dw)
        y, _ = fft(yr, yi, True, self.dw, 2)
        sh = (2 * self.s4 - 4) + 17 + (round(math.log2(self.os)) - 2) - 4
        self.acc = fits("overlap-add", self.acc + rnd(y * self.ws, sh), 25)
        out = rnd(self.acc[:hop], 4)
        self.acc = np.concatenate([self.acc[hop:], np.zeros(hop, np.int64)])
        lim = np.clip(out, -32768, 32767)
        return [(int(a != b), int(b)) for a, b in zip(out, lim)]


class FloatVoice:
    """The same method in double precision with library FFTs, no rounding and no limiting."""

    def __init__(self, n, osamp):
        self.n, self.os, self.hop = n, osamp, n // osamp
        self.w = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)
        self.hist, self.acc = np.zeros(n), np.zeros(n)
        self.last, self.phase = np.zeros(n // 2), np.zeros(n // 2)

    def block(self, x, ratio):
        n, m = self.n, self.n // 2
        r = ratio / 16384
        self.hist = np.concatenate([self.hist[self.hop:], x])
        spec = np.fft.fft(self.hist * self.w)[:m]
        turns = np.angle(spec) / (2 * np.pi)
        k = np.arange(m)
        dev = turns - self.last - k / self.os
        dev -= np.floor(dev + 0.5)
        self.last = turns
        freq = (k / self.os + dev) * r
        tgt = np.floor(k * r + 0.5).astype(int)
        y = np.zeros(n, complex)
        for t in np.unique(tgt[tgt < m]):
            src = np.nonzero(tgt == t)[0]
            best = src[np.argmax(np.abs(spec[src]))]
            self.phase[t] = (self.phase[t] + freq[best]) % 1.0
            y[t] = np.abs(spec[src]).sum() * np.exp(2j * np.pi * self.phase[t]) * (0.5 if t == 0 else 1)
        self.acc += 2 * np.fft.ifft(y).real * self.w * 8 / (3 * self.os)
        out = self.acc[:self.hop].copy()
        self.acc = np.concatenate([self.acc[self.hop:], np.zeros(self.hop)])
        return out
