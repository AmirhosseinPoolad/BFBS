"""Integer model of nlms_aec, one call per sample, and a double-precision NLMS filter to compare it with."""
import numpy as np

DELTA = 1 << 17
MARG = {}                                       # largest use of each width, as a fraction of its range


def lim(v, lo, hi, name=None):
    if name and not lo <= v <= hi:
        STAT[name] = STAT.get(name, 0) + 1
    return min(max(v, lo), hi)


def note(name, v, bits):
    MARG[name] = max(MARG.get(name, 0.0), abs(v) / 2.0 ** (bits - 1))


STAT = {}


class Channel:
    def __init__(self, taps, hang):
        self.taps, self.hang = taps, hang
        self.clear()

    def clear(self):
        self.x = np.zeros(self.taps + 1, np.int64)      # x[0] newest; one more than the filter needs
        self.w = np.zeros(self.taps, np.int64)
        self.step, self.exp, self.hold, self.lead = 0, 2, 0, 0

    def sample(self, far, mic, mu, dt):
        """Returns err, echo, held."""
        # update caused by the previous sample; self.x still is its history
        p = self.step * self.x[:self.taps]
        s = 8 * self.exp
        d = (p + (1 << s >> 1)) >> s
        w = self.w + d
        STAT["weights limited"] = STAT.get("weights limited", 0) + int(np.sum((w > 2 ** 26 - 1) | (w < -2 ** 26)))
        self.w = np.clip(w, -2 ** 26, 2 ** 26 - 1)
        self.x[1:] = self.x[:-1].copy()
        self.x[0] = far
        h = self.x[:self.taps]
        acc = int(np.dot(self.w, h))
        note("sum", acc, 43 + self.taps.bit_length() - 1)
        y = (acc + (1 << 21)) >> 22                     # 3 fraction bits
        e = lim(8 * mic - y, -262144, 262136, "error limited")
        echo = lim((y + 4) >> 3, -32768, 32767, "echo limited")
        # double talk
        peak = int(np.abs(h).max())
        hit = dt != 0 and abs(mic) * 2 ** (dt - 1) > peak
        held = hit or (dt != 0 and self.hold > 0)
        self.hold = 0 if dt == 0 else self.hang if hit else max(self.hold - 1, 0)
        # step: mu * e / power, 16 fraction bits
        power = int(np.dot(h, h)) + DELTA
        note("power", power, 43)
        self.lead = power.bit_length() - 1              # position of the leading one
        sh = self.lead - 17
        mid = ((power >> sh) & ~127) + 64               # middle of the table interval
        rec = (2 * 2 ** 35 + mid) // (2 * mid)
        g = 0 if held else (mu * e * rec) >> (4 + sh)
        self.exp = 2
        while not -2 ** 24 <= g < 2 ** 24:
            g >>= 8
            self.exp -= 1
        assert self.exp >= 0
        STAT[f"exponent {self.exp}"] = STAT.get(f"exponent {self.exp}", 0) + 1
        self.step = g
        return (e + 4) >> 3, echo, int(held)


class FloatNlms:
    def __init__(self, taps):
        self.x, self.w = np.zeros(taps), np.zeros(taps)

    def sample(self, far, mic, mu):
        self.x = np.concatenate(([far], self.x[:-1]))
        y = self.w @ self.x
        e = mic - y
        self.w = self.w + mu / 128 * e * self.x / (DELTA + self.x @ self.x)
        return e, y
