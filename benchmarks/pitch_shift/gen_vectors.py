"""Writes vec_<N>_<OSAMP>.hex for tb_pitch_shift.sv and checks the integer model against independent ones.

One 40-bit word per line. Block header: F, type[3:0], restart, 0, voice[7:0], ratio[15:0] (type 1: the output
must equal the input N-HOP samples earlier within 2 LSB). Then HOP words: {0, clip, 2'b0, expected[15:0], input[15:0]}.
"""
import sys
import numpy as np
import vocoder as V

rng = np.random.default_rng(2024)
ONE = 16384


def tone(n, f, a, ph=0.0):
    return a * np.sin(2 * np.pi * (f * np.arange(n) + ph))


def speech(n, f0):
    """Harmonics with a falling spectrum, a slow glide and a fade-in: hardly any energy at half the sample rate."""
    t = np.arange(n)
    fade = np.minimum(t / (n / 4), 1)
    p = f0 * t + f0 * 0.1 * t * t / n
    return fade * sum(9000 / h * np.sin(2 * np.pi * h * p + h * h) for h in range(1, 7) if h * f0 * 1.2 < 0.4)


def signals(n, length):
    t = np.arange(length)
    noise = rng.integers(-32768, 32768, length)
    kc = n // 8 + 1.5                       # two equal bins that fall together at ratio 1/2
    return {
        "noise": noise,
        "max": np.full(length, 32767), "min": np.full(length, -32768),
        "square": np.where(np.sin(2 * np.pi * (t + 0.5) / 16) > 0, 32767, -32768),
        "slow square": np.where(np.sin(2 * np.pi * (t + 0.25) / n) > 0, 32767, -32768),
        "alternate": np.where(t % 2 == 0, 32767, -32768),
        "between": tone(length, kc / n, 32767),
        "impulses": np.where(t % (n // 2 + 3) == 5, 32767, 0),
        "zero": np.zeros(length, int),
        "small": rng.integers(-2, 3, length),
        "speech": speech(length, 0.031),
    }


def aligned(n, odd):
    """A full-scale frame whose low bins all have phase 0 or 1/2 (+-1/4 if odd). At ratio 2 the phases double, so all
    bins add up in the middle of the frame: the largest sums of the inverse FFT and the overlap-add, of either sign."""
    m = n // 2
    best = None
    for _ in range(60):
        c = rng.normal(size=n // 4)
        k = np.arange(n // 4)
        ph = 2 * np.pi * np.outer(np.arange(n), k) / n
        x = (np.sin(ph) if odd else np.cos(ph)) @ np.sign(c)
        x = np.where(x >= 0, 32767, -32767)
        if odd:
            x[0] = x[m] = 0
        peak = np.abs(np.fft.fft(x * (1 - np.cos(2 * np.pi * np.arange(n) / n)))[:n // 4]).sum()
        if best is None or peak > best[0]:
            best = peak, x
    return best[1]


class Stream:
    def __init__(self, n, osamp):
        self.n, self.os, self.hop = n, osamp, n // osamp
        self.v, self.lines, self.blocks, self.stat = {}, [], 0, dict(merges=0, gaps=0, drops=0, second=0, clip=[0, 0])

    def block(self, voice, x, ratio, restart=False, typ=0):
        x = np.clip(np.floor(np.asarray(x) + 0.5), -32768, 32767).astype(np.int64)
        assert len(x) == self.hop
        if voice not in self.v:
            self.v[voice] = V.Voice(self.n, self.os)
        out = self.v[voice].block(x, ratio, restart)
        self.lines.append((0xF << 36) | (typ << 32) | (int(restart) << 28) | (voice << 16) | ratio)
        for a, (c, y) in zip(x, out):
            self.lines.append((c << 34) | ((y & 0xFFFF) << 16) | (int(a) & 0xFFFF))
            if c:
                self.stat["clip"][y > 0] += 1
        self.blocks += 1
        return [y for _, y in out]

    def play(self, parts):
        """parts: list of [voice, samples, ratio or list of ratios, restart, type]; blocks interleaved at random."""
        pos = [0] * len(parts)
        res = [[] for _ in parts]
        while True:
            left = [i for i, p in enumerate(parts) if (pos[i] + 1) * self.hop <= len(p[1])]
            if not left:
                return [np.array(r) for r in res]
            i = left[rng.integers(len(left))]
            v, x, r, rs, ty = parts[i]
            b = pos[i]
            res[i] += self.block(v, x[b * self.hop:(b + 1) * self.hop], r[b % len(r)] if isinstance(r, list) else r,
                                 rs and b == 0, ty)
            pos[i] += 1

    def save(self):
        for v in self.v.values():
            for k in ("merges", "gaps", "drops", "second"):
                self.stat[k] += getattr(v, k)
        with open(f"vec_{self.n}_{self.os}.hex", "w") as f:
            f.write("".join(f"{w:010x}\n" for w in self.lines))
        print(f"N={self.n} OSAMP={self.os}: {self.blocks} blocks, {self.stat}")


def level(y, f):
    """Amplitude of the component at f and the RMS of what remains after a least-squares fit."""
    t = np.arange(len(y))
    a = np.stack([np.sin(2 * np.pi * f * t), np.cos(2 * np.pi * f * t)], 1)
    c = np.linalg.lstsq(a, y, rcond=None)[0]
    return np.hypot(*c), np.std(y - a @ c)


def head(s):
    """The first ten blocks: also used after every reset of the sweep. No restart flags; loud from the start."""
    n, h = s.n, s.hop
    a, b, c = (rng.integers(-32768, 32768, 10 * h) for _ in range(3))
    for i, (v, x, r) in enumerate([(0, a, 20000), (1, b, ONE), (1, b, 11000), (0, a, 32768), (0, a, 8192), (1, c, 30000),
                                   (0, c, ONE), (1, a, 9000), (1, b, 23000), (0, b, 16000)]):
        s.block(v, x[i * h:(i + 1) * h], r)


def small(n, osamp, voices, reps):
    s = Stream(n, osamp)
    head(s)
    flen = n + 4 * s.hop
    for rep in range(reps):
        sig = signals(n, flen)
        names = list(sig)
        rng.shuffle(names)
        for i in range(0, len(names), 2):
            parts = []
            for j, name in enumerate(names[i:i + 2]):
                ratio = [ONE, 8192, 32768, int(rng.integers(8192, 32769)), int(rng.integers(8192, 32769)),
                         [int(r) for r in rng.integers(0, 65536, 5)], [ONE, 32768, 8192]][rng.integers(7)]
                parts.append([(rep + i + j) % voices, sig[name], ratio, True, 0])
            if parts[0][0] == parts[-1][0]:
                parts = parts[:1]
            s.play(parts)
    s.play([[0, aligned(n, False), 32768, True, 0], [1, aligned(n, True), 32768, True, 0]])
    x = np.where(np.cos(3 * np.pi * (np.arange(n) - n / 2) / n) > 0, 32767, -32767)
    s.play([[0, x, 8192, False, 0], [1, -x, 8192, True, 0]])      # bins 1 and 2 merge to 0.89 of the range; the most any input reaches is 0.92
    # identity, up to the last voice; the other voice runs without restart, so it continues an old signal
    x = speech(2 * n, 0.043)
    s.play([[voices - 1, x, ONE, True, 1], [0, rng.integers(-32768, 32768, 2 * n), 13107, False, 0]])
    s.play([[voices - 1, speech(n, 0.029), [ONE, 24576], False, 0]])
    s.play([[v, np.tile(aligned(n, v == 1), 3), 32768, True, 0] for v in (0, 1)])
    s.save()


def default(n, osamp, first, second, third, fourth, fifth):
    """The arguments are the voice numbers of each play(). Voices do not depend on each other, so the numbers appear in
    the block headers only. At the default size every index bit has a pair of voices that differ in this bit alone and
    run interleaved: an address without that bit mixes them in every memory that is kept per voice."""
    s = Stream(n, osamp)
    head(s)
    d = n - s.hop
    # tones up a fifth, down a fourth and an octave up; settled after 2N samples
    f = [0.0312, 0.0833, 0.0571]
    r = [24576, 12288, 32768]
    y = s.play([[first[i], tone(3 * n, f[i], 16000), r[i], True, 0] for i in range(3)]
               + [[first[3], speech(3 * n // 2, 0.021), ONE, True, 1]])
    for i in range(3):
        x, g = np.floor(tone(3 * n, f[i], 16000) + 0.5), V.FloatVoice(n, osamp)
        z = np.concatenate([g.block(x[j:j + s.hop], r[i]) for j in range(0, 3 * n, s.hop)])
        (a, rest), (af, restf) = level(y[i][2 * n:], f[i] * r[i] / ONE), level(z[2 * n:], f[i] * r[i] / ONE)
        print(f"   tone {f[i]} x {r[i] / ONE}: level {a:.0f} of 16000, rest {rest:.1f} rms; double precision {af:.0f}, {restf:.1f}")
        assert abs(a - af) < 8 and abs(rest - restf) < 2 and a > 0.5 * 16000
    s.play([[second[0], aligned(n, False), 32768, True, 0], [second[1], aligned(n, True), 32768, True, 0]])
    s.play([[third, rng.integers(-32768, 32768, d // 2 // s.hop * s.hop), [40000, 5000, 21000], True, 0],
            [second[0], signals(n, d // 2 // s.hop * s.hop)["slow square"], 8192, False, 0]])      # goes on without restart
    sig = signals(n, n)
    s.play([[fourth[0], sig["min"], 8192, True, 0], [fourth[1], sig["alternate"], 18000, True, 0]])
    # repeated, the peaks of all frames meet: the largest overlap-add sums, about 9 times full scale
    s.play([[fifth[i], np.tile(aligned(n, i == 1), 3), 32768, True, 0] for i in (0, 1)])
    s.save()


def compare_float():
    """Integer against double precision where the method itself is stable: ratio 1 and 2."""
    for n, osamp in ((64, 4), (256, 8), (1024, 16)):
        h = n // osamp
        for r in (ONE, 2 * ONE):
            x = np.floor(speech(4 * n, 0.0371) + 0.5).astype(int)
            a, b = V.Voice(n, osamp), V.FloatVoice(n, osamp)
            e = max(abs(v[1] - w) for i in range(0, len(x), h) for v, w in zip(a.block(x[i:i + h], r), b.block(x[i:i + h], r)))
            print(f"   integer - double, N={n} OSAMP={osamp} ratio {r / ONE}: at most {e:.2f} LSB")
            assert e < 2.5


compare_float()
small(64, 4, 3, 3)
small(64, 16, 2, 2)
small(256, 8, 5, 1)
# index bits decided: head() 0; then 6, 5, 4 (127 against 63, 95, 111); 1; 6; 2; 3
default(1024, 16, [63, 127, 95, 111], [0, 2], 64, [85, 81], [42, 34])
small(64, 8, 20, 2)                         # more voices than N/4
if "all" in sys.argv:                       # the other parameter sets, not delivered
    for n, osamp in ((256, 4), (256, 16)):
        small(n, osamp, 2, 1)
    default(1024, 4, [4, 0, 3, 2], [0, 3], 4, [3, 2], [4, 0])
    default(1024, 8, [8, 0, 3, 2], [0, 3], 8, [3, 2], [8, 0])
print("   largest use of each width:", {k: round(v, 3) for k, v in V.MARG.items()})
