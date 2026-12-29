"""Writes vec_<TAPS>_<P>.hex and vec_2048_16_short.hex for tb_nlms_aec.sv from the integer model in aec_model.py.

One 92-bit word per sample: F, 000, tail, held, restart, dt[1:0], chan[7:0], mu[7:0], far, mic, expected err, expected echo (16 bits
each). tail marks samples of an echo-only signal after the filter has settled; the bench measures the echo reduction there.
The last word is E and the number of samples. Afterwards the integer model is compared with a double-precision NLMS filter.
"""
import numpy as np
import aec_model as M

rng = np.random.default_rng(85)
FS = 32767


def s16(v):
    return np.clip(np.floor(np.asarray(v, float) + 0.5), -32768, 32767).astype(int)


def room(taps, gain):
    """Echo path: a delay, a direct sound and a decaying tail; gain is the norm of the response."""
    h = rng.normal(size=taps) * np.exp(-np.arange(taps) / (taps / 6))
    d = taps // 16
    h[:d] = 0
    h[d] = 3
    return h * gain / np.linalg.norm(h)


def speech(n, level):
    """Coloured noise in bursts."""
    x = rng.normal(size=n + 2)
    x = x[2:] + 0.9 * x[1:-1] + 0.4 * x[:-2]
    return s16(level * x * (0.15 + (np.sin(np.arange(n) * 2 * np.pi / max(n / 5, 50)) > -0.3)))


class Stream:
    def __init__(self, taps, p, channels, hang):
        self.taps, self.p, self.nch, self.hang = taps, p, channels, hang
        self.c, self.lines, self.leads = {}, [], set()
        M.STAT.clear()

    def put(self, ch, far, mic, mu=128, dt=0, restart=False, tail=False):
        c = self.c.setdefault(ch, M.Channel(self.taps, self.hang))
        if restart:
            c.clear()
        far, mic = int(far), int(mic)
        err, echo, held = c.sample(far, mic, mu, dt)
        if c.step:
            self.leads.add(c.lead)
        w = 0xF
        for v, b in ((0, 3), (int(tail), 1), (held, 1), (int(restart), 1), (dt, 2), (ch, 8), (mu, 8), (far, 16), (mic, 16), (err, 16), (echo, 16)):
            v = int(v)                                      # numpy integers would overflow in the long word
            assert -(1 << b - 1) <= v < 1 << b
            w = (w << b) | (v & ((1 << b) - 1))
        self.lines.append(w)
        return err

    def play(self, parts):
        """parts: per channel a list of argument tuples for put; interleaved at random, sometimes in runs."""
        pos = [0] * len(parts)
        while True:
            left = [i for i in range(len(parts)) if pos[i] < len(parts[i])]
            if not left:
                return
            i = left[rng.integers(len(left))]
            for _ in range(rng.choice([1, 1, 1, 2, 5])):
                if pos[i] < len(parts[i]):
                    self.put(*parts[i][pos[i]])
                    pos[i] += 1

    def save(self, tag=""):
        # a step was taken at every size of the power, from silence to a full-scale history
        assert tag or self.leads == set(range(17, 31 + self.taps.bit_length() - 1)), sorted(self.leads)
        with open(f"vec_{self.taps}_{self.p}{tag}.hex", "w") as f:
            f.write("".join(f"{w:023x}\n" for w in self.lines + [0xE << 88 | len(self.lines)]))
        print(f"TAPS={self.taps} P={self.p}: {len(self.lines)} samples, {dict(sorted(M.STAT.items()))}")


def head(s):
    """The first twelve samples, also sent after every reset of the sweep. No restart flags; every sample changes the
    weights a lot and the next ones of the channel show it."""
    for i, ch in enumerate((0, 1, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0)):
        s.put(ch, rng.choice([-1, 1]) * rng.integers(9000, 32768), rng.integers(-30000, 30000), 128 - 7 * i, 3 if i in (4, 5, 9) else 0)


def converge(s, ch, n, tail, level, mu):
    x, h = s16(rng.normal(size=n) * level), room(s.taps, 0.6)
    d = s16(np.convolve(x, h)[:n])
    return [(ch, x[i], d[i], mu, 0, i == 0, i >= n - tail) for i in range(n)]


def extremes(s, ch, sign):
    """All weights at the limit sign * 2, then a history of full-scale samples: the largest sums of either sign."""
    t, v = s.taps, max(1, 16384 // s.taps)
    q = [(ch, v, 0, 0, 0, i == 0) for i in range(t)]
    q += [(ch, v, sign * FS - (sign < 0), 255, 0) for _ in range(3)]
    q += [(ch, -32768 if sign < 0 else 32767, rng.integers(-32768, 32768), 0, 0) for _ in range(t)]
    q += [(ch, 32767 if sign < 0 else -32768, rng.integers(-32768, 32768), 0, 0) for _ in range(t if t < 2048 else 40)]
    # weights leave the limit again
    return q + [(ch, rng.integers(-32768, 32768), rng.integers(-32768, 32768), 255, 0) for _ in range(12)]


def loud(s, ch):
    """A step in every octave of the power. First twelve samples that double it one by one, then full-scale samples fill the
    history, with some steps per octave and at the largest power; in between the weights rest. Then the power falls again."""
    t, own = s.taps, np.random.default_rng(s.taps)
    on = {t, t + 1, t + 2}
    for j in range(t.bit_length() - 1):
        on |= {2 ** j, 3 * 2 ** j // 2, 2 ** (j + 1) - 1}
    mic = lambda: own.integers(-3000, 3000)
    q = [(ch, -32768, mic(), own.integers(60, 256) if k in on else 0, 0) for k in range(1, t + 4)]
    ramp = [(ch, int((2 ** j) ** 0.5), mic(), own.integers(60, 256), 0, j == 18) for j in range(18, 30)]
    q = ramp + q + [(ch, own.integers(-32768, 32768), mic(), 255, 0) for _ in range(12)]
    for a in q:
        s.put(*a)


def detector(s, ch, reps):
    """Levels at the threshold and one above, the peak in the newest and in the oldest tap, the hold time to its end."""
    t, q = s.taps, []
    for r in range(reps):
        for dt in (1, 2, 3):
            for peak in (-32768 if dt > 1 else -30000, 20000):
                f, a = 2 ** (dt - 1), abs(peak)
                sg = 1 if r % 2 else -1
                small = lambda: rng.integers(-300, 300)
                q.append((ch, peak, sg * (a // f), 100, dt, True))                      # equal: no detection
                q += [(ch, small(), small(), 100, dt) for _ in range(t - 2)]
                q.append((ch, small(), sg * (a // f), 100, dt))                         # peak in the last tap, equal
                q.append((ch, small(), 400 // f * f, 100, dt))                          # peak has left: detection
                q += [(ch, small(), 0, 100, dt) for _ in range(s.hang + 2)]
                q.append((ch, peak, sg * (a // f + 1), 100, dt))                        # one above
                q += [(ch, small(), small(), 100, dt) for _ in range(rng.integers(s.hang + 1))]
                q.append((ch, small(), sg * (a // f + 1), 100, dt))                     # again before the hold ends
                q += [(ch, small(), small(), 100, dt) for _ in range(min(s.hang, 2))]
                q.append((ch, small(), 32767, 90, 0))                                   # detector off: ends the hold
                q += [(ch, small(), small(), 100, dt) for _ in range(3)]
    # the lowest level: |d| = |x| = 32768
    q += [(ch, -32768, -32768, 100, 1, True), (ch, 5, -32768, 100, 1), (ch, 5, -32768, 100, 2)]
    return q


def talk(s, ch, n):
    """Echo of bursts plus near-end speech in the middle, detector on."""
    x = speech(n, 5000)
    d = np.convolve(x, room(s.taps, 0.3))[:n]
    d[n // 2:3 * n // 4] += speech(n, 6000)[n // 2:3 * n // 4]
    d = s16(d + rng.normal(size=n) * 3)
    mu = int(rng.choice([255, 128, 64, 20, 1]))
    return [(ch, x[i], d[i], mu, int(rng.integers(1, 4)) if i % 97 == 50 else 2, i == 0) for i in range(n)]


def wild(ch, n):
    """Everything random, sizes from a few bits to full scale."""
    a, b = 2.0 ** rng.integers(1, 16, 2)
    return [(ch, *s16(rng.uniform(-1, 1, 2) * (a, b)), int(rng.integers(256)), int(rng.integers(4)), rng.random() < 0.02)
            for _ in range(n)]


def small(taps, p, channels, hang, reps):
    s = Stream(taps, p, channels, hang)
    head(s)
    for r in range(reps):
        s.play([talk(s, c, 6 * taps) if (c + r) % 2 else wild(c, 5 * taps) for c in range(channels)])
    s.play([converge(s, 0, 30 * taps, 4 * taps, 6000, 128)] + [wild(c, 5 * taps) for c in range(1, channels)])
    s.play([extremes(s, 0, -1), extremes(s, channels - 1, 1)])
    s.play([detector(s, 0, 1), wild(1, 4 * taps)])
    loud(s, channels - 1)
    s.save()


def default(taps, p, channels, hang):
    s = Stream(taps, p, channels, hang)
    head(s)
    # every channel, three times around without restart: state of a channel must survive all others
    for r in range(3):
        for c in rng.permutation(channels):
            s.put(int(c), rng.integers(-32768, 32768), rng.integers(-32768, 32768), 200)
    s.play([extremes(s, channels - 1, -1)])
    # a periodic far-end signal has 16 degrees of freedom only, so the echo is gone after a few hundred samples
    n = 600
    x, h = np.resize(s16(rng.normal(size=16) * 6000), n), room(taps // 8, 0.6)
    d = s16(np.convolve(x, h)[:n])
    hold = [(40, 1000, 5000, 128, 1, True)] + [(40, *rng.integers(-900, 900, 2), 128, 1) for _ in range(hang + 5)]
    s.play([[(12, x[i], d[i], 128, 0, i == 0, i >= n - 128) for i in range(n)], wild(5, 60), wild(37, 60), hold])
    loud(s, 20)
    s.save()


def brief(taps, p, channels, hang):
    """The default size for the ordinary run of the bench: every channel, convergence, detector and hold time, random settings and
    restarts. The histories full of full-scale samples need several times TAPS samples and are left to default()."""
    s = Stream(taps, p, channels, hang)
    head(s)
    for r in range(3):
        for c in rng.permutation(channels):
            s.put(int(c), rng.integers(-32768, 32768), rng.integers(-32768, 32768), 200)
    n = 600
    x, h = np.resize(s16(rng.normal(size=16) * 6000), n), room(taps // 8, 0.6)
    d = s16(np.convolve(x, h)[:n])
    hold = [(40, 1000, 5000, 128, 1, True)] + [(40, *rng.integers(-900, 900, 2), 128, 1) for _ in range(hang + 5)]
    s.play([[(12, x[i], d[i], 128, 0, i == 0, i >= n - 128) for i in range(n)], wild(5, 60), wild(37, 60), hold])
    s.save("_short")


def against_float(taps, n, mu, level, gain, noise):
    """Integer model beside the textbook recursion in double precision: noise through an echo path, no detector. Step sizes up
    to 1 only: near 2 the filter hardly forgets, and rounding differences add up."""
    x, h = s16(rng.normal(size=n) * level), room(taps, gain)
    d = s16(np.convolve(x, h)[:n] + rng.normal(size=n) * noise)
    a, b, worst, ein, eout = M.Channel(taps, 1), M.FloatNlms(taps), 0.0, 0.0, 0.0
    for i in range(n):
        e, y, _ = a.sample(int(x[i]), int(d[i]), mu, 0)
        fe, fy = b.sample(float(x[i]), float(d[i]), mu)
        worst = max(worst, abs(e - fe), abs(y - fy))
        if i >= n - taps:
            ein, eout = ein + float(d[i]) ** 2, eout + float(e) ** 2
    print(f"TAPS={taps} mu={mu}/128 level {level}: at most {worst:.2f} LSB from double precision over {n} samples, "
          f"echo reduced by {10 * np.log10(ein / (eout + 1)):.1f} dB")
    assert worst < 3


if __name__ == "__main__":
    small(64, 4, 5, 12, 1)
    small(32, 16, 2, 1, 2)
    small(32, 2, 3, 7, 1)
    default(2048, 16, 64, 240)
    print("largest use of each width:", {k: round(v, 3) for k, v in M.MARG.items()})
    against_float(32, 3000, 128, 6000, 0.6, 0)
    against_float(64, 6000, 64, 6000, 0.6, 30)
    against_float(64, 6000, 128, 300, 0.6, 0)
    against_float(2048, 30000, 128, 6000, 0.6, 3)
    brief(2048, 16, 64, 240)
