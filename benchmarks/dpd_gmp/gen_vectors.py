"""Vectors for tb_dpd_gmp.sv: python3 gen_vectors.py writes vec_1, vec_3, vec_5, vec_10 and vec_16.hex (number of terms).

One 72-bit word per line, op in bits 71:68.
  1 epoch      59:44 samples, 43:28 configuration words, 27:20 idle clocks in percent, 19:12 the same for configuration words,
               11:0 clocks until the reset that ends it, 0: no reset, wait until everything is out
  2 cfg word   56 commit in the clock of the last beat before it (otherwise in a clock without a beat), 55:36 sample before which a commit
               takes effect, 48:36 address (other words), 35:0 data
  3 sample     64 limited, 63:32 y, 31:0 x
  4 reset      64:32 configuration word {valid, address (13), data (19)} offered in the clock of the reset, 31:0 sample offered
  F end        number of lines before
All positions are multiples of the number of lanes.
"""
import sys
import numpy as np
from dpd_model import Dpd, LIMIT, D_ADDR, COMMIT

SCALE = 32768.0


def pack(v):
    return (int(v[1]) & 0xFFFF) << 16 | int(v[0]) & 0xFFFF


def knot(t, k, re, im):
    return t << 8 | k, (int(im) & 0x3FFFF) << 18 | int(re) & 0x3FFFF


def term(t, en, i, j):
    return 0x1000 + t, en << 8 | j << 4 | i


class Script:
    def __init__(self, terms, unit):
        self.m, self.w, self.unit = Dpd(terms), [], unit

    def epoch(self, items, gap=0, cgap=0, reset=0, offered=None):
        """items: ('w', [(addr, data)...]), ('x', samples), ('c', same_clock). Configuration words run beside the samples."""
        cfg, smp, n = [], [], 0
        for kind, v in items:
            if kind == 'w':
                for a, d in v:
                    self.m.write(a, d)
                    cfg.append(2 << 68 | a << 36 | d)
            elif kind == 'c':
                assert n > 0 or not v
                self.m.write(COMMIT, 0)
                cfg.append(2 << 68 | 1 << 57 | int(v) << 56 | n << 36)
            else:
                if len(v) % self.unit:                   # whole beats
                    v = np.concatenate([v, np.zeros((-len(v) % self.unit, 2), np.int64)])
                y, s = self.m.run(v)
                smp += [3 << 68 | int(b) << 64 | pack(q) << 32 | pack(p) for p, q, b in zip(v, y, s)]
                n += len(v)
        assert n < 65536 and len(cfg) < 65536
        self.w += [1 << 68 | n << 44 | len(cfg) << 28 | gap << 20 | cgap << 12 | reset] + cfg + smp
        if reset:
            a, d, x = offered or (0, 0, 0)
            self.w.append(4 << 68 | (1 << 64 | a << 51 | d << 32 if offered else 0) | x)
            self.m.reset()

    def save(self, name):
        self.w.append(0xF << 68 | len(self.w))
        with open(name, 'w') as f:
            f.writelines('%018x\n' % w for w in self.w)
        print(name, len(self.w), 'lines')


# ---------------------------------------------------------------- signals
def noise(rng, n, peak):
    """uniform in a square"""
    return rng.integers(-peak, peak, (n, 2), endpoint=True)


def spread(rng, n):
    """amplitudes over the whole range, uniform in |x| up to a little above the limit"""
    r, a = rng.uniform(0, 33500, n), rng.uniform(0, 2 * np.pi, n)
    return np.clip(np.rint(np.stack([r * np.cos(a), r * np.sin(a)], 1)), -32768, 32767).astype(np.int64)


def multicarrier(rng, n, rms):
    """64 QPSK carriers in a quarter of the band, soft peak limit at 0.7 of full scale"""
    m = -(-n // 256)
    s = np.zeros((m, 256), complex)
    c = np.arange(-32, 32)
    s[:, c] = rng.choice([-1, 1], (m, 64)) + 1j * rng.choice([-1, 1], (m, 64))
    x = np.fft.ifft(s, axis=1).ravel()[:n]
    x *= rms / np.sqrt(np.mean(abs(x) ** 2))
    return x * np.minimum(1, 0.7 / np.maximum(abs(x), 1e-9))


def to_int(x):
    return np.rint(np.stack([x.real, x.imag], 1) * SCALE).astype(np.int64)


def delayed(x, d):
    return np.concatenate([np.zeros(d, complex), x])[:len(x)]


# ---------------------------------------------------------------- amplifier and its predistorter
def amplifier(u):
    """memory polynomial with a cross term, compression and phase rotation growing with the envelope"""
    a = abs(u)
    y = u * (1 - (0.25 - 0.18j) * a ** 2 - (0.12 + 0.05j) * a ** 4)
    u1, u2 = delayed(u, 1), delayed(u, 2)
    y += u1 * (0.05 - 0.02j + (0.04 + 0.03j) * abs(u1) ** 2) + u2 * (-0.015 + 0.01j)
    return y + 0.03 * u * abs(u1) ** 2


PAIRS = [(0, 0), (1, 1), (0, 1), (2, 2), (1, 0), (3, 3), (0, 2), (2, 1), (1, 2), (2, 0)]
ORDER = 7


def basis(x, terms):
    return np.stack([delayed(x, i) * abs(delayed(x, j)) ** k for i, j in PAIRS[:terms] for k in range(ORDER)], 1)


def nmse(a, b):
    return 10 * np.log10(np.sum(abs(a - b) ** 2) / np.sum(abs(b) ** 2))


def fit(rng, terms):
    """indirect learning, three rounds: coefficients that turn the output of the amplifier into its input"""
    x = multicarrier(rng, 16384, 0.2)
    u = x
    for _ in range(3):
        z = amplifier(u)
        h = basis(z, terms)
        q = np.linalg.solve(h.conj().T @ h + 1e-7 * np.eye(h.shape[1]), h.conj().T @ u)
        u = basis(x, terms) @ q
    return q.reshape(terms, ORDER)


def polynomial_case(s, rng, terms):
    q = fit(rng, terms)
    r = np.arange(256) * 128 / SCALE
    w = []
    for t in range(terms):
        f = np.polyval(q[t, ::-1], np.minimum(r, 0.75))      # held constant above the range of the signal
        f = np.rint(f * 65536)
        assert max(abs(f.real).max(), abs(f.imag).max()) < 131072
        w += [knot(t, k, f[k].real, f[k].imag) for k in range(256)]
        w.append(term(t, 1, *PAIRS[t]))
    x = to_int(multicarrier(rng, 1024, 0.2))
    s.epoch([('w', w + [(D_ADDR, 0)]), ('c', False), ('x', x)], reset=0)
    # the same samples again through a model of its own, after a silence, against the polynomials in double precision
    d = Dpd(terms)
    for a, v in w + [(D_ADDR, 0), (COMMIT, 0)]:
        d.write(a, v)
    x = to_int(multicarrier(rng, 8192, 0.2))
    y, sat = d.run(x)
    xf = (x[:, 0] + 1j * x[:, 1]) / SCALE
    yf = (y[:, 0] + 1j * y[:, 1]) / SCALE
    exact = basis(xf, terms) @ q.ravel()
    e = nmse(yf, exact)
    plain, corrected = nmse(amplifier(xf), xf), nmse(amplifier(yf), xf)
    print('terms %2d: tables against polynomials %.1f dB, amplifier error %.1f dB, with predistorter %.1f dB' % (terms, e, plain, corrected))
    assert e < -72 and not sat.any() and corrected < plain - 10


# ---------------------------------------------------------------- the script
def random_tables(rng, terms):
    f = rng.integers(-131072, 131071, (terms, 256, 2), endpoint=True)
    return [knot(t, k, *f[t, k]) for t in range(terms) for k in range(256)]


def small_tables(rng, terms):
    """sum below full scale, so that nothing is limited"""
    f = rng.integers(-65536 // terms // 2, 65536 // terms // 2, (terms, 256, 2))
    return [knot(t, k, *f[t, k]) for t in range(terms) for k in range(256)]


def lags(c, terms, on=None):
    return [term(t, 1 if on is None else on >> t & 1, (c + 3 * t) % 16, (5 * c + 7 * t + 2) % 16) for t in range(terms)]


def edges(rng):
    """squared magnitudes around the limit and around knots and segments, both signs"""
    v = []
    for a in [LIMIT - 1, LIMIT, LIMIT + 1, 32767, 32768] + [128 * k + d for k in (1, 2, 100, 101, 254) for d in (-1, 0, 1)]:
        v += [(min(a, 32767), 0), (-a, 0), (0, min(a, 32767)), (0, -a)]
    v += [(19584, 26112), (19584, 26111), (19585, 26112), (-26112, 19584), (-32768, -32768), (32767, 32767), (0, 0), (0, 1), (-1, 0), (1, 1)]
    # just above the limit: a root of less than one step more
    a = 32640
    for b in range(100, 250, 10):
        v += [(a, b), (-b, -a)]
    while len(v) % 4:
        v.append((0, 0))
    v = np.array(v, np.int64)
    return v[rng.permutation(len(v))]


def script(terms, lanes, seed, sweep):
    rng = np.random.default_rng(seed)
    s = Script(terms, 4 if lanes in (1, 2) else lanes)
    X = lambda n, p=32767: ('x', noise(rng, n, p))
    # after power-up, tables never written
    s.epoch([X(64)])
    # both pages random and large: sums far beyond the output range as well
    s.epoch([('w', random_tables(rng, terms) + lags(1, terms)), X(256), ('c', True), ('x', spread(rng, 512)), ('w', [(D_ADDR, 0)])], cgap=0)
    # small tables in the other page, exchanged with the large ones beat by beat
    s.epoch([('w', small_tables(rng, terms) + lags(2, terms)), ('x', spread(rng, 400)), ('c', True), ('x', spread(rng, 400)),
             ('c', True), ('x', spread(rng, 4)), ('c', False), ('x', spread(rng, 4)), ('c', True), ('x', spread(rng, 8)), ('c', True), ('x', spread(rng, 200)), ('c', True), ('x', spread(rng, 160)), ('c', False),
             ('x', edges(rng)), ('x', spread(rng, 40))], gap=30, cgap=20)
    # every lag of both kinds on every term; the first write after a commit changes what the last beat before it still needs
    for c in range(16):
        on = (1 << terms) - 1 if c % 4 else int(rng.integers(1 << terms))
        w = lags(c, terms, on)
        s.epoch([('w', w[::-1] if c % 2 else w), ('w', [(D_ADDR, c >> 1 & 1)]), X(24), ('c', c % 3 != 0), ('w', [term(c % terms, 1 - (on >> c % terms & 1), 15 - c, c)]),
                 ('x', spread(rng, 60))], gap=(0, 0, 50)[c % 3])
    # changes of single settings straight after a commit in the clock of a beat
    both = lags(3, terms)
    s.epoch([('w', both + [(D_ADDR, 1)]), ('c', False), ('w', both + [(D_ADDR, 1)]), X(48)])
    for a, d in [term(terms - 1, 0, 1, 2), term(0, 1, 9, both[0][1] >> 4 & 15), (D_ADDR, 0)]:
        s.epoch([X(120, 20000), ('c', True), ('w', [(a, d)]), X(120, 20000), ('c', True), ('w', both + [(D_ADDR, 1)]), X(40, 20000), ('c', True), X(40, 20000)])
    # words that must be ignored
    s.epoch([('w', [term(t, 1, 3, 3) for t in range(terms, 16)] + [knot(t, 255, 99999, -99999) for t in range(terms, 16)]), ('c', False), X(32)])
    # largest sums, all four sign patterns per component, reached with constant samples; steepest segments
    top, low = 131071, -131072
    for fr, fi in [(top, top), (top, low), (low, top), (low, low)]:
        w = [knot(t, 255, fr, fi) for t in range(terms)] + [term(t, 1, t % 4, 15 - t) for t in range(terms)] + [(D_ADDR, 1)]
        x = np.array([(32767, -32768)] * 20 + [(-32768, 32767)] * 20 + [(32767, 32767)] * 20 + [(-32768, -32768)] * 20)
        s.epoch([('w', w), ('c', False), ('x', x)])
    w = [knot(t, k, *((top, low) if (k + t) % 2 else (low, top))) for t in range(terms) for k in range(99, 104)] + [term(t, 1, 0, 0) for t in range(terms)]
    for one in range(terms + 1):
        r = rng.integers(99 * 128, 103 * 128, 16)
        x = np.stack([r * rng.choice([-1, 1], 16), np.zeros(16, np.int64)], 1)
        on = [term(t, int(t == one or one == terms), 0, 0) for t in range(terms)]
        s.epoch([('w', (w if one < 2 else []) + on + [(D_ADDR, 0)]), ('c', False), ('x', x)])
    # rounding ties and the first values that are limited: y = x + x * n / 65536 at full scale, and x * n / 65536 alone
    for d in (1, 0):
        for n in (1, 2, 3, -1, -2):
            w = [knot(0, 255, n, 0), knot(0, 254, n, 0)] + [term(t, int(t == 0), 0, 0) for t in range(terms)] + [(D_ADDR, d)]
            x = np.array([(32767, -32768), (-32768, 32767), (32766, -32767), (-32767, 32766)])
            s.epoch([('w', w), ('c', False), ('x', x)])
    # sum one step of 2^-35 below a tie: F' = 524287 / 2^20 at |x| = 1
    w = [knot(0, 0, 32768, 0), knot(0, 1, 32760, 0)] + [term(t, int(t == 0), 0, 0) for t in range(terms)] + [(D_ADDR, 1)]
    s.epoch([('w', w), ('c', False), ('x', np.array([(1, 0), (0, 1), (-1, 0), (1, 0)]))])
    assert list(s.m.run(np.array([(1, 0)]))[0][0]) == [1, 0]
    if 3 <= terms <= len(PAIRS):
        polynomial_case(s, rng, terms)
    # one-clock resets: load page 1 again, then in every epoch y = x first, a commit under traffic and a reset d clocks after the start.
    # Words offered in the clock of the reset would change page 1 if they were taken
    s.epoch([('x', noise(rng, 16, 30000))], reset=40)
    s.epoch([('w', small_tables(rng, terms)), X(8)])
    first = terms + 3
    for r in range(sweep):
        d = 1 + r
        n = (lanes * (d + 4) + 3) // 4 * 4
        w = lags(r, terms) + [(D_ADDR, r & 1)]
        k = int(rng.integers(256))
        off = [knot(r % terms, k, 1111, 0), term(r % terms, 1, 7, 7), (D_ADDR, 0), (COMMIT, 0)][r % 4]
        x = pack(noise(rng, 1, 32767)[0])
        items = [X(4 * terms + 16, 25000), ('c', True), X(n, 25000)]
        # a short epoch ends before its commit; its writes are then only partly taken, and the next epoch writes the same settings again
        s.epoch([('w', w)] + items if d >= first else [X(n, 25000)], reset=d, offered=(off[0], off[1] & 0x7FFFF, x))
        # after it samples at once; or the commit first, so that the lags reach back before the reset, where all samples count as zero
        after = [X(4 * terms + 16, 25000), ('c', True)] if r % 2 else [('c', False)]
        s.epoch([('w', lags(r + 5, terms))] + after + [X(40, 25000)], reset=5 * terms + 140, offered=(off[0], off[1] & 0x7FFFF, x))
    # a knot written in the clock before a reset stays
    for r in range(4):
        s.epoch([('w', [knot(0, 200 + r, 30000 + r, -r)])], reset=1)
        x = noise(rng, 8, 0) + np.array([(200 + r) * 128, 0])
        s.epoch([('w', [term(t, int(t == 0), 0, 0) for t in range(terms)]), ('c', False), ('x', x)], reset=100)
    # long random part: gaps, changes of settings
    for r in range(6):
        s.epoch([('w', lags(int(rng.integers(16)), terms, int(rng.integers(1 << terms)))), ('w', [(D_ADDR, r & 1)]), X(100, 32767), ('c', bool(r & 1)), ('x', spread(rng, 100))],
                gap=(0, 20, 90)[r % 3], cgap=(50, 0)[r % 2])
    s.save('vec_%d.hex' % terms)


if __name__ == '__main__':
    script(1, 3, 4, 50)
    script(3, 1, 1, 90)
    script(5, 2, 2, 72)
    script(10, 4, 3, 64)
    script(16, 8, 5, 50)
