#!/usr/bin/env python3
"""Writes vectors.hex for tb_mp3_synth.sv: voices, each a sequence of granules of one channel, with the expected samples.

Words of 32 bits, bits 31..28 give the kind:
  1  granule {restart, mixed, type[1:0]} in bits 27..24, bit 23: last granule of the voice, bit 22: input values follow as
     words of kind 2, otherwise they come from the generator below with the seed in the next word (kind 3, 28 bits) and
     bits 21..17 shift, 16..12 shift added at the upper end of the spectrum
  2  input value    4  expected sample    F  end, number of words before it
"""
import sys
import numpy as np
from math import pi, cos, sin, log10, sqrt
import mp3_model as M

FS = 2**22                                          # 1.0 at the input


def noise(seed, sh, slope):
    """xorshift32 from the seed; value k = top 24 bits, signed, shifted right by sh + (k * slope >> 9)"""
    s = seed | 0x80000000; x = []
    for k in range(576):
        s ^= (s << 13) & 0xffffffff; s ^= s >> 17; s ^= (s << 5) & 0xffffffff
        v = s >> 8
        if v >= 2**23: v -= 2**24
        x.append(v >> min(sh + (k * slope >> 9), 23))
    return x


def analysis(pcm, types):
    """encoder side in double precision: analysis filter bank, MDCT (normal and switched windows), alias butterflies"""
    nd = M.D / 65536 / 32
    A = np.array([[cos((2*i + 1) * (k - 16) * pi / 64) for k in range(64)] for i in range(32)])
    X = np.zeros(512); sub = []
    for t in range(len(pcm) // 32):
        X = np.concatenate([pcm[32*t:32*t + 32][::-1], X[:480]])
        sub.append(A @ (X * nd).reshape(8, 64).sum(0))
    sub = np.array(sub); sub[1::2, 1::2] *= -1
    res = []
    for g, (t, mixed) in enumerate(types):
        x = np.zeros(576)
        for sb in range(32):
            b = sub[18*g:18*g + 36, sb]; bt = M.subband_type(t, mixed, sb)
            if bt == 2:
                for w in range(3): x[18*sb + w:18*sb + 18:3] = (b[6 + 6*w:18 + 6*w] * M.Ref.W[2][:12]) @ M.Ref.M12 / 3
            else:
                x[18*sb:18*sb + 18] = (b * M.Ref.W[bt]) @ M.Ref.M36 / 9
        for b in range(1, M.boundaries(t, mixed) + 1):
            for i, c in enumerate(M.CI):
                cs, ca = 1 / sqrt(1 + c*c), c / sqrt(1 + c*c)
                u, d = x[18*b - 1 - i], x[18*b + i]
                x[18*b - 1 - i] = u * cs + d * ca; x[18*b + i] = d * cs - u * ca
        res.append([int(v) for v in np.clip(np.round(x * FS), -2**23, 2**23 - 1)])
    return res


rng = np.random.default_rng(11172)
voices = []


def voice(gr): voices.append(gr)


def g(t, x, mixed=0, restart=0): return dict(t=t, mixed=mixed, restart=restart, x=x)


def r(sh, slope=0): return (int(rng.integers(2**28)), sh, slope)


MAXP, MAXN = 2**23 - 1, -2**23
# 0..3: the usual orders of block types, mixed blocks, orders that an encoder does not produce
voice([g(0, r(5, 4)), g(0, r(6, 6)), g(1, r(5, 5)), g(2, r(5, 3)), g(2, r(6, 3)), g(3, r(5, 5)), g(0, r(7, 8)), g(0, r(5, 0))])
voice([g(1, r(6, 4), 1), g(2, r(5, 2), 1), g(2, r(5, 4), 1), g(3, r(5, 4), 1), g(0, r(5, 5), 1), g(2, r(5, 3), 1), g(2, r(5, 3)), g(2, r(5, 3), 1)])
voice([g(int(rng.integers(4)), r(int(rng.integers(4, 9)), int(rng.integers(9))), int(rng.integers(2))) for _ in range(10)])
voice([g(3, r(5, 2)), g(1, r(5, 2)), g(3, r(5, 2), 1), g(0, r(4, 2)), g(2, r(4, 2)), g(1, r(4, 2)), g(2, r(5, 2), 1), g(0, r(5, 2), 1)])
# 4: full-scale noise, all limiters behind it; 5: a few last places only; 6: loud, silence (the tail runs out), restart
voice([g(t, r(0), m) for t, m in ((0, 0), (0, 0), (1, 0), (2, 0), (3, 1), (2, 1))])
voice([g(t, r(21), m) for t, m in ((0, 0), (1, 0), (2, 0), (3, 0), (2, 1))])
voice([g(0, r(1, 4)), g(0, r(23, 0)), g(0, [0] * 576), g(2, r(1, 4)), g(0, r(4, 4), 0, 1), g(1, r(2, 6)), g(2, r(3, 4), 1, 1), g(3, r(3, 4), 0, 1)])
# 7: one line at a time, both signs, at the corners of the spectrum and beside the subband boundaries
x = []
for k, v, t, m in ((0, MAXP, 0, 0), (575, MAXN, 0, 0), (17, MAXP, 1, 0), (558, MAXN, 3, 0), (35, MAXN, 2, 1), (36, MAXP, 2, 1), (573, MAXP, 2, 0)):
    z = [0] * 576; z[k] = v; x.append(g(t, z, m))
voice(x)


# 8, 9: largest sums: the signs of one row of the transform, in the subbands with the signs of one cosine row of the filter bank,
# so that first the inverse MDCT, then overlap-add, then the filter bank reach their largest values, of either sign
def extreme(m, n, sgn, t=0):
    x = [0] * 576
    for sb in range(32):
        s = sgn * (1 if cos(pi / 64 * n * (2*sb + 1)) >= 0 else -1)
        for k in range(18):
            if t == 2: c = cos(pi / 24 * (2*(m % 6) + 1) * (2*(k // 3) + 1))
            else: c = cos(pi / 72 * (2*m + 1) * (2*k + 1))
            x[18*sb + k] = MAXP if s * c >= 0 else MAXN
    return x


voice([g(0, extreme(17, 16, 1)), g(0, extreme(0, 16, -1)), g(0, extreme(9, 3, 1)), g(2, extreme(5, 24, 1, 2)), g(2, extreme(0, 0, -1, 2))])
voice([g(3, extreme(8, 8, -1)), g(1, extreme(9, 31, 1)), g(1, extreme(0, 1, 1)), g(0, extreme(0, 16, -1), 0, 1), g(0, extreme(0, 16, 1))])
# 10, 11: signals through an encoder: tones near full scale; an attack, coded with short and with mixed blocks
n = np.arange(576 * 9 + 1152)
tones = .45 * np.sin(2*pi*n*997/44100) + .3 * np.sin(2*pi*n*7350/44100 + 1) + .2 * np.sin(2*pi*n*15101/44100)
att = np.where(n < 2400, .001, .7 * np.exp(-(n - 2400) / 900.)) * np.sin(2*pi*n*3100/44100)
types10 = [(0, 0)] * 9
types11 = [(0, 0), (1, 0), (2, 0), (3, 0), (1, 1), (2, 1), (2, 1), (3, 1), (0, 0)]
voice([g(t, x, m) for x, (t, m) in zip(analysis(tones, types10), types10)])
voice([g(t, x, m) for x, (t, m) in zip(analysis(att, types11), types11)])



# 12: a subband sample of exactly -16 that the frequency inversion negates, then a cosine sum of exactly -16 that the filter bank
# negates: the limits are symmetrical, so both must come out as the largest number
def exact16(row, probe, want):
    '''scale the sign pattern row, then move single values by a few last places until probe() gives want'''
    lo, hi = 0., 1.
    make = lambda f: [int(v * f) for v in row]
    for _ in range(40):
        f = (lo + hi) / 2
        if probe(make(f)) > want: lo = f
        else: hi = f
    x = make(lo); ks = [k for k in range(576) if row[k]]
    for step in range(2000):
        d = probe(x) - want
        if d == 0: return x
        x[ks[step % len(ks)]] += (1 if row[ks[step % len(ks)]] > 0 else -1) * (1 if d > 0 else -1)
    raise SystemExit('no exact hit')


class Probe(M.Exact):
    def limit(self, v, lo, hi, name):
        self.raw.setdefault(name, []).append(np.array(v)); return super().limit(v, lo, hi, name)


def raw(x, name, place, i):
    p = Probe(); p.raw = {}; p.granule(x, 0, 0, 0)
    return int(p.raw[name][place][i])


row = [0] * 576
for k in range(18): row[18 + k] = MAXP if cos(pi / 72 * 19 * (2*k + 1)) >= 0 else MAXN      # u[9] is -y[17]
xa = exact16(row, lambda x: raw(x, 'hyb', 1, 17), -2**25)
row = extreme(10, 20, 1)                           # u[10] is -y[16]
xb = exact16(row, lambda x: raw(x, 'vec', 16, 20), -2**23)
voice([g(0, xa), g(0, xb, 0, 1), g(0, r(6, 4)), g(0, r(6, 4))])

words = []; stat = {}; err2 = 0.; errmax = 0.; cnt = 0; nlim = 0; pairs = set()
for vi, v in enumerate(voices):
    ex, ref = M.Exact(), M.Ref(); pcm = []; prev = None; clean = True
    for i, q in enumerate(v):
        gen = isinstance(q['x'], tuple)
        x = noise(*q['x']) if gen else q['x']
        words.append(1 << 28 | (q['restart'] << 27 | q['mixed'] << 26 | q['t'] << 24) | (i == len(v) - 1) << 23 | (not gen) << 22 |
                     ((q['x'][1] << 17 | q['x'][2] << 12) if gen else 0))
        words += [3 << 28 | q['x'][0]] if gen else [2 << 28 | (int(a) & 0xffffff) for a in x]
        inner = lambda: sum(ex.stat[a] for a in ('hyb_hi', 'hyb_lo', 'vec_hi', 'vec_lo'))
        lim = inner()
        y = ex.granule(x, q['t'], q['mixed'], q['restart'] or i == 0)
        z = ref.granule(x, q['t'], q['mixed'], q['restart'])
        # the reference has no limits: samples at the limit are left out, and everything after an inner limit until a restart
        clean = inner() == lim and (clean or q['restart'] or i == 0)
        if clean:
            # errors in units of full scale, above full scale in units of the peak
            e = (y / 2**23 - z)[abs(z) < 1 - 2**-14] / max(1, abs(z).max())
            err2 += (e**2).sum(); cnt += len(e); errmax = max(errmax, abs(e).max())
        else: nlim += 1
        words += [4 << 28 | (int(a) & 0xffffff) for a in y]
        pcm.append(y / 2**23)
        pairs.add((prev, q['t'], q['mixed'])); prev = (q['t'], q['mixed'])
    for a, b in ex.stat.items(): stat[a] = max(stat.get(a, 0), b) if a == 'u' else stat.get(a, 0) + b
    if vi in (10, 11):                                    # the coded signal comes back, 481 samples later
        y = np.concatenate(pcm); sig = tones if vi == 10 else att; o = 1200
        snr = {d: 10 * log10((sig[o:4500]**2).sum() / ((y[o + d:4500 + d] - sig[o:4500])**2).sum()) for d in range(470, 492)}
        print('voice', vi, 'signal to difference %.1f dB' % snr[481])
        assert max(snr, key=snr.get) == 481 and snr[481] > 70
rms = sqrt(err2 / cnt)
print(len(voices), 'voices', sum(map(len, voices)), 'granules;', stat, '; largest |u|', stat['u'] / 2**21)
print(f'against double precision: {cnt} samples, rms {rms:.3g} = 2^{np.log2(rms):.2f}, largest {errmax:.3g} = 2^{np.log2(errmax):.2f}; {nlim} granules at or after an inner limit not compared')
# the limits that ISO/IEC 11172-4 sets for a full accuracy decoder, used as a yardstick
assert rms < 2**-15 / sqrt(12) and errmax < 2**-14
assert all(stat[k] > 0 for k in stat)
words.append(15 << 28 | len(words))
open('vectors.hex', 'w').write('\n'.join('%08x' % w for w in words) + '\n')
print(len(words), 'words; type changes covered:', len(pairs))
