#!/usr/bin/env python3
"""Writes frames_8.hex, frames_16.hex and frames_32.hex for tb_turbo_dec: one line per block with what to send and what must come out.

The bench builds the soft bits itself (random bits, encoder, noise); this script builds them a second time from the text of the standard
and decodes them with a model of the algorithm: plain integers without a word length for the metrics, whole windows as arrays, the
interleaver as a list of positions. It knows nothing of memories, permutation networks or clocks. A line has the fields
  K, iterations, stop, checksum kind, checksum appended, amplitude, noise, seed | half iterations, checksum good, signature of the bits"""
import sys
import numpy as np
from gen_rom import TABLE

M32 = 0xFFFFFFFF
POLY = (0x864CFB, 0x800063)


def step(x):                                       # xorshift generator of Marsaglia
    x ^= x << 13 & M32
    x ^= x >> 17
    return x ^ (x << 5 & M32)


def crc24(bits, kind):
    r = 0
    for b in list(bits) + [0] * 24:
        r = r << 1 | b
        if r >> 24:
            r ^= 1 << 24 | POLY[kind]
    return r


def rsc(bits):
    """parity bits, then the tail as x, z, x, z, x, z"""
    d1 = d2 = d3 = 0
    z, tail = [], []
    for u in list(bits) + [None] * 3:
        fb = d2 ^ d3
        end = u is None
        if end:
            u = fb
        a = u ^ fb
        p = a ^ d1 ^ d3
        d1, d2, d3 = a, d1, d2
        if end:
            tail += [u, p]
        else:
            z.append(p)
    assert (d1, d2, d3) == (0, 0, 0)
    return z, tail


def block(K, kind, good, amp, noise, seed):
    """soft bits as rows d0, d1, d2 of K + 4 steps, and the bits sent"""
    x = seed
    bits = []
    for _ in range(K - 24 if good else K):
        x = step(x)
        bits.append(x >> 31)
    if good:
        r = crc24(bits, kind)
        bits += [r >> i & 1 for i in range(23, -1, -1)]
    f1, f2 = TABLE[K]
    z1, t1 = rsc(bits)
    z2, t2 = rsc([bits[(f1 * i + f2 * i * i) % K] for i in range(K)])
    t = t1 + t2
    d = np.array([bits + t[0::3], z1 + t[1::3], z2 + t[2::3]])
    out = np.zeros_like(d)
    for i in range(K + 4):
        for n in range(3):
            x = step(x)
            s = sum(x >> 8 * k & 255 for k in range(4)) - 512
            out[n, i] = max(-32, min(31, (amp if d[n, i] else -amp) + (s * noise >> 9)))
    return out, bits


NEXT = [[0] * 2 for _ in range(8)]                 # trellis, state = newest register * 4 + .. + oldest
PAR = [[0] * 2 for _ in range(8)]
for _s in range(8):
    for _u in range(2):
        _a = _u ^ (_s >> 1 & 1) ^ (_s & 1)
        NEXT[_s][_u] = _a << 2 | _s >> 1
        PAR[_s][_u] = _a ^ (_s >> 2) ^ (_s & 1)
NEXT, PAR = np.array(NEXT), np.array(PAR)
PREV = [[(s, u) for s in range(8) for u in range(2) if NEXT[s, u] == n] for n in range(8)]


def windows(K, NP):
    P = min(NP, 8 if K <= 512 else 16 if K <= 1024 else 32)
    return P, K // P


def decode(d, K, NP, iters, stop, peak=None):
    P, W = windows(K, NP)
    f1, f2 = TABLE[K]
    i = np.arange(K)
    pi = (f1 * i + f2 * i * i) % K
    order = [i, pi]
    tails = [d[:, K:K + 2].T.flatten(), d[:, K + 2:K + 4].T.flatten()]
    end = []
    for t in tails:                                # metrics at the end of the block: the only path to state 0
        m = []
        for s in range(8):
            v = 0
            for k in range(3):
                u = (s >> 1 & 1) ^ (s & 1)
                v += int(t[2 * k]) * u + int(t[2 * k + 1]) * PAR[s, u]
                s = NEXT[s, u]
            assert s == 0
            m.append(v)
        end.append(np.array(m))
    starts = list(range(0, W, 32))
    fa = [np.zeros((P, 8), dtype=np.int64) for _ in range(2)]                    # metrics at the window ends, previous iteration
    fb = [np.zeros((len(starts), P, 8), dtype=np.int64) for _ in range(2)]       # and at the starts of the sub-windows
    apriori = np.zeros(K, dtype=np.int64)
    bits = None
    half = 0
    while True:
        c = half % 2
        a = (d[0, :K] + apriori)[order[c]].reshape(P, W)
        p = d[1 + c, :K].reshape(P, W)
        g = a[:, :, None, None] * np.arange(2) + p[:, :, None, None] * PAR       # [window, step, state, input]
        al = np.zeros((W + 1, P, 8), dtype=np.int64)
        al[0, 1:] = fa[c][:-1]
        al[0, 0] = [0] + [-768] * 7
        for k in range(W):
            for n in range(8):
                (s0, u0), (s1, u1) = PREV[n]
                al[k + 1, :, n] = np.maximum(al[k, :, s0] + g[:, k, s0, u0], al[k, :, s1] + g[:, k, s1, u1])
        new = np.zeros_like(fb[c])
        ext = np.zeros((P, W), dtype=np.int64)
        for q, lo in enumerate(starts):
            hi = min(lo + 32, W)
            if hi < W:
                be = fb[c][q + 1].copy()
            else:
                be = np.vstack([fb[c][0][1:], end[c]])
            for k in range(hi - 1, lo - 1, -1):
                v = al[k][:, :, None] + be[:, NEXT] + p[:, k, None, None] * PAR
                ext[:, k] = v[:, :, 1].max(axis=1) - v[:, :, 0].max(axis=1)
                if peak is not None:
                    peak[0] = max(peak[0], int((v.reshape(P, 16).max(axis=1) - v.reshape(P, 16).min(axis=1)).max()))
                    peak[1] = max(peak[1], int(np.abs(ext[:, k]).max()))
                be = (be[:, NEXT] + g[:, k]).max(axis=2)
            new[q] = be
        fa[c], fb[c] = al[W].copy(), new
        dec = np.zeros(K, dtype=np.int64)
        dec[order[c]] = (ext + a > 0).reshape(K)
        apriori = np.zeros(K, dtype=np.int64)
        apriori[order[c]] = np.clip((3 * ext) >> 2, -128, 127).reshape(K)
        same = bits is not None and np.array_equal(dec, bits)
        bits = dec
        half += 1
        if half == 2 * max(iters, 1) or stop and same:
            return bits, half


def signature(bits):
    r = M32
    for b in bits:
        r = (r << 1 & M32) ^ (0x04C11DB7 if (r >> 31) ^ int(b) else 0)
    return r


class Set:
    def __init__(self, NP, seed):
        self.NP, self.lines, self.rng = NP, [], np.random.default_rng(seed)
        self.peak = [0, 0]
        self.wrong = 0

    def add(self, K, iters=8, stop=1, kind=None, good=1, amp=8, noise=16, seed=None, note=""):
        kind = int(self.rng.integers(2)) if kind is None else kind
        seed = int(self.rng.integers(1, 2 ** 32)) if seed is None else seed
        d, sent = block(K, kind, good, amp, noise, seed)
        bits, half = decode(d, K, self.NP, iters, stop, self.peak)
        ok = int(crc24(bits[:-24], kind) == int("".join(map(str, bits[-24:])), 2))
        errors = int((bits != np.array(sent)).sum())
        self.wrong += errors != 0
        print("NP %2d %3d: K %4d iter %2d stop %d kind %d good %d amp %2d noise %3d -> half %2d crc %d wrong bits %4d %s"
              % (self.NP, len(self.lines), K, iters, stop, kind, good, amp, noise, half, ok, errors, note))
        v = 0
        for x, n in ((K, 16), (iters, 4), (stop, 4), (kind, 4), (good, 4), (amp, 8), (noise, 12), (seed, 32), (half, 8), (ok, 4), (signature(bits), 32)):
            v = v << n | x
        self.lines.append("%032x\n" % v)
        return errors, ok

    def write(self):
        with open("frames_%d.hex" % self.NP, "w") as f:
            f.write("%032x\n" % len(self.lines) + "".join(self.lines))
        print("NP %d: %d blocks, %d with wrong bits, largest spread of a set of 16 sums %d, largest extrinsic value %d"
              % (self.NP, len(self.lines), self.wrong, *self.peak))


def main():
    sizes = sorted(TABLE)
    for NP in [int(a) for a in sys.argv[1:]] or [8, 16, 32]:
        s = Set(NP, NP)
        # short blocks first: the bench uses blocks 0 to 15 for resets and clocks
        for n in range(16):
            s.add(sizes[n % 8], iters=1 + n % 4, stop=n % 2, noise=12 + 2 * n)
        few = [40, 48, 56, 104, 248, 256, 264, 504, 512, 528, 544, 1008, 1024, 1056, 1088, 1984, 2048, 2112, 3136, 4096, 5056, 6080, 6144]
        for K in sizes if NP == 8 else few:
            s.add(K, iters=6, noise=22)
        for it in range(16):                       # the count itself, without the stop
            s.add(40 + 8 * it, iters=it, stop=0, noise=30)
        for n in range(60 if NP == 8 else 16):     # around and below the limit of the code
            s.add(int(self_pick(s, sizes[:80 if NP == 8 else 124])), iters=int(s.rng.integers(1, 16)), stop=int(s.rng.integers(2)), good=int(s.rng.integers(2)),
                  amp=int(s.rng.integers(1, 12)), noise=int(s.rng.integers(10, 60)))
        for K in (40, 56, 264, 512, 1024, 1056):   # full scale: without noise, with noise, only noise
            s.add(K, amp=32, noise=0, iters=15, stop=0)
            s.add(K, amp=20, noise=200, iters=15, stop=0)
            s.add(K, amp=0, noise=2000, iters=15, stop=0)
        # two of the few blocks whose metrics differ by 1024 where they are compared and decide a bit there: all 12 bits are needed
        s.add(56, kind=0, good=0, amp=32, noise=0, iters=11, stop=0, seed=2515044020)
        s.add(144, kind=0, good=0, amp=32, noise=0, iters=14, stop=0, seed=2713651751)
        s.write()


def self_pick(s, a):
    return a[int(s.rng.integers(len(a)))]


if __name__ == "__main__":
    main()
