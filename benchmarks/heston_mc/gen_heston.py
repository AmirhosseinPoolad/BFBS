#!/usr/bin/env python3
"""Vectors for tb_heston_mc: register settings and expected sums, one file per size of the design.

  gen_heston.py            writes heston_a.hex .. heston_f.hex (about 4 minutes)
  gen_heston.py check      compares the integer model with double precision on the same random numbers, and its prices with the
                           semi-analytic Heston prices (characteristic function, Fourier integral)

The integer model works on all paths of a batch at once, step by step, from the formulas in the header of heston_mc.sv.
"""
import math
import random
import sys
import numpy as np

I = np.int64
M32 = 0xffffffff
LOG2E = 1 / math.log(2)


def table(f, n=256):
    s = 2.0 ** 28
    r = lambda a: math.floor(a + 0.5)
    t = []
    for i in range(n):
        y0, y1, y2 = f(i, i % 256 / 256.0), f(i, (i % 256 + 0.5) / 256.0), f(i, (i % 256 + 1.0) / 256.0)
        t.append((r(s * y0), r(s * (4.0 * y1 - 3.0 * y0 - y2)), r(s * (2.0 * (y0 + y2) - 4.0 * y1))))
    return np.array(t, dtype=I)


T_LN = table(lambda i, t: math.log(1.0 + t))
T_SIN = table(lambda i, t: math.sin(1.5707963267948966 * t))
T_COS = table(lambda i, t: math.cos(1.5707963267948966 * t))
T_EXP = table(lambda i, t: math.exp(0.6931471805599453 * t))
T_SQRT = table(lambda i, t: math.sqrt(2.0 + 2.0 * t if i >= 256 else 1.0 + t), 512)


def parabola(tab, x, odd=0):
    """x: 24-bit fraction; result with 26 fraction bits"""
    c = tab[(x >> 16) + 256 * odd]
    r = x & 0xffff
    u = c[..., 1] + ((c[..., 2] * r) >> 16)
    return (c[..., 0] + ((u * r) >> 16) + 2) >> 2


def msb(n):
    """place of the leading one, 0 for n = 0 (exact below 2^53)"""
    return np.frexp(np.maximum(n, 1).astype(np.float64))[1].astype(I) - 1


def isqrt(n):
    p = msb(n)
    x = ((n << (31 - p)) & 0x7fffffff) >> 7
    return np.where(n == 0, 0, parabola(T_SQRT, x, p & 1) >> (15 - (p >> 1)))


def rnd(a, s):
    return (a + (1 << (s - 1))) >> s


def exp2(x):
    y = parabola(T_EXP, (x & 0xfffffff) >> 4)
    return (y << 5) >> (7 - (x >> 28))


def fmix32(h):
    h ^= h >> 16
    h = h * 0x85ebca6b & M32
    h ^= h >> 13
    h = h * 0xc2b2ae35 & M32
    return h ^ h >> 16


class Lfsr113:
    def __init__(self, seed, lanes, g):
        w = [[fmix32((seed + (8 * i + 4 * g + k) * 0x9e3779b9) & M32) | 0x80 for i in range(lanes)] for k in range(4)]
        self.z = [np.array(a, dtype=np.uint64) for a in w]

    def next(self):
        m, z = np.uint64(M32), self.z
        S = np.uint64
        for k, (q, a, keep, s) in enumerate(((6, 13, 0xfffffffe, 18), (2, 27, 0xfffffff8, 2), (13, 21, 0xfffffff0, 7), (3, 12, 0xffffff80, 13))):
            b = (((z[k] << S(q)) & m) ^ z[k]) >> S(a)
            z[k] = (((z[k] & S(keep)) << S(s)) & m) ^ b
        return (z[0] ^ z[1] ^ z[2] ^ z[3]).astype(I)


def gauss(n1, n2):
    m = 2 * n1 + 1
    p = msb(m)
    f = ((m << (32 - p)) & M32) >> 8
    g = (33 - p) * 46516320 - parabola(T_LN, f)
    rad = rnd(isqrt(2 * g), 1)
    a = n2 >> 6
    s, c = rnd(parabola(T_SIN, a & 0xffffff), 2), rnd(parabola(T_COS, a & 0xffffff), 2)
    q = a >> 24
    cq = np.choose(q, (c, -s, -c, s))
    sq = np.choose(q, (s, c, -s, -c))
    return rnd(rad * cq, 25), rnd(rad * sq, 25)


def sat(a, st, key):
    hi, lo = (1 << 31) - 1, -(1 << 31)
    st[key + "+"] = st.get(key + "+", 0) + int((a > hi).sum())
    st[key + "-"] = st.get(key + "-", 0) + int((a < lo).sum())
    return np.clip(a, lo, hi)


REGS = "steps batches seed x0 v0 mu hdt sa sb rho rhc kt kdt ash inv".split()


def run(c, opts, lanes, L, st=None, flt=False):
    """one run; returns the sums [P, P^2, P*S_T] per option and, with flt, the largest differences from double precision"""
    st = {} if st is None else st
    ga, gb = Lfsr113(c["seed"], lanes, 0), Lfsr113(c["seed"], lanes, 1)
    sums = [[0, 0, 0] for _ in opts]
    dev = [0.0, 0.0, 0.0, 0.0]
    for _ in range(c["batches"]):
        x = np.full((L, lanes), c["x0"], dtype=I)
        v = np.full((L, lanes), c["v0"], dtype=I)
        hi, lo, tot = x.copy(), x.copy(), np.zeros((L, lanes), dtype=I)
        fx, fv = x / 2.0 ** 28, v / 2.0 ** 28
        for _ in range(c["steps"]):
            n = [(ga.next(), gb.next()) for _ in range(L)]
            n1, n2 = np.array([a for a, _ in n]), np.array([b for _, b in n])
            z1, z2 = gauss(n1, n2)
            for key in (0, 1, M32):
                st["n1=%x" % key] = st.get("n1=%x" % key, 0) + int((n1 == key).sum())
            vp = np.maximum(v, 0)
            sg = rnd(isqrt(vp), 1)
            a, b = rnd(sg * c["sa"], 25), rnd(sg * c["sb"], 24)
            w = rnd(c["rho"] * z1 + c["rhc"] * z2, 24)
            st["w+"] = max(st.get("w+", 0), int(w.max()))
            st["w-"] = max(st.get("w-", 0), int(-w.min()))
            x = sat(x + rnd(c["mu"], 3) - rnd(c["hdt"] * (vp >> 5), 21) + rnd(a * z1, 17), st, "x")
            v = sat(v + c["kt"] - rnd(c["kdt"] * (vp >> 5), 19) + rnd(b * w, 18), st, "v")
            st["vneg"] = st.get("vneg", 0) + int((v < 0).sum())
            hi, lo = np.maximum(hi, x), np.minimum(lo, x)
            s = exp2(x)
            tot += s
            if flt:
                u1, u2 = (n1 + 0.5) / 2.0 ** 32, (n2 >> 6) / 2.0 ** 26
                r = np.sqrt(-2 * np.log(u1))
                g1, g2 = r * np.cos(2 * np.pi * u2), r * np.sin(2 * np.pi * u2)
                dev[0] = max(dev[0], abs(g1 - z1 / 2.0 ** 22).max(), abs(g2 - z2 / 2.0 ** 22).max())
                fp = np.maximum(fv, 0)
                q = np.sqrt(fp)
                fx = fx + c["mu"] / 2.0 ** 31 - c["hdt"] / 2.0 ** 26 * fp + c["sa"] / 2.0 ** 24 * q * g1
                fv = fv + c["kt"] / 2.0 ** 28 - c["kdt"] / 2.0 ** 24 * fp + c["sb"] / 2.0 ** 24 * q * (c["rho"] * g1 + c["rhc"] * g2) / 2.0 ** 24
                dev[1] = max(dev[1], np.sqrt(((fx - x / 2.0 ** 28) ** 2).mean()))
                dev[2] = max(dev[2], np.sqrt(((fv - v / 2.0 ** 28) ** 2).mean()))
                dev[3] = max(dev[3], (abs(2.0 ** (x / 2.0 ** 28) * 2.0 ** 24 / np.maximum(s, 1) - 1)).max())
        st["ends"] = hi, lo
        mean = rnd(rnd(tot >> c["ash"], 5) * c["inv"], 19)
        st["mean+"] = st.get("mean+", 0) + int((mean > M32).sum())
        mean = np.minimum(mean, M32)
        s8 = np.minimum(rnd(s, 8), 0xffffff)
        for o, (k, h, kind) in enumerate(opts):
            u = (s, mean, exp2(hi), exp2(lo))[kind & 3]
            d = k - u if kind & 4 else u - k
            hit = hi >= h if kind & 32 else lo <= h
            alive = np.full(d.shape, True) if not kind & 16 else hit == bool(kind & 64)
            st["d=0"] = st.get("d=0", 0) + int((d == 0).sum())
            st["h="] = st.get("h=", 0) + (int(((hi if kind & 32 else lo) == h).sum()) if kind & 16 else 0)
            if kind & 16:
                for key, m in (("out", ~alive), ("in", alive)):
                    kk = "bar%d%s" % (kind >> 5 & 3, key)
                    st[kk] = st.get(kk, 0) + int((m & (d > 0)).sum())
            p = np.where(alive & (d > 0), (1 << 24) if kind & 8 else d, 0)
            p8 = np.minimum(rnd(p, 8), 0xffffff)
            st["P+"] = st.get("P+", 0) + int((p8 == 0xffffff).sum())
            sums[o][0] += int(p.sum())
            sums[o][1] += sum(int(q) for q in (p8 * p8).ravel())
            sums[o][2] += sum(int(q) for q in (p8 * s8).ravel())
    return (sums, dev) if flt else sums


def fix(a, b, bits=32):
    return int(math.floor(a * 2.0 ** b + 0.5))


def model(S0=1.0, v0=0.04, r=0.03, kappa=2.0, theta=0.04, xi=0.4, rho=-0.7, T=1.0, steps=64, batches=1, seed=1):
    dt = T / steps
    ash = (steps - 1).bit_length()
    return dict(steps=steps, batches=batches, seed=seed, x0=fix(math.log2(S0), 28), v0=fix(v0, 28), mu=fix(r * dt * LOG2E, 31),
                hdt=fix(dt / 2 * LOG2E, 26), sa=fix(math.sqrt(dt) * LOG2E, 24), sb=fix(xi * math.sqrt(dt), 24), rho=fix(rho, 24),
                rhc=fix(math.sqrt(1 - rho * rho), 24), kt=fix(kappa * theta * dt, 28), kdt=fix(kappa * dt, 24), ash=ash,
                inv=fix(2.0 ** ash / steps, 24))


def heston_call(S, K, T, r, v0, kappa, theta, xi, rho):
    u = np.linspace(1e-6, 200, 200001)

    def p(j):
        w = u - 1j * (j == 1)
        d = np.sqrt((rho * xi * 1j * w - kappa) ** 2 + xi * xi * (1j * w + w * w))
        g = (kappa - rho * xi * 1j * w - d) / (kappa - rho * xi * 1j * w + d)
        e = np.exp(-d * T)
        f = np.exp(1j * w * (math.log(S) + r * T) + kappa * theta / xi ** 2 * ((kappa - rho * xi * 1j * w - d) * T - 2 * np.log((1 - g * e) / (1 - g)))
                   + v0 / xi ** 2 * (kappa - rho * xi * 1j * w - d) * (1 - e) / (1 - g * e))
        if j == 1:
            f = f / (S * math.exp(r * T))
        y = (np.exp(-1j * u * math.log(K)) * f / (1j * u)).real
        return 0.5 + ((y[1:] + y[:-1]) / 2 * np.diff(u)).sum() / math.pi

    return S * p(1) - K * math.exp(-r * T) * p(2)


# registers as raw bits: width, signed
RAW = dict(seed=(32, 0), x0=(32, 1), v0=(32, 1), mu=(32, 1), hdt=(26, 0), sa=(25, 0), sb=(25, 0), rho=(26, 1), rhc=(26, 1), kt=(32, 1), kdt=(25, 0),
           ash=(4, 0), inv=(25, 0), K=(32, 0), H=(32, 1), kind=(7, 0))


def flip(val, key, bit):
    w, signed = RAW[key]
    a = (val & ((1 << w) - 1)) ^ (1 << bit)
    return a - (1 << w) if signed and a >> (w - 1) else a


def effects(c, opts, lanes, L, todo):
    """the elements of todo that this run covers: (register, place, value) when the bit has this value and a sum changes if it is inverted; HU and HD are
    H of options with an up and with a down barrier"""
    ref, found = run(c, opts, lanes, L), set()
    for key, bit, value in sorted(todo):
        if key in c:
            if (c[key] >> bit & 1) != value:
                continue
            changed = run(dict(c, **{key: flip(c[key], key, bit)}), opts, lanes, L) != ref
        else:                       # in all options in which the bit has the value
            f = dict(K=0, HU=1, HD=1, kind=2)[key]
            new = [tuple(flip(x, key[:1] if f < 2 else key, bit) if g == f else x for g, x in enumerate(o))
                   if (o[f] >> bit & 1) == value and (f != 1 or o[2] & 48 == (48 if key == "HU" else 16)) else o for o in opts]
            changed = new != opts and run(c, new, lanes, L) != ref
        if changed:
            found.add((key, bit, value))
    return found


def range_runs(rg, lanes, L):
    """runs with registers at the ends of their range and one past them, then random runs until every bit of every register but STEPS and
    BATCHES (the bench tests these two itself) has mattered to a sum in one of these runs, once while 0 and once while 1"""
    top, low, one = (1 << 31) - 1, -(1 << 31), 1 << 24
    b14 = fix(1.4, 24)
    still = dict(model(v0=0.0, theta=0.0, r=0.0), hdt=0, sa=0, sb=0, kdt=0)
    call = [(0, 0, 0), (one, 0, 1), (one, 0, 2), (M32, 0, 4 | 3)]
    runs = [
        # everything at the top (B and |RHO| one step past the documented end), everything at the bottom
        (dict(steps=4, batches=2, seed=M32, x0=top, v0=top, mu=top, hdt=(1 << 26) - 1, sa=(1 << 25) - 1, sb=b14 + 1, rho=one + 1, rhc=one, kt=top,
              kdt=(1 << 25) - 1, ash=15, inv=(1 << 25) - 1), [(M32, top, 127), (0, low, 0), (M32, low, 4 | 16 | 32), (0, top, 1 | 16)]),
        (dict(steps=3, batches=2, seed=0, x0=low, v0=low, mu=low, hdt=0, sa=0, sb=0, rho=-one - 1, rhc=-one, kt=low, kdt=0, ash=2, inv=0),
         [(M32, low, 4), (0, low, 16), (0, top, 3), (1 << 16, low, 5)]),
        # the largest volatility of v from the largest v, RHO and RHC of both signs
        (dict(model(steps=5, seed=5), x0=0, v0=top, sb=b14, rho=-one - 1, rhc=-one - 1, kt=0, kdt=0), call),
        (dict(model(steps=5, seed=6), x0=0, v0=top, sb=b14, rho=one + 1, rhc=one + 1, kt=low, kdt=(1 << 25) - 1), call),
        # V0 just below, at and just above 0
        (dict(model(steps=3, seed=7), v0=-1, kt=0), call), (dict(model(steps=3, seed=8), v0=0, kt=1), call), (dict(model(steps=3, seed=9), v0=1, kt=0), call),
        # a negative V0 that climbs through 0
        (dict(model(steps=5, seed=10, xi=0.8), v0=-(1 << 26), kt=1 << 25), call),
        # x reaches the end of its range exactly and then stays there, both signs
        (dict(still, steps=3, x0=top - 1, mu=8, ash=2, inv=fix(4 / 3, 24)), [(0, top, 16 | 32), (0, top, 16 | 32 | 64), (0, 0, 2), (0, 0, 1)]),
        (dict(still, steps=3, x0=low + 1, mu=-8, ash=2, inv=fix(4 / 3, 24)), [(0, low, 16), (0, low, 16 | 64), (0, 0, 3), (M32, 0, 5)]),
        # the same for v, seen through HDT
        (dict(still, steps=4, x0=0, v0=top - 1, kt=1, hdt=1 << 20, ash=2, inv=one), call),
        (dict(still, steps=4, x0=0, v0=low + 1, kt=-1, hdt=1 << 20, ash=2, inv=one), call),
        # P rounded to 16 fraction bits: just above, at and below the value from which it saturates; S = ffffffe0h
        (dict(still, steps=1, x0=top, mu=0, ash=0, inv=one), [(0x5f, 0, 0), (0x60, 0, 0), (0x61, 0, 0), (0xe1, 0, 0)]),
        # the mean ends just below, at and above its limit
        (dict(still, steps=1, x0=top, mu=0, ash=0, inv=one), [(0, 0, 1), (M32, 0, 5), (M32 - 0x20, 0, 5), (M32 - 0x21, 0, 5)]),
        (dict(still, steps=1, x0=top, mu=0, ash=0, inv=one + 1), [(0, 0, 1), (M32, 0, 5), (M32 - 0x20, 0, 5), (M32 - 0x21, 0, 5)]),
    ]
    todo = {(k, i, b) for r, (w, _) in RAW.items() for k in (("HU", "HD") if r == "H" else (r,)) for i in range(w) for b in (0, 1)}
    todo -= {("mu", i, b) for i in (0, 1) for b in (0, 1)}
    for c, o in runs:
        todo -= effects(c, o, lanes, L, todo)
    n = 0
    while todo:
        n += 1
        assert n < 200, sorted(todo)
        steps = rg.choice((2, 3, 4, 6))
        c = model(steps=steps, seed=rg.getrandbits(32))
        big = n % 2
        c.update(x0=rg.randrange(low, top + 1) >> (0 if big else 3), v0=rg.randrange(low // 4, top + 1) >> (0 if big else 4), mu=rg.randrange(low, top + 1),
                 hdt=rg.randrange(1 << 26) >> (0 if big else 3), sa=rg.randrange(1 << 25) >> (0 if big else 3), sb=rg.randrange(b14 + 1),
                 rho=rg.randrange(-one, one + 1), rhc=rg.randrange(-one, one + 1), kt=rg.randrange(low, top + 1) >> 3, kdt=rg.randrange(1 << 25),
                 ash=rg.randrange(c["ash"], 16), inv=rg.randrange(1 << 25))
        ends = {}
        run(c, [], lanes, L, ends)
        hi, lo = (sorted(int(a) for a in e.ravel()) for e in ends["ends"])
        q = rg.randrange(lanes * L)
        o = [(0, min(hi[q] + rg.randrange(2), top), 16 | 32), (0, max(lo[q] - rg.randrange(2), low), 16), (rg.getrandbits(32) >> rg.randrange(8), 0, 1),
             (rg.getrandbits(32), 0, rg.randrange(16))]
        found = effects(c, o, lanes, L, todo)
        if found:
            todo -= found
            runs.append((c, o))
    return runs


def check():
    # the function tables over all 2^24 arguments
    ok, t = True, np.arange(1 << 24, dtype=I)
    f = t / 2.0 ** 24
    for name, tab, odd, ref in (("ln", T_LN, 0, np.log1p(f)), ("sin", T_SIN, 0, np.sin(np.pi / 2 * f)), ("cos", T_COS, 0, np.cos(np.pi / 2 * f)),
                                ("2^x", T_EXP, 0, np.exp2(f)), ("sqrt", T_SQRT, 0, np.sqrt(1 + f)), ("sqrt2", T_SQRT, 1, np.sqrt(2 + 2 * f))):
        y = parabola(tab, t, odd)
        e = abs(y / 2.0 ** 26 - ref).max()
        print("%-5s largest error %.2f * 2^-26, range %d .. %d" % (name, e * 2 ** 26, y.min(), y.max()))
        ok &= e < 2.0 ** -25 and y.min() >= 0 and y.max() < 1 << 27
    lanes, L, steps, batches = 1024, 256, 128, 4
    c = model(steps=steps, batches=batches, seed=2024)
    ks = (0.8, 0.9, 1.0, 1.1, 1.2)
    opts = [(fix(k, 24), 0, 0) for k in ks] + [(fix(k, 24), 0, 4) for k in ks] + [(0, 0, 0)]
    s = run(c, opts, lanes, L)
    n, disc = lanes * L * batches, math.exp(-0.03)
    fwd = s[-1][0] / 2.0 ** 24 / n * disc
    se = math.sqrt(s[-1][1] / 2.0 ** 32 / n - (s[-1][0] / 2.0 ** 24 / n) ** 2) / math.sqrt(n) * disc
    print("%d paths, discounted S_T %.5f +- %.5f, exact 1" % (n, fwd, se))
    ok &= bool(abs(fwd - 1) < 4 * se)
    for i, k in enumerate(ks + ks):
        ref = heston_call(1.0, k, 1.0, 0.03, 0.04, 2.0, 0.04, 0.4, -0.7) + (k * disc - 1.0 if i >= len(ks) else 0.0)
        m = s[i][0] / 2.0 ** 24 / n
        e = math.sqrt(s[i][1] / 2.0 ** 32 / n - m * m) / math.sqrt(n)
        print("%s %.1f: %.5f +- %.5f, exact %.5f" % ("put " if i >= len(ks) else "call", k, m * disc, e * disc, ref))
        ok &= abs(m * disc - ref) < 4 * e * disc + 0.0005
    _, dev = run(model(steps=64, seed=7), opts[:1], 256, 64, flt=True)
    print("largest difference from double precision: z %.1e; rms x %.1e, rms v %.1e; S relative %.1e" % tuple(dev))
    ok &= dev[0] < 3e-5 and dev[1] < 2e-6 and dev[2] < 2e-6 and dev[3] < 1e-5
    print("OK" if ok else "FAILED")
    return ok


def main():
    st = {}
    # name, lanes, paths per lane, options, number of random runs
    for name, lanes, L, O, nr in (("a", 2, 32, 4, 40), ("b", 12, 64, 16, 10), ("c", 2, 256, 8, 5), ("d", 16, 64, 8, 5), ("e", 160, 64, 8, 1),
                                ("f", 1024, 32, 4, 0)):
        rg = random.Random("heston " + name)
        runs = []
        U = lambda: fix(2.0 ** rg.uniform(-0.6, 0.6), 24)
        H = lambda: fix(rg.uniform(-0.6, 0.6), 28)

        def options(c, first=0):
            o = []
            for i in range(O):
                kind = rg.randrange(128)
                if rg.random() < 0.4:
                    kind &= ~16
                o.append((U(), H(), kind))
            return o

        # a year of a market-like setting: calls, puts, mean, barriers
        base = [(fix(1.0, 24), 0, 0), (0, 0, 0), (fix(1.05, 24), fix(0.3, 28), 16 | 32), (fix(1.0, 24), fix(-0.2, 28), 4 | 16 | 64),
                (fix(1.0, 24), 0, 1), (fix(1.2, 24), 0, 2), (fix(0.9, 24), 0, 4 | 3), (fix(1.0, 24), 0, 8)]
        c = model(steps=dict(d=5, e=5, f=2).get(name, 16), batches=1 if name == "f" else 2, seed=0x12345678)
        runs.append((c, (base + options(c) + options(c))[:O]))
        for i in range(nr):
            steps = rg.choice((1, 2, 3, 5, 7, 8, 13, 16, 33)) if name != "e" else 1
            c = model(S0=2.0 ** rg.uniform(-0.5, 0.5), v0=rg.uniform(0, 0.5), r=rg.uniform(-0.1, 0.2), kappa=rg.uniform(0, 4), theta=rg.uniform(0, 0.5),
                      xi=rg.uniform(0, 1.2), rho=rg.uniform(-1, 1), T=rg.uniform(0.1, 1.0), steps=steps, batches=rg.choice((1, 2, 3)), seed=rg.getrandbits(32))
            o = options(c)
            if i % 4 == 1:          # ties: digital options, strikes and barriers at the start value, nothing moves
                c.update(v0=0, kt=0, mu=0, x0=rg.randrange(-8, 9) << 25)
                s = int(exp2(np.array([c["x0"]], dtype=I))[0])
                o = [(s + rg.randrange(-1, 2), c["x0"] + rg.randrange(-1, 2), k) for _, _, k in o]
            if i % 4 == 2:          # wild: x and v run into their limits
                c.update(x0=rg.choice((-7, 0, 6)) << 28, v0=rg.randrange(1 << 31), sb=fix(rg.uniform(0.5, 1.39), 24), sa=fix(rg.uniform(0.5, 1.9), 24),
                         kt=rg.randrange(-1 << 31, 1 << 31), mu=rg.randrange(-1 << 31, 1 << 31), kdt=rg.randrange(1 << 25), hdt=rg.randrange(1 << 26),
                         ash=rg.randrange(c["ash"], 13), inv=rg.randrange(1 << 25))
                o = [(rg.getrandbits(32), rg.randrange(-1 << 31, 1 << 31), k) for _, _, k in o]
            runs.append((c, o))
        if name == "a":             # the longest path at the largest price
            c = model(S0=1.0, v0=0.0, r=0.0, kappa=0.0, theta=0.0, steps=4096, batches=1, seed=99)
            c.update(x0=(1 << 31) - 1, mu=0)
            runs.append((c, [(0, 0, 1), (M32, 0, 5), (0, 0, 0), (1 << 31, 0, 2)]))
            c = dict(c, steps=3, ash=2, inv=(1 << 25) - 1)
            runs.append((c, [(0, 0, 1), (M32, 0, 5), (M32 - 1, 0, 1 | 8), (1 << 31, 0, 1)]))
            c = model(v0=0.09, steps=4095, batches=1, seed=100)
            runs.append((c, options(c)))
            # seeds that give the radius generator of a lane the numbers 0, 1 and 2^32 - 1 in the first two steps
            for i, seed in enumerate((52456992, 3289753, 168518)):
                c = model(steps=2, seed=seed, rho=0.5)
                runs.append((c, [(0, 0, 0), (fix(1.0, 24), 0, 0), (M32, 0, 4 | 3), (0, 0, 2)]))
            # correlation at its ends
            for rho in (1.0, -1.0, 0.0):
                c = model(steps=8, xi=1.0, seed=rg.getrandbits(32), rho=rho)
                runs.append((c, options(c)))
            # barriers exactly at the largest and the smallest x of one path
            c = model(v0=0.09, steps=8, seed=rg.getrandbits(32))
            ends = {}
            run(c, [], lanes, L, ends)
            hi, lo = (sorted(e.ravel()) for e in ends["ends"])
            assert hi[40] > hi[39] > c["x0"] > lo[20] > lo[19]
            runs.append((c, [(0, int(h), k) for h, k in ((hi[40], 16 | 32), (hi[40], 16 | 32 | 64), (lo[20], 16), (lo[20], 16 | 64))]))
            # both factors of the correlation at an end: RHO z1 + RHC z2 beyond 8 in magnitude, which RHC = sqrt(1 - RHO^2) does not reach
            for rho, rhc in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                c = model(steps=4, xi=1.0, v0=0.2, seed=52456992)
                c.update(rho=rho << 24, rhc=rhc << 24)
                runs.append((c, [(0, 0, 0), (0, 0, 1), (0, 0, 2), (M32, 0, 4 | 3)]))
            assert len(runs) == 55          # the bench counts on it
            runs += range_runs(rg, lanes, L)
        out = []
        for c, o in runs:
            r = run(c, o, lanes, L, st)
            out += [c[k] & M32 for k in REGS]
            for x in o:
                out += [w & M32 for w in x]
            for p, q, m in r:
                out += [p & M32, p >> 32] + [(q >> 32 * i) & M32 for i in range(3)] + [(m >> 32 * i) & M32 for i in range(3)]
        out = [len(runs)] + out + [0x600dc0de]
        with open("heston_%s.hex" % name, "w") as f:
            f.write("\n".join("%08x" % w for w in out) + "\n")
        print("heston_%s.hex: %d runs, %d words" % (name, len(runs), len(out)))
    del st["ends"]
    print("reached:", " ".join("%s=%d" % k for k in sorted(st.items())))
    assert st["w+"] >= 1 << 25 and st["w-"] > 1 << 25
    assert st["n1=0"] and st["n1=1"] and st["n1=ffffffff"]
    assert all(st[k] > 20 for k in ("x+", "x-", "v+", "v-", "vneg", "mean+", "d=0", "h=", "P+") + tuple("bar%d%s" % (i, e) for i in range(4) for e in ("in", "out")))


if __name__ == "__main__":
    if len(sys.argv) > 1:
        sys.exit(not check())
    main()
