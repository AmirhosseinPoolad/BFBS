#!/usr/bin/env python3
"""Scripts for tb_ray_tri.sv. The expected results come from the formulas at the top of ray_tri.sv: every operation is done
in binary64, which holds a product of two binary32 numbers exactly and a sum or quotient closely enough that the second
rounding does not matter, and is then rounded to 24 bits here. Usage: gen_vectors.py [directory]; the seeds are fixed.
vec_/res_<c>.hex belong to the full run, cut_/cutres_<c>.hex to the normal one: the same scenes with fewer repetitions.

vec_<c>.hex, one line {op[127:124], a[123:96], d[95:0]}:
  0 end, a = number of results       1 triangle beat, a = address     2 the same in the clock of the next line
  3 ray beat, waits for ray_ready    4 idle clocks: d
  5 results are taken: d = 0 never, 100 always, else percent of the clocks
  6 reset of one clock with all inputs busy; a = number of the next result expected; those before it may be missing
  7 start of a time measurement      8 wait for result number a - 1; d = clocks since line 7, 0: not checked
  9 fill all triangle memories, d = seed; see fill() here and in the bench
 10 ray beat d offered for a clocks in which it must not be taken; line 3 with the same beat follows
res_<c>.hex: {hit, t, u, v, triangle (32 bits), tag (32 bits)} per result
vec_fp.hex: {0 product, 1 sum, 2 quotient; a; b; y}"""
import sys, os, numpy as np
np.seterr(all='ignore')
QNAN = 0x7fc00000

# ---------------------------------------------------------------- binary32 on uint32 arrays
def dec(x):
    x = np.asarray(x, np.uint32)
    return np.where((x >> 23 & 255) == 0, x & np.uint32(1 << 31), x).astype(np.uint32).view(np.float32).astype(np.float64)
def enc(v):
    # Round in binary32 before flushing subnormals. Some values just below
    # the normal range round up to its smallest member.
    bits = np.asarray(v, dtype=np.float32).view(np.uint32)
    subnormal_or_zero = (bits & np.uint32(0x7f800000)) == 0
    bits = np.where(subnormal_or_zero, bits & np.uint32(0x80000000), bits)
    return np.where(np.isnan(v), np.uint32(QNAN), bits).astype(np.uint32)
def mul(a, b): return enc(dec(a) * dec(b))
def add(a, b): return enc(dec(a) + dec(b))
def sub(a, b): return enc(dec(a) - dec(b))
def div(a, b): return enc(dec(a) / dec(b))
def dot(a, b): return add(add(mul(a[..., 0], b[..., 0]), mul(a[..., 1], b[..., 1])), mul(a[..., 2], b[..., 2]))
def cross(a, b):
    c = lambda i, j: sub(mul(a[..., i], b[..., j]), mul(a[..., j], b[..., i]))
    return np.stack([c(1, 2), c(2, 0), c(0, 1)], -1)
def bits(f): return np.asarray(f, np.float32).view(np.uint32)
def num(b): return float(np.uint32(b).view(np.float32))

def mix(seed, idx):
    M = np.uint64(0xffffffff)
    x = (np.uint64(seed) + np.asarray(idx, np.uint64) * np.uint64(0x9E3779B1)) & M
    x = ((x ^ (x >> np.uint64(16))) * np.uint64(0x85EBCA6B)) & M
    x = ((x ^ (x >> np.uint64(13))) * np.uint64(0xC2B2AE35)) & M
    return (x ^ (x >> np.uint64(16))).astype(np.uint32)

class Script:
    def __init__(s, seed, LU, LB, LT, LF):
        s.LU, s.LB, s.LT, s.LF, s.P, s.D = LU, LB, LT, LF, 1 << LU, 1 << LB
        s.r = np.random.default_rng(seed)
        s.v0, s.e1, s.e2 = (np.zeros((s.D, s.P, 3), np.uint32) for _ in range(3))
        s.lines, s.res = [], []
        s.loaded = False                                                 # a triangle was written since the last ray
        s.stat = dict(rays=0, hits=0, det0=0, back=0, notfinite=0, u_neg=0, v_neg=0, w=0, tmin=0, tmax=0, tie_unit=0, tie_near=0,
                      tie_batch=0, stopped=0, on_edge=0)
    def op(s, o, a=0, d=0): s.lines.append(o << 124 | int(a) << 96 | int(d))
    def w3(s, x): return int(x[0]) | int(x[1]) << 32 | int(x[2]) << 64

    # ---- triangles ----
    def store(s, b, u, v):
        s.v0[b, u] = v[0]; s.e1[b, u] = sub(v[1], v[0]); s.e2[b, u] = sub(v[2], v[0])
    def tri(s, b, u, v, op=1):
        v = np.asarray(v, np.uint32); s.store(b, u, v); s.loaded = True
        for i in range(3): s.op(op, (b << s.LU | u) if i == 0 else int(s.r.integers(1 << (s.LB + s.LU))), s.w3(v[i]))
    def fill(s, seed):
        """coordinates of either sign with exponents from 2^-4 to 2^3"""
        s.op(9, 0, seed)
        i = np.arange(s.D * s.P * 9).reshape(s.D, s.P, 3, 3)
        x = mix(seed, i); x = (x & np.uint32(0x83ffffff)) + np.uint32(123 << 23)
        s.v0, s.e1, s.e2 = x[:, :, 0].copy(), x[:, :, 1].copy(), x[:, :, 2].copy()

    # ---- the function ----
    def test(s, b, o, d, tmin, tmax, cull):
        """all units on the batches b: hit, t', u', v', |det| and the values before the decision"""
        v0, e1, e2 = s.v0[b], s.e1[b], s.e2[b]
        O, D = np.broadcast_to(o, v0.shape), np.broadcast_to(d, v0.shape)
        p = cross(D, e2); tv = sub(O, v0); q = cross(tv, e1)
        det, u, v, t = dot(e1, p), dot(tv, p), dot(D, q), dot(e2, q)
        w = dec(add(u, v)); det, u, v, t = dec(det), dec(u), dec(v), dec(t)
        sg = np.copysign(1.0, det); fin = np.isfinite(det) & np.isfinite(u) & np.isfinite(v) & np.isfinite(t)
        a = np.abs(det); u, v, t, w = u*sg, v*sg, t*sg, w*sg
        c = [fin, det != 0, ~(cull & (det < 0)), u >= 0, v >= 0, w <= a, num(tmin)*a < t, t < (np.inf if num(tmax) == np.inf else num(tmax)*a)]
        return np.logical_and.reduce(c), t, np.abs(u), np.abs(v), a, c
    def trace(s, o, d, tmin, tmax, first, count, any_, cull):
        z = (0, 0, 0, 0, 0); s.stat['rays'] += 1; s.clocks = max(count, 1)
        if count == 0: return z
        b = (first + np.arange(count)) % s.D
        hit, t, u, v, a, c = s.test(b, o, d, tmin, tmax, cull)
        ok = np.ones_like(hit)
        for name, x in zip(('notfinite', 'det0', 'back', 'u_neg', 'v_neg', 'w', 'tmin', 'tmax'), c):
            s.stat[name] += int((ok & ~x).sum()); ok &= x
        s.stat['on_edge'] += int((hit & ((u == 0) | (v == 0) | (u + v == a))).sum())
        n = np.zeros(count, int) - 1                                     # nearest unit of each batch, exactly
        k = np.arange(count)
        for i in range(s.P):
            near = hit[:, i] & ((n < 0) | (t[:, i]*a[k, n] < t[k, n]*a[:, i]))
            same = hit[:, i] & (n >= 0) & (t[:, i]*a[k, n] == t[k, n]*a[:, i]); s.stat['tie_unit'] += int(same.sum())
            close = near & (n >= 0) & (enc(t[:, i]/a[:, i]) == enc(t[k, n]/a[k, n])); s.stat['tie_near'] += int(close.sum())
            n = np.where(near, i, n)
        best = None
        for j in np.nonzero(n >= 0)[0]:
            i = n[j]; q = enc(t[j, i]/a[j, i])
            if best is not None and q == best[1]: s.stat['tie_batch'] += 1
            if best is None or q < best[1]:
                best = (1, int(q), int(enc(u[j, i]/a[j, i])), int(enc(v[j, i]/a[j, i])), int(b[j]) << s.LU | int(i))
            if any_:                                                     # issue goes on until the hit is known
                s.clocks = min(count, int(j) + 52 + 5*s.LU); s.stat['stopped'] += count - s.clocks
                break
        if best is None: return z
        s.stat['hits'] += 1
        return best
    def ray(s, o, d, tmin=0, tmax=0x7f800000, first=0, count=None, any_=False, cull=False, gap=None, tag=None):
        count = s.D if count is None else count
        o, d = np.asarray(o, np.uint32), np.asarray(d, np.uint32)
        tag = int(s.r.integers(1 << s.LT)) if tag is None else tag
        r = s.trace(o, d, tmin, tmax, first, count, any_, cull)
        s.res.append((r[0] << 160 | r[1] << 128 | r[2] << 96 | r[3] << 64 | r[4] << 32 | tag))
        x = int(tmin) | int(tmax) << 32 | (first | count << s.LB | tag << (2*s.LB + 1) | int(cull) << (2*s.LB + 1 + s.LT) |
                                           int(any_) << (2*s.LB + 2 + s.LT)) << 64
        s.settle()
        for i, y in enumerate((s.w3(o), s.w3(d), x)):
            s.op(3, 0, y)
            if gap and i < 2 and s.r.integers(2): s.op(4, 0, int(s.r.integers(1, gap)))
        return r
    def settle(s):
        if s.loaded: s.op(4, 0, 4)                                       # third beat to third beat: 7 clocks
        s.loaded = False
    def wait(s, clocks=0): s.op(8, len(s.res), clocks)
    def ready(s, pct): s.op(5, 0, pct)
    def timed(s, rays):
        """rays without a pause, results taken at once: the clocks from the first beat to the last result"""
        s.wait(); s.settle(); s.op(4, 0, 3); s.op(7)
        third = -3; free = 0                                             # edges of third beats; first edge for a load
        for i, kw in enumerate(rays):
            s.ray(**kw)
            third = max(third + 3, load + 2 if i else 0) if i else 3
            load = max(third + 1, free); free = load + s.clocks
        s.wait(free + 82 + 5*s.LU)
    def save(s, d, c, cut=False):
        s.wait(); s.op(4, 0, 200); s.op(0, len(s.res))
        with open(f'{d}/{"cut" if cut else "vec"}_{c}.hex', 'w') as f: f.write(''.join('%032x\n' % x for x in s.lines))
        with open(f'{d}/{"cutres" if cut else "res"}_{c}.hex', 'w') as f: f.write(''.join('%042x\n' % x for x in s.res))
        print(c, len(s.lines), 'lines', len(s.res), 'results', s.stat)
        n = c.upper() + "S" * cut
        return f"localparam int NL_{n} = {len(s.lines)}, NR_{n} = {len(s.res)};\n"

    # ---- scenes ----
    def ints(s, n, shape): return bits(s.r.integers(-n, n + 1, shape))
    def floats(s, shape, lo=-3, hi=4): return bits((s.r.random(shape) + 1) * 2.0**s.r.integers(lo, hi, shape) * s.r.choice([-1, 1], shape))
    def wild(s, shape):
        """any bit pattern, mostly with exponents at the ends"""
        x = s.r.integers(0, 1 << 32, shape, dtype=np.uint32); e = s.r.choice([0, 1, 2, 60, 63, 64, 126, 127, 128, 189, 190, 191, 253, 254, 255], shape)
        return np.where(s.r.integers(4, size=shape) > 0, (x & np.uint32(0x807fffff)) | (e.astype(np.uint32) << np.uint32(23)), x)
    def rng(s):
        f = int(s.r.integers(s.D)); c = [0, 1, 2, 3, 4, s.D, int(s.r.integers(s.D + 1)), int(s.r.integers(s.D + 1))][s.r.integers(8)]
        return dict(first=f, count=min(c, s.D), any_=bool(s.r.integers(3) == 0), cull=bool(s.r.integers(3) == 0))
    def load_all(s, make):
        for b in range(s.D):
            for u in range(s.P): s.tri(b, u, make(b, u))

def small(seed, c, d, n, cut=False, **par):
    s = Script(seed, **par); r = s.r; ONE = bits(1.0)
    vec = lambda *x: bits(np.array(x, float))
    s.ready(100)
    # integer coordinates: exact arithmetic, many points on edges and corners, many equal distances
    s.load_all(lambda b, u: s.ints(4, (3, 3)))
    for i in range(n):
        z = dict(tmin=0, tmax=0x7f800000)
        if r.integers(3) == 0: z['tmin'] = int(bits(float(r.integers(0, 4))))
        if r.integers(3) == 0: z['tmax'] = int(bits(float(r.integers(0, 8))))
        s.ray(s.ints(6, 3), s.ints(3, 3), **z, **s.rng())
    s.wait()
    # one triangle in front of the origin, everything else of no area: borders of every condition by one unit
    s.load_all(lambda b, u: np.tile(s.ints(4, 3), (3, 1)))
    V = np.array([[0, 0, 4], [4, 0, 4], [0, 4, 4]], float)
    up = lambda x, k: int(bits(x)) + k
    for b, u in {(s.D - 1, s.P - 1)} if cut else {(0, 0), (s.D - 1, s.P - 1), (s.D // 2, 1)}:
        old = np.stack([s.v0[b, u]]*3)
        for flip in (0, 1):
            s.tri(b, u, bits(V[[0, 2, 1]] if flip else V))
            for x, y in ((1, 1), (0, 0), (4, 0), (0, 4), (2, 2), (1, 3), (0, 2), (2, 0)):
                for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
                    o = np.array([up(float(x), dx) if x else int(bits(dx*1e-6)), up(float(y), dy) if y else int(bits(dy*1e-6)), 0], np.uint32)
                    s.ray(o, vec(0, 0, 1), first=b, count=1, cull=bool(r.integers(2)))
            for k in (-1, 0, 1):
                s.ray(vec(1, 1, 0), vec(0, 0, 1), tmin=up(4.0, k), first=b, count=1)
                s.ray(vec(1, 1, 0), vec(0, 0, 1), tmax=up(4.0, k), first=b, count=1)
                s.ray(vec(1, 1, 0), vec(0, 0, 2), tmin=up(2.0, k), first=b, count=1)
                s.ray(vec(1, 1, 0), vec(0, 0, 2), tmax=up(2.0, k), first=b, count=1)
            s.ray(vec(1, 1, 4), vec(0, 0, 1), first=b, count=1)          # origin in the plane: t = 0
            s.ray(vec(1, 1, 8), vec(0, 0, 1), first=b, count=1)          # behind
            s.ray(vec(1, 1, 8), vec(0, 0, -1), first=b, count=1, cull=True)
            s.ray(vec(1, 1, 8), vec(1, 0, 0), first=b, count=1)          # parallel
            s.ray(vec(1, 1, 0), vec(0, 0, 1), tmax=0, first=b, count=1)
            s.wait()
        s.tri(b, u, old)
    # copies at nearly the same distance: the order inside a batch is exact, between batches it is that of the rounded t
    for i in range(n // 4 + 8):
        base = s.floats((3, 3), -1, 2); o = s.floats(3, -1, 2); f = r.random(3); f /= f.sum()
        aim = bits((dec(base) * f[:, None]).sum(0) - dec(o))
        for k in range(min(s.P, 6)):
            v = base.copy()
            if r.integers(3): v = (v.astype(np.int64) + r.integers(-1, 2, (3, 3))).astype(np.uint32)
            s.tri(i % s.D, int(r.integers(s.P)), v)
            s.tri(int(r.integers(s.D)), int(r.integers(s.P)), v)
        s.ray(o, aim); s.ray(o, aim, first=int(r.integers(s.D)), any_=True); s.wait()
    # general coordinates, stalls and gaps
    s.load_all(lambda b, u: s.floats((3, 3)))
    for i in range(n):
        if i % 16 == 0: s.ready([100, 50, 5, 100][i // 16 % 4])
        lim = dict(tmin=int(bits(r.random())), tmax=int(bits(r.random()*4 + .5))) if r.integers(3) == 0 else {}
        s.ray(s.floats(3), s.floats(3), gap=[None, 4, 30][i // 32 % 3], **lim, **s.rng())
        if i % 7 == 3: s.op(4, 0, int(r.integers(1, 60)))
    s.ready(100); s.wait()
    # the ends of the number range, infinities and NaN
    s.load_all(lambda b, u: s.wild((3, 3)) if r.integers(3) else s.floats((3, 3), -70, -55) if r.integers(2) else s.floats((3, 3), 28, 32))
    for i in range(n):
        k = r.integers(4)
        x = (s.wild(3), s.wild(3)) if k == 0 else (s.floats(3, 28, 32), s.floats(3, 28, 32)) if k == 1 else (s.floats(3, -70, -55), s.floats(3, -70, -55)) if k == 2 else (s.floats(3), s.floats(3))
        s.ray(*x, tmin=int(bits(2.0**r.integers(-126, 127))) if r.integers(4) == 0 else 0,
              tmax=int(bits(2.0**r.integers(-126, 127))) if r.integers(4) == 0 else 0x7f800000, **s.rng())
    s.wait()
    # speed and latency: single rays, then without pauses
    s.load_all(lambda b, u: s.floats((3, 3)))
    a = lambda n, **k: dict(o=s.floats(3), d=s.floats(3), count=min(n, s.D), first=int(r.integers(s.D)), **k)
    for n1 in (1, 0, 2, 3, s.D): s.timed([a(n1)])
    if 2**s.LF >= 48: s.timed([a(1) for _ in range(200)])
    s.timed([a(4 if i % 2 else 3) for i in range(1 << s.LF)]); s.timed([a([0, 1, 5, 2, s.D][i % 5]) for i in range(1 << s.LF)])
    s.timed([a(s.D) for _ in range(min(20, 1 << s.LF))])
    # no result taken until every place is used, then all at once
    s.ready(0)
    for i in range(1 << s.LF): s.ray(**a(1))
    s.op(4, 0, 150 + 3*(1 << s.LF) + 5*s.LU)
    s.ready(100)
    for i in range(5): s.ray(**a(2))
    s.wait()
    # a triangle that is just early enough for a ray, and loading next to rays
    for i in range(4 if cut else 12):
        b, u = int(r.integers(s.D)), int(r.integers(s.P)); o, v = s.floats(3, -1, 1), s.floats((3, 3), 0, 2)
        aim = bits(dec(v).mean(0) - dec(o))
        s.tri(b, u, v)
        if i % 3 == 0: s.op(4, 0, 1)
        s.ray(o, aim, first=b, count=1); s.wait()
    for i in range(4 if cut else 20):
        half = s.D // 2
        x = dict(o=s.floats(3), d=s.floats(3), first=(i % 2)*half, count=max(half, 1), gap=None)
        s.wait(); L = len(s.lines); s.ray(**x); rl = s.lines[L:]; del s.lines[L:]
        s.tri((1 - i % 2)*half, int(r.integers(s.P)), s.floats((3, 3)), op=2); tl = s.lines[L:]; del s.lines[L:]; s.loaded = False
        for y, z in zip(tl, rl): s.lines += [y, z]
    s.wait()
    s.stat['lines before resets'] = len(s.lines)
    resets(s, a, cut); far_ratios(s, 6 if cut else 24); near_ties(s, range(0, 48, 5) if cut else range(48)); infinite(s, 4 if cut else 8); full(s, a)
    return s.save(d, c, cut)

def resets(s, a, cut=False):
    """a reset in every clock of a short program, each time followed at once by rays that are checked"""
    r = s.r; S = 5*s.LU
    def after(k):
        s.op(6, len(s.res)); s.ray(**a([1, 3, 0][k % 3])); s.ray(**a(2, any_=bool(k % 2)))
        s.wait()
    def dropped(f):
        L = len(s.lines); f(); return L                                  # their results are checked as far as they come
    for k in [*range(9), *range(9, 108 + S, 7)] if cut else range(108 + S):                                             # rays under way, results waiting or taken
        s.ready(0 if k % 2 else 100); s.op(4, 0, 2)
        def go():
            for _ in range(3 if s.LF > 1 else 2): s.ray(**a(2 + k % 3))
        L = dropped(go)
        if k < 9: del s.lines[L + min(k, len(s.lines) - L):]
        else: s.op(4, 0, k - 8)
        s.ready(100); after(k)
    for k in range(3):                                                   # in the middle of a ray, and right after its end
        dropped(lambda: s.ray(**a(s.D))); 
        if k: del s.lines[-k:]
        after(k)
    for k in range(0, 12, 2 if cut else 1):                              # while a triangle is loaded
        b, u = int(r.integers(s.D)), int(r.integers(s.P)); L = len(s.lines)
        old = s.v0[b, u].copy(), s.e1[b, u].copy(), s.e2[b, u].copy(); s.tri(b, u, s.floats((3, 3)))
        if k < 3: del s.lines[L + k:]
        else: s.op(4, 0, k - 2)
        s.op(6, len(s.res)); s.tri(b, u, s.floats((3, 3))); s.ray(s.floats(3), s.floats(3), first=b, count=1); s.wait()

def far_ratios(s, n):
    """distances so small or large against the direction that t itself is no binary32 number any more"""
    r = s.r; p2 = lambda k: 2.0**k
    s.load_all(lambda b, u: np.tile(s.ints(4, 3), (3, 1)))
    for i in range(n):
        b, u = int(r.integers(s.D)), int(r.integers(s.P)); keep = np.stack([s.v0[b, u]]*3)
        z, k = [(-60, 70), (-60, 68), (-58, 67), (60, -70), (60, -66), (58, -69)][i % 6]
        s.tri(b, u, bits(np.array([[-1, -1, p2(z)], [3, -1, p2(z)], [-1, 3, p2(z)]])))
        o, d = bits(np.zeros(3)), bits(np.array([0, 0, p2(k)]))
        for lo, hi in ((0, 0x7f800000), (0, 1), (0, 0), (1, 0x7f800000), (0x800000, 0x7f800000), (0, 0x800000), (0x7f7fffff, 0x7f800000), (0, 0x7f7fffff)):
            s.ray(o, d, tmin=lo, tmax=hi, first=b, count=1)
        s.wait(); s.tri(b, u, keep)

def near_ties(s, places):
    """two hits in a batch whose cross products t'a * det b and t'b * det a, integers of 47 or 48 bits, differ by 1, 2, 4 .. 2^23.
    The triangle (-1/4, -1/4, z), e1 = (p, 0, 0), e2 = (0, 1, 0) seen along z has |det| = p and |t'| = round(z * p)."""
    r = s.r; lo = 1 << 23
    def height(T, p):                                                    # z with round(z * p) = T, all with 24 bits
        for z in range(max(lo, T*lo // p - 2), min(2*lo, T*lo // p + 3)):
            if num(mul(bits(z / lo), bits(p / lo))) == T / lo: return z
    for i in places:
        k = 1 << i // 2
        while True:
            T1, p1 = (int(x) for x in r.integers(lo, 2*lo, 2))
            if np.gcd(T1, p1) != 1 or T1 < p1: continue
            p2 = k * pow(T1, -1, p1) % p1
            if p2 < lo: continue
            T2 = (T1*p2 - k) // p1                                       # T1 * p2 - T2 * p1 = k: the second one is nearer
            if not lo <= T2 < 2*lo: continue
            z = height(T1, p1), height(T2, p2)
            if None not in z: break
        b = int(r.integers(s.D)); ua, ub = (int(x) for x in r.choice(s.P, 2, replace=False))
        if i % 2 == (ua < ub): ua, ub = ub, ua                           # the nearer one in the lower and in the higher unit
        keep = {u: np.stack([s.v0[b, u]]*3) for u in (ua, ub)}
        for u, zz, p in ((ua, z[0], p1), (ub, z[1], p2)):
            s.tri(b, u, bits(np.array([[-.25, -.25, zz/lo], [p/lo - .25, -.25, zz/lo], [-.25, .75, zz/lo]])))
        x = s.ray(bits(np.zeros(3)), bits(np.array([0, 0, 1.0])), first=b, count=1)
        assert x[0] and x[4] == (b << s.LU | ub)
        # a limit equal to z: t' is z * det rounded, so only the bits lost by the rounding tell whether the hit is inside
        for zz in z:
            for lim in (dict(tmin=int(bits(zz / lo))), dict(tmax=int(bits(zz / lo)))):
                s.ray(bits(np.zeros(3)), bits(np.array([0, 0, 1.0])), first=b, count=1, **lim)
        s.wait()
        for u in keep: s.tri(b, u, keep[u])

def infinite(s, n):
    """a large triangle and a long direction: det or t' overflows while the other values stay finite: no hit"""
    p2 = lambda k: 2.0**k
    for i in range(n):
        b, u = int(s.r.integers(s.D)), int(s.r.integers(s.P)); keep = np.stack([s.v0[b, u]]*3)
        k, z = [(28, 1.0), (27, 1.0), (24, 1.0), (0, p2(28))][i % 4]     # det = 2^(k+102)
        s.tri(b, u, bits(np.array([[-1, -p2(-20), z], [p2(100), -p2(-20), z], [-1, 4, z]])))
        for hi in (0x7f800000, 0x7f7fffff):
            s.ray(bits(np.zeros(3)), bits(np.array([0, 0, p2(k)*(-1)**(i // 4)])), tmax=hi, first=b, count=1)
        s.wait(); s.tri(b, u, keep)

def full(s, a):
    """no result taken: 2^LF rays go on their way and one waits in the buffer, the next one is not taken; then all of it leaves"""
    n = 1 << s.LF; settled = 150 + 3*n + 5*s.LU
    s.load_all(lambda b, u: s.floats((3, 3)))
    for k in range(3):
        s.wait(); s.ready(0)
        for i in range(n): s.ray(**a(1))
        s.op(4, 0, settled); s.op(7); s.ready(100); s.wait(n)            # one result per clock
        s.ready(0)
        for i in range(n + 1): s.ray(**a(1 + (i + k) % 2))
        L = len(s.lines); s.ray(**a(1)); beat = s.lines[L] & (1 << 96) - 1
        s.lines.insert(L, 10 << 124 | settled << 96 | beat); s.lines.insert(L + 1, 5 << 124 | [100, 50, 5][k])
    s.wait(); s.ready(100)

def any_hit(seed, c, d, cut=False, **par):
    """long lists: an any-hit ray stops when its hit is known, no other ray does; every time is checked"""
    s = Script(seed, **par); r = s.r; s.ready(100)
    s.load_all(lambda b, u: np.tile(s.ints(4, 3), (3, 1)))
    V = np.array([[-4, -4, 4], [12, -4, 4], [-4, 12, 4]], float); known = 52 + 5*s.LU
    o = lambda: bits(r.random(3)); z = bits(np.array([0, 0, 1.0])); away = bits(np.array([0, 0, -1.0]))
    # three triangles far apart, the nearest one last in the list
    at = 20, 120, 200
    for i, b in enumerate(at): s.tri(b, int(r.integers(s.P)), bits(V - [0, 0, i]))
    hit = lambda first, n, any_=True: dict(o=o(), d=z, first=first % s.D, count=n, any_=any_)
    miss = lambda n, any_=True: dict(o=o(), d=away, first=int(r.integers(s.D)), count=n, any_=any_)
    # the hit is known 3 clocks before the end of the list to 3 clocks after it, for the first and for a later batch
    for k in (0, 19) if cut else (0, 1, 19):
        for n in range(known + k - 1, known + k + 2) if cut else range(known + k - 3, known + k + 4): s.timed([hit(20 - k, n)])
    s.timed([hit(21, s.D)]); s.timed([hit(21, s.D, False)]); s.timed([miss(s.D)]); s.timed([hit(20, 1), hit(20, 60), hit(20, s.D)])
    # a hit becomes known while another ray is issued: that one goes on, whether it looks for any hit or for the nearest
    for any_ in (True, False):
        for n in (2, 30) if cut else (1, 2, 5, 30): s.timed([hit(20, n), miss(s.D, any_), hit(100, 90, any_)])
        s.timed([hit(20, 1, False), miss(150, any_), hit(20, s.D, any_), hit(20, s.D, True)])
    # a ray of no batches between them
    s.timed([hit(20, 1), miss(0), miss(100), hit(20, 0), hit(90, s.D)])
    for i in range(5 if cut else 60):
        q = []
        for _ in range(int(r.integers(2, 7))):
            n = int(r.choice([0, 1, 3, 40, 80, 130, s.D])); a = bool(r.integers(2))
            q.append(hit(int(r.integers(s.D)), n, a) if r.integers(3) else miss(n, a))
        s.timed(q)
    # a reset while a long ray is issued, about the clock in which its hit becomes known
    for k in range(known - 3, known + 6, 4 if cut else 1):
        s.ray(**hit(20, s.D)); s.op(4, 0, k); s.op(6, len(s.res)); s.ray(**miss(s.D)); s.ray(**hit(20, 100)); s.wait()
    return s.save(d, c, cut)

def cut_default(seed, c, d, **par):
    """default size: 64 rays, each aimed at another unit and batch, lists around the end of the memory, an early stop, results
    that wait and a reset"""
    s = Script(seed, **par); r = s.r; s.ready(100)
    s.fill(78)
    V = np.array([[-8, -8, 40], [16, -8, 40], [-8, 16, 40]], float); z = bits(np.array([0, 0, 1.0])); o = lambda: bits(r.random(3))
    ends = [(0, 0), (s.D - 1, s.P - 1), (s.D // 2, s.P // 2)]
    for b, u in ends: s.tri(b, u, bits(V))
    def aimed(i):
        u = 2*i + i % 2; b = [1 << i % s.LB, int(r.integers(s.D)), s.D - 1 - i][i % 3]
        e = [dec(x[b, u]) for x in (s.v0, s.e1, s.e2)]; q = s.floats(3, -1, 1)
        return dict(o=q, d=bits(e[0] + (e[1] + e[2])*.25 - dec(q)), first=b, count=1)
    ray = lambda f, n, **k: dict(o=o(), d=z, first=f, count=n, **k)
    s.timed([aimed(i) for i in range(s.P // 2)] + [ray(s.D - 20, 40), ray(s.D - 3, s.D, any_=True), ray(5, 0), ray(500, 30, cull=True), ray(s.D - 1, 1)])
    s.ready(0)
    for i in range(3): s.ray(**ray(ends[i][0], 1 + i))
    s.op(4, 0, 95 + 5*s.LU); s.op(6, len(s.res)); s.ready(100)
    for i in range(3): s.ray(**ray(ends[i][0], 3 - i))
    s.wait()
    return s.save(d, c, True)

def default(seed, c, d, **par):
    s = Script(seed, **par); r = s.r; s.ready(100)
    s.fill(77)
    a = lambda n, f=None, **k: dict(o=s.floats(3, -2, 2), d=s.floats(3, -1, 1), count=n, first=int(r.integers(s.D)) if f is None else f, **k)
    s.timed([a(s.D)]); s.timed([a(1) for _ in range(150)])
    s.timed([a(s.D, 700), a(700, 324, cull=True), a(37)])
    s.ray(**a(s.D, any_=True))
    for i in range(24): s.ray(**a([1, 2, 3, 17][i % 4], any_=bool(i & 4), cull=bool(i & 8)))
    s.wait()
    # one unit after the other with the only triangle in reach
    b = [1023, 512, 255]
    v = bits(np.array([[-8, -8, 4], [16, -8, 4], [-8, 16, 4]], float)); far = bits(np.full((3, 3), 1000.0))
    for x in b:
        for u in range(s.P): s.tri(x, u, far)
    for u in range(0, s.P, 3):
        k = [(b[i], u + i) for i in range(3) if u + i < s.P]
        for x, w in k: s.tri(x, w, v)
        for x, w in k: s.ray(bits(r.random(3)), bits(np.append(r.random(2)*.1, 1.0)), first=x, count=1)
        s.wait()
        for x, w in k: s.tri(x, w, far)
    # nearest first or last in the tree
    for k in range(6):
        for u in range(s.P):
            z = u if k % 2 else s.P - u; w = v.copy(); w[:, 2] = bits(4 + z/8 if k < 4 else 4.0); s.tri(b[k % 3], u, w)
        s.ray(bits(r.random(3)), bits([0, 0, 1.0]), first=b[k % 3], count=1); s.wait()
    return s.save(d, c)

def units(d):
    r = np.random.default_rng(9)
    c = np.array([0, 1, 0x7fffff, 0x800000, 0x800001, 0xffffff, 0x1000000, 0x33800000, 0x33800001, 0x34000000, 0x3f000000, 0x3f7fffff, 0x3f800000, 0x3f800001,
                  0x3f800002, 0x3fffffff, 0x40000000, 0x4b000000, 0x4b7fffff, 0x4b800000, 0x4b800001, 0x4c000000, 0x5f800000, 0x7e800000, 0x7effffff,
                  0x7f000000, 0x7f7ffffe, 0x7f7fffff, 0x7f800000, 0x7f800001, 0x7fc00000, 0x7fffffff], np.uint32)
    c = np.concatenate([c, c | np.uint32(1 << 31)]); A, B = (x.ravel() for x in np.meshgrid(c, c))
    n = 6000; x, y = (r.integers(0, 1 << 32, n, dtype=np.uint32) for _ in range(2))
    near = (x.astype(np.int64) + (r.integers(-26, 27, n) << 23) + r.integers(-3, 4, n)) & 0x7fffffff | (y & 0x80000000)
    thin = lambda n: (r.integers(1, 255, n).astype(np.uint32) << np.uint32(23)) | (np.uint32(1) << r.integers(0, 23, n).astype(np.uint32)) | (r.integers(0, 2, n).astype(np.uint32) << np.uint32(31))
    # products and quotients around the smallest and the largest number
    ex = r.integers(1, 255, n); lim = np.clip(np.where(r.integers(2, size=n) == 1, 127 - ex, 381 - ex) + r.integers(-2, 3, n), 1, 254)
    ex2 = np.clip(np.where(r.integers(2, size=n) == 1, ex + 126, ex - 128) + r.integers(-2, 3, n), 1, 254)
    e = lambda v, x: (v & np.uint32(0x807fffff)) | (x.astype(np.uint32) << np.uint32(23))
    a = np.concatenate([A, x, x, thin(n), e(x, ex), e(y, ex2)]); b = np.concatenate([B, y, near.astype(np.uint32), thin(n), e(y, lim), e(x, ex)])
    L = []
    for k, f in enumerate((mul, add)): L += ['%01x%08x%08x%08x' % (k, *t) for t in zip(a, b, f(a, b))]
    p, q = a & np.uint32(0x7fffffff), b & np.uint32(0x7fffffff); ok = (p < 0x7f800000) & (q >= 0x800000) & (q < 0x7f800000); p, q = p[ok], q[ok]
    L += ['2%08x%08x%08x' % t for t in zip(p, q, div(p, q))]
    # products of which half a unit and one single bit below it are cut off, for every such bit; the last place is even
    for g in (22, 23):                                                  # place of the half: product below 2^47 or not
        for p in range(g):
            n = 0
            while n < 4:
                x = int(r.integers(1 << 22, 1 << 23)) * 2 + 1
                y = ((1 << g) + (1 << p)) * pow(x, -1, 2 << g) % (2 << g) + (1 << 23 if g == 22 else 0)
                if y >> 23 != 1 or x*y >> 47 != g - 22 or x*y >> (g + 1) & 1: continue
                t = np.uint32(127 << 23 | x & 0x7fffff), np.uint32(int(r.integers(1, 200)) << 23 | y & 0x7fffff); n += 1
                L.append('0%08x%08x%08x' % (*t, int(mul(*t))))
    # Exact products below, at and above the halfway point at the normal boundary.
    # Both signs exercise signed zero and signed minimum normal.
    for aa, bb in ((0x00800001, 0x3f7ffffd), (0x00800000, 0x3f7fffff), (0x00801802, 0x3f7fd004)):
        for sign in (0, 0x80000000):
            a = aa | sign
            L.append('0%08x%08x%08x' % (a, bb, int(mul(a, bb))))
    with open(d + '/vec_fp.hex', 'w') as f: f.write('\n'.join(L) + '\n')
    return f"localparam int NL_FP = {len(L)};\n"

if __name__ == '__main__':
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    t = '// lines of the scripts and results they expect, written by gen_vectors.py\n' + units(d)
    t += small(1, 'a', d, 160, LU=2, LB=3, LT=5, LF=3)
    t += small(2, 'b', d, 40, LU=1, LB=1, LT=1, LF=1)
    t += small(3, 'c', d, 60, LU=4, LB=4, LT=8, LF=6)
    t += any_hit(5, 'e', d, LU=1, LB=8, LT=3, LF=3)
    t += default(4, 'd', d, LU=7, LB=10, LT=8, LF=6)
    t += small(6, 'a', d, 24, cut=True, LU=2, LB=3, LT=5, LF=3)
    t += any_hit(7, 'e', d, cut=True, LU=1, LB=8, LT=3, LF=3)
    t += cut_default(8, 'd', d, LU=7, LB=10, LT=8, LF=6)
    open(d + '/tb_sizes.svh', 'w').write(t)
