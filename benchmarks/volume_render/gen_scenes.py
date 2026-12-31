#!/usr/bin/env python3
"""Scenes and expected images for tb_volume_render.

The reference follows every ray on its own: all steps from 0 to steps - 1 are visited and each position is tested against the
volume, so no entry or exit is computed; numbers are plain integers without width limits. float_image() is a second model in
floating point, written from the formulas of the header; both have to agree within a few grey levels (checked for every scene
that asks for it).

One text file per bench size. Each line holds a tag and hexadecimal numbers:
  R addr data   register          T addr data   transfer function entry       V addr data   eight voxels
  F width height                  start a frame; its height * width pixels follow row by row:
  P pixel count                   the same pixel count times
  N samples                       number of samples in the frame, comes before F
  E count                         end: number of lines before this one
"""
import itertools
import math
import random
import sys

FR = 20
ONE = 1 << FR


def wrap(v):
    v &= 0xffffffff
    return v - (1 << 32) if v >> 31 else v


def isqrt_round(num, den):
    """round(sqrt(num / den))"""
    r = math.isqrt(4 * num // den)
    return (r + 1) // 2


RS = {i: isqrt_round(1 << 40, i) for i in range(64, 257)}


class Scene:
    def __init__(self, ln, seed):
        self.n = 1 << ln
        self.rnd = random.Random(seed)
        self.vox = [0] * self.n ** 3
        self.tf = [(0, 0, 0, 0)] * 256             # opacity, blue, green, red
        self.cam = [[0] * 3 for _ in range(6)]     # O, OU, OV, D, DU, DV
        self.L = [0, 0, 1 << 14]
        self.H = [0, 0, 1 << 14]
        self.ka, self.kd, self.ks, self.se = 32, 96, 32, 3
        self.limit, self.steps, self.w, self.h = 0, 64, 8, 8
        self.stat = {}

    def seen(self, key, v):
        lo, hi = self.stat.get(key, (v, v))
        self.stat[key] = (min(lo, v), max(hi, v))

    def fill(self, f):
        n = self.n
        self.vox = [max(0, min(255, int(f(x, y, z)))) for z in range(n) for y in range(n) for x in range(n)]

    # ------------------------------------------------------------ one sample
    def sample(self, p):
        n = self.n
        i = [c >> FR for c in p]
        f = [(c >> (FR - 10)) & 1023 for c in p]
        base = i[0] + n * (i[1] + n * i[2])
        c = [[[self.vox[base + x + n * (y + n * z)] for x in (0, 1)] for y in (0, 1)] for z in (0, 1)]
        ty = [[c[z][0][x] * 1024 + (c[z][1][x] - c[z][0][x]) * f[1] for x in (0, 1)] for z in (0, 1)]
        tz = [(ty[0][x] * 1024 + (ty[1][x] - ty[0][x]) * f[2] + 512) >> 10 for x in (0, 1)]
        val = (tz[0] * 1024 + (tz[1] - tz[0]) * f[0] + 2048) >> 12
        gx = tz[1] - tz[0]
        dz = [ty[1][x] - ty[0][x] for x in (0, 1)]
        gz = (dz[0] * 1024 + (dz[1] - dz[0]) * f[0] + 512) >> 10
        dy = [[c[z][1][x] - c[z][0][x] for x in (0, 1)] for z in (0, 1)]
        yz = [dy[0][x] * 1024 + (dy[1][x] - dy[0][x]) * f[2] for x in (0, 1)]
        gy = (yz[0] * 1024 + (yz[1] - yz[0]) * f[0] + 512) >> 10
        return val, [(g + 4) >> 3 for g in (gx, gy, gz)]

    def cosine(self, g, vec):
        mag = sum(a * a for a in g)
        dot = abs(sum(a * b for a, b in zip(g, vec)))
        self.seen('mag', mag)
        self.seen('dot', dot)
        s = 0
        while mag << (2 * s) < 1 << 30:
            s += 1
        self.seen('shift', s)
        m = mag << (2 * s)
        k = m >> 24
        r = RS[k] - ((RS[k] - RS[k + 1]) * ((m >> 14) & 1023) >> 10)
        return min(65535, ((dot << s) >> 14) * r >> 16)

    def shade(self, val, g):
        i, f = val >> 8, val & 255
        a, b = self.tf[i], self.tf[min(i + 1, 255)]
        op = (a[0] * 256 + (b[0] - a[0]) * f + 128) >> 8
        col = [a[k] * 256 + (b[k] - a[k]) * f for k in (1, 2, 3)]
        if any(g):
            cl, ch = self.cosine(g, self.L), self.cosine(g, self.H)
        else:
            cl, ch = 65535, 0
        self.seen('cos', cl)
        for _ in range(self.se):
            ch = ch * ch >> 16
        lum = self.ka * 512 + (self.kd * cl >> 7)
        high = self.ks * ch >> 7
        self.seen('lum', lum)
        raw = [(x * lum >> 16) + high for x in col]
        self.seen('raw', max(raw))
        return op, [min(65535, x) for x in raw]

    # ------------------------------------------------------------ whole rays
    def ray(self, x, y):
        O, OU, OV, D, DU, DV = self.cam
        p = [wrap(O[a] + x * OU[a] + y * OV[a]) for a in range(3)]
        d = [wrap(D[a] + x * DU[a] + y * DV[a]) for a in range(3)]
        return p, d

    def pixel(self, x, y):
        p, d = self.ray(x, y)
        top = (self.n - 1) << FR
        t, col, used, first = 65536, [0, 0, 0], 0, None
        for k in range(self.steps):
            q = [p[a] + k * d[a] for a in range(3)]
            if not all(0 <= c < top for c in q):
                continue
            first = k if first is None else first
            used += 1
            op, c = self.shade(*self.sample(q))
            w = t * op >> 16
            col = [u + (w * v >> 16) for u, v in zip(col, c)]
            t -= w
            if t <= self.limit:
                self.stat['cut'] = self.stat.get('cut', 0) + 1
                break
        if first is None:
            self.stat['miss'] = self.stat.get('miss', 0) + 1
        else:
            self.seen('first', first)
            self.seen('used', used)
            self.stat['samples'] += used
        self.seen('col', max(col))
        self.seen('t', t)
        return min(255, (65536 - t) >> 8) << 24 | (col[0] >> 8) << 16 | (col[1] >> 8) << 8 | col[2] >> 8

    def image(self):
        self.stat['samples'] = 0
        return [self.pixel(x, y) for y in range(self.h) for x in range(self.w)]

    def float_image(self):
        """The formulas of the header in floating point, with interpolation weights instead of nested steps."""
        n, out = self.n, []
        L, H = ([v / 16384 for v in q] for q in (self.L, self.H))
        for y in range(self.h):
            for x in range(self.w):
                p, d = self.ray(x, y)
                t, col = 1.0, [0.0] * 3
                for k in range(self.steps):
                    q = [(p[a] + k * d[a]) / ONE for a in range(3)]
                    if min(q) < 0 or max(q) >= n - 1:
                        continue
                    i = [int(c) for c in q]
                    f = [c - j for c, j in zip(q, i)]
                    v, g = 0.0, [0.0] * 3
                    for c in range(8):
                        b = [c >> a & 1 for a in range(3)]
                        s = self.vox[(i[0] + b[0]) + n * ((i[1] + b[1]) + n * (i[2] + b[2]))]
                        wt = [f[a] if b[a] else 1 - f[a] for a in range(3)]
                        v += s * wt[0] * wt[1] * wt[2]
                        for a in range(3):
                            g[a] += (s if b[a] else -s) * wt[(a + 1) % 3] * wt[(a + 2) % 3]
                    e = min(int(v), 254)
                    m = [self.tf[e][j] + (self.tf[e + 1][j] - self.tf[e][j]) * (v - e) for j in range(4)]
                    size = math.sqrt(sum(a * a for a in g))
                    if size < 1e-9:
                        cl, ch = 1.0, 0.0
                    else:
                        cl = min(1.0, abs(sum(a * b for a, b in zip(g, L))) / size)
                        ch = min(1.0, abs(sum(a * b for a, b in zip(g, H))) / size)
                    lum = (self.ka + self.kd * cl) / 128
                    hi = self.ks / 128 * ch ** (1 << self.se)
                    w = t * m[0] / 65536
                    col = [u + w * min(1.0, m[j + 1] / 256 * lum + hi) for j, u in enumerate(col)]
                    t -= w
                    if t <= self.limit / 65536:
                        break
                out.append([(1 - t) * 256] + [u * 256 for u in col])
        return out

    # ------------------------------------------------------------ settings
    def look(self, eye, at, up, fov, step, parallel=None):
        """Camera at eye (voxels) looking to at; fov = tangent of half the view, or half the width in voxels when parallel."""
        def norm(v):
            s = math.sqrt(sum(a * a for a in v))
            return [a / s for a in v]

        def cross(a, b):
            return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
        fw = norm([a - b for a, b in zip(at, eye)])
        rt = norm(cross(fw, up))
        dn = cross(fw, rt)
        q = lambda v: [round(c * ONE) for c in v]
        du = [c * 2 * fov / self.w for c in rt]
        dv = [c * 2 * fov / self.w for c in dn]
        c0 = [-(self.w - 1) / 2 * a - (self.h - 1) / 2 * b for a, b in zip(du, dv)]
        if parallel:
            self.cam = [q([e + c for e, c in zip(eye, c0)]), q(du), q(dv), q([step * a for a in fw]), [0] * 3, [0] * 3]
        else:
            self.cam = [q(eye), [0] * 3, [0] * 3, q([step * (a + c) for a, c in zip(fw, c0)]),
                        q([step * a for a in du]), q([step * a for a in dv])]

    def unit(self, v):
        s = math.sqrt(sum(a * a for a in v))
        return [round(16384 * a / s) for a in v]

    def regs(self):
        r = [(3 * i + a, self.cam[i][a] & 0xffffffff) for i in range(6) for a in range(3)]
        r += [(18 + a, (self.H[a] & 0xffff) << 16 | self.L[a] & 0xffff) for a in range(3)]
        r += [(21, self.se << 24 | self.ks << 16 | self.kd << 8 | self.ka), (22, self.limit),
              (23, self.steps << 16 | (self.h - 1) << 8 | self.w - 1)]
        return r


class File:
    def __init__(self, name):
        self.name, self.lines, self.old = name, [], {}
        self.tf, self.vox = None, None

    def put(self, *a):
        self.lines.append('%s %x %x' % (a + (0,) * (3 - len(a))))

    def frame(self, s, check=None, ignored_writes=()):
        if s.vox is not self.vox:
            n = s.n
            for z in range(0, n, 2):
                for y in range(0, n, 2):
                    for x in range(0, n, 2):
                        w = 0
                        for b in range(8):
                            w |= s.vox[x + (b & 1) + n * (y + (b >> 1 & 1) + n * (z + (b >> 2)))] << 8 * b
                        self.put('V', x // 2 + (n // 2) * (y // 2 + (n // 2) * (z // 2)), w)
            self.vox = s.vox
        if s.tf is not self.tf:
            for i, (a, b, g, r) in enumerate(s.tf):
                self.put('T', i, a << 24 | b << 16 | g << 8 | r)
            self.tf = s.tf
        for a, v in s.regs():
            if self.old.get(a) != v:
                self.put('R', a, v)
                self.old[a] = v
        for write in ignored_writes:
            self.put(*write)
        img = s.image()
        self.put('N', s.stat['samples'])
        self.put('F', s.w, s.h)
        for p, run in itertools.groupby(img):
            self.put('P', p, len(list(run)))
        worst = None
        if check is not None:
            worst = 0
            for p, q in zip(img, s.float_image()):
                for j in range(4):
                    worst = max(worst, abs((p >> (24, 16, 8, 0)[j] & 255) + 0.5 - q[j]))
            assert worst <= check, worst
        print(self.name, '%dx%d' % (s.w, s.h), 'steps', s.steps, '' if worst is None else 'float differs by %.2f' % worst, s.stat)
        s.stat = {}
        return img

    def close(self):
        self.put('E', len(self.lines))
        with open(self.name, 'w') as f:
            f.write('\n'.join(self.lines) + '\n')


def ramp(rnd, top=65535, start=20):
    """A smooth transfer function: transparent below start, then rising opacity and changing colours."""
    c = [rnd.uniform(0, 6) for _ in range(3)]
    t = []
    for i in range(256):
        a = 0 if i < start else int(top * ((i - start) / (255 - start)) ** 2)
        t.append((a,) + tuple(int(127 + 120 * math.sin(i / 40 + k)) for k in c))
    return t


def small(name):
    """N = 16: every setting and limit."""
    f, s = File(name), Scene(4, 1)
    rnd, n = s.rnd, 16
    any_tf = lambda top: [(rnd.randrange(top),) + tuple(rnd.randrange(256) for _ in range(3)) for _ in range(256)]
    ball = lambda x, y, z: 260 - 28 * math.sqrt((x - 7.3) ** 2 + (y - 7.9) ** 2 + (z - 7.1) ** 2)
    # a ball, parallel and in perspective, against the floating-point model
    s.fill(ball)
    s.tf = ramp(rnd, 30000)
    s.L, s.H = s.unit([1, -2, -2]), s.unit([1, -1, -4])
    s.w, s.h, s.steps = 16, 12, 60
    s.look([7.5, 7.5, -9], [7.5, 7.5, 7.5], [0, 1, 0], 9, 0.5, parallel=True)
    # Bit 31 of the clipping divider's subtrahend is set for this ray.
    # Only steps 256 and 257 are inside. The reserved writes precede start:
    # cell (4,3,3) contains the second sample, and register 23 holds the step count.
    edge = Scene(4, 1)
    edge.vox, edge.tf = s.vox, s.tf
    edge.w, edge.h, edge.steps = 1, 1, 512
    edge.cam[0] = [-2048 * ONE, 7 * ONE, 7 * ONE]
    edge.cam[3] = [8 * ONE, 0, 0]
    edge.ka, edge.kd, edge.ks = 128, 0, 0
    f.frame(edge, ignored_writes=[('I', 4 + 8 * (3 + 8 * 3), 0), ('R', 31, 1 << 16)])
    f.frame(s, 1.6)
    s.look([31, 24, -13], [7.5, 7.5, 7.5], [0, 1, 0], 0.4, 0.8)
    f.frame(s, 1.6)
    s.limit = 20000
    s.tf = ramp(rnd, 65535)
    f.frame(s, 3)
    # noise, seen from all sides and from inside; sizes with one row or one column
    s.fill(lambda x, y, z: rnd.randrange(256))
    for k in range(18):
        s.tf = any_tf(rnd.choice([3000, 20000, 65536])) if k % 3 == 0 else s.tf
        s.w, s.h = [(9, 7), (1, 1), (31, 1), (1, 17), (8, 8), (12, 5)][k % 6]
        s.steps = rnd.choice([1, 2, 17, 40, 100, 300])
        s.limit = rnd.choice([0, 0, 655, 30000, 65535, 65534])
        s.ka, s.kd, s.ks = (rnd.randrange(256) for _ in range(3))
        s.se = k % 6
        s.L, s.H = (s.unit([rnd.gauss(0, 1) for _ in range(3)]) for _ in range(2))
        eye = [rnd.uniform(-20, 36) for _ in range(3)] if k % 4 else [rnd.uniform(1, 14) for _ in range(3)]
        s.look(eye, [rnd.uniform(4, 11) for _ in range(3)], [0.1, 1, 0.2], rnd.uniform(0.2, 1.2) if k % 2 else 8,
               rnd.choice([0.1, 0.37, 1, 2.6]), parallel=k % 2 == 0)
        f.frame(s)
    # vectors with arbitrary bits, among them starts at +-2048 and steps of any length
    for k in range(10):
        m = [21, 24, 26, 31, 31][k % 5]
        s.w, s.h, s.steps, s.limit = 11, 11, 1023, 0
        s.cam = [[rnd.randrange(-(1 << m), 1 << m) for _ in range(3)] for _ in range(6)]
        for v in (1, 2, 4, 5):
            s.cam[v] = [c >> 4 for c in s.cam[v]]
        if k >= 5:                                 # aimed: after j steps the ray is somewhere inside
            j = rnd.randrange(1, 900)
            d = [rnd.randrange(-(1 << 20), 1 << 20) for _ in range(3)]
            s.cam[0] = [rnd.randrange(15 << 20) - j * c for c in d]
            s.cam[3] = d
            s.cam[1], s.cam[2] = ([rnd.randrange(-(1 << 18), 1 << 18) for _ in range(3)] for _ in range(2))
            s.cam[4], s.cam[5] = ([rnd.randrange(-300, 300) for _ in range(3)] for _ in range(2))
        f.frame(s)
    # along the axes on the voxels: starts on 0 and on N - 1, just inside and outside, steps of 1, 0 and one unit
    s.tf = any_tf(9000)
    s.steps, s.w, s.h = 40, 16, 16
    for a in range(3):
        for sign in (1, -1):
            u, v = [0] * 3, [0] * 3
            u[(a + 1) % 3], v[(a + 2) % 3] = ONE, ONE
            o, d = [0] * 3, [0] * 3
            o[a], d[a] = (0, ONE) if sign > 0 else (15 * ONE, -ONE)
            s.cam = [o, u, v, d, [0] * 3, [0] * 3]
            f.frame(s)
    s.w, s.h, s.steps = 9, 6, 1023
    for a in range(3):                              # 9 starts around an end, 3 steps for each sign
        for top in (0, 15 * ONE):
            o, u, dv = [5 * ONE + 77777] * 3, [0] * 3, [0] * 3
            o[a], u[a], dv[a] = top - 4, 1, 1
            d = [0] * 3
            d[a] = -3
            d[(a + 1) % 3] = 14000                  # leaves through another side after some 700 steps
            s.cam = [o, u, [0] * 3, d, [0] * 3, dv]
            f.frame(s)
    # the last step numbers: first sample at 1022, at 1023 (none) and 1023 samples in the volume
    s.w, s.h, s.steps = 5, 1, 1023
    s.cam = [[-1020 * ONE, 3 * ONE, 4 * ONE], [-ONE, 0, 0], [0] * 3, [ONE, 0, 0], [0] * 3, [0] * 3]
    f.frame(s)
    s.cam = [[15 * ONE + 1019 * ONE, 3 * ONE, 4 * ONE], [ONE, 0, 0], [0] * 3, [-ONE, 0, 0], [0] * 3, [0] * 3]
    f.frame(s)
    s.cam = [[5 * ONE, 3 * ONE, 4 * ONE], [0, ONE, 0], [0] * 3, [1000, -2000, 3000], [0] * 3, [0] * 3]
    f.frame(s)
    s.cam[3] = [0, 0, 0]
    f.frame(s)
    # steps of 1100 and 2000 voxels: the ray is inside for one step only, number 0 or 1
    for sign in (1, -1):
        for size in (1100, 2000):
            for k in (0, 1):
                o = [int((5 + sign * a) * ONE) + 4321 * a - sign * k * size * ONE for a in range(3)]
                s.cam = [o, [ONE // 3, 0, 70], [0] * 3, [sign * size * ONE] * 3, [0, 99, 0], [0] * 3]
                f.frame(s)
    # the ends of the number range: starts at -2048 and just below 2048 that cross the whole volume, a step of exactly -2048
    s.w, s.h = 6, 2
    for a in range(3):
        for sign in (1, -1):
            o, u, d = [4 * ONE + 5555] * 3, [0] * 3, [0] * 3
            o[a] = -2048 * ONE if sign > 0 else 2048 * ONE - 1
            u[a], u[(a + 1) % 3] = sign * ONE // 2, ONE
            d[a] = sign * 5 * ONE // 2 + 31
            s.cam = [o, u, [0] * 3, d, [0] * 3, [0] * 3]
            f.frame(s)
        d = [0] * 3
        d[a] = -2048 * ONE
        s.cam = [[4 * ONE + 5555] * 3, [ONE, ONE // 2, 9], [0] * 3, d, [0] * 3, [0] * 3]
        f.frame(s)
    # largest gradients and light terms, lights longer than 1 in both signs
    s.w, s.h, s.steps, s.limit = 14, 14, 30, 0
    for k, vol in enumerate([lambda x, y, z: 255 * ((x + y + z) & 1), lambda x, y, z: 255 * (x & 1), lambda x, y, z: 255 * (y & 1),
                             lambda x, y, z: 255 * (z & 1), lambda x, y, z: 255, lambda x, y, z: 255 * ((x & y & z) & 1),
                             lambda x, y, z: 80 + (x == 7), lambda x, y, z: 255 * (x + y + z > 21)]):
        s.fill(vol)
        s.tf = [(60 * i, 255, i, 255 - i) for i in range(256)]
        s.ka, s.kd, s.ks, s.se = [(255, 255, 255, 0), (0, 255, 0, 0), (0, 0, 255, 1), (9, 100, 200, 5)][k % 4]
        for sg in (1, -1):
            s.L = [min(32767, 32768 * sg)] * 3 if k % 2 else [sg * 9459, 9459, 9459]
            s.H = [sg * 16384, 0, 0] if k % 2 else [min(32767, 32768 * sg)] * 3
            s.cam = [[rnd.randrange(ONE) for _ in range(3)], [ONE - 1000, 5, 7], [3, ONE - 5000, 9], [70, 90, ONE // 2 + 1], [0] * 3, [0] * 3]
            f.frame(s)
    # the longest lights along the steepest gradient: |g . L| beyond 2^31, one cosine at a time
    s.fill(lambda x, y, z: 255 * (x & y & z & 1))
    s.w, s.h, s.steps = 9, 9, 2
    for k in range(4):
        s.ka, s.kd, s.ks, s.se = 0, 100 * (k & 1), 100 * (1 - (k & 1)), 0
        s.L = s.H = [32767 if k < 2 else -32768] * 3
        s.cam = [[ONE * 7 // 10] * 3, [ONE // 30, 0, ONE // 50], [0, ONE // 30, ONE // 50], [ONE // 90] * 3, [0] * 3, [0] * 3]
        f.frame(s)
    # the least gradients: |g|^2 of 0, 1, 2 and some more, in units of 1/128
    s.fill(lambda x, y, z: 80 + (x & y & z & 1))
    s.w, s.h, s.steps = 40, 3, 1
    s.ka, s.kd, s.ks, s.se = 10, 100, 60, 1
    s.L, s.H = [8192, 5000, -3000], [6000, -9000, 9000]
    for a in range(3):
        o, u, dv = [0] * 3, [0] * 3, [0] * 3
        o[(a + 2) % 3], u[(a + 1) % 3], dv[a] = ONE * 4 // 5, 700, ONE // 150
        s.cam = [o, u, dv, [0] * 3, [0] * 3, [0] * 3]
        f.frame(s)
    # opaque from the first sample; then a long and sparse image
    s.w, s.h, s.steps = 14, 14, 30
    s.cam = [[ONE // 3] * 3, [ONE - 1000, 5, 7], [3, ONE - 5000, 9], [70, 90, ONE // 2 + 1], [0] * 3, [0] * 3]
    s.tf = [(65535, 200, 100, 50)] * 256
    s.limit = 1
    f.frame(s)
    s.tf = ramp(rnd, 9000)
    s.fill(ball)
    s.limit, s.w, s.h, s.steps = 100, 256, 3, 90
    s.look([40, 9, 7], [7, 7, 7], [0, 1, 0], 0.6, 0.5)
    f.frame(s)
    # last scene, used again after every reset: short rays, some of them cut, some beside the volume
    s.fill(lambda x, y, z: rnd.randrange(256))
    s.tf = any_tf(50000)
    s.ka, s.kd, s.ks, s.se, s.limit = 40, 80, 60, 2, 20000
    s.L, s.H = s.unit([3, -1, 2]), s.unit([1, 1, -5])
    s.w, s.h, s.steps = 14, 10, 9
    s.cam = [[-ONE, ONE // 3, 9 * ONE], [ONE + 99, 700, -300], [-44, ONE * 3 // 2, 0], [5000, -9000, 2 * ONE - 777], [0] * 3, [0] * 3]
    f.frame(s)
    f.close()


def shape(x, y, z):
    """The volume of the default size; tb_volume_render builds the same from this formula."""
    a, b, c = x - 64, y - 60, z - 66
    v = 255 - ((a * a + 2 * b * b + c * c) >> 4)
    u = 230 - (((a - 30) ** 2 + (b + 25) ** 2 + (c + 20) ** 2) >> 1)
    return max(v, u, 0) ^ ((x ^ y ^ z) & 3)


def large(name):
    """N = 128: volume from shape(), not in the file."""
    f, s = File(name), Scene(7, 2)
    s.fill(shape)
    f.vox = s.vox
    s.tf = ramp(s.rnd, 9000, 40)
    s.L, s.H = s.unit([-1, 2, 2]), s.unit([-1, 1, 4])
    s.w, s.h, s.steps = 48, 36, 400
    s.look([-90, 150, -120], [64, 60, 64], [0, 1, 0], 0.32, 0.9)
    f.frame(s, 3)
    s.w, s.h, s.steps = 256, 256, 700
    s.look([500, 100, 380], [64, 60, 64], [0, 1, 0], 0.9, 2.5)
    s.limit = 3000
    f.frame(s)
    f.close()


def quick(name):
    """Two default-hardware views using only the voxel words the rays can visit."""
    f, s = File(name), Scene(7, 3)
    # Both slabs are written through the host before either frame. Corresponding
    # words differ in the high address bit and contain different voxel values.
    for base_z in (56, 120):
        for z in range(base_z, base_z + 6, 2):
            for y in range(80, 86, 2):
                for x in range(70, 106, 2):
                    word = 0
                    for bank in range(8):
                        vx, vy, vz = x + (bank & 1), y + (bank >> 1 & 1), z + (bank >> 2)
                        value = (11 * vx + 23 * vy + 31 * vz) & 255
                        s.vox[vx + s.n * (vy + s.n * vz)] = value
                        word |= value << (8 * bank)
                    f.put('V', x // 2 + 64 * (y // 2 + 64 * (z // 2)), word)
    f.vox = s.vox
    s.tf = ramp(s.rnd, 30000, 0)
    s.L, s.H = s.unit([1, 2, 3]), s.unit([-2, 1, 4])
    s.steps = 5
    for w, h, x, z, sign in ((32, 4, 71, 120, 1), (24, 2, 102, 56, -1)):
        s.w, s.h = w, h
        s.cam = [[x * ONE + ONE // 4, 80 * ONE + ONE // 2, z * ONE + 3 * ONE // 4],
                 [sign * ONE, 0, 0], [0, ONE, 0], [sign * ONE // 8, 0, 3 * ONE // 4],
                 [0] * 3, [0] * 3]
        pixels = f.frame(s, 3)
        assert len(set(pixels)) >= w
    f.close()


if __name__ == '__main__':
    selected = set(sys.argv[1:]) or {'small', 'large', 'quick'}
    if 'small' in selected:
        small('scenes_s.txt')
    if 'large' in selected:
        large('scenes_l.txt')
    if 'quick' in selected:
        quick('tb_volume_quick.mem')
