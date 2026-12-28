#!/usr/bin/env python3
"""Vectors for tb_msm_bn254, from affine curve arithmetic with Python integers.

adder.hex      point additions: x1 y1 z1 x2 y2 z2, then X Y Z of the formula modulo P (its common
               factor R^-3 included) and the affine sum with a flag for the point at infinity
divider.hex    X Y Z, then X/Z, Y/Z and a flag for Z = 0 modulo P
<config>.hex   one 136-bit word per line, op in the top byte:
               00 input beat, 01 input beat with in_last, 10 + inf + 2*err expected output beat,
               20 traffic: data[7:0] input gap, data[15:8] output stall probability (of 256),
               30 limit for the clocks from the first beat of the next job to its result, ff end
"""
import random

P = 0x30644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd47
N = 0x30644e72e131a029b85045b68181585d2833e84879b9709143e1f593f0000001     # group order
G = (1, 2)
TOP = (1 << 254) - 1


def add(a, b):
    if a is None:
        return b
    if b is None:
        return a
    if a[0] == b[0]:
        if (a[1] + b[1]) % P == 0:
            return None
        s = 3 * a[0] * a[0] * pow(2 * a[1], -1, P)
    else:
        s = (b[1] - a[1]) * pow(b[0] - a[0], -1, P)
    x = (s * s - a[0] - b[0]) % P
    return x, (s * (a[0] - x) - a[1]) % P


def mul(k, p):
    r = None
    while k:
        if k & 1:
            r = add(r, p)
        p = add(p, p)
        k >>= 1
    return r


def neg(p):
    return p[0], P - p[1]


# published results: 2*G, and the scalar multiplication vector used for the EVM precompile (EIP-196)
assert mul(2, G) == (0x030644e72e131a029b85045b68181585d97816a916871ca8d3c208c16d87cfd3,
                     0x15ed738c0e0a7c92e7845f96b2ae9c0a68a6a449e3538fc7ff3ebf7a5a18a2c4)
EVM_P = (0x2bd3e6d0f3b142924f5ca7b49ce5b9d54c4703d7ae5648e61d02268b1a0a9fb7,
         0x21611ce0a6af85915e2f1d70300909ce2e49dfad4a4619c8390cae66cefdb204)
EVM_K = 0x11138ce750fa15c2
assert mul(EVM_K, EVM_P) == (0x070a8d6a982153cae4be29d434e8faef8a47b274a053f5a4ee2a6c9c13c31e5c,
                             0x031b8ce914eba3a9ffb989f9cdd5b0f01943074bf4f0f315690ec3cec6981afc)
assert mul(N, G) is None


# ---- adder ----
def formula(x1, y1, z1, x2, y2, z2):
    f = pow(1 << 264, -3, P)
    a, b, c = x1*y2 + x2*y1, y1*z2 + y2*z1, x1*z2 + x2*z1
    d, e, g = 3*x1*x2, y1*y2 + 9*z1*z2, y1*y2 - 9*z1*z2
    return [(a*g - 9*b*c) * f % P, (g*e + 9*c*d) * f % P, (e*b + d*a) * f % P]


def proj(p, rng):
    z = rng.randrange(1, P)
    v = (0, z, 0) if p is None else (p[0]*z % P, p[1]*z % P, z)
    return [c + P if c + P <= TOP and rng.random() < 0.5 else c for c in v]     # second representative


# ---- operands that take the unreduced intermediate values to their extremes ----
R = 1 << 264


def inv(a):
    return pow(a, -1, P)


def redc(t):
    return (t + (t % R * -inv_p % R) * P) // R


inv_p = pow(P, -1, R)


def x3_sum(v):
    """t3*tm - 9*t4*ty of msm_padd, without its positive offset"""
    x1, y1, z1, x2, y2, z2 = v
    a, b, c = redc(x1*x2), redc(y1*y2), redc(z1*z2)
    t3 = redc((x1 + y1)*(x2 + y2)) - a - b + 3*P
    t4 = redc((y1 + z1)*(y2 + z2)) - b - c + 3*P
    ty = redc((x1 + z1)*(x2 + z2)) - a - c + 3*P
    return t3*(b - 9*c + 10*P) - 9*t4*ty


def root(a):
    r = pow(a, (P + 1) // 4, P)
    return r if r*r % P == a % P else None


def low_x3(rng):
    """x1x2, y1y2, z1z2 reduce to small values, y1z2+y2z1 and x1z2+x2z1 to values just below P"""
    while True:
        a, b, c, d, e = [rng.randrange(P >> 9, P >> 7) for _ in range(5)]
        u, v = root(d*d - 4*b*c), root(e*e - 4*a*c)
        if u and v:
            z = rng.randrange(1, P)
            y, x = (u - d) * inv(2*c) * z % P, (v - e) * inv(2*c) * z % P
            return [x, y, z, a*R*inv(x) % P, b*R*inv(y) % P, c*R*inv(z) % P]


def low_tm(rng):
    """z1z2 reduces to a little more than P, y1y2 to nearly nothing"""
    while True:
        z1, y1 = rng.randrange(P, TOP), rng.randrange(1, P)
        c, b = P * 8 // 10000, P * 15 // 10000
        z2 = c*R*inv(z1) % P
        z2 += P if z2 + P <= TOP else 0
        if redc(z1*z2) > P:
            return [rng.randrange(P), y1, z1, rng.randrange(P), b*R*inv(y1) % P, z2]


def corners(rng):
    v = sorted((low_x3(rng) for _ in range(3000)), key=x3_sum)[:20]
    assert x3_sum(v[0]) < -110*P*P
    return v + [low_tm(rng) for _ in range(20)]


def adder(name, n):
    rng = random.Random(5)
    with open(name, 'w') as f:
        for i in range(2*n):
            if i < n:                                                          # curve points
                a, b = mul(rng.randrange(1, N), G), mul(rng.randrange(1, N), G)
                kind = i % 8
                if kind == 1:
                    b = a
                if kind == 2:
                    b = neg(a)
                if kind == 3:
                    a = None
                if kind == 4:
                    b = None
                if kind == 5 and i % 16 == 5:
                    a = b = None
                v = proj(a, rng) + proj(b, rng)
                s = add(a, b)
                e = [0, 0, 1] if s is None else [s[0], s[1], 0]
            else:                                                              # ends of the number range
                v = [TOP if (i - n) >> k & 1 else 0 for k in range(6)] if i - n < 64 else \
                    [rng.choice([0, 1, TOP, TOP - 1, P, P - 1, P + 1, rng.randrange(TOP + 1)]) for _ in range(6)]
                e = [0, 0, 2]
            f.write(' '.join('%064x' % c for c in v + formula(*v) + e) + '\n')
        for v in corners(rng):
            f.write(' '.join('%064x' % c for c in v + formula(*v) + [0, 0, 2]) + '\n')


# ---- divider ----
def divider(name):
    rng = random.Random(7)
    val = [0, 1, 2, P - 1, P, P + 1, P + 2, TOP - 1, TOP]
    zs = val + [1 << i for i in (2, 100, 252, 253)] + [P + (1 << i) for i in (2, 100, 250)]
    with open(name, 'w') as f:
        for i in range(160):
            z = zs[i % len(zs)] if i < 128 else rng.randrange(TOP + 1)
            x, y = [rng.choice(val + [rng.randrange(P, TOP + 1), rng.randrange(P)]) for _ in range(2)]
            q = pow(z, -1, P) if z % P else 0
            f.write(' '.join('%064x' % c for c in (x, y, z, x*q % P, y*q % P, int(z % P == 0))) + '\n')


# ---- jobs ----
class Script:
    def __init__(self, name, sbits, c):
        self.f = open(name, 'w')
        self.sbits, self.c = sbits, c
        self.rng = random.Random(name)
        self.pool = [mul(self.rng.randrange(1, N), G) for _ in range(48)]

    def word(self, op, data):
        self.f.write('%02x%032x\n' % (op, data))

    def traffic(self, gap, stall):
        self.word(0x20, gap | stall << 8)

    def job(self, terms, cut=0):
        """terms: (point or None or raw (x, y) out of range, scalar); cut: beats sent of an extra last term"""
        r, err, beats = None, cut > 0, []
        for q, k in terms:
            x, y = q or (0, 0)
            beats += [v >> s & (1 << 128) - 1 for v in (x, y, k) for s in (0, 128)]
            if x >= P or y >= P:
                err = True
            elif q:
                r = add(r, mul(k % (1 << self.sbits), q))
        beats += [self.rng.getrandbits(128) for _ in range(cut)]
        for i, b in enumerate(beats):
            self.word(i == len(beats) - 1, b)
        x, y = r or (0, 0)
        for v in (x, y):
            for s in (0, 128):
                self.word(0x10 | (r is None) | err << 1, v >> s & (1 << 128) - 1)

    def pt(self):
        p = self.rng.choice(self.pool)
        return neg(p) if self.rng.random() < 0.5 else p

    def k(self):
        return self.rng.getrandbits(256)

    def digits(self, d):
        """scalar whose recoded digits are all d (taken modulo 2^sbits)"""
        return sum(d << self.c*i for i in range(-(-self.sbits // self.c))) % (1 << self.sbits)

    def edge_scalars(self):
        h = 1 << self.c - 1
        m = 1 << self.sbits
        return [0, 1, m - 1, m >> 1, (m >> 1) - 1, h - 1, h, h + 1, 2*h - 1, 2*h, self.digits(-h),
                self.digits(h - 1), self.digits(-1), self.digits(1), (1 << 256) - 1]

    def bads(self):
        x, y = self.pt()
        return [(P, y), (x, P), (x + P, y), (x, y + P), (x | 1 << 255, y), (x, y | 1 << 254),
                ((1 << 256) - 1, y), (P, P)]

    def bad(self):
        return self.rng.choice(self.bads())

    def end(self):
        self.word(0xff, 0)
        self.f.close()


def directed(s):
    a, b = s.pool[0], s.pool[1]
    s.traffic(0, 0)
    s.job([(G, 1)])
    s.job([(EVM_P, EVM_K)])
    s.job([(None, 5)])
    s.job([(a, 0)])
    s.job([(a, 3), (neg(a), 3)])
    s.job([(a, 3), (a, 3), (b, 1), (b, 1)])
    s.traffic(100, 160)
    s.job([(s.pt(), k) for k in s.edge_scalars()])
    s.job([(a, k) for k in s.edge_scalars()])
    s.job([((P, 2), 7)])
    s.job([(a, 9), (s.bad(), s.k()), (b, 6)])
    s.job([(b, 6)])                                             # flag is gone again
    s.job([(s.bad(), s.k()) if i % 2 else (s.pt(), s.k()) for i in range(16)])
    for cut in range(1, 6):
        s.job([(a, 5)] if cut != 3 else [], cut)
    s.traffic(0, 0)
    s.job([(a, s.digits(1))]*30)                                # every operation of a window hits one bucket
    s.job([(s.pt() if i % 5 else None, s.digits(1 + i % 3)) for i in range(60)])


def main():
    adder('adder.hex', 200)
    divider('divider.hex')

    s = Script('small.hex', 14, 4)                              # 4 windows, 8 buckets
    directed(s)
    for i in range(30):
        s.traffic(*s.rng.choice([(0, 0), (0, 0), (40, 200), (200, 0), (250, 100)]))
        s.job([(s.pt() if s.rng.random() < 0.95 else None, s.k()) for _ in range(s.rng.randrange(1, 60))])
    s.traffic(0, 0)
    for b in s.bads():                                          # every kind of bad coordinate alone
        s.job([(b, 5), (s.pool[1], 2)])
    s.word(0x30, 10100)                                         # equal scalars: 120 clocks per term, and the reduction
    s.job([(s.pt(), s.digits(1)) for _ in range(60)])
    s.end()

    s = Script('three.hex', 30, 5)                              # 7 windows on 3 lanes
    directed(s)
    for i in range(10):
        s.traffic(s.rng.choice([0, 0, 220]), 60)
        s.job([(s.pt(), s.k()) for _ in range(s.rng.randrange(1, 80))])
    s.end()

    s = Script('wide.hex', 256, 7)                              # full scalars, one lane
    s.traffic(0, 0)
    s.job([(s.pt(), k) for k in s.edge_scalars()])
    s.job([(a, k) for a, k in zip([G]*5, [N, N - 1, N + 1, 2*N, 5*N])] + [(s.pool[3], N)])
    s.job([(G, N)])
    s.job([(s.pt(), s.k()) for _ in range(120)])
    s.job([(s.pt(), s.digits(1)) for _ in range(12)])           # 37 conflicts in a row fill the retry FIFO
    s.end()

    s = Script('default.hex', 256, 11)
    s.traffic(0, 0)
    s.job([(s.pt(), s.rng.randrange(N)) for _ in range(400)])   # rate is checked on this one
    s.job([(s.pt(), k) for k in s.edge_scalars()])
    s.job([(s.pt(), s.digits(d) if i % 2 else s.digits(-d)) for i in range(4) for d in (1023, 1024, 1, 64, 65, 512)])
    s.traffic(30, 100)
    s.job([(EVM_P, EVM_K), (s.bad(), 1)] + [(s.pt(), s.k()) for _ in range(150)])
    s.end()

    s = Script('rtl_small.hex', 14, 4)                          # complete RTL, adder included
    s.traffic(0, 0)
    s.job([(EVM_P, EVM_K)])
    s.job([(s.pt(), k) for k in s.edge_scalars()])
    s.job([(s.pt(), s.k()) for _ in range(50)])
    s.job([(s.pool[0], 0x0123), (neg(s.pool[0]), 0x0123)])
    s.end()

    s = Script('rtl_default.hex', 256, 11)
    s.traffic(0, 0)
    s.job([(EVM_P, EVM_K), (G, N - 1)] + [(s.pt(), k) for k in s.edge_scalars()] +
          [(s.pt(), s.rng.randrange(N)) for _ in range(47)])
    s.end()

    s = Script('reset.hex', 6, 3)                               # job to interrupt, then job to check
    s.traffic(0, 0)
    s.job([(s.bad(), 1)] + [(s.pool[2], s.digits(1))]*6 + [(s.pt(), s.k()) for _ in range(3)])
    s.job([(s.pool[4], s.digits(1)), (s.pool[5], s.digits(1)), (s.pool[6], s.k()), (s.pool[7], s.k())])
    s.end()

    s = Script('tiny.hex', 1, 3)                                # one window; the job to check has nothing to add
    s.traffic(0, 0)
    s.job([(s.bad(), 1)] + [(s.pt(), 1) for _ in range(9)])
    s.job([(s.pool[0], 0)])
    s.end()

    s = Script('short.hex', 25, 3)                              # 9 windows, again nothing to add after the reset
    s.traffic(0, 0)
    s.job([(s.pt(), s.digits(1)), (s.pt(), s.digits(2))] + [(s.pt(), s.k()) for _ in range(4)])
    s.job([(s.pool[0], 0)])
    s.end()


main()
