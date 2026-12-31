#!/usr/bin/env python3
"""Test programs for tb_sat_bcp: small.hex (NV=16, NC=64, K=4), k2.hex and k5.hex (the same with K=2 and 5),
corner.hex and full.hex (NV=256, NC=1024, K=4; full.hex is used by the extended run only).

Expected values come from two references that share nothing with the hardware structure:
  - satisfying assignments counted by exhaustive evaluation of the formula (small instances);
  - a plain software DPLL that rescans the clause list, with the documented branching rule.
    Unit propagation reaches the same fixpoint (or a conflict) in any order, so its numbers of
    decisions and conflicts must be met exactly.
Word format: op[31:28], argument below. 1 literal {neg[8], var[7:0]}   2 end of clause   3 CLEAR
  4 SOLVE  5 NEXT: argument bit 0 = sat, then decisions, conflicts and, if sat and not bit 1, the solution
    (bit 1: the bench does not read the model)
  6 SOLVE and enumerate: then assignments (over all NV variables), solutions, decisions, conflicts
    and all solutions in the order of the search
  7 expected decision {value[8], var[7:0]}, in order, ahead of the 4, 5 or 6 that makes it
  8 argument 1/0: the bench stores the following clauses through the load registers, one per clock,
    instead of the clause port / back to the port
  9 end of the default run; the extended run goes on
  solution: NV-bit mask of assigned variables, then NV-bit values, least significant word first
  0 end of program
The positioned formulas (near, groups) are built so that single bits decide a branch. That is not
assumed: decisive() replays every decision with one bit dropped and corner() and small() assert the result.
"""
import random
import numpy as np

class Dpll:
    """clauses: lists of (var, neg)."""
    def __init__(self, cls, nv):
        self.cls, self.val = cls, [None] * nv
        self.trail, self.dec, self.conf, self.over, self.started = [], 0, 0, False, False
        self.log = []                            # per decision: (var, value), see decisive()

    watch = False
    weights = {2: 4, 3: 2, 4: 1}                 # by number of free literals
    def near_index(self, opened, size, weigh, best):
        """which index bits and which length comparisons matter for this decision"""
        st = [None if f is None else min(len(f), 4) for f in map(self.status, self.cls)]
        i = st.index(size)
        for b in range(10):
            j = i ^ (1 << b)                     # clause read instead if this bit is stuck
            if j < len(self.cls):
                free = [v for v, _ in self.cls[j] if self.val[v] is None]
                if choose([weigh(v) for v in free])[1:] != best[1:]: self.hits.add(("index", b, i >> b & 1))
        for t in st[:i]:
            if t is not None: self.hits.add(("longer before", size, t))
        if size in st[i + 1:]: self.hits.add(("tie after", size))
        for j, t in enumerate(st[:i]):
            if j >> 8 != i >> 8: self.hits.add(("satisfied before in another quarter", size) if t is None else ("longer before in another quarter", size, t))
        cl = self.cls[i]; slot = next(k for k, (v, _) in enumerate(cl) if v == best[1])
        self.hits.add(("won by slot", slot))
        for b in range(8): self.hits.add(("won", slot, b, best[1] >> b & 1))
        for k, (v, _) in enumerate(cl):          # probed although it is assigned
            if self.val[v] is None: continue
            t = sum({2: 4, 3: 2, 4: 1}[n] * len({m for x, m in c if x == v}) for c, n in zip(self.cls, st) if n)
            if t > best[0]: self.hits.add(("false literal would win in slot", k))

    def status(self, cl):
        """None if satisfied, else the list of free literals"""
        free = []
        for v, neg in cl:
            if self.val[v] is None: free.append((v, neg))
            elif self.val[v] != neg: return None
        return free

    def assign(self, v, b, tried):
        self.val[v] = b
        self.trail.append((v, tried))

    def propagate(self):
        again = True
        while again:
            again = False
            for cl in self.cls:
                f = self.status(cl)
                if f is None: continue
                if not f: return False
                if len(f) == 1:
                    if self.watch: self.hits.add(("implied from slot", cl.index(f[0])))
                    self.assign(f[0][0], not f[0][1], True)
                    again = True
        return True

    def backtrack(self):
        while self.trail:
            v, tried = self.trail.pop()
            b, self.val[v] = self.val[v], None
            if not tried:
                self.assign(v, not b, True)
                return True
        return False

    def run(self, limit=10**9):
        """next solution as a partial assignment, or None"""
        if self.started and not self.backtrack(): return None
        self.started = True
        while True:
            if not self.propagate():
                self.conf += 1
                if self.conf > limit: self.over = True; return None
                if not self.backtrack(): return None
                continue
            opened = [f for f in map(self.status, self.cls) if f is not None]
            if not opened: return list(self.val)
            size = min(min(len(f), 4) for f in opened)
            pick = next(f for f in opened if min(len(f), 4) == size)
            def weigh(v):
                w = {False: 0, True: 0}
                for f in opened:
                    for neg in (False, True):
                        if (v, neg) in f: w[neg] += self.weights[min(len(f), 4)]
                return v, w[False], w[True]
            seen = [weigh(v) for v, _ in pick]
            best = choose(seen)
            self.dec += 1
            self.log.append((best[1], best[2], seen, pick, self))
            if self.watch: self.near_index(opened, size, weigh, best)
            self.assign(best[1], best[2], False)

def choose(seen, total=~0, kept=~0, pos=~0, neg=~0):
    """branching rule on [(var, positive weight, negative weight)]; the masks model lost bits"""
    best = (0, None, None)
    for v, p, n in seen:
        p &= pos; n &= neg
        if (p + n) & total > best[0]: best = ((p + n) & total & kept, v, p >= n)
    return best

def decisive(logs, bits, bits1):
    """every bit of the sums (bits1: of the total) changes some decision if it is lost"""
    for k in range(bits1):
        for what in ("total", "kept", "pos", "neg")[:4 if k < bits else 1]:
            if what == "kept" and k > bits - 1: continue
            assert any(choose(seen, **{what: ~(1 << k)})[1:] != (v, b) for v, b, seen, _, _ in logs), (what, k)

def count_models(cls, nv):
    x = np.arange(1 << nv, dtype=np.uint32)
    ok = np.ones(1 << nv, bool)
    for cl in cls:
        t = np.zeros(1 << nv, bool)
        for v, neg in cl: t |= ((x >> v) & 1) != neg
        ok &= t
    return int(ok.sum())

class Prog:
    def __init__(self, nv, k=4): self.w, self.nv, self.k, self.logs, self.hits = [], nv, k, [], set()
    def dpll(self, cls):
        s = Dpll(cls, self.nv); s.watch, s.hits, s.told = True, self.hits, 0
        return s
    def tell(self, s):                           # decisions since the last call
        self.w += [7 << 28 | int(b) << 8 | v for v, b, *_ in s.log[s.told:]]
        self.logs += s.log[s.told:]; s.told = len(s.log)
    def cube(self, r):
        for m in (sum(1 << i for i, b in enumerate(r) if b is not None), sum(1 << i for i, b in enumerate(r) if b)):
            self.w += [m >> i & 0xffffffff for i in range(0, self.nv, 32)]
    def load(self, cls, clear=True, port=None):
        """port: indices of the clauses that use the clause port, None for all"""
        if clear: self.w.append(3 << 28)
        fast = False
        for i, cl in enumerate(cls + [None]):
            if fast != (cl is not None and port is not None and i not in port):
                fast = not fast; self.w.append(8 << 28 | fast)
            if cl is None: break
            assert len(cl) <= self.k
            self.w += [1 << 28 | int(neg) << 8 | v for v, neg in cl] + [2 << 28]
            if not fast:
                self.hits.add(("port, literals", len(cl)))
                self.hits |= {("port", k, b, v >> b & 1) for k, (v, _) in enumerate(cl) for b in range(8)}
    def solve(self, cls, more=0, known=None, read=None):
        """read: which of the solutions the bench reads and compares, None for all"""
        s, self.seq = self.dpll(cls), []
        for i in range(1 + more):
            r = s.run()
            if known is not None and i == 0: assert (r is not None) == known
            self.tell(s)
            quiet = r is not None and read is not None and i not in read
            self.w += [(5 if i else 4) << 28 | quiet << 1 | (r is not None), s.dec, s.conf]
            self.seq.append("unsat" if r is None else "sat")
            if r is None: break
            if not quiet: self.cube(r)
        return s
    def enum(self, cls):
        s, total, cubes = self.dpll(cls), 0, []
        while True:
            r = s.run()
            if r is None: break
            total += 1 << r.count(None); cubes.append(r)
        assert total == count_models(cls, self.nv)
        self.tell(s)
        self.w += [6 << 28, total, len(cubes), s.dec, s.conf]
        for r in cubes: self.cube(r)
    def write(self, name):
        with open(name, "w") as f: f.writelines("%08x\n" % x for x in self.w + [0])

def rand_cls(rng, nv, nc, lens, distinct=True):
    out = []
    for _ in range(nc):
        k = rng.choice(lens)
        vs = rng.sample(range(nv), k) if distinct else [rng.randrange(nv) for _ in range(k)]
        out.append([(v, rng.random() < .5) for v in vs])
    return out

def pigeonhole(p, h):
    v = lambda i, j: i * h + j
    cls = []
    for i in range(p):                       # pigeon i sits in some hole (split to K literals)
        cls.append([(v(i, j), False) for j in range(h)])
    for j in range(h):
        for a in range(p):
            for b in range(a): cls.append([(v(a, j), True), (v(b, j), True)])
    return cls

class Circuit:
    """Tseitin encoding of a gate-level circuit"""
    def __init__(self): self.n, self.cls = 0, []
    def var(self): self.n += 1; return self.n - 1
    def gate(self, fn, *ins):
        o = self.var()
        for m in range(1 << len(ins)):
            b = [m >> i & 1 for i in range(len(ins))]
            y = fn(*b) & 1
            self.cls.append([(v, bool(x)) for v, x in zip(ins, b)] + [(o, not y)])
        return o
    def fix(self, v, b): self.cls.append([(v, not b)])

def adder_miter(n, bug):
    """ripple-carry adder against generate/propagate carry chain; sat iff they differ"""
    c = Circuit()
    a = [c.var() for _ in range(n)]; b = [c.var() for _ in range(n)]
    maj, xor3 = lambda x, y, z: (x + y + z) >> 1, lambda x, y, z: x ^ y ^ z
    s1, cy = [], None
    for i in range(n):
        if i == 0: s1.append(c.gate(lambda x, y: x ^ y, a[0], b[0])); cy = c.gate(lambda x, y: x & y, a[0], b[0])
        else: s1.append(c.gate(xor3, a[i], b[i], cy)); cy = c.gate(maj, a[i], b[i], cy)
    s1.append(cy)
    s2, cg = [], None
    for i in range(n):
        g = c.gate(lambda x, y: x & y, a[i], b[i]); p = c.gate(lambda x, y: x ^ y, a[i], b[i])
        if i == 0: s2.append(p); cg = g
        else:
            s2.append(c.gate(lambda x, y: x ^ y, p, cg))
            cg = c.gate((lambda g, p, q: g | (p | q)) if bug == i else (lambda g, p, q: g | (p & q)), g, p, cg)
    s2.append(cg)
    d = [c.gate(lambda x, y: x ^ y, x, y) for x, y in zip(s1, s2)]
    while len(d) > 1:                        # OR tree, output forced to 1
        d = [c.gate(lambda *x: int(any(x)), *d[i:i + 3]) if len(d[i:i + 3]) > 1 else d[i]
             for i in range(0, len(d), 3)]
    c.fix(d[0], 1)
    return c

def factoring(n, product):
    """n x n array multiplier whose output is tied to product; both factors > 1"""
    c = Circuit()
    a = [c.var() for _ in range(n)]; b = [c.var() for _ in range(n)]
    cols = [[] for _ in range(2 * n)]
    for i in range(n):
        for j in range(n): cols[i + j].append(c.gate(lambda x, y: x & y, a[i], b[j]))
    for k in range(2 * n):
        while len(cols[k]) > 1:
            t = [cols[k].pop(0) for _ in range(min(3, len(cols[k])))]
            cols[k].append(c.gate(lambda *x: sum(x) & 1, *t))
            if k + 1 < 2 * n: cols[k + 1].append(c.gate(lambda *x: sum(x) >> 1, *t))
        if cols[k]: c.fix(cols[k][0], product >> k & 1)
        else: assert not product >> k & 1
    c.cls.append([(v, False) for v in a[1:]]); c.cls.append([(v, False) for v in b[1:]])
    return c

def near(n, a, b, z, heavy_neg, first=True):
    """The first clause offers a and b. b weighs 2^n + 2, of which 2^n is on one polarity and 2 on the
    other; a weighs 2^n - 1. first: b is probed first. z: three filler variables"""
    m, s = (1 << n) // 4, heavy_neg
    pair = [(b, s), (a, False)] if first else [(a, False), (b, s)]
    return [pair] * (m - 1) + [[(b, s), (z[0], False)], [(b, not s), (z[0], False), (z[1], False)],
                               [(a, False), (z[1], False), (z[2], False)],
                               [(a, True), (z[0], False), (z[1], True), (z[2], False)]]

def interleave(rng, parts, at=()):
    """random order of all clauses that keeps the order within each part"""
    order = [i for i, p in enumerate(parts) for _ in p]; rng.shuffle(order)
    its = [iter(p) for p in parts]
    return [next(its[i]) for i in order]

DEFAULT_RANDOM = 12                              # random formulas of small.hex in the default run
DEFAULT_OTHER = {2: 15, 5: 10}                   # the same for k2.hex and k5.hex

def small():
    rng, p = random.Random(1), Prog(16)
    def e(cls): p.load(cls); return p.enum(cls)
    x = lambda s: [(abs(v) - 1, v < 0) for v in s]
    F = lambda *cs: [x(c) for c in cs]
    e([])                                            # empty formula
    e([[]])                                          # empty clause
    e(F([1], [-1])); e(F([16], [-16, 1], [-1, 2], [-2, -16]))
    e(F([1, 1], [-1, -1])); e(F([1, 1, 1, 1])); e(F([3, -3], [4, 5]))   # repeated / tautological
    e(F([1, 2], [1, -2], [-1, 2], [-1, -2]))
    e([[(i, False)] for i in range(16)])             # 16 units at once, full trail
    e([[(i, i % 2 == 0)] for i in range(16)] * 4)    # 64 units, every one delivered four times
    e([[(i, True), (i + 1, False)] for i in range(15)] + F([1]))        # chain
    e([[(i, True), (i + 1, False)] for i in range(15)] + F([1], [-16]))
    e(pigeonhole(4, 3)); e(pigeonhole(4, 4)); e(pigeonhole(3, 3))
    keep, rng = rng, random.Random(2)
    sums = []
    # single bits of the weight sums decide; 2^8 and 2^9 are the largest sums of 64 clauses
    for n in range(2, 8):
        for neg in (False, True):
            for first in (False, True):
                if n < 7 or first != neg:        # the first solution; all of them in the extended run
                    sums.append(near(n, 9, 6, (1, 12, 15), neg, first)); p.load(sums[-1]); p.solve(sums[-1], known=True, read=())
    e([[(5, True), (10, True)]] * 63 + F([-6, 4]))
    e([[(10, False), (10, True)]] * 64); e([[(5, False), (5, True)]] * 64)
    for i in range(3):                           # sums that differ by one or not at all
        for d in (-1, 0, 1):
            a, b, c = rng.sample(range(16), 3)
            t = [[(a, False), (b, False)], [(b, True), (c, False)]] + [[(a, False), (c, True)]] * i
            t += [[(a, d > 0), (c, False), (b, False), (c, True)]] * abs(d)
            e(t)
    # conflict with all 16 variables on the trail, below it an untried decision
    e(F([1, -1]) + [[(0, True), (i, False)] for i in range(1, 16)] + F([-16, -16]))
    rng = keep
    i = 0
    while i < 150:
        if i == DEFAULT_RANDOM and not p.w[-1] == 9 << 28:
            p.w.append(9 << 28)
            decisive(p.logs, 8, 9)
            assert {("longer before", x, y) for x, y in ((2, 3), (2, 4), (3, 4))} | {("tie after", x) for x in (2, 3, 4)} <= p.hits
            assert all(("index", b, v) in p.hits for b in range(6) for v in (0, 1))
            for cls in sums: e(cls)
        nv = rng.randint(3, 16)
        r = rng.uniform(2, 5) if nv < 9 else rng.uniform(3.4, 5)
        lens = rng.choice([[3], [2, 3], [2, 3, 4], [1, 2, 3, 3, 4, 4], [4], [3, 3, 4]])
        if lens == [4]: r = 6
        nc = min(64, max(1, int(nv * r)))
        cls = rand_cls(rng, nv, nc, [min(k, nv) for k in lens], distinct=i % 5 != 0)
        if count_models(cls, 16) >> (16 - nv) > 120: continue     # keep the simulation short
        i += 1
        e(cls)
        if i % 10 == 3 and nc < 60:                  # add clauses to a kept formula
            extra = rand_cls(rng, nv, 64 - nc if i % 20 == 3 else 2, [2, 3])
            p.load(extra, clear=False); p.enum(cls + extra)
    p.write("small.hex")
    return len(p.w)

def other_k(k):
    """clause length other than the default"""
    rng, p = random.Random(k), Prog(16, k)
    i = 0
    while i < 30:
        nv = rng.randint(3, 14)
        lens = list(range(1, k + 1)) if i % 3 == 0 else [k] if i % 3 == 1 else [2, k]
        cls = rand_cls(rng, nv, min(64, rng.randint(nv, 6 * nv)), [min(x, nv) for x in lens], distinct=i % 4 != 0)
        if count_models(cls, 16) >> (16 - nv) > 60: continue
        i += 1
        p.load(cls); p.enum(cls)
        if i == DEFAULT_OTHER[k]: p.w.append(9 << 28)
    p.write("k%d.hex" % k)
    return len(p.w)

def zipf(rng, nc, lens, nv, a):
    """clauses satisfied by a hidden assignment, over variables of very different frequency"""
    m = list(range(nv)); rng.shuffle(m); w = [1 / (i + 3) ** a for i in range(nv)]
    hid, out = [rng.random() < .5 for _ in range(nv)], []
    while len(out) < nc:
        k, vs = rng.choice(lens), []
        while len(vs) < k:
            v = m[rng.choices(range(nv), w)[0]]
            if v not in vs: vs.append(v)
        c = [(v, rng.random() < .5) for v in vs]
        if any(hid[v] != n for v, n in c): out.append(c)
    return out

def block(rng, a, b, pure, n, low):
    """n clauses on a and b, half of them (b, a), half (not b, not a). b weighs 2n positive and 2n negative
    (low: 2n-2 and 2n), a two to four less in total; pure: variables that occur with one polarity only"""
    f = lambda k: [(v, v % 2 == 0) for v in rng.sample(pure, k)]
    h, s = n // 2, rng.random() < .5
    rng.random()
    c = [[(b, False), (a, s)] for _ in range(h)] + [[(b, True), (a, not s)] for _ in range(h)]
    if low: c[h-1:h] = [[(b, False)] + f(2)]
    else: c[h-1:h] = [[(b, False)] + f(1), [(a, s)] + f(2), [(a, s)] + f(3)]
    rng.shuffle(c)
    first = next(i for i, x in enumerate(c) if len(x) == 2 and {v for v, _ in x} == {a, b})
    c.insert(0, c.pop(first))
    return [rng.sample(x, len(x)) for x in c]

def whole(rng, neg, last):
    """p, q and r stand in all 1024 clauses, s in all but four, whose indices have the base-4 digits 00001, 11111,
    22222 and 33333: p = 1024 against 1020, after NEXT q = 2048 against 2040, after NEXT r = 4096 against 4080.
    So every top bit of every partial sum decides. neg: polarities of p, q, r; last: s behind the others or ahead"""
    p, q, r, s, *z = rng.sample(range(256), 9)
    lit, hole, cls = list(zip((p, q, r), neg)), (1, 341, 682, 1023), []
    for i in range(1024):
        o = [(z[hole.index(i)], False) if i in hole else (s, neg[0])]
        c = lit + o if last else o + lit
        cls.append(rng.sample(c, 4) if i in hole or i % 7 == 3 else c)
    return cls

def fill(rng, n):
    """1024 clauses. d0 implies the other 255 variables, then a conflict: 256 entries, popped down to d0. Then 32
    decisions, each refuted by one clause in its own group of 32, with 4, 6, .. 66 entries on the trail; a block of
    n clauses; d1 is refuted with 128 entries; d2 fills the trail to 255, a decision of its own to 256: sat, and NEXT
    pops this one entry only. Implied literals from all slots"""
    m = rng.sample(range(256), 256); d0, d1, d2, w1, w2 = m[:5]; g, ab, pure, x = m[5:69], m[69:71], m[71:91], m[91:]
    s = lambda *c: rng.sample(c, len(c))
    val = {v: rng.random() < .5 for v in m[1:]}; order = rng.sample(m[1:], 255)
    all_ = [s((d0, True), (v, not val[v])) for v in order] + [s((d0, True), *[(v, val[v]) for v in order[-3:]])]
    pol = {v: rng.random() < .5 for v in x}; pol.update({v: v % 2 == 1 for v in pure})
    no, yes = lambda v: (v, pol[v]), lambda v: (v, not pol[v])
    o, gate = (d0, False), (g[62], False)            # gate: false once the 32 pairs are settled
    pairs = [s(o, (g[2*i], False), (g[2*i+1], False)) for i in range(32)]
    single = [s(o, (g[2*i], True), (g[2*i], True)) for i in range(32)]
    def tree(d, vs, r, off):                         # d implies the first r of vs, they imply the others
        return ([s(o, off, (d, True), yes(v)) for v in vs[:r]],
                [s(o, off, no(vs[i % r]), yes(v)) for i, v in enumerate(vs[r:])])
    r1, l1 = tree(d1, x[:60], 15, gate); r1 += [s(o, (d1, True), *[no(v) for v in x[58:60]])]
    y = rng.sample(x + pure, len(x + pure)); r2, l2 = tree(d2, y, 14, (d1, False))
    r2 = [s(o, (d2, False), (d2, False), (d1, False)) for _ in range(16)] + r2
    l2[-1] = [(y[-1], True), (y[-1], False), o, (d1, False)]     # not implied, open for a last decision
    bl = [s(*(c + [o, (d1, False)])) if len(c) < 3 else s(*(c[:3] + [o])) for c in block(rng, *ab, pure, n, 0)]
    b = pairs + r1 + r2 + l1 + l2; nf = 1024 - 32 - len(all_) - len(b) - len(bl)
    cls = interleave(rng, [all_, b, bl, [s(o, (rng.choice((w1, w2)), False)) for _ in range(nf)]])
    for i in range(32): cls.insert(32 * i + rng.randrange(32), single[i])
    assert len(cls) == 1024 and all(cls.index(c) // 32 == i for i, c in enumerate(single))
    return cls

# Clauses {index: literals} of variables of their own, and what is added before each further SOLVE: 0 satisfies the
# clause, 1 falsifies one literal. Found by a search, so that the choices made at the nodes of the minimum tree run
# through the pairs of child keys (2, 3, 4 free, none open), at every level and for each of the three comparisons.
LONE = {
    974: 4, 506: 4, 507: 3, 115: 4, 703: 2, 286: 4, 282: 2, 782: 3, 680: 3, 727: 4, 825: 3, 681: 4,
    692: 4, 878: 4, 781: 3, 438: 4, 776: 3, 693: 3, 721: 3, 687: 4, 779: 4, 798: 3, 263: 4, 110: 2,
    720: 2, 361: 2, 696: 3, 479: 2, 762: 4, 975: 4, 777: 2, 131: 3, 320: 4, 787: 4,
}
STEP = [
    {798: 0, 878: 1, 721: 0, 782: 0, 727: 0, 825: 0, 693: 0, 361: 1, 131: 0, 438: 0, 696: 0, 507: 0, 720: 1, 974: 1,
     680: 0, 479: 0, 779: 0, 781: 0, 975: 1, 263: 0, 286: 0, 320: 0},
    {115: 1, 777: 1, 703: 1, 878: 0, 282: 1, 776: 0, 687: 1, 974: 0, 975: 0},
    {687: 1, 762: 0, 115: 0, 506: 1},
    {687: 1, 506: 1, 787: 0, 110: 1, 681: 0},
    {506: 1, 692: 1},
    {692: 1},
    {},
    {692: 1},
    {},
]
LATE = (5, 6)       # a 3-literal clause in the last quarter: added in the first, satisfied in the second of these steps
MOVED = [(45, 678), (168, 752), (246, 634), (224, 570), (37, 531), (75, 679), (44, 517), (146, 763), (135, 668)]    # moves clauses of the largest block to quarter 2, so that bit 6 of its sum is set there

def staged(rng, sizes, nz, za, lens):
    """1024 clauses in stages. All but the lone ones contain w, which is decided first: true, so that only the lone
    clauses stay open. The last stage makes w false, which opens blocks of the given sizes and nz random clauses"""
    m = rng.sample(range(256), 256); w, y = m[:2]; W, pos, item, units = (w, False), 2, {}, []
    for i, k in LONE.items(): item[i] = [(v, rng.random() < .5) for v in m[pos:pos+k]]; pos += k
    left = {i: list(c) for i, c in item.items()}
    for step in STEP:
        u = []
        for i, k in step.items():
            if not left[i]: continue
            l = rng.choice(left[i])
            if k == 0 or len(left[i]) == 2: u.append([l]); left[i] = None
            else: u.append([(l[0], not l[1])]); left[i].remove(l)
        units.append(u)
    x = [(v, rng.random() < .5) for v in m[pos:pos+5]]; pos += 5
    units[LATE[0]].append(x[:3]); units[-1].append(x[3:]); units[LATE[1]].append([x[0]])
    room = 1024 - sum(map(len, units)) - 1 - len(LONE) - 1
    ab = m[pos:pos+2*len(sizes)]; pos += len(ab); pure = m[pos:pos+20]; rest = m[pos+20:]
    parts = [[rng.sample(c + [W], len(c) + 1) if len(c) < 4 else c[:3] + [W]
              for c in block(rng, ab[2*i], ab[2*i+1], pure, n, low)] for i, (n, low) in enumerate(sizes)]
    r = room - sum(map(len, parts))
    parts.append([rng.sample([(rest[v], n) for v, n in c] + [W], len(c) + 1) for c in zipf(rng, nz, lens, len(rest), za)])
    parts.append([rng.sample([W, (w, True)], 2) for _ in range(r - nz)])
    cls = interleave(rng, parts); cls.insert(0, [W, (y, False)])
    for i in sorted(item): cls.insert(i, item[i])
    for i, j in MOVED: cls[i], cls[j] = cls[j], cls[i]
    return [cls] + units + [[[(w, True)]]]

def corner():
    """default size, positioned by construction; as few clocks as possible"""
    p = Prog(256); cur = []
    def add(name, cls, clear=True, port=(), more=0, read=(), trail=None):
        """clauses added (clear: after CLEAR), then SOLVE and `more` NEXT; trail: entries at the first NEXT"""
        cur[:] = cls if clear else cur + cls
        p.load(cls, clear=clear, port=port); s = p.solve(cur, more=more, known=True, read=read)
        if trail:                                # before the first NEXT; the last entry is an untried decision
            f = Dpll(cur, 256); f.run(); assert len(f.trail) == trail and not f.trail[-1][1]
        print("%-34s %4d clauses  %4d decisions %4d conflicts  %s" % (name, len(cur), s.dec, s.conf, ", ".join(p.seq)))
    rng = random.Random(1); m = rng.sample(range(256), 256); q, s, t = m[:3]; T, F = True, False
    lits = lambda vs: [(v, rng.random() < .5) for v in vs]
    add("conflicts with 1 and 2 entries", [[(q, T), (q, T)], [(q, F), (s, F), (t, F)], [(q, F), (t, F), (s, F)],
                                           [(s, T), (s, T)], [(q, F), (s, F), (t, F)]])
    e, o = lits(m[210:219]), m[219:226]
    add("unused slots, weights 1 and 1", [e[:4]] * 5 + [e[4:6], e[6:]] +
        [rng.sample([(o[0], i > 0)] + [(v, F) for v in o[1+3*i:4+3*i]], 4) for i in (0, 1)])
    n, f = 0, []
    for k in (2, 4, 2, 4, 4, 4, 4, 2): f.append(lits(m[n:n+k])); n += k
    add("neighbours of 2 and 4 literals", f)
    # NEXT with 2^k entries, run to its end. The last entry is an untried decision, so it costs one pop. Clauses with 4 free
    # literals settle this decision: b, probed first, weighs 8 against 9 (10 against 10 if they counted 2), from the
    # second formula on 10 against 10 (6 against 8 if they counted nothing). The first one goes on to "no more solutions"
    a, b, n = m[0], m[1], 5; even = [(b, F), (b, T), (a, F), (a, F)]; four = set()
    def fours():
        for w in (0, 2):
            f = Dpll(cur, 256); f.weights = {2: 4, 3: 2, 4: w}; f.run()
            if f.log[0][:2] != p.logs[-1][:2]: four.add(w)
    add("NEXT with 4 entries", [[(b, F), (a, F)], [(a, F), (a, T), (b, F)], even] + [lits([v]) for v in m[2:5]], more=2, trail=4); fours()
    for k in (4, 8, 16, 32, 64):
        add("NEXT with %d entries" % (2 * k), [even][k > 4:] + [lits([v]) for v in m[n:n+k]], clear=False, more=1, trail=2 * k); fours(); n += k
    assert four == {0, 2}
    v = m[230:240]
    add("weights near 512 and 256", interleave(rng, [near(9, *v[:2], v[2:5], F), near(8, *v[5:7], v[7:10], F)]))
    a, z, n = *m[200:202], 0
    for k in (8, 16, 32, 64, 128):                   # negative 4k against positive 4k - 4
        add("negative weight %d" % (4 * k), [[(a, T), (z, F)]][n:] + [rng.sample([(a, F), (a, T)], 2) for _ in range(k - max(n, 1))], clear=n == 0); n = k
    add("positive and negative weight 512", [[(a, F), (m[202], F)]], clear=False)
    add("weights 1024, 2048, 4096", whole(random.Random(3), (F, T, T), True), more=2)
    add("the same, other polarities", whole(random.Random(4), (T, F, F), False), more=2)
    rng = random.Random(2); a = rng.randrange(256)
    add("weight 8192", [rng.sample([(a, F), (a, T)], 2) for _ in range(1024)])
    rng = random.Random(72801); rng.randrange(6)     # the first draw chose n in the search for a good seed
    add("trail", fill(rng, 372), more=1, read=(1,), trail=256)
    rng = random.Random(82603)
    for k in (4, 4, 3, 5, 3): rng.randrange(k)       # as above
    st = staged(rng, [(380, 1), (100, 0), (32, 0), (32, 1), (16, 0), (16, 1), (8, 0), (8, 1)], 160, .5, [3])
    # clause port: around the carries of the clause counter, 3- and 4-literal clauses in between, all later stages
    port = {i for b in range(1, 10) for i in range((1 << b) - 2, (1 << b) + 1)} | {i for i in range(20, len(st[0]), 60) if len(st[0][i]) > 2} | set(LONE)
    for i, c in enumerate(st): add("stage %d" % i, c, clear=i == 0, port=port if i == 0 else None, read=(0,) if i == len(st) - 1 else ())
    assert len(cur) == 1024
    logs = p.logs
    for k in range(7, 14):
        for what in ("total", "kept", "pos", "neg")[:1 if k == 13 else 4]:
            assert any(choose(seen, **{what: ~(1 << k)})[1:] != (v, b) for v, b, seen, _, _ in logs), (what, k)
    for b in range(10):
        for v in (0, 1): assert ("index", b, v) in p.hits, ("index", b, v)
    for h in [(x, i) for x in ("won by slot", "implied from slot", "false literal would win in slot") for i in range(4)] + \
             [("port, literals", n) for n in (1, 2, 3, 4)] + [("longer before in another quarter", *x) for x in ((2, 3), (2, 4), (3, 4))] + \
             [("satisfied before in another quarter", n) for n in (2, 3, 4)]: assert h in p.hits, h
    # every variable bit, both values, in every slot: literals stored by the port, winners of a decision
    for what in ("port", "won"):
        for i in range(4):
            for b in range(8):
                for x in (0, 1): assert (what, i, b, x) in p.hits, (what, i, b, x)
    p.write("corner.hex")
    return len(p.w)

def full():
    rng, p = random.Random(7), Prog(256)
    def run(name, cls, **kw):
        assert len(cls) <= 1024 and max(v for c in cls for v, _ in c) < 256
        p.load(cls); s = p.solve(cls, **kw)
        print("%-34s %4d vars %4d clauses  %4d decisions %4d conflicts  %s" % (name,
              len({v for c in cls for v, _ in c}), len(cls), s.dec, s.conf,
              ", ".join(p.seq)))
    # spread the variables over the whole index range so that every address bit matters; take
    # an arrangement that the search finishes (all solutions) within limit conflicts
    def spread(base, limit):
        while True:
            m = list(range(256)); rng.shuffle(m)
            cls = [[(m[v], neg) for v, neg in c] for c in base]; rng.shuffle(cls)
            s = Dpll(cls, 256)
            while not s.over and s.run(limit): pass
            if not s.over: return cls
    def bugged(n, bit, limit):              # as spread, but only the first solution counts
        base = adder_miter(n, bit).cls
        while True:
            m = list(range(256)); rng.shuffle(m)
            cls = [[(m[v], neg) for v, neg in c] for c in base]
            s = Dpll(cls, 256); s.run(limit)
            if not s.over: return cls
    c = adder_miter(3, None); run("adder equivalence", spread(c.cls, 200), known=False)
    run("adder with injected bug", bugged(20, 18, 40), known=True)
    c = factoring(4, 143); run("143 = 11 x 13, all factorings", spread(c.cls, 30), more=2, known=True)
    run("pigeonhole 5 into 4", spread(pigeonhole(5, 4), 30), known=False)
    # all 1024 clauses, all 256 variables, 3- and 4-literal clauses around a hidden solution
    hid = [rng.random() < .5 for _ in range(256)]
    while True:
        cls = [c for c in rand_cls(rng, 256, 2200, [3, 4]) if any(hid[v] != n for v, n in c)][:1024]
        s = Dpll(cls, 256); s.run(limit=60)
        if not s.over: break
    run("random, full capacity", cls, more=1, known=True)
    p.write("full.hex")
    return len(p.w)

if __name__ == "__main__":
    print("small.hex", small(), "words")
    for k in (2, 5): print("k%d.hex" % k, other_k(k), "words")
    print("corner.hex", corner(), "words"); print("full.hex", full(), "words")
