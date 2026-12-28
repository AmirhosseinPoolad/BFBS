#!/usr/bin/env python3
"""Test programs for tb_sat_bcp: writes small.hex (NV=16, NC=64) and full.hex (NV=256, NC=1024).

Expected values come from two references that share nothing with the hardware structure:
  - satisfying assignments counted by exhaustive evaluation of the formula (small instances);
  - a plain software DPLL that rescans the clause list, with the documented branching rule.
    Unit propagation reaches the same fixpoint (or a conflict) in any order, so its numbers of
    decisions and conflicts must be met exactly.
Word format: op[31:28], argument below. 1 literal {neg[8], var[7:0]}   2 end of clause   3 CLEAR
  4 SOLVE  5 NEXT: argument 1 = sat, then decisions, conflicts and, if sat, the solution
  6 SOLVE and enumerate: then assignments (over all NV variables), solutions, decisions, conflicts
    and all solutions in the order of the search
  solution: NV-bit mask of assigned variables, then NV-bit values, least significant word first
  0 end of program
"""
import random, sys
import numpy as np

K = 4

class Dpll:
    """clauses: lists of (var, neg)."""
    def __init__(self, cls, nv):
        self.cls, self.val = cls, [None] * nv
        self.trail, self.dec, self.conf, self.over, self.started = [], 0, 0, False, False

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
            best = (0, None, None)
            for v, _ in pick:
                w = {False: 0, True: 0}
                for f in opened:
                    for neg in (False, True):
                        if (v, neg) in f: w[neg] += {2: 4, 3: 2, 4: 1}[min(len(f), 4)]
                if w[False] + w[True] > best[0]:
                    best = (w[False] + w[True], v, w[False] >= w[True])
            self.dec += 1
            self.assign(best[1], best[2], False)

def count_models(cls, nv):
    x = np.arange(1 << nv, dtype=np.uint32)
    ok = np.ones(1 << nv, bool)
    for cl in cls:
        t = np.zeros(1 << nv, bool)
        for v, neg in cl: t |= ((x >> v) & 1) != neg
        ok &= t
    return int(ok.sum())

class Prog:
    def __init__(self, nv): self.w, self.nv = [], nv
    def cube(self, r):
        for m in (sum(1 << i for i, b in enumerate(r) if b is not None), sum(1 << i for i, b in enumerate(r) if b)):
            self.w += [m >> i & 0xffffffff for i in range(0, self.nv, 32)]
    def load(self, cls, clear=True):
        if clear: self.w.append(3 << 28)
        for cl in cls:
            assert len(cl) <= K
            self.w += [1 << 28 | int(neg) << 8 | v for v, neg in cl] + [2 << 28]
    def solve(self, cls, more=0, known=None):
        s, self.seq = Dpll(cls, self.nv), []
        for i in range(1 + more):
            r = s.run()
            if known is not None and i == 0: assert (r is not None) == known
            self.w += [(5 if i else 4) << 28 | (r is not None), s.dec, s.conf]
            self.seq.append("unsat" if r is None else "sat")
            if r is None: break
            self.cube(r)
        return s
    def enum(self, cls):
        s, total, cubes = Dpll(cls, self.nv), 0, []
        while True:
            r = s.run()
            if r is None: break
            total += 1 << r.count(None); cubes.append(r)
        assert total == count_models(cls, self.nv)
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
        assert h <= K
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
    i = 0
    while i < 150:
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
    print("small.hex", small(), "words"); print("full.hex", full(), "words")
