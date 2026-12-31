#!/usr/bin/env python3
"""Writes script_*.hex for tb_logic_emulator: what to do at the ports of the emulator and what must come out.

Two references, both written from the description of the machine and without its pipeline:
- Circuits. A netlist of tables and flip-flops is placed on the processors, routed and scheduled here (class Mapping), as a compiler for the
  machine would do it. The expected output does not come from the netlist but from ordinary arithmetic on the input words (checksum, product,
  small processor, counter); only for random netlists the netlist itself is evaluated.
- Random programs. Bench and script make the same random instructions from a seed; run_random() executes them step by step on arrays with
  one rule for time: a result is new 4 steps (received bits: 6) after it was made, before that the old one is read."""
import random
import sys
import zlib
import numpy as np

M32 = 0xFFFFFFFF
END, WRITE, READ, WAIT, RESET, IN, OUT, MODE, DRAIN, IDLE, PROG, SIG, INIT, SPACE, PORTS, INS = range(16)


def xs(x):                                         # xorshift generator of Marsaglia
    x ^= x << 13 & M32
    x ^= x >> 17
    return x ^ (x << 5 & M32)


# ------------------------------------------------------------------------------------------------------------------------------ circuits
class Netlist:
    """signals are numbers; node: ("in", word, bit) | ("lut", table, inputs) | ("ff", initial value, [input])"""

    def __init__(self):
        self.nodes, self.outs, self.trigger, self.words = [], [], None, 0

    def add(self, *n):
        self.nodes.append(n)
        return len(self.nodes) - 1

    def inp(self):
        self.words += 1
        return [self.add("in", self.words - 1, b) for b in range(32)]

    def lut(self, f, *x):
        t = 0
        for i in range(1 << len(x)):
            t |= (int(f(*[i >> k & 1 for k in range(len(x))])) & 1) << i
        return self.add("lut", t, list(x))

    def ff(self, init=0):
        return self.add("ff", init, [])

    def ffs(self, n, init=0):
        return [self.ff(init >> i & 1) for i in range(n)]

    def load(self, q, d):
        for a, b in zip(q, d):
            self.nodes[a][2][:] = [b]

    def out(self, bits):
        self.outs.append(list(bits) + [None] * (32 - len(bits)))

    def xor(self, x):
        x = list(x)
        while len(x) > 1:
            x = x[4:] + [self.lut(lambda *a: sum(a) & 1, *x[:4])]
        return x[0]

    def mux(self, s, a, b):                        # s ? b : a
        return self.lut(lambda s, a, b: b if s else a, s, a, b)

    def adder(self, a, b, c):
        s = []
        for x, y in zip(a, b):
            s.append(self.lut(lambda x, y, c: x ^ y ^ c, x, y, c))
            c = self.lut(lambda x, y, c: x + y + c > 1, x, y, c)
        return s, c

    def evaluate(self, words):
        """output words for a list of input words, all of them of one emulated clock after the other"""
        order, seen = [], set()
        for top in range(len(self.nodes)):
            stack = [top]
            while stack:
                n = stack[-1]
                need = [i for i in self.nodes[n][2] if i not in seen] if self.nodes[n][0] == "lut" and n not in seen else []
                if need:
                    stack += need
                else:
                    stack.pop()
                    if n not in seen:
                        seen.add(n)
                        order.append(n)
        q = {n: x[1] for n, x in enumerate(self.nodes) if x[0] == "ff"}
        res = []
        for c in range(len(words) // self.words):
            v = dict(q)
            for n in order:
                k, a, b = self.nodes[n]
                if k == "in":
                    v[n] = words[c * self.words + a] >> b & 1
                elif k == "lut":
                    v[n] = a >> sum(v[i] << j for j, i in enumerate(b)) & 1
            res += [sum(v[b] << i for i, b in enumerate(o) if b is not None) for o in self.outs]
            q = {n: v[self.nodes[n][2][0]] for n in q}
        return res


class DoesNotFit(Exception):
    pass


class Mapping:
    """Netlist on the machine. Every flip-flop is a table that copies its input late in the emulated clock; whoever needs the output of the
    flip-flop reads that result before the copy is made again."""

    def __init__(self, net, size, seed, late_trigger=False):
        self.C, self.P, self.S = size
        self.net = net
        rng = self.rng = random.Random(seed)
        # cells: [table, inputs, (cluster, processor)]; an input is ("cell", number), ("old", cell of a flip-flop) or ("word", step)
        self.cells, name = [], {}
        nodes = net.nodes
        home = [rng.randrange(self.C) for _ in range(net.words)]
        for n, (k, a, b) in enumerate(nodes):
            if k == "in":
                name[n] = self.cell(2, [("word", a)], (home[a], b))
            elif k == "ff":
                name[n] = self.cell(2, [], None)
        ffs = [n for n, x in enumerate(nodes) if x[0] == "ff"]
        for n, (k, a, b) in enumerate(nodes):
            if k == "lut":
                name[n] = self.cell(a, [], None)
        ref = lambda i: ("old" if nodes[i][0] == "ff" else "cell", name[i])
        for n, (k, a, b) in enumerate(nodes):
            if k == "lut":
                self.cells[name[n]][1] = [ref(i) for i in b]
            elif k == "ff":
                d = ref(b[0])
                if d[0] == "old":
                    d = ("cell", self.cell(2, [d], None))
                self.cells[name[n]][1] = [d]
        self.state = {name[n]: nodes[n][1] for n in ffs}
        # places: often near a cell that is read
        for n, x in enumerate(self.cells):
            if x[2] is None:
                near = [self.cells[i[1]][2] for i in x[1] if i[0] != "word" and self.cells[i[1]][2]]
                r = rng.random()
                if near and r < .5:
                    x[2] = rng.choice(near)
                elif near and r < .97:
                    x[2] = (rng.choice(near)[0], rng.randrange(self.P))
                else:
                    x[2] = (rng.randrange(self.C), rng.randrange(self.P))
        self.groups = []
        for w, o in enumerate(net.outs):
            c = rng.randrange(self.C)
            self.groups.append([self.cell(2 if b is not None else 0, [ref(b)] if b is not None else [], (c, i)) for i, b in enumerate(o)])
        self.trig = None
        if net.trigger is not None:
            self.trig = self.cell(2, [ref(net.trigger)], (rng.randrange(self.C), 0))
        # two hops: a copy at the processor with the number of the source in the cluster of the reader
        relay = {}
        for n in range(len(self.cells)):
            x = self.cells[n]
            for j, i in enumerate(x[1]):
                if i[0] == "word":
                    continue
                (c0, p0), (c1, p1) = self.cells[i[1]][2], x[2]
                if c0 != c1 and p0 != p1:
                    if (i, c1) not in relay:
                        relay[i, c1] = self.cell(2, [i], (c1, p0))
                    x[1][j] = ("cell", relay[i, c1])
        self.schedule(late_trigger)

    def cell(self, table, inputs, place):
        self.cells.append([table, inputs, place])
        return len(self.cells) - 1

    def schedule(self, late_trigger):
        cells, nw = self.cells, self.net.words
        readers = [[] for _ in cells]
        for n, x in enumerate(cells):
            for i in x[1]:
                if i[0] != "word":
                    readers[i[1]].append(n)
        remote = [{cells[r][2] for r in readers[n]} - {cells[n][2]} for n in range(len(cells))]
        at = self.at = {}
        busy, recv = set(), {}                     # (place, step) that computes / receives
        for x in cells:
            for i in x[1]:
                if i[0] == "word":
                    assert (x[2], i[1]) not in recv
                    recv[x[2], i[1]] = (2, x[2][1])

        def ready(n):
            t = 0
            for k, i in cells[n][1]:
                if k == "word":
                    t = max(t, i + 6)
                elif k == "cell":
                    t = max(t, at[i] + (4 if cells[i][2] == cells[n][2] else 6))
            return t

        def free(n, t):
            return (cells[n][2], t) not in busy and all((q, t) not in recv for q in remote[n])

        def put(n, t):
            if t >= self.S:
                raise DoesNotFit
            c, p = cells[n][2]
            at[n] = t
            busy.add(((c, p), t))
            for q in remote[n]:
                recv[q, t] = (0, p) if q[0] == c else (1, c)

        grouped = {n for g in self.groups for n in g}
        comb = [n for n in range(len(cells)) if n not in self.state and n not in grouped and n != self.trig]
        height = {}
        def high(n):                               # length of the longest way to the end
            stack = [n]
            while stack:
                m = stack[-1]
                need = [r for r in readers[m] if r not in height and r not in self.state]
                if need:
                    stack += need
                else:
                    stack.pop()
                    height[m] = 1 + max([height[r] for r in readers[m] if r not in self.state], default=0)
            return height[n]
        for n in comb:
            high(n)
        left = {n: sum(i[0] == "cell" for i in cells[n][1]) for n in comb}
        todo = [n for n in comb if left[n] == 0]
        done = 0
        while todo:
            n = max(todo, key=lambda n: (height[n], -n))
            todo.remove(n)
            t = ready(n)
            while not free(n, t):
                t += 1
            put(n, t)
            done += 1
            for r in set(readers[n]):
                if r in left:
                    left[r] -= sum(i == ("cell", n) for i in cells[r][1])
                    if left[r] == 0:
                        todo.append(r)
        assert done == len(comb)
        self.sched = [0] * self.S
        for w in range(nw):
            self.sched[w] |= 128
        t = 0
        for g in self.groups:
            t = max([t + 1] + [ready(n) for n in g])
            while not all(free(n, t) for n in g):
                t += 1
            for n in g:
                put(n, t)
            self.sched[t] |= 64 | cells[g[0]][2][0]
        if self.trig is not None:
            t = ready(self.trig)
            while not free(self.trig, t) or t < self.S and self.sched[t] & 64:
                t += 1
            put(self.trig, t)
            self.sched[t] |= 32 | cells[self.trig][2][0]
        for n in self.state:
            t = ready(n)
            for r in readers[n]:
                t = max(t, at[r] - (3 if cells[r][2] == cells[n][2] else 5))
            while not free(n, t):
                t += 1
            put(n, t)
        self.LEN = max([15] + [at[n] + 6 for n in self.state] + [t for t in range(self.S) if self.sched[t]] + [at[n] for n in at])
        if self.trig is not None and not late_trigger:
            self.LEN = max(self.LEN, at[self.trig] + 8)
        if self.LEN >= self.S:
            raise DoesNotFit
        self.trigger_in_time = self.trig is None or at[self.trig] <= self.LEN - 8
        self.recv = recv
        self.remote = remote

    def instructions(self):
        """(cluster, processor, step, 60 bits)"""
        op, use = {}, {}
        for n, (table, inputs, place) in enumerate(self.cells):
            k = len(inputs)
            t = sum((table >> (i & (1 << k) - 1) & 1) << i for i in range(16))
            v = t
            for j in range(4):
                a = self.at[n]                     # a constant reads its own result; inputs that are not needed repeat the first one
                if k:
                    kind, i = inputs[j if j < k else 0]
                    a = 256 + i if kind == "word" else self.at[i] + (0 if self.cells[i][2] == place else 256)
                v |= a << 16 + 9 * j
            op[place, self.at[n]] = v
        for key in set(op) | set(self.recv):
            m, sel = self.recv.get(key, (3, 0))
            (c, p), t = key
            yield c, p, t, op.get(key, 0) | sel << 52 | m << 58

    def initial(self):
        """data words {address: value} that put the flip-flops in their first state"""
        rows = {}
        start = {n: 0 for n, x in enumerate(self.cells) if not x[1]}
        start.update(self.state)
        for n, v in start.items():
            c, p = self.cells[n][2]
            for m, (c, p) in [(0, (c, p))] + [(1, q) for q in self.remote[n]]:
                a = 3 << 20 | m << 14 | c << 9 | (p >> 5) << 8 | self.at[n]
                rows[a] = rows.get(a, 0) | v << (p & 31)
        return rows


def fit(net, size, seed, **k):
    for s in range(60):
        try:
            return Mapping(net, size, seed * 1000 + s, **k)
        except DoesNotFit:
            pass
    raise SystemExit("circuit does not fit")


# circuits: (netlist, function that gives the output words for the input words)
def crc_net(copies=1):
    """CRC-32 of Ethernet over one word per clock, bits in the order of zlib"""
    n = Netlist()
    for _ in range(copies):
        x, q = n.inp(), n.ffs(32, M32)
        mask = []                                  # which bits of (state ^ word) go into each bit of the next state
        s = [1 << i for i in range(32)]
        for _ in range(32):
            s = [(s[i + 1] if i < 31 else 0) ^ (s[0] if 0xEDB88320 >> i & 1 else 0) for i in range(32)]
        y = [n.lut(lambda a, b: a ^ b, a, b) for a, b in zip(x, q)]
        d = [n.xor([y[j] for j in range(32) if s[i] >> j & 1]) for i in range(32)]
        n.load(q, d)
        n.out([n.lut(lambda a: 1 - a, a) for a in d])

    def f(words):
        r = []
        crc = [0] * copies
        for i, w in enumerate(words):
            crc[i % copies] = zlib.crc32(w.to_bytes(4, "little"), crc[i % copies])
            r.append(crc[i % copies])
        return r
    return n, f


def mul_net(copies=1, w=16):
    n = Netlist()
    for _ in range(copies):
        x = n.inp()
        a, b = x[:w], x[16:16 + w]
        fs = lambda a, b, s, c: (a & b) ^ s ^ c
        fc = lambda a, b, s, c: (a & b) + s + c > 1
        zero = n.lut(lambda: 0)
        s, p, c = [zero] * w, [], [zero] * w
        for j in range(w):                         # carry-save rows, then one ripple adder
            t = [n.lut(fs, a[i], b[j], s[i], c[i]) for i in range(w)]
            c = [n.lut(fc, a[i], b[j], s[i], c[i]) for i in range(w)]
            p.append(t[0])
            s = t[1:] + [zero]
        h, _ = n.adder(s, c, zero)
        n.out(p + h)
    m = (1 << w) - 1
    return n, lambda words: [(x & m) * (x >> 16 & m) for x in words]


def cpu_net():
    """8 registers of 8 bits; one instruction per clock: op [2:0], rd [5:3], rs [8:6], immediate [16:9], use it [17]. Two output words:
    result, carry and zero flag; registers 0 to 3 before the instruction"""
    n = Netlist()
    x = n.inp()
    op, rd, rs, imm, ui = x[0:3], x[3:6], x[6:9], x[9:17], x[17]
    regs = [n.ffs(8, 17 * k) for k in range(8)]

    def pick(s, v):
        for b in s:
            v = [[n.mux(b, p, q) for p, q in zip(v[2 * i], v[2 * i + 1])] for i in range(len(v) // 2)]
        return v[0]
    a = pick(rd, regs)
    b = [n.mux(ui, p, q) for p, q in zip(pick(rs, regs), imm)]
    sub = n.lut(lambda p, q, r: p and not q and not r, *op)
    s, c = n.adder(a, [n.lut(lambda p, q: p ^ q, p, sub) for p in b], sub)
    zero = n.lut(lambda: 0)
    logic = lambda f: [n.lut(f, p, q) for p, q in zip(a, b)]
    r = pick(op, [s, s, logic(lambda p, q: p & q), logic(lambda p, q: p | q), logic(lambda p, q: p ^ q), b, [zero] + b[:7], b[1:] + [zero]])
    arith = n.lut(lambda p, q: not p and not q, op[1], op[2])
    z = n.lut(lambda *v: not any(v), *[n.lut(lambda *v: any(v), *r[i:i + 4]) for i in (0, 4)])
    for k in range(8):
        we = n.lut(lambda *v, k=k: v[0] + 2 * v[1] + 4 * v[2] == k, *rd)
        n.load(regs[k], [n.mux(we, p, q) for p, q in zip(regs[k], r)])
    n.out(r + [n.lut(lambda p, q: p & q, c, arith), z])
    n.out(sum(regs[:4], []))

    def f(words):
        g = [17 * k for k in range(8)]
        out = []
        for w in words:
            o, d = w & 7, w >> 3 & 7
            a, b = g[d], (w >> 9 & 255) if w >> 17 & 1 else g[w >> 6 & 7]
            v = [a + b, a + (255 - b) + 1, a & b, a | b, a ^ b, b, b << 1 & 255, b >> 1][o]
            y, c = v & 255, v >> 8
            out += [y | c << 8 | (y == 0) << 9, sum(g[i] << 8 * i for i in range(4))]
            g[d] = y
        return out
    return n, f


def count_net(bits, step_bits=4):
    """adds the low bits of each input word to a counter; trigger when it equals the upper half word"""
    n = Netlist()
    x, q = n.inp(), n.ffs(bits)
    d, c = [], None
    for i in range(bits):                          # sum with carry look-ahead over two bits at most
        a = x[i] if i < step_bits else n.lut(lambda: 0)
        d.append(n.lut(lambda a, b: a ^ b, a, q[i]) if c is None else n.lut(lambda a, b, c: a ^ b ^ c, a, q[i], c))
        c = n.lut(lambda a, b: a & b, a, q[i]) if c is None else n.lut(lambda a, b, c: a + b + c > 1, a, q[i], c)
    n.load(q, d)
    ne = [n.lut(lambda a, b, c, d: a == b and c == d, d[i], x[16 + i], d[i + 1], x[17 + i]) for i in range(0, bits, 2)]
    n.trigger = n.lut(lambda *v: all(v), *ne)
    n.out(q)
    return n


def trigger_net():
    """each bit of the input word xor the next one; trigger when the low 4 bits are ones; no flip-flops"""
    n = Netlist()
    x = n.inp()
    n.out([n.lut(lambda a, b: a ^ b, x[i], x[(i + 1) % 32]) for i in range(32)])
    n.trigger = n.lut(lambda *v: all(v), *x[:4])
    return n, lambda words: [w ^ (w >> 1 | (w & 1) << 31) for w in words]


def random_net(rng, words, outs, cells, ffs, depth):
    n = Netlist()
    level = {}
    for _ in range(words):
        for s in n.inp():
            level[s] = 0
    q = n.ffs(ffs, rng.getrandbits(max(ffs, 1)))
    for s in q:
        level[s] = 0
    for _ in range(cells):
        k = rng.randrange(1, 5)
        src = [s for s in level if level[s] < depth]
        i = rng.sample(src[-60:] if rng.random() < .5 else src, k)
        s = n.add("lut", rng.getrandbits(1 << k), i)
        level[s] = 1 + max(level[j] for j in i)
    n.load(q, [rng.choice(list(level)) for _ in q])
    for _ in range(outs):
        n.out([rng.choice(list(level)) if rng.random() < .9 else None for _ in range(32)])
    return n, n.evaluate


# ------------------------------------------------------------------------------------------------------------------------ random programs
def sched_random(C, L):
    return [(128 if t % 8 == 1 else 0) | (64 | (t >> 3) % C if t % 8 == 3 else 0) for t in range(L + 1)]


def run_random(size, L, seed, dseed, clocks, words, every=1):
    C, P, S = size
    f = np.zeros((9, C, P, L + 1), dtype=np.int64)  # table, 4 operands (bit 8: received), receive from, number
    x = seed
    for c in range(C):
        for p in range(P):
            for t in range(L + 1):
                r1 = x = xs(x)
                r2 = x = xs(x)
                f[0, c, p, t] = r1 & 0xFFFF
                mode = r1 >> 16 & 3
                f[5, c, p, t] = 3 if mode == 2 and t % 8 != 1 else mode
                f[6, c, p, t] = r1 >> 18 & 63
                for k in range(4):
                    rec = r1 >> 24 + k & 1
                    u = r2 >> 8 * k & 255
                    if k == 3 and r1 >> 28 == 0:
                        u %= S                     # may be a step that is not run: a constant
                    else:
                        u %= L + 1
                    if u <= L and u > t + L - (5 if rec else 3):
                        u = t                      # too close across the border
                    f[1 + k, c, p, t] = rec << 8 | u
    mem = np.zeros((2, C, P, S), dtype=np.int64)
    x = dseed
    for m in range(2):
        for c in range(C):
            for h in range(P // 32):
                for t in range(S):
                    x = xs(x)
                    mem[m, c, 32 * h:32 * h + 32, t] = [x >> i & 1 for i in range(32)]
    ci, pi = np.meshgrid(np.arange(C), np.arange(P), indexing="ij")
    words = list(words)
    out = []
    for _ in range(clocks):
        old = mem.copy()
        for t in range(L + 1):
            idx = 0
            for k in range(4):
                a = f[1 + k, :, :, t]
                m, u = a >> 8, a & 255
                new = u <= t - 4 - 2 * m
                idx = idx | np.where(new, mem[m, ci, pi, u], old[m, ci, pi, u]) << k
            res = f[0, :, :, t] >> idx & 1
            mode, sel = f[5, :, :, t], f[6, :, :, t]
            w = words.pop(0) if t % 8 == 1 else 0
            got = np.select([mode == 0, mode == 1, mode == 2], [res[ci, sel % P], res[sel % C, pi], w >> (sel & 31) & 1], old[1, :, :, t])
            mem[0, :, :, t] = res
            mem[1, :, :, t] = got
            if t % 8 == 3:
                out.append(sum(int(b) << i for i, b in enumerate(res[(t >> 3) % C, :32])))
    sig = 1
    for m in range(2):
        for c in range(C):
            for h in range(P // 32):
                b = (mem[m, c, 32 * h:32 * h + 32, :] << np.arange(32)[:, None]).sum(axis=0)
                for t in range(0, S, every):
                    sig = (xs(sig ^ int(b[t])) + 0x9E3779B9) & M32
    return out, sig


# -------------------------------------------------------------------------------------------------------------------------------- scripts
class Script:
    def __init__(self, tag, size, seed):
        self.tag, self.size, self.rng, self.lines = tag, size, random.Random(seed), []

    def op(self, code, a=0, d=0):
        assert 0 <= a < 1 << 28 and 0 <= d < 1 << 64
        self.lines.append(code << 92 | a << 64 | d)

    def write(self, a, d): self.op(WRITE, a, d)
    def read(self, a, d): self.op(READ, a, d)
    def mode(self, gap=0, stall=0, closed=0): self.op(MODE, closed << 16 | gap << 8 | stall)

    def setup(self, L, sched, limit):
        for t in range(L + 1):
            self.write(2 << 20 | t, sched[t])
        self.registers(L, sched, limit)

    def registers(self, L, sched, limit):
        self.write(1, L)
        self.write(2, limit)
        self.write(3, sum(bool(x & 64) for x in sched) << 16 | sum(bool(x & 128) for x in sched))

    def load(self, m):
        low = None
        for c, p, t, v in sorted(m.instructions(), key=lambda x: (x[3] & M32, x)):
            self.op(INS, (v & M32 == low) << 27 | c << 15 | p << 9 | t << 1, v)      # the lower half is sent only when it changes
            low = v & M32

    def initial(self, m):
        for a, v in sorted(m.initial().items()):
            self.write(a, v)

    def finish(self, status, begun):
        self.op(WAIT, 0, status)
        self.read(4, begun)
        self.op(DRAIN)

    def circuit(self, name, m, f, clocks, gap=0, stall=0, words=None, load=True):
        nw, no = m.net.words, len(m.net.outs)
        words = words or [self.rng.getrandbits(32) for _ in range(nw * clocks)]
        res = f(words)
        assert len(res) == no * clocks
        if load:
            self.load(m)
        self.setup(m.LEN, m.sched, clocks)
        self.initial(m)
        self.mode(gap, stall)
        for w in words:
            self.op(IN, 0, w)
        self.op(IDLE, 0 if gap or stall else min(600, len(words)) + 10)       # all input there: then the clocks follow without a pause
        self.op(SPACE, 0, 0)
        self.write(0, 1)
        for w in res:
            self.op(OUT, 0, w)
        self.finish(0, clocks)
        if not gap and not stall and clocks > 1 and len(words) <= 512 and no:
            self.op(SPACE, 1, (clocks - 1) * (m.LEN + 1) + max(t for t in range(m.S) if m.sched[t] & 64) - min(t for t in range(m.S) if m.sched[t] & 64))
        print("%s %-14s %5d cells, %5d instructions, LEN %3d, %3d emulated clocks, gap %d%%, stall %d%%"
              % (self.tag, name, len(m.cells), sum(1 for _ in m.instructions()), m.LEN, clocks, gap, stall))

    def program(self, L, clocks, gap=0, stall=0, every=0):
        C, P, S = self.size
        seed, dseed = self.rng.getrandbits(32) | 1, self.rng.getrandbits(32) | 1
        sched = sched_random(C, L)
        words = [self.rng.getrandbits(32) for _ in range(clocks * sum(bool(x & 128) for x in sched))]
        out, sig = run_random(self.size, L, seed, dseed, clocks, words, every or (5 if C * P * S > 100000 else 1))
        self.op(PROG, L, seed)
        self.op(INIT, 0, dseed)
        self.setup(L, sched, clocks)
        self.mode(gap, stall)
        for w in words:
            self.op(IN, 0, w)
        self.write(0, 1)
        for w in out:
            self.op(OUT, 0, w)
        self.finish(0, clocks)
        self.op(SIG, every, sig)                   # 0: every step, or every fifth at the default size
        print("%s random program LEN %3d, %d emulated clocks, gap %d%%, stall %d%%" % (self.tag, L, clocks, gap, stall))

    # (emulated clock of the trigger, limit, further input words); the last run has no trigger
    TRIGGERS = ((0, 0, 0), (1, 0, 0), (5, 0, 0), (5, 6, 0), (5, 30, 0), (4, 5, 0), (0, 0, 3), (3, 0, 3), (5, 30, 3), (2, 0, 0), (None, 4, 0))

    def trigger(self, late, bits, cases=TRIGGERS):
        net = count_net(bits)
        m = fit(net, self.size, 7 + late, late_trigger=late)
        assert m.trigger_in_time != late
        self.load(m)
        # more: input words for further emulated clocks are there, only the trigger keeps them from starting. The last run has no trigger
        for hit, limit, more in cases:
            words, q, out = [], 0, []
            n = limit if hit is None else hit + 1 if not late or limit == hit + 1 else hit + 2
            for c in range(n):
                a = self.rng.randrange(1, 16)
                out.append(q)
                q = q + a & (1 << bits) - 1
                words.append((q if c == hit else q ^ 1) << 16 | a)
            self.setup(m.LEN, m.sched, limit)
            self.initial(m)
            self.mode()
            for w in words:
                self.op(IN, 0, w)
            for _ in range(more):
                self.op(IN, 0, self.rng.getrandbits(32))
            self.op(IDLE, len(words) + more + 10)
            self.write(0, 1)
            for w in out:
                self.op(OUT, 0, w)
            self.finish(0 if hit is None else 2, n)
            if more:                               # these words are still in the FIFO
                self.op(RESET, 0, 0)
        print("%s trigger in step %d, LEN %d, late %d" % (self.tag, m.at[m.trig], m.LEN, late))
        return m

    def fifo_limits(self, m, f):
        """m has one input and one output word: output closed until the places are used up; then more input words than the FIFO holds
        while the machine stands"""
        assert m.net.words == len(m.net.outs) == 1
        n = 700
        self.load(m)
        for full_input in (0, 1):
            words = [self.rng.getrandbits(32) for _ in range(n)]
            self.setup(m.LEN, m.sched, n)
            self.initial(m)
            self.mode(closed=1 - full_input)
            for w in words:
                self.op(IN, 0, w)
            self.op(IDLE, 1200)
            if full_input:
                self.op(PORTS, 512, 0)             # words taken, {out_valid, in_ready}
            self.write(0, 1)
            for w in f(words):
                self.op(OUT, 0, w)
            if not full_input:
                self.op(IDLE, 520 * (m.LEN + 1))
                self.read(0, 1)
                self.read(4, 512)
                self.op(PORTS, 700, 3)
                self.mode()
            self.finish(0, n)

    def control(self, L):
        """machine without input and output: start, stop, count, accesses while it runs"""
        go = lambda m: 2 + L + (m - 1) * (L + 1)   # clock of the m-th further start of an emulated clock, start command in clock 0
        begun = lambda k: 1 + sum(go(m) <= k for m in range(1, 40))
        none = [0] * (L + 1)
        # the instructions left in the machine receive input words although none is taken: every place of the input FIFO is written first
        self.mode()
        for _ in range(512):
            self.op(IN, 0, self.rng.getrandbits(32))
        self.op(IDLE, 530)
        self.op(RESET, 0, 0)
        self.op(INIT, 0, self.rng.getrandbits(32) | 1)
        self.setup(L, none, 0)
        for k in [1, 2, 5] + [go(m) + d for m in (1, 2, 5) for d in (-1, 0, 1)]:
            self.write(0, 1)
            self.op(IDLE, k - 1)
            self.write(0, 2)
            self.finish(0, begun(k))
        self.write(0, 3)                           # start and stop in one access
        self.finish(0, 0)
        for k in [go(m) + d for m in (1, 2, 3) for d in (0, 1, 2)]:
            self.write(0, 1)
            self.op(IDLE, k - 1)
            self.read(4, begun(k - 1))
            self.write(0, 1)                       # the machine runs already
            self.write(0, 2)
            self.finish(0, begun(k + 2))
        for limit in (1, 2, 9):
            self.write(2, limit)
            self.write(0, 1)
            self.finish(0, limit)
        for limit in (1 << 9 | 1, 1 << 16 | 1, 1 << 31 | 1):      # all bits of the limit count
            self.write(2, limit)
            self.read(2, limit)
            self.write(0, 1)
            self.op(IDLE, go(3) - 1)
            self.write(0, 2)
            self.finish(0, begun(go(3)))
        for v in (0x01FF0000, 0x000001FF, 0x015500AA):
            self.write(3, v)
            self.read(3, v & 0x01FF01FF)
        self.write(3, 0)
        # registers and memories are closed while it runs
        a = self.rng.getrandbits(32)
        rows = [3 << 20 | self.rng.randrange(2) << 14 | self.rng.randrange(self.size[0]) << 9 | self.rng.randrange(self.size[2] - L - 1) + L + 1
                for _ in range(6)] if self.size[2] > L + 1 else []
        for i, r in enumerate(rows):
            self.write(r, a ^ i * 0x01010101)
        self.write(2, 0)
        self.write(0, 1)
        self.op(IDLE, 7)
        for r in rows:
            self.write(r, 0)
            self.read(r, 0)
        self.write(1, 20)
        self.write(2, 1)
        self.write(3, 0x01000100)
        self.read(0, 1)
        self.write(0, 2)
        self.op(WAIT, 0, 0)
        for r, v in ((0, 0), (1, L), (2, 0), (3, 0), (5, 0), (6, 0), (7, 0), (1 << 20, 0), (2 << 20, 0)):
            self.read(r, v)
        last = {}
        for i, r in enumerate(rows):
            last[r] = a ^ i * 0x01010101
        for r in rows:
            self.read(r, last[r])
        if not rows:
            return
        # accesses next to a start: before it they count, from the next clock on they do not
        r = rows[0]
        v = self.rng.getrandbits(32)
        for w in ((r, ~v & M32), (1, 20), (2, 7), (3, 0x01000100)):
            self.write(2, 1)
            self.write(r, v)
            self.read(r, v)
            self.write(0, 1)
            self.write(*w)
            self.read(r, 0)
            self.finish(0, 1)
            for x in ((r, v), (1, L), (2, 1), (3, 0)):
                self.read(*x)
        # and next to the end: writes count from the clock in which the state is read as stopped
        end = L + 11                               # clock of the first such access, start command in clock 0
        for k in range(end - 4, end + 3):
            self.write(r, v)
            self.write(0, 1)
            self.op(IDLE, k - 1)
            self.read(0, int(k < end))
            v = ~v & M32 if k + 1 >= end else v
            self.write(r, v if k + 1 >= end else ~v & M32)
            self.read(r, v if k + 2 >= end else 0)
            self.finish(0, 1)
            self.read(r, v)
        self.write(2, 0)

    def every_step(self, n):
        """an input and an output word in every step: processor p of the last cluster receives bit p and passes it on 6 steps later, across the
        border of two emulated clocks too. The output is the input, 6 words late"""
        C, P, S = self.size
        self.op(INIT, 0, self.rng.getrandbits(32) | 1)
        for t in range(S):
            for p in range(32):
                self.op(INS, (p > 0) << 27 | C - 1 << 15 | p << 9 | t << 1, 2 << 58 | p << 52 | (256 | (t - 6) % S) << 16 | 0xAAAA)
        sched = [128 | 64 | C - 1] * S
        for gap, stall in ((0, 0), (20, 0), (0, 20)):
            self.setup(S - 1, sched, n)
            first = [self.rng.getrandbits(32) for _ in range(6)]
            for i, w in enumerate(first):
                self.write(3 << 20 | 1 << 14 | C - 1 << 9 | S - 6 + i, w)
            words = [self.rng.getrandbits(32) for _ in range(n * S)]
            self.mode(gap, stall)
            for w in words:
                self.op(IN, 0, w)
            self.op(IDLE, 600)
            self.op(SPACE, 0, 0)
            self.write(0, 1)
            for w in (first + words)[:n * S]:
                self.op(OUT, 0, w)
            self.finish(0, n)
            if not gap and not stall:
                self.op(SPACE, 1, n * S - 1)
        print("%s %d words in and out per emulated clock" % (self.tag, S))

    def closed_program(self, m, f):
        """writes to the instructions and the schedule while a circuit runs must not disturb it"""
        n = 12
        words = [self.rng.getrandbits(32) for _ in range(n * m.net.words)]
        self.setup(m.LEN, m.sched, n)
        self.initial(m)
        self.mode()
        for w in words:
            self.op(IN, 0, w)
        self.op(IDLE, len(words) + 5)
        self.write(0, 1)
        for w in f(words):
            self.op(OUT, 0, w)
        self.op(IDLE, 3)
        for c, p, t, v in list(m.instructions())[:60]:
            self.op(INS, c << 15 | p << 9 | t << 1, v ^ 0xFFFF)
        for t in range(m.LEN + 1):
            self.write(2 << 20 | t, 0)
        for a in m.initial():
            self.write(a, self.rng.getrandbits(32))
        self.finish(0, n)

    def resets(self, m, f, offsets):
        """m has no flip-flops. A reset at each offset of a run, then at once a checked run, for which only registers are written"""
        nw = m.net.words
        self.load(m)
        self.setup(m.LEN, m.sched, 0)
        for k, off in enumerate(offsets):
            self.mode(closed=k % 3 == 2)
            words = [self.rng.getrandbits(32) for _ in range(nw * (5 + 3 * (k % 3 == 1)))]
            for w in words:
                self.op(IN, 0, w)
            for w in f(words):                     # those that come before the reset are compared
                self.op(OUT, 0, w)
            if k % 2:
                self.op(IDLE, nw * 8)
            self.write(0, 1 + 2 * (k % 7 == 5))
            if k % 5 == 4:
                self.read(0, 1)                    # its answer may be cut off
            self.op(RESET, off, k % 2)             # odd: a start is offered in the clock of the reset
            if k % 4 == 0:
                for r, v in ((0, 0), (1, m.S - 1), (2, 0), (3, 0), (4, 0)):
                    self.read(r, v)
            self.mode()
            self.registers(m.LEN, m.sched, 3)
            words = [self.rng.getrandbits(32) for _ in range(3 * nw)]
            for w in words:
                self.op(IN, 0, w)
            self.write(0, 1)
            for w in f(words):
                self.op(OUT, 0, w)
            self.finish(0, 3)
        print("%s %d resets, LEN %d" % (self.tag, len(offsets), m.LEN))

    def open_resets(self, m, f):
        """m as in resets, loaded. Resets while answers of the host port are on their way (none may come), and with a full output FIFO"""
        self.setup(m.LEN, m.sched, 0)
        self.mode()
        for a, v in ((1, m.S - 1), (3 << 20, None)):
            for off in range(12):
                if v is None:
                    self.write(a, M32)
                    self.read(a, M32)
                else:
                    self.read(a, v)
                self.op(RESET, off, 0)
                self.op(IDLE, 12)
        nw = m.net.words
        for n in (520, 3):                         # the second run is checked: all 512 places are free again
            words = [self.rng.getrandbits(32) for _ in range(n * nw)]
            self.registers(m.LEN, m.sched, n)
            self.mode(closed=n > 512)
            for w in words:
                self.op(IN, 0, w)
            self.write(0, 1)
            for w in f(words):
                self.op(OUT, 0, w)
            if n > 512:
                self.op(IDLE, 515 * (m.LEN + 1) + 2 * nw * n)
                self.read(4, 512)                  # it waits for a place
                self.op(IDLE, 10)
                self.op(RESET, 0, 0)
            else:
                self.finish(0, n)

    def quick_resets(self, offsets, look=False):
        """resets of a machine whose trigger is on its way, the next start two clocks later: LEN and the limit are those of the reset"""
        net, f = trigger_net()
        m = fit(net, self.size, 3)
        m.LEN = m.S - 1
        assert m.at[m.trig] <= m.LEN - 8
        self.load(m)
        self.setup(m.LEN, m.sched, 0)
        self.mode()
        io = 1 << 16 | 1
        for k, off in enumerate(offsets):
            self.write(3, io)
            words = [self.rng.getrandbits(32) & ~1 | (15 if i == k % 3 else 0) for i in range(5)]
            for w in words:
                self.op(IN, 0, w)
            for w in f(words):
                self.op(OUT, 0, w)
            self.op(IDLE, 10)
            self.write(0, 1)
            self.op(RESET, off, 0)
            if look:                               # nothing is left of the trigger
                self.read(0, 0)
                self.read(4, 0)
            self.write(3, io)
            words = [self.rng.getrandbits(32) & ~1 for _ in range(3)]
            for w in words:
                self.op(IN, 0, w)
            self.write(0, 1)
            for w in f(words):
                self.op(OUT, 0, w)
            self.op(IDLE, 5 * (m.LEN + 1))
            self.write(0, 2)                       # it has been waiting for input
            self.finish(0, 3)
        print("%s %d resets with a trigger, step %d" % (self.tag, len(offsets), m.at[m.trig]))

    def save(self, prefix="script"):
        self.op(END, 0, len(self.lines))
        with open("%s_%s.hex" % (prefix, self.tag), "w") as h:
            h.write("%x\n" % len(self.lines) + "".join("%x\n" % x for x in self.lines))
        print("%s %s: %d lines" % (prefix, self.tag, len(self.lines)))


def quick(which):
    """scripts of the ordinary run: every kind of test of main() with fewer circuits, emulated clocks and reset offsets"""
    if "a" in which:
        s = Script("a", (2, 32, 32), 1)
        s.program(31, 3)
        s.program(16, 3, 30, 40)
        net, f = random_net(s.rng, 1, 1, 12, 4, 1)
        s.fifo_limits(fit(net, s.size, 0), f)
        net, f = random_net(s.rng, 1, 1, 40, 12, 1)
        s.circuit("random", fit(net, s.size, 0), f, 10)
        net, f = random_net(s.rng, 2, 1, 40, 0, 1)
        m = fit(net, s.size, 5)
        s.circuit("random", m, f, 10, 30, 20)
        s.resets(m, f, list(range(1, 150, 7)))
        s.open_resets(m, f)
        s.quick_resets(list(range(1, 115, 16)))
        s.quick_resets(list(range(5, 115, 8)), True)
        s.control(15)
        s.save("quick")
    if "b" in which:
        s = Script("b", (4, 64, 64), 2)
        s.program(63, 2)
        net, f = random_net(s.rng, 2, 2, 100, 30, 2)
        m = fit(net, s.size, 1)
        s.circuit("random", m, f, 6, 30, 0)
        s.closed_program(m, f)
        for late in (0, 1):
            s.trigger(late, 4, ((1, 0, 0), (2, 3, 0), (0, 0, 3), (None, 3, 0)))
        s.save("quick")
    if "c" in which:                               # the processor has flip-flops, a multiplexer tree and an adder; its paths are long
        s = Script("c", (8, 32, 256), 3)
        net, f = cpu_net()
        s.circuit("processor", fit(net, s.size, 1), f, 8)
        s.every_step(2)
        s.save("quick")
    if "d" in which:                               # default size: all processors and steps, then a small circuit through the port
        s = Script("d", (32, 64, 256), 4)
        s.program(255, 2, every=129)
        net, f = random_net(s.rng, 1, 1, 60, 16, 1)
        s.circuit("random", fit(net, s.size, 1), f, 5)
        s.save("quick")


def main():
    which = sys.argv[1:] or ["a", "b", "c", "d"]
    quick(which)
    if "a" in which:                               # every parameter at its minimum
        s = Script("a", (2, 32, 32), 1)
        for L, n, g, w in ((31, 4, 0, 0), (15, 6, 0, 0), (31, 6, 40, 30), (16, 5, 0, 60), (30, 3, 70, 0)):
            s.program(L, n, g, w)
        for i in range(6):
            net, f = random_net(s.rng, 1 + i % 2, 1, 40, 0 if i == 5 else 12, 1)
            m = fit(net, s.size, i)
            if i == 0:
                s.fifo_limits(m, f)
            s.circuit("random %d" % i, m, f, 20, 30 * (i % 3), 20 * (i // 2))
            s.circuit("random %d" % i, m, f, 20, load=False)
        s.resets(m, f, list(range(1, 150)))
        s.open_resets(m, f)
        s.quick_resets(list(range(1, 115)))
        s.quick_resets(list(range(1, 115)), True)
        s.control(15)
        s.control(24)
        s.save()
    if "b" in which:
        s = Script("b", (4, 64, 64), 2)
        for L, n, g, w in ((63, 3, 0, 0), (40, 3, 30, 50), (15, 5, 0, 0)):
            s.program(L, n, g, w)
        for i in range(5):
            net, f = random_net(s.rng, 1 + i % 3, 1 + i % 2, 150, 40, 3)
            m = fit(net, s.size, i)
            s.circuit("random %d" % i, m, f, 15, 30 * (i % 2), 0)
        s.closed_program(m, f)
        for late in (0, 1):
            s.trigger(late, 4)
        s.control(37)
        s.save()
    if "c" in which:                               # many steps, circuits with long paths
        s = Script("c", (8, 32, 256), 3)
        for L, n, g, w in ((255, 3, 0, 0), (100, 2, 40, 40)):
            s.program(L, n, g, w)
        for name, (net, f) in (("multiplier", mul_net()), ("processor", cpu_net()), ("crc32", crc_net())):
            m = fit(net, s.size, 1)
            s.circuit(name, m, f, 40)
            s.circuit(name, m, f, 12, 40, 40, load=False)
        for i in range(2):
            net, f = random_net(s.rng, 2, 3, 900, 200, 10)
            s.circuit("random %d" % i, fit(net, s.size, i), f, 12)
        s.trigger(0, 8)
        s.every_step(4)
        s.save()
    if "d" in which:                               # default size
        s = Script("d", (32, 64, 256), 4)
        s.program(255, 2)
        net, f = mul_net(4, 12)
        s.circuit("4 multipliers", fit(net, s.size, 1), f, 4)
        net, f = crc_net(4)
        s.circuit("4 crc32", fit(net, s.size, 1), f, 6)
        s.save()


if __name__ == "__main__":
    main()
