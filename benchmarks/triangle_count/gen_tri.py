#!/usr/bin/env python3
"""gen_tri.py: graphs and expected results for tb_triangle_count.sv (small.hex, single.hex, medium.hex, reset.hex, default.hex, long.hex,
short_default.hex).

A file is a list of 32-bit words. Per graph: 1, mode, clock limit (0: none), vertices, edges, error bits, triangles, the number of
triangles below each vertex (only without an error), number of beats, beats. A beat is {repeat - 1 (24 bits), end, last, n} followed by two
words with four 16-bit numbers. At the end the word 2 and the number of graphs.
mode: bits 1:0 load (0 full speed, 1 random gaps), bits 3:2 results (0 always taken, 1 random, 2 mostly blocked).

The expected numbers come from Python sets: the triangles below u are the pairs v, w of larger neighbours of u that are neighbours."""

import random
import sys


class File:
    def __init__(self, seed, idw, bw, kb):
        self.r = random.Random(seed)
        self.maxv, self.blocks, self.lmax = (1 << idw) - 1, 1 << bw, 8 << kb
        self.out, self.graphs, self.steps = [], 0, 0

    def graph(self, n, edges, mode=0, limit=False, upper=0.0, split=0.0, lists=None):
        """edges: set of (u, v) with u < v. upper: share of the smaller neighbours left out. split: chance of a beat that is not full.
        lists: neighbour lists instead of edges, for faulty input"""
        r = self.r
        if lists is None:
            adj = [set() for _ in range(n)]
            for u, v in edges:
                adj[u].add(v)
                if r.random() >= upper:
                    adj[v].add(u)
            lists = [sorted(a) for a in adj]
        n = len(lists)
        big = [set(w for w in a if w > u) for u, a in enumerate(lists)]
        err = 0
        err |= any(a[i] <= a[i - 1] for a in lists for i in range(1, len(a))) or any(u in a for u, a in enumerate(lists))
        err |= any(sum(w > u for w in a) > self.lmax for u, a in enumerate(lists)) << 1
        err |= (sum((sum(w > u for w in a) + 7) // 8 for u, a in enumerate(lists)) > self.blocks) << 2
        err |= (n > self.maxv) << 3
        err |= any(w >= min(n, self.maxv + 1) for a in lists for w in a) << 4
        count = [] if err else [sum(len(b & big[v]) for v in b) for b in big]
        edges = sum(w > u for u, a in enumerate(lists) for w in a)
        beats = []
        for u, a in enumerate(lists):
            i = 0
            while True:
                k = min(4, len(a) - i)
                if r.random() < split:
                    k = r.randrange(k + 1)
                last = i + k == len(a) and r.random() >= split
                ids = a[i:i + k] + [0] * (4 - k)
                end = last and u == n - 1
                if last and len(a) == 0 and not end and beats and beats[-1][0] & 0xff == 8 and beats[-1][0] >> 8 < 1000:
                    beats[-1][0] += 256
                else:
                    beats.append([end << 4 | last << 3 | k, ids[1] << 16 | ids[0], ids[3] << 16 | ids[2]])
                i += k
                if last:
                    break
        self.out += [1, mode, clocks(big) if limit and err == 0 and mode < 4 else 0, n, edges, err, sum(count)] + count + [len(beats)] + [w for b in beats for w in b]
        self.graphs += 1
        return big

    def write(self, name):
        self.out += [2, self.graphs]
        with open(name, "w") as f:
            f.write("".join("%x\n" % w for w in self.out))
        print("%s: %d graphs, %d words" % (name, self.graphs, len(self.out)))


def clocks(big):
    """clocks one engine needs: one per pair of blocks it compares, up to 5 for blocks of N(v) that were on their way when N(u) ended,
    18 per vertex to start and to finish, 7 where there is nothing to look up"""
    total = 24
    for b in big:
        a = sorted(b)
        total += 18 if len(b) > 1 else 7
        for i, v in enumerate(a[:-1]):
            c = sorted(big[v])
            x, y = i // 8, 0
            while x * 8 < len(a) and y * 8 < len(c):
                total += 1
                ax, cy = a[min(x * 8 + 7, len(a) - 1)], c[min(y * 8 + 7, len(c) - 1)]
                x, y = x + (ax <= cy), y + (cy <= ax)
            total += min(5, max(0, (len(c) + 7) // 8 - y))
    return total


def rand_graph(r, n, p):
    return {(u, v) for u in range(n) for v in range(u + 1, n) if r.random() < p}


def power_graph(r, n, m):
    """edges that prefer few vertices, vertices numbered by ascending degree"""
    e = set()
    while len(e) < m:
        u, v = int(n * r.random() ** 2.5), r.randrange(n)
        if u != v:
            e.add((min(u, v), max(u, v)))
    deg = [0] * n
    for u, v in e:
        deg[u] += 1
        deg[v] += 1
    order = sorted(range(n), key=lambda x: (deg[x], x))
    pos = [0] * n
    for i, x in enumerate(order):
        pos[x] = i
    return {(min(pos[u], pos[v]), max(pos[u], pos[v])) for u, v in e}


def full(n):
    return {(u, v) for u in range(n) for v in range(u + 1, n)}


def star_pair(f, mode):
    """a long list against short ones, blocks that are exactly full, lists that end together or far apart"""
    r = f.r
    n = min(f.maxv, 8 * f.lmax, 2 * f.lmax + 40)
    e = {(0, v) for v in r.sample(range(1, n), f.lmax)}
    near = sorted(v for _, v in e)
    for v in near[:3] + near[-3:] + r.sample(near, 4):
        for w in [near[-1]] + r.sample(range(1, n), r.choice([7, 8, 9])):
            if w != v:
                e.add((min(v, w), max(v, w)))
    deg = {}
    for u, _ in e:
        deg[u] = deg.get(u, 0) + 1
    if max(deg.values()) <= f.lmax:
        f.graph(n, e, mode)


def faults(f):
    """every error alone and in the last vertex, limits met exactly, each followed by a correct graph"""
    r = f.r
    ok = lambda: f.graph(12, rand_graph(r, 12, 0.5), r.randrange(2))
    base = lambda n: [[] for _ in range(n)]
    for at in (0, 1, 4, 9):
        for bad in ([at + 1, at + 1], [at + 2, at + 1], [at], [at, at + 1], [at + 1, at + 2, at + 3, at + 4, at + 4], [at + 1, at + 2, at + 3, at + 5, at + 4]):
            a = base(16)
            a[at] = bad
            f.graph(16, None, r.randrange(2), lists=a, split=r.choice([0, 0.5]))
            ok()
    for at in (3, 15):                                                   # among the smaller neighbours
        for bad in ([1, 1], [2, 1], [0, 0]):
            a = base(16)
            a[at] = bad
            f.graph(16, None, 0, lists=a)
            ok()
    for n in (1, 2, 5, 17):                                              # a neighbour that does not exist: the first one behind, the padding value
        for w in (n, f.maxv):
            for at in (0, n - 1):
                a = base(n)
                a[at] = [w]
                f.graph(n, None, 0, lists=a)
                ok()
    f.graph(6, None, lists=[[], [0], [0, 1], [], [], [3]])               # list of the smaller neighbours only: no edge
    if f.lmax + 3 < f.maxv:
        for k in (0, 1):                                                 # list limit
            for at in (0, 1):
                a = base(f.lmax + 3)
                a[at] = list(range(at + 1, at + 1 + f.lmax + k))
                f.graph(len(a), None, 0, lists=a)
                ok()
    a = base(2 * f.maxv + 5)                                             # so many vertices that a counter of IDW + 1 bits comes round
    a[0] = [1, 2, f.maxv // 2]
    f.graph(len(a), None, 0, lists=a)
    ok()
    for k in (0, 1, 2):                                                  # vertex limit
        a = base(f.maxv + k)
        a[0] = [1, 2]
        a[1] = [2, f.maxv - 1]
        f.graph(len(a), None, k % 2, lists=a)
        ok()


def capacity(f, r):
    """all blocks used, and one more"""
    n = f.maxv
    for more in (0, 1):
        for style in (0, 1):
            left, a = f.blocks + more, [[] for _ in range(n)]
            for u in range(n - 1):
                room = (n - 1 - u) // 8 if style else min(1, n - 1 - u)
                k = min(left, room, f.lmax // 8)
                if style and u % 3 == 0:
                    k = min(k, 2)
                a[u] = sorted(r.sample(range(u + 1, n), min(8 * k - (r.randrange(8) if style == 0 and k else 0), n - 1 - u)))
                left -= (len(a[u]) + 7) // 8
            if left == 0:
                f.graph(n, None, 2 * more, lists=a)


def rest_block(f):
    """the last list needs two blocks with its last beat (a dropped neighbour in front shifts the packing); the second one is the last
    free block, or one too many. Then the same as the last list of the graph, where the numbers cannot be vertices"""
    n = f.maxv
    for more in (0, 1):
        for size in (9, 10, 11):
            m, left, a = n - 1 - size, f.blocks + more - 2, [[] for _ in range(n)]
            for u in range(m):
                k = min(f.lmax // 8, left, (n - 1 - u) // 8)
                a[u] = list(range(u + 1, u + 1 + 8 * k))
                left -= k
            assert left == 0
            a[m] = [0] + list(range(m + 1, n))
            for lists in (a, a[:m + 1]):
                f.graph(len(lists), None, 0, lists=lists)
                f.graph(5, full(5))


def main():
    which = sys.argv[1:] or ["small", "single", "medium", "reset", "default", "long", "short_default"]
    if "small" in which:                                                 # 4 engines, 4 banks, 127 vertices, 64 blocks, lists up to 32
        f = File(1, 7, 6, 2)
        r = f.r
        for n in range(1, 9):
            f.graph(n, full(n))
            f.graph(n, set())
        f.graph(16, full(16))
        f.graph(18, full(18), 5)
        faults(f)
        capacity(f, r)
        rest_block(f)
        for k in range(300):
            n = r.choice([2, 5, 9, 14, 20, 30])
            e = rand_graph(r, n, r.choice([0.1, 0.3, 0.6, 0.9]) if n < 16 else 0.25)
            f.graph(n, e, r.choice([0, 0, 1, 4, 5, 8, 9]), upper=r.choice([0, 0, 1, 0.5]), split=r.choice([0, 0, 0.3, 0.6]))
        for k in range(12):
            star_pair(f, r.choice([0, 1, 4]))
        f.write("small.hex")
    if "single" in which:                                                # one engine, two banks, 63 vertices, 32 blocks, lists up to 16
        f = File(2, 6, 5, 1)
        r = f.r
        for k in range(120):
            n = r.choice([3, 8, 15])
            f.graph(n, rand_graph(r, n, r.choice([0.3, 0.6, 1.0])), r.choice([0, 1, 4, 9]), split=r.choice([0, 0.3]), limit=True)
        for k in range(4):                                               # many short lists behind one long one, then long lists
            e = {(0, v) for v in range(1, 17)} | {(v, w) for v in range(1, 17) for w in r.sample(range(17, 40), 1 + 5 * k)}
            f.graph(40, e, limit=True)
        f.graph(17, full(17), limit=True)
        faults(f)
        capacity(f, r)
        f.write("single.hex")
    if "medium" in which:                                                # 16 engines on 4 banks, 1023 vertices, 1024 blocks, lists up to 128
        f = File(3, 10, 10, 4)
        r = f.r
        f.graph(100, full(100))
        for k in range(8):
            n = r.choice([60, 150, 300, 500])
            f.graph(n, power_graph(r, n, 6 * n), r.choice([0, 0, 1, 4]))
        for k in range(6):
            star_pair(f, 0)
        capacity(f, r)
        f.write("medium.hex")
    if "reset" in which:                                                 # 4 engines, 4 banks
        f = File(4, 7, 6, 2)
        r = f.r
        e = rand_graph(r, 14, 0.6) | {(0, k) for k in range(1, 30)} | {(3, k) for k in range(15, 40)}
        f.graph(40, e)
        a = [[] for _ in range(20)]                                      # several errors, rest blocks with and without numbers behind them
        a[0], a[1], a[2], a[5], a[18] = list(range(1, 36)), [0] + list(range(2, 13)), [5, 4], [5], [17, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29]
        f.graph(20, None, lists=a)
        for k in range(8):
            n = r.choice([6, 10, 14])
            f.graph(n, rand_graph(r, n, 0.7))
        f.write("reset.hex")
    if "long" in which:                                                  # one engine, two banks, 255 vertices, 256 blocks, lists up to 128; clock limits
        f = File(6, 8, 8, 4)
        r = f.r
        f.graph(60, full(60), limit=True)                                # lists that end together
        e = {(0, v) for v in range(1, 129)}                              # a long list, entered at each of its blocks
        for v in range(1, 128):
            e |= {(v, w) for w in r.sample(range(v + 1, 130), min(4, 129 - v))}
        f.graph(130, e, limit=True)
        e = {(u, 100 + k) for u in range(100) for k in range(3)}         # short lists that meet long ones: most of these is not needed
        e |= {(100 + k, w) for k in range(3) for w in range(103, 228)} | {(100, 101), (101, 102), (100, 102)}
        f.graph(228, e, limit=True)
        e = {(0, v) for v in range(1, 129)} | {(v, v + k) for v in range(1, 128) for k in (1, 2)}
        f.graph(130, e, limit=True)                                      # the same with lists that end in the block where they begin
        for k in range(6):
            n = r.choice([40, 80, 120])
            f.graph(n, rand_graph(r, n, 14 / n), limit=True)
        f.write("long.hex")
    if "short_default" in which:                                         # the default size, small enough for the default run
        f = File(7, 14, 14, 6)
        f.graph(40, full(40))
        f.graph(200, power_graph(f.r, 200, 1200))
        f.write("short_default.hex")
    if "default" in which:
        f = File(5, 14, 14, 6)
        r = f.r
        f.graph(1400, power_graph(r, 1400, 16000))
        e = {(0, v) for v in r.sample(range(1, 16383), 510)} | {(0, 1), (0, 16382)}
        near = sorted(v for _, v in e)
        for u in range(16200, 16382):
            for v in range(u + 1, 16383):
                if r.random() < 0.1:
                    e.add((u, v))
        for v in near[:6] + r.sample(near, 20):
            e |= {(min(v, w), max(v, w)) for w in r.sample(near, 24) + [r.randrange(16383)] if w != v}
        while sum(u == 0 for u, _ in e) < 512:
            e.add((0, r.randrange(1, 16383)))
        f.graph(16383, e)
        f.graph(40, full(40))
        f.write("default.hex")


if __name__ == "__main__":
    main()
