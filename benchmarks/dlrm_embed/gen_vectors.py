#!/usr/bin/env python3
"""Reference model and test programs for tb_dlrm_embed.sv.

usage: gen_vectors.py            writes small.hex, narrow.hex and full.hex

The model computes a query straight from the definition (sum of table rows, matrix products, a
dictionary of all vector pairs) with exact integers. Each file is a list of 32-bit words:
  1 sel n, then n x (addr, data)            configuration writes
  2 model n, then n x (table << 16 | row)   embedding rows to load; contents: row_words()
  3 flags nq nb, then nb x (ctl, lo, hi)    queries; ctl = sparse | last << 1 | table << 4 | count << 8
    then nq x expected values: NT pooled vectors, v0, NV dot words, hidden outputs of the bottom
    and both top layers (all packed bytes, padded to words), {logit, probability}
  0                                         end
flags = gap mode | stall% << 8 | repeat after resets << 16; stall 255 = 4 of every 1024 clocks ready
"""
import numpy as np

M = 0xffffffff
def mix(h):
    h ^= h >> 15; h = h * 0x2C1B3C6D & M
    h ^= h >> 12; h = h * 0x297A2D39 & M
    return h ^ h >> 15
def row_words(model, t, row, nw):
    k = row & 63
    if k == 63: return [0x80808080]*nw
    if k == 62: return [0x7f7f7f7f]*nw
    if k == 61: return [0x807f807f]*nw
    return [mix((model*0x9E3779B1 + t*0x85EBCA6B + row*0xC2B2AE35 + w*0x27D4EB2F) & M) for w in range(nw)]

def rescale(x, mult, shift, lo=-128, hi=127):
    y = [(int(v)*mult + ((1 << shift) >> 1)) >> shift for v in x]
    return np.array([max(lo, min(hi, v)) for v in y], dtype=np.int64)
def pack(b):
    b = [int(v) & 255 for v in b]
    b += [0]*(-len(b) % 4)
    return [b[i] | b[i+1] << 8 | b[i+2] << 16 | b[i+3] << 24 for i in range(0, len(b), 4)]

class Gen:
    def __init__(s, NT, RA, D, P, HB, H1, H2, seed):
        s.NT, s.RA, s.D, s.P, s.H = NT, RA, D, P, (HB, D, H1, H2, P)
        s.NV, s.NU = NT+1, NT//2
        s.ndot = -(-s.NV*s.NU // P)*P
        s.nin = (P, HB, s.ndot + D, H1, H2)
        s.rng = np.random.default_rng(seed); s.w = []; s.cache = {}

    def row(s, t, r):
        if (t, r) not in s.cache:
            s.cache[t, r] = np.frombuffer(np.array(row_words(s.model, t, r, s.D//4), dtype='<u4').tobytes(), dtype=np.int8).astype(np.int64)
        return s.cache[t, r]

    # ---- model
    def layer(s, l, x):
        a = s.W[l] @ x + s.B[l]
        s.peak[l] = (max(s.peak[l][0], int(a.max())), min(s.peak[l][1], int(a.min())))
        lo, hi = (-1024, 1023) if l == 4 else (-128, 127)
        y = rescale(a, *s.LS[l], lo, hi)
        return np.maximum(y, 0) if s.relu[l] else y
    def infer(s, dense, bags):
        v = [None]; out = []
        for t in range(s.NT):
            a = np.zeros(s.D, dtype=np.int64)
            for r in bags[t]: a = a + s.row(t, r & ((1 << s.RA) - 1))
            v.append(rescale(a, *s.PS[t])); out += pack(v[-1])
        h = s.layer(0, dense); v[0] = s.layer(1, h); out += pack(v[0])
        pair = {}
        for i in range(s.NV):
            for j in range(i):
                pair[i, j] = pair[j, i] = rescale([int(v[i] @ v[j])], *s.DS)[0]
                s.dpk = (max(s.dpk[0], int(v[i] @ v[j])), min(s.dpk[1], int(v[i] @ v[j])))
        x = []
        for w in range(s.NV):
            b = [pair[(w+s.NU) % s.NV, (w+s.NU-1-u) % s.NV] for u in range(s.NU)]
            x += b
        out += pack(x)
        x = np.array(x + [0]*(s.ndot - len(x)) + list(v[0]))
        g1 = s.layer(2, x); g2 = s.layer(3, g1); y = int(s.layer(4, g2)[0])
        s.acts = (dense, h, x, g1, g2)
        return out + pack(h) + pack(g1) + pack(g2) + [(y & 0x7ff) << 16 | int(s.cal[y & 0x7ff])], y

    # ---- model parameters
    def random_model(s, model):
        s.model = model; s.cache = {}
        s.peak = [(0, 0)]*5; s.dpk = (0, 0)
        r = s.rng
        s.W = [r.integers(-128, 128, (s.H[l], s.nin[l])) for l in range(5)]
        s.B = [r.integers(-20000, 20000, s.H[l]) for l in range(5)]
        s.relu = [int(v) for v in r.integers(0, 2, 5)]
        s.PS = [(int(r.integers(30000, 131072)), 18) for t in range(s.NT)]
        s.PS[1] = (1, 0)                                    # plain sum
        s.DS = (int(r.integers(40000, 131072)), 25 if s.D == 32 else 24)
        s.LS = [(int(r.integers(40000, 131072)), v) for v in (24, 25, 26, 25, 22)]
        z = r.permutation(2048)
        s.cal = (65535/(1 + np.exp(-(((np.arange(2048) + 1024) & 2047) - 1024)/160))).astype(int)
    def extreme(s, dense, bags, sign):
        """Weights that drive every accumulator to its largest sum for this query, both signs."""
        s.relu = [0]*5
        for l in range(5):
            s.LS[l] = (131071, 28 if l == 4 else 24)        # hidden outputs saturate, so every input is full scale
            s.infer(dense, bags); x = s.acts[l]
            pos = np.where(x < 0, -128, 127); neg = np.where(x < 0, 127, -128)
            for n in range(s.H[l]):
                up = (n & 1) ^ sign
                s.W[l][n] = pos if up else neg
                s.B[l][n] = ((8388607 if up else -8388608) if n & 2 else 0)
        s.peak = [(0, 0)]*5; s.dpk = (0, 0)
    def emit_model(s, rows):
        P = s.P; wr = []; a = 0; ba = 0; bi = []
        for l in range(5):
            for ob in range(1 if l == 4 else s.H[l]//P):
                for n in range(P): bi.append((ba*P + n, int(s.B[l][ob*P+n]) & 0xffffff))
                ba += 1
                for ib in range(s.nin[l]//P):
                    for n in range(P):
                        aw = max(1, (s.nw() - 1).bit_length())
                        for k, wd in enumerate(pack(s.W[l][ob*P+n, ib*P:ib*P+P])):
                            wr.append((((n << aw) | a)*(P//4) + k, wd))
                    a += 1
        sc = [(l, m | sh << 24 | s.relu[l] << 31) for l, (m, sh) in enumerate(s.LS)] + [(5, s.DS[0] | s.DS[1] << 24)]
        sc += [(16+t, m | sh << 24) for t, (m, sh) in enumerate(s.PS)]
        for sel, lst in ((1, wr), (2, bi), (3, sc), (4, [(i, int(c)) for i, c in enumerate(s.cal)])):
            s.w += [1, sel, len(lst)]
            for ad, d in lst: s.w += [ad, d]
        s.w += [2, s.model, len(rows)] + rows
    def nw(s): return sum((1 if l == 4 else s.H[l]//s.P)*(s.nin[l]//s.P) for l in range(5))

    # ---- queries
    def query(s, bag):
        r = s.rng; dense = r.integers(-128, 128, s.P)
        return dense, [[int(v) for v in r.integers(0, 1 << s.RA, bag(t))] for t in range(s.NT)]
    def beats(s, q):
        dense, bags = q; r = s.rng; lists = []
        for t, b in enumerate(bags):
            l = []; i = 0
            while i < len(b):
                n = min(len(b) - i, int(r.choice([4, 4, 4, 4, 1, 2, 3, 0])))
                f = [int(v) for v in r.integers(0, 65536, 4)]           # unused positions carry junk
                for k in range(n): f[k] = b[i+k] | (f[k] & (0xffff << s.RA) & 0xffff)
                l.append((1 | t << 4 | n << 8, f[0] | f[1] << 16, f[2] | f[3] << 16)); i += n
            if l: lists.append(l)
        dw = pack(dense)
        lists.append([(0, dw[i], dw[i+1]) for i in range(0, len(dw), 2)])
        order = r.permutation([i for i, l in enumerate(lists) for _ in l]); out = []
        for i in order: out.append(lists[i].pop(0))
        c, lo, hi = out[-1]; out[-1] = (c | 2, lo, hi)
        return out
    def run(s, qs, gap=0, stall=0, resets=0, model=True):
        exp = []; bt = []; ys = []
        for q in qs:
            e, y = s.infer(*q); exp += e; ys.append(y); bt += s.beats(q)
        if model:
            rows = sorted({t << 16 | (r & ((1 << s.RA) - 1)) for q in qs for t in range(s.NT) for r in q[1][t]})
            if s.RA <= 8: rows = [t << 16 | r for t in range(s.NT) for r in range(1 << s.RA)]
            s.emit_model([int(v) for v in s.rng.permutation(rows)])
        s.w += [3, gap | stall << 8 | resets << 16, len(qs), len(bt)]
        for b in bt: s.w += list(b)
        s.w += exp
        print(f"  {len(qs)} queries, {len(bt)} beats, logit {min(ys)}..{max(ys)}, dot {s.dpk}, sums {s.peak}")
    def write(s, name):
        s.w.append(0); print(name, len(s.w))
        open(name, "w").write("\n".join("%x" % v for v in s.w) + "\n")

def big_query(g, sign):
    """Bags of 256 rows at full scale: all vectors +127 or -128, dot products at both ends."""
    d = np.where(g.rng.integers(0, 2, g.P) == 1, 127, -128)
    b = [[(63 if (t & 1) ^ sign else 62)]*256 for t in range(g.NT)]
    return d, b

def programs(g, n, heavy, name):
    r = g.rng
    def bag(t): return int(r.choice([0, 1, 1, 2, 3, 4, 5, 8, 13]))
    g.random_model(1)
    g.run([g.query(bag) for _ in range(n)])                                  # back to back
    g.run([g.query(bag) for _ in range(n)], gap=1, stall=60, model=False)
    g.run([g.query(bag) for _ in range(n//2)], gap=2, stall=20, resets=1, model=False)
    for k in range(2):                                                       # accumulators at their limits
        g.random_model(2 + k)
        g.PS = [(65536, 24)]*g.NT
        g.DS = (131071, 29)
        q = big_query(g, k)
        g.extreme(*q, k)
        qs = [q, big_query(g, 1 - k)] + [g.query(lambda t: 2) for _ in range(4)]
        g.run(qs + [q])
    if heavy:
        g.random_model(4)                                                    # one table far behind the others
        g.PS[3] = (131071, 23)
        g.run([g.query(lambda t: 256 if t == 3 else 1) for _ in range(12)])
        g.run([g.query(lambda t: 0) for _ in range(60)], stall=255, model=False)   # empty bags, output blocked
        for k in range(4):
            g.random_model(5 + k)
            g.relu = [int(k == 0)]*4 + [int(k & 1)]
            g.LS = [(m if k else 1, s - 1 if k else 0) for m, s in g.LS]     # k = 0: shift 0
            g.run([g.query(bag) for _ in range(n//2)], gap=k % 3, stall=10*k)
    g.write(name)

if __name__ == "__main__":
    programs(Gen(8, 6, 32, 16, 16, 48, 32, 11), 60, 1, "small.hex")
    programs(Gen(4, 8, 8, 8, 24, 16, 16, 12), 80, 1, "narrow.hex")
    g = Gen(16, 16, 32, 16, 64, 64, 32, 13)
    g.random_model(1)
    r = g.rng
    qs = [g.query(lambda t: int(r.choice([0, 1, 2, 4, 6, 9, 14, 20]))) for _ in range(40)]
    for t in range(16): qs[t][1][t] += [0, 65535, 32768, 32767]             # ends and middle of every table
    g.run(qs)
    g.random_model(2); g.PS = [(65536, 24)]*16; g.DS = (131071, 29)
    q = big_query(g, 0); g.extreme(*q, 0)
    g.run([q, big_query(g, 1), q] + [g.query(lambda t: 1) for _ in range(3)], gap=1, stall=40)
    g.write("full.hex")
