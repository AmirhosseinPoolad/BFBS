#!/usr/bin/env python3
"""Reference model and test programs for tb_dlrm_embed.sv.

usage: gen_vectors.py            writes small.hex, narrow.hex, full.hex, long.hex and edge.hex

The model computes a query straight from the definition (sum of table rows, matrix products, a
dictionary of all vector pairs) with exact integers. Each file is a list of 32-bit words:
  1 sel n, then n x (addr, data)            configuration writes
  2 model n, then n x (table << 16 | row)   embedding rows to load; contents: row_words()
  3 flags nq nb, then nb x (ctl, lo, hi)    queries; ctl = sparse | last << 1 | table << 4 | count << 8
    then nq x expected values: NT pooled vectors, v0, NV dot words, hidden outputs of the bottom
    and both top layers (all packed bytes, padded to words), {logit, probability}
  4 n, then n x (sel << 24 | addr, data)    configuration writes of all kinds, mixed at random or by directed_load()
  0                                         end
256 is added to the first word of a section that only the full suite uses.
flags = gap mode | stall% << 8 | resets << 16; stall 255 = 4 of every 512 clocks ready, 254 = ready only
after the input has been blocked for 32 clocks; resets 1 = in every state, 2 = three: with full queues, 700 clocks later, within a dense word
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

def rescale(x, mult, shift, lo=-128, hi=127, rnd=1):
    y = [(int(v)*mult + ((rnd << shift) >> 1)) >> shift for v in x]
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
        s.rng = np.random.default_rng(seed); s.w = []; s.cache = {}; s.only = 0
        s.rng2 = np.random.default_rng(seed + 100); s.rec = False; s.seen = set()

    def row(s, t, r):
        if (t, r) not in s.cache:
            s.cache[t, r] = np.frombuffer(np.array(row_words(s.model, t, r, s.D//4), dtype='<u4').tobytes(), dtype=np.int8).astype(np.int64)
        return s.cache[t, r]

    def scaled(s, stage, x, mult, shift, lo=-128, hi=127):
        y = rescale(x, mult, shift, lo, hi)
        if s.rec and shift and (y != rescale(x, mult, shift, lo, hi, 0)).any(): s.seen.add((stage, shift))
        return y

    # ---- model
    def layer(s, l, x):
        a = s.W[l] @ x + s.B[l]
        s.peak[l] = (max(s.peak[l][0], int(a.max())), min(s.peak[l][1], int(a.min())))
        lo, hi = (-1024, 1023) if l == 4 else (-128, 127)
        y = s.scaled(l, a, *s.LS[l], lo, hi)
        return np.maximum(y, 0) if s.relu[l] else y
    def infer(s, dense, bags):
        v = [None]; out = []
        for t in range(s.NT):
            a = np.zeros(s.D, dtype=np.int64)
            for r in bags[t]: a = a + s.row(t, r & ((1 << s.RA) - 1))
            v.append(s.scaled('table', a, *s.PS[t])); out += pack(v[-1])
        h = s.layer(0, dense); v[0] = s.layer(1, h); out += pack(v[0])
        pair = {}
        for i in range(s.NV):
            for j in range(i):
                pair[i, j] = pair[j, i] = s.scaled('pair', [int(v[i] @ v[j])], *s.DS)[0]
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
    def extreme(s, dense, bags, sign, flat=False):
        """Weights that drive every accumulator to its largest sum for this query, both signs. flat: all outputs of layer 0 are -128."""
        s.relu = [0]*5
        for l in range(5):
            s.LS[l] = (131071, 28 if l == 4 else 24)        # hidden outputs saturate, so every input is full scale
            s.infer(dense, bags); x = s.acts[l]
            pos = np.where(x < 0, -128, 127); neg = np.where(x < 0, 127, -128)
            for n in range(s.H[l]):
                ob = n//s.P                                 # each engine row meets both signs, with and without the bias
                up = 0 if flat and l == 0 else (n ^ ob ^ sign) & 1
                s.W[l][n] = pos if up else neg
                s.B[l][n] = ((8388607 if up else -8388608) if (n >> 1 ^ ob >> 1) & 1 else 0)
        s.peak = [(0, 0)]*5; s.dpk = (0, 0)
    def emit_model(s, rows, order):
        """order 0: weights, biases, scales, calibration, rows; 1: the reverse, each kind shuffled; 2: all kinds mixed word by word"""
        wr, bi, sc, ca = s.words()
        if order: wr, bi, sc, ca = ([v[i] for i in s.rng2.permutation(len(v))] for v in (wr, bi, sc, ca))
        if s.model not in (1, 5): ca = []                       # the same table for every model
        parts = [(1, [x for g in wr for x in g]), (2, bi), (3, sc), (4, ca)]
        if order == 2:
            parts.append((0, [(((r >> 16 << s.RA) + (r & 0xffff))*(s.D//4) + k, wd)
                              for r in rows for k, wd in enumerate(row_words(s.model, r >> 16, r & 0xffff, s.D//4))]))
            its = [iter(l) for _, l in parts]; s.w += [4 | s.only, sum(len(l) for _, l in parts)]
            for i in s.rng2.permutation([i for i, (_, l) in enumerate(parts) for _ in l]):
                ad, d = next(its[i]); s.w += [parts[i][0] << 24 | ad, d]
            return
        if not order: s.emit(parts)
        s.w += [2 | s.only, s.model, len(rows)] + rows
        if order: s.emit(parts[::-1])
    def words(s):
        """All (address, data) of kinds 1 (one list per block), 2, 3 and 4"""
        P = s.P; wr = []; a = 0; ba = 0; bi = []
        aw = max(1, (s.nw() - 1).bit_length())
        for l in range(5):
            for ob in range(1 if l == 4 else s.H[l]//P):
                for n in range(P): bi.append((ba*P + n, int(s.B[l][ob*P+n]) & 0xffffff))
                ba += 1
                for ib in range(s.nin[l]//P):
                    for n in range(P):
                        wr.append([(((n << aw) | a)*(P//4) + k, wd) for k, wd in enumerate(pack(s.W[l][ob*P+n, ib*P:ib*P+P]))])
                    a += 1
        sc = s.scales(); ca = [(i, int(c)) for i, c in enumerate(s.cal)]
        return wr, bi, sc, ca
    def directed_load(s, seed):
        """Kinds inside each other's unfinished words. For every other kind and every word position but the last, a row is
        interrupted after that word by a write of the other kind to the same position; the same for blocks of weights.
        At the end every kind writes a last word at the address of a loaded row and of a loaded block. The queries read
        all of these; load_fault() shows for each pair and position that a wrong decode changes a result."""
        keep = s.rng, s.model; r = s.rng = np.random.default_rng(seed); s.model += 8; s.cache = {}
        nr, nb, aw = s.D//4, s.P//4, max(1, (s.nw() - 1).bit_length())
        s.W[0] = r.integers(-128, 128, (s.H[0], s.P)); s.B[0] = r.integers(-4000, 4000, s.H[0])
        s.relu[0] = 0; s.LS[0] = (131071, 25); s.PS = [(131071, 17)]*s.NT      # pooled vector of one row = the row
        wr, bi, sc, ca = s.words(); kinds = {2: bi[:s.H[0]], 3: sc, 4: ca}
        def pick(l, n, k): c = [x for x in l if x[0] % n == k]; return c[int(r.integers(len(c)))]
        def row(t, w): return [(0, ((t << s.RA) + w)*nr + k, d) for k, d in enumerate(row_words(s.model, t, w, nr))]
        def other(A, n, k):                                     # a write of kind A to position k of n words
            if A == 0: return [row(0, int(r.integers(1 << s.RA)))[k]]
            if A == 1: return [(1, *x) for x in next(b for b in wr if any(x[0] % n == k for x in b)) if x[0] % n <= k]
            return [(A, *pick(kinds[A], n, k))]
        out = [(3, *x) for x in sc] + [(2, *x) for x in kinds[2]]; bags = [[] for _ in range(s.NT)]; i = 0
        for A in (1, 2, 3, 4):
            for k in range(nr - 1):
                t = 1 + i % (s.NT - 1); w = int(r.integers(1 << s.RA)); i += 1
                while w in bags[t]: w = int(r.integers(1 << s.RA))
                x = row(t, w); out += x[:k+1] + other(A, nr, k) + x[k+1:]; bags[t].append(w)
        cut = [(A, k) for A in (0, 2, 3, 4) for k in range(nb - 1)]
        for j, b in enumerate(r.permutation(s.H[0])):           # all blocks of layer 0, the first ones interrupted
            x = [(1, *y) for y in wr[b]]
            if j < len(cut): A, k = cut[j]; x = x[:k+1] + other(A, nb, k) + x[k+1:]
            out += x
        last = []
        for A in (3, 2, 1, 4):                                  # last word of a row of table 0 that is read
            l = [b for b in wr if b[-1][0] % nr == nr - 1] if A == 1 else [[x] for x in kinds[A] if x[0] % nr == nr - 1]
            b = next(b for b in l if b[-1][0]//nr < 1 << s.RA and b[-1][0]//nr not in bags[0])
            out += row(0, b[-1][0]//nr); bags[0].append(b[-1][0]//nr); last += [(A, *x) for x in b]
        for A in (2, 3, 4):                                     # last word of a block of layer 0
            last.append((A, *next(x for x in kinds[A] if x[0] % nb == nb - 1 and (x[0]//nb & (1 << aw) - 1) < s.H[0]//s.P)))
        w = next(w for w in range(1 << s.RA) if any(a % nb == nb - 1 and (a//nb & (1 << aw) - 1) < s.H[0]//s.P for _, a, _ in row(0, w)))
        out += row(0, w) + last
        qs = []
        for q in range(max(len(b) for b in bags)):
            d = r.integers(64, 128, s.P)*r.choice([-1, 1], s.P)
            d[np.arange(s.P) % 4 > 1] = 0                       # the bench puts junk into the unused upper bits of kinds 2 and 4
            qs.append((d, [b[q:q+1] for b in bags]))
        assert not s.load_fault(out, qs, None, None, None, aw)
        for reg, n, ks in (("row", nr, (1, 2, 3, 4)), ("block", nb, (0, 2, 3, 4))):
            for A in ks:
                for k in range(n): assert s.load_fault(out, qs, reg, A, k, aw), (reg, A, k)
        s.w += [4 | s.only, len(out)]
        for sel, ad, d in out: s.w += [sel << 24 | ad, d]
        s.run(qs, model=False)
        s.rng, s.model = keep; s.cache = {}
    # ---- saturation and shifts
    def raw_row(s, t, r, v):
        """Row r of table t with chosen contents"""
        s.cache[t, r] = np.array(v, dtype=np.int64)
        return [(0, ((t << s.RA) + r)*(s.D//4) + k, d) for k, d in enumerate(pack(v))]
    def table_rows(s, t, r, xs):
        """Rows r and r+1 and a bag of them whose sums are xs"""
        n = max(1, -(-(max(abs(x) for x in xs) - 64)//127)); xs = list(xs) + [0]*(s.D - len(xs))
        a = [max(-127, min(127, round(x/n))) for x in xs]; b = [x - n*v for x, v in zip(xs, a)]
        assert max(abs(v) for v in b) < 128
        return s.raw_row(t, r, a) + s.raw_row(t, r+1, b), [r]*n + [r+1]
    def pair_rows(s, r, xs):
        """One row per table; the vector of table 0 has the dot products xs with those of tables 1, 2, ..."""
        out = s.raw_row(0, r, [127]*(s.D-1) + [1])
        for t, x in enumerate(xs, 1):
            a = round(x/127); q, m = divmod(a, s.D-1)
            out += s.raw_row(t, r, [q + 1]*m + [q]*(s.D-1-m) + [x - 127*a])
        return out
    def some(s, n, m, sh, top, y=120):
        """n values up to top with results up to y at (m, sh); the rounding shows in the first half"""
        out = []; top = min((y << sh)//m, top)
        while len(out) < n:
            x = int(s.rng.integers(-top, top + 1))
            if not sh or 2*len(out) >= n or x*m >> sh != x*m + (1 << sh-1) >> sh: out.append(x)
        return out
    def aim(s, wr, qs, eng):
        """Loads wr, the scale registers and new biases, then runs qs. eng: per layer None or (mult, shift, sums); with the biases
        the first query has these sums in the layer, and sums with results in range in the other outputs where a bias can do it."""
        s.relu = [0]*5
        for l, e in enumerate(eng):
            if not e: continue
            m, sh, xs = e
            s.LS[l] = (m, sh); s.infer(*qs[0]); a = s.W[l] @ s.acts[l]
            left = [int(n) for n in np.argsort(a)] if l < 4 else [0]
            for i, x in enumerate(sorted(xs, key=abs, reverse=True) + s.some(len(left) - len(xs), m, sh, 8000000, 1000 if l == 4 else 120)):
                n = left.pop() if x > 0 else left.pop(0); b = x - int(a[n])
                if i >= len(xs) and abs(b) > 8388607: continue
                assert -8388608 <= b <= 8388607, (l, x, int(a[n]))
                s.B[l][n] = b
                wr.append((2, sum(s.H[i] for i in range(l)) + n, b & 0xffffff))
        wr = [(3, *x) for x in s.scales()] + wr
        s.w += [4 | s.only, len(wr)]
        for sel, ad, d in wr: s.w += [sel << 24 | ad, d]
        s.run(qs, model=False)
    def windows(s, seed, shifts):
        """Every bit of a shifted value alone in the saturation test: for each k a result just above 2^k and one just below -2^k, up
        to the largest value of the stage, in tables, pairs and layers. Then for each of shifts results in range in the pairs, in one
        table (sizes with few tables) and, for all 32 shifts, in the layers."""
        keep = s.rng; r = s.rng = np.random.default_rng(seed); NT = s.NT; pl = 127*127*(s.D-1)
        dense = r.integers(-128, 128, s.P)
        def mul(sh): return int(r.integers(1 << sh, 2 << sh)) | (sh < 8)*(2 - (sh & 1 or not sh)) if sh < 17 else int(r.integers(100000, 131072))
        def both(d): return [(m, [y for x in xs for y in (x, -x)]) for m, xs in d.items()]
        def cut(l, n): return [l[i:i+n] for i in range(0, len(l), n)]
        eng = both(just_above(range(7, 41), 8430000))
        def layers():                                           # the next sums, as many as a layer has outputs
            out = []
            for l in range(5):
                if eng and l < 4: m, xs = eng.pop(0); out.append((m, 0, xs[:s.H[l]])); xs[s.H[l]:] and eng.insert(0, (m, xs[s.H[l]:]))
                else: sh = int(r.integers(0, 32)); out.append((mul(sh), sh, []))
            return out
        ts = sorted(both(just_above(range(7, 32), 30000)), key=lambda x: -len(x[1])); wr = []; qs = []; row = 0
        s.PS = [(ts[t % len(ts)][0], 0) for t in range(NT)]; s.DS = (131071, 31)
        todo = [cut(xs, s.D) for _, xs in ts]
        while any(todo):
            bags = [[] for _ in range(NT)]
            for t in range(NT):
                l = todo[t % len(ts)]
                if l: w, bags[t] = s.table_rows(t, row, l.pop(0)); wr += w
            qs.append((dense, bags)); row += 2
        s.aim(wr, qs, layers())
        for m, xs in both(just_above(range(7, 36 if s.D == 32 else 34), pl)):
            s.PS = [(1, 0)]*NT; s.DS = (m, 0); wr = []; qs = []; row = 0
            for c in cut(xs, NT-1): wr += s.pair_rows(row, c); qs.append((dense, [[row] if t <= len(c) else [] for t in range(NT)])); row += 1
            s.aim(wr, qs, layers())
        assert not eng
        n = max(1, (NT-2)//4)                                   # shifts of the dot products per set of rows
        for i in range(0, len(shifts), n):
            ms = [mul(sh) for sh in shifts[i:i+n]]; wr = []; bag = []
            if n == 1:
                mt = mul(shifts[i]); s.PS[NT-1] = (mt, shifts[i])
                wr, bag = s.table_rows(NT-1, 0, s.some(s.D, mt, shifts[i], 12000))
            s.PS[:NT-1] = [(1, 0)]*(NT-1)
            wr += s.pair_rows(0, [x for m, sh in zip(ms, shifts[i:]) for x in s.some((NT-2)//n, m, sh, pl)])
            for j, m in enumerate(ms):
                s.DS = (m, shifts[i+j])
                s.aim(wr, [(dense, [[0]]*(NT-1) + [bag])], [(mul(q), q, []) for q in ((5*(i+j) + l) % 32 for l in range(5))] if i+j < 7 else [None]*5)
                wr = []
        s.rng = keep; s.cache = {}
    def load_fault(s, wr, qs, reg, A, k, aw):
        """Does a pooled vector or an output of layer 0 change if writes of kind A to word k are also taken for a row / block?
        k below the last word: only collected; the last one: only stored. The lower half of each word decides."""
        nr, nb = s.D//4, s.P//4; mem = {"row": {}, "block": {}}; col = {"row": [0]*nr, "block": [0]*nb}
        for sel, ad, d in wr:
            for g, n, own in (("row", nr, 0), ("block", nb, 1)):
                f = g == reg and sel == A and ad % n == k; new = list(col[g]); new[ad % n] = d
                if ad % n == n - 1 and (sel == own or f): mem[g][ad//n % (s.NT << s.RA if g == "row" else s.P << aw)] = new
                if sel == own or f and k < n - 1: col[g] = new
        for q in qs:
            for t in range(s.NT):
                for w in q[1][t]:
                    if any((a ^ b) & 0xffff for a, b in zip(mem["row"][(t << s.RA) + w], row_words(s.model, t, w, nr))): return True
            x = q[0]; W = np.array([np.frombuffer(np.array(mem["block"][(n % s.P) << aw | n//s.P], dtype='<u4').tobytes(), dtype=np.int8) for n in range(s.H[0])]).astype(np.int64)
            if (rescale(W @ x + s.B[0], *s.LS[0]) != rescale(s.W[0] @ x + s.B[0], *s.LS[0])).any(): return True
        return False
    def scales(s):
        sc = [(l, m | sh << 24 | s.relu[l] << 31) for l, (m, sh) in enumerate(s.LS)] + [(5, s.DS[0] | s.DS[1] << 24)]
        sc += [(16+t, m | sh << 24) for t, (m, sh) in enumerate(s.PS)]
        return sc
    def emit(s, parts):
        for sel, lst in parts:
            s.w += [1 | s.only, sel, len(lst)]
            for ad, d in lst: s.w += [ad, d]
    def nw(s): return sum((1 if l == 4 else s.H[l]//s.P)*(s.nin[l]//s.P) for l in range(5))

    # ---- queries
    def query(s, bag):
        r = s.rng; dense = r.integers(-128, 128, s.P)
        return dense, [[int(v) for v in r.integers(0, 1 << s.RA, bag(t))] for t in range(s.NT)]
    def beats(s, q, thin=()):              # thin: tables whose beats carry 0 or 1 index
        dense, bags = q; r = s.rng; lists = []
        for t, b in enumerate(bags):
            l = []; i = 0
            while i < len(b):
                n = min(len(b) - i, int(r.choice([0, 1] if t in thin else [4, 4, 4, 4, 1, 2, 3, 0])))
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
    def run(s, qs, gap=0, stall=0, resets=0, model=True, thin=(), order=0):
        exp = []; bt = []; ys = []; s.rec = not s.only
        for q in qs:
            e, y = s.infer(*q); exp += e; ys.append(y); bt += s.beats(q, thin)
        s.rec = False
        if model:
            rows = sorted({t << 16 | (r & ((1 << s.RA) - 1)) for q in qs for t in range(s.NT) for r in q[1][t]})
            if s.RA <= 8 and s.model < 4: rows = [t << 16 | r for t in range(s.NT) for r in range(1 << s.RA)]
            s.emit_model([int(v) for v in s.rng.permutation(rows)], order)
        s.w += [3 | s.only, gap | stall << 8 | resets << 16, len(qs), len(bt)]
        for b in bt: s.w += list(b)
        s.w += exp
        s.ys = ys
        print(f"  {len(qs)} queries, {len(bt)} beats, logit {min(ys)}..{max(ys)}, dot {s.dpk}, sums {s.peak}")
    def write(s, name):
        s.w.append(0); print(name, len(s.w))
        open(name, "w").write("\n".join("%x" % v for v in s.w) + "\n")

def just_above(ks, lim):
    """Multipliers for shift 0 and values x up to lim with x*mult = 2^k + 1..126, for every k of ks: {mult: [x]}"""
    m = np.arange(1, 131072); left = {}
    for k in ks:
        x = (1 << k)//m + 1; d = x*m - (1 << k); left[k] = np.where((d <= 126) & (x <= lim), x, 0)
    out = {}
    while left:
        n = sum((x > 0).astype(int) for x in left.values()); i = int(np.flatnonzero(n == n.max())[-1]); assert n[i]
        out[i+1] = [int(x[i]) for x in left.values() if x[i]]; left = {k: x for k, x in left.items() if not x[i]}
    return out

def no_shift(g, qs, big=()):
    """The full-scale queries once more at shift 0 with the largest multiplier: the largest values before the saturation. One row
    is enough for a full-scale vector now; two tables keep their full bags. Then the first query with biases that bring the
    full-scale sums of the layer with the most inputs back into the range of the results (big: mult and sums for shift 0 there)."""
    g.PS = [(131071, 0)]*g.NT; g.DS = (131071, 0); g.LS = [(131071, 0)]*5
    g.emit([(3, g.scales())])
    qs = [(d, [b if t < 2 else b[:1] for t, b in enumerate(bags)]) for d, bags in qs]
    g.run(qs, model=False)
    e = [None]*5; e[int(np.argmax(g.nin))] = (big[0], 0, big[1]) if big else (90001, 16, [])
    g.aim([], qs[:1], e)

def big_query(g, sign, flat=False):
    """Bags of 256 rows at full scale: all vectors +127 or -128, dot products at both ends. flat: all dense features -128,
    so that a block of weights of -128 gives the largest sum of a block, 16384*P."""
    d = np.where(g.rng.integers(0, 2, g.P) == 1, 127, -128)
    if flat: d[:] = -128
    b = [[(63 if (t & 1) ^ sign else 62)]*256 for t in range(g.NT)]
    return d, b

def far_shifts(g, j, near=25):
    """Shift 30 or 31 in every rescaler (26 to 29 in two tables), with sums large enough for the rounding to show; needs full bags
    there. near: shift of the other tables, 25 for full bags, 17 for one row."""
    g.PS = [(127565 if t == 10 else 131071, {2: 30, 6: 30, 10: 26, 14: 28}.get(t, near - j) + j) for t in range(g.NT)]
    g.DS = (131071, 30 + j)
    g.LS = [(131071, 30 + (l + j) % 2) for l in range(5)]
    g.emit([(3, g.scales())])

def programs(g, n, heavy, name):
    r = g.rng
    def bag(t): return int(r.choice([0, 1, 1, 2, 3, 4, 5, 8, 13]))
    g.random_model(1)
    g.run([g.query(bag) for _ in range(n)])                                  # back to back
    g.run([g.query(bag) for _ in range(n)], gap=1, stall=60, model=False)
    g.run([g.query(bag) for _ in range(n//2)], gap=2, stall=20, resets=1, model=False)
    for k in range(2):                                                       # accumulators at their limits
        g.random_model(2 + k)
        g.PS = [(131071, 25)]*g.NT                                           # full bags give exactly 127 and -128
        g.DS = (131071, 29)
        q = big_query(g, k, True)
        g.extreme(*q, k)
        qs = [q, big_query(g, 1 - k)] + [g.query(lambda t: 2) for _ in range(4)]
        g.run(qs + [q], order=1 - k)
        far_shifts(g, k)
        g.run([q, big_query(g, 1 - k)], model=False)
        no_shift(g, [q, big_query(g, 1 - k)])
        if k: g.windows(31, range(32))
    if heavy:
        g.random_model(4)                                                    # one table far behind the others
        g.PS[3] = (131071, 23)
        g.run([g.query(lambda t: 256 if t == 3 else 1) for _ in range(12)], order=1)
        g.run([g.query(lambda t: 0) for _ in range(60)], stall=255, model=False)   # empty bags, output blocked
        for k in range(4):
            g.random_model(5 + k)
            g.relu = [int(k == 0)]*4 + [int(k & 1)]
            g.LS = [(m if k else 1, s - 1 if k else 0) for m, s in g.LS]     # k = 0: shift 0
            g.run([g.query(bag) for _ in range(n//2)], gap=k % 3, stall=10*k, order=(2, 1, 0, 1)[k])
    assert g.seen >= {(st, sh) for st in (0, 1, 2, 3, 4, 'table', 'pair') for sh in (30, 31)}
    g.directed_load(21)
    g.write(name)

def default_size():
    g = Gen(16, 16, 32, 16, 64, 64, 32, 13)
    r = g.rng
    # Every table holds one row and its 16 neighbours at a distance of one index bit, at the same places in all
    # tables, and the ends and the middle. Whatever index or table bit is lost, two loaded rows that are read
    # fall together. Ten queries with long bags fill the index queue of table 5 once the output is blocked, the
    # others the dense queue.
    base = 0x5a16
    pool = [base] + [base ^ 1 << b for b in range(16)] + [0, 0x7fff, 0x8000, 0xffff]
    g.random_model(1)
    g.PS = [(m, sh if t == 1 else 17 + t % 3) for t, (m, sh) in enumerate(g.PS)]
    qs = [g.query(lambda t: 0) for _ in range(50)]
    for t in range(16):
        for q in qs[1:]: q[1][t] += [int(v) for v in r.choice(pool, int(r.choice([0, 1, 1, 2])))]
        for k, v in enumerate(r.permutation(pool)): qs[2*k + 1][1][t].append(int(v))
    for q in qs[10:20]: q[1][5] += [int(v) for v in r.choice(pool, 28)]
    g.run(qs, stall=254, resets=2, thin=(5,), order=1)
    for b in range(11):                                                      # every address bit of the calibration table
        assert any(not y >> b & 1 and g.cal[y & 0x7ff] != g.cal[(y | 1 << b) & 0x7ff] for y in g.ys)
        assert any(y >> b & 1 for y in g.ys)
    # Only the scale registers are loaded again. Every shift bit, the mult bits that count for the result and relu
    # take both values in each register.
    ma = r.integers(32, 96, 6); mt = r.integers(1 << 14, 7 << 14, 16); mb = r.integers(1 << 15, 1 << 17, 6); mc = r.integers(64, 448, 16)
    for k in range(4):
        inv = 0x7f if k < 2 else 0x1ffff
        ml = [int(v) ^ (inv if k & 1 else 0) for v in (ma if k < 2 else mb)]
        sh = 15 + k if k < 2 else 26
        g.LS = [(m, sh - 2*(l == 4 and k > 1)) for l, m in enumerate(ml[:5])]; g.DS = (ml[5], sh)
        if k < 2: g.LS[4] = ((9, 11), (54, 14))[k]
        g.PS = [(int(v) ^ (0x1ffff if k & 1 else 0), 15 + k) for v in mt] if k < 2 else [(int(v) ^ (0x1ff if k & 1 else 0), 9) for v in mc]
        g.relu = [(l + k + l//4) & 1 for l in range(5)]
        g.emit([(3, g.scales())])
        g.run([(r.integers(-128, 128, 16), [[int(v) for v in r.choice(pool, 1 + int(r.integers(0, 4)))] for t in range(16)]) for _ in range(4)], model=False)
    for k in range(2):                                                       # shifts 1..16 and 17..24 in the tables
        shs = [1 + t if k == 0 else 17 + t//2 for t in range(16)]
        g.PS = [(min(131071, int(0.9*2**sh)) | 1, sh) for sh in shs]
        g.emit([(3, g.scales())])
        g.run([(r.integers(-128, 128, 16), [[int(v) for v in r.choice(pool, 1 << max(0, sh - 17))] for sh in shs]) for _ in range(3)], model=False)
    g.random_model(2); g.PS = [(131071, 25)]*16; g.DS = (131071, 29)         # accumulators at their limits
    q = big_query(g, 0, True); g.extreme(*q, 0)
    g.run([q, big_query(g, 1)] + [g.query(lambda t: 1) for _ in range(2)], stall=40)
    for j in range(2):
        far_shifts(g, j, 17)
        g.run([(q[0], [b if t % 4 == 2 else b[:1] for t, b in enumerate(q[1])])], model=False)
    no_shift(g, [q, big_query(g, 1)])
    g.windows(32, range(30))
    assert g.seen >= {('table', sh) for sh in range(1, 32)} | {(st, sh) for st in (0, 1, 2, 3, 4, 'pair') for sh in (30, 31)}
    g.directed_load(22)
    g.only = 256                                                             # random rows, longer bags
    g.random_model(3)
    qs = [g.query(lambda t: int(r.choice([0, 1, 2, 4, 6, 9, 14, 20]))) for _ in range(40)]
    g.run(qs, order=1)
    g.random_model(4); g.PS = [(131071, 25)]*16; g.DS = (131071, 29)
    q = big_query(g, 1); g.extreme(*q, 1)
    g.run([q, big_query(g, 0), q] + [g.query(lambda t: 1) for _ in range(3)], gap=1, stall=40)
    g.write("full.hex")

def limits():
    """Two sizes at the documented limits: 1016 inputs of a layer (the largest multiple of 8 below 1024), and NT/2 = P with
    the largest hidden layer 2P. Both have the smallest ROW_AW."""
    g = Gen(4, 4, 8, 8, 1016, 16, 8, 14)
    bag = lambda t: int(g.rng.choice([0, 1, 2, 5]))
    g.random_model(1); g.LS[1] = (g.LS[1][0], 28)
    g.run([g.query(bag) for _ in range(8)], order=1)
    for k in range(2):                                                       # layer 1: 1016 inputs of -128
        g.random_model(2 + k)
        q = g.query(bag); g.extreme(*q, k, True)
        g.run([q, g.query(bag), q])
        assert g.peak[1] == (16384*1016 + 8388607, -16256*1016 - 8388608)
        g.LS[1] = (10000, 31)                                                # the same sums without saturation
        g.emit([(3, g.scales())])
        g.run([q], model=False)
        for m, (x,) in just_above([41], 25000000).items(): no_shift(g, [q, g.query(bag)], (m, [x, -x]))      # only 1016 inputs reach 2^41
    g.write("long.hex")
    g = Gen(16, 4, 8, 8, 16, 16, 8, 15)
    bag = lambda t: int(g.rng.choice([0, 1, 1, 2, 3, 4, 5, 8, 13]))
    for k in range(2):
        g.random_model(1 + k)
        g.run([g.query(bag) for _ in range(25)], gap=k, stall=30*k, order=k)
    g.write("edge.hex")

if __name__ == "__main__":
    programs(Gen(8, 6, 32, 16, 16, 48, 32, 11), 60, 1, "small.hex")
    programs(Gen(4, 8, 8, 8, 24, 16, 16, 12), 60, 1, "narrow.hex")
    default_size()
    limits()
