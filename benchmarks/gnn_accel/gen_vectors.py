#!/usr/bin/env python3
"""Scripts for tb_gnn_accel.sv. The expected features come from the formulas at the top of gnn_accel.sv, evaluated on
whole matrices in 64-bit integers. Usage: gen_vectors.py [directory]; the seeds are fixed.
vec_<c>.hex are the full scripts of the five configurations, cut_<c>.hex the short ones of the normal run.

A line is {op[95:92], a[91:64], d[63:0]}:
  0 end                         1 write, a = {sel, address}, d data
  2 write in the clock of the next start (as 1)
  3 read, a = address, d expected data (one read per clock)
  4 fill straight into the memories, a = {sel, 0}, d = {mode, number[27:0], seed}: features of all words of the nodes
    0..number-1, all edges of all PEs, or the rows of the nodes 0..number-1; see fill() here and in the bench
  5 run, a = {layers - 1, nodes}, d = {most clocks, least clocks}      6 the same with host accesses while busy
  7 read in the clock of the next start (as 3)
  8 run, a as 5, and a reset of one clock d clocks after start
  9 reset sweep: a = number of lines L, d = {step, last, first}: for every delay run as in the last line 5, reset, then the
    next L lines
  11 idle clocks: d                   12 reset of one clock
  14 a reads, 1..4, and a reset of one clock right after the last: none of them is answered
  13 sum over the features of the nodes 0..d[59:32]-1, words 0..a-1, straight from the memories: d[31:0], see signature()"""
import sys, os, numpy as np

M32 = 0xffffffff
def mix(seed, idx):
    x = (np.uint64(seed) + np.asarray(idx, np.uint64) * np.uint64(0x9E3779B1)) & np.uint64(M32)
    for m in (0x85EBCA6B, 0xC2B2AE35):
        x ^= x >> np.uint64(16 if m == 0x85EBCA6B else 13)
        x = (x * np.uint64(m)) & np.uint64(M32)
    return x ^ (x >> np.uint64(16))

class Script:
    sizes = []
    def __init__(s, seed, LP, LS, LK, LV, LB, LE, LW, LL):
        s.LP, s.LS, s.LK, s.LV, s.LB, s.LE, s.LW, s.LL = LP, LS, LK, LV, LB, LE, LW, LL
        s.P, s.S, s.K = 1 << LP, 1 << LS, 1 << LK
        s.LN, s.G, s.WPB = LS - 3, s.S // s.K, 1 << (LS - 3)
        s.r = np.random.default_rng(seed)
        s.lines = []
        # what the memories hold
        s.F = [np.zeros((1 << LV, s.S << LB), np.int64) for _ in range(2)]; s.cur = 0      # X is the buffer in use
        s.E_src = np.zeros((s.P, 1 << LE), np.int64)
        s.E_val = np.zeros((s.P, 1 << LE), np.int64)
        s.row = np.zeros((1 << LV, 2), np.int64)                         # first, count
        s.W = np.zeros((1 << LW, s.K, s.S), np.int64)
        s.B = np.zeros((1 << (LL + LB + LS - LK), s.K), np.int64)
        s.T = [None] * (1 << LL)
        s.stat = dict(runs=0, layers=0, edges=0, empty=0, full_rows=0, sat_t=0, sat_t_neg=0, sat_y=0, sat_y_neg=0, relu=0,
                      maxi=0, top_sum=0, low_sum=0, top_acc=0, low_acc=0, values=0, collisions=0)

    @property
    def X(s): return s.F[s.cur]
    @X.setter
    def X(s, x): s.F[s.cur] = x

    def op(s, o, a, d):
        if o in (8, 9, 12, 14): s.cur = 0                               # a reset selects the first buffer
        s.lines.append((o << 92) | (int(a) << 64) | (int(d) & (1 << 64) - 1))
    def write(s, sel, addr, data, with_start=False): s.op(2 if with_start else 1, sel << 25 | int(addr), data)

    # ---- loading, a python copy is kept of everything ----
    def pack(s, v, bits): return sum((int(x) & ((1 << bits) - 1)) << (bits * i) for i, x in enumerate(v))
    def feature_word(s, v, w, n, ws=False):
        s.write(0, (v << s.LB | w) << s.LN | n, s.pack(s.X[v, w*s.S + 8*n:][:8], 8), ws)
    def features(s, nodes, words, data):
        for i, v in enumerate(nodes):
            s.X[v, :words*s.S] = data[i]
            for w in range(words):
                for n in range(s.WPB): s.feature_word(v, w, n)
    def edge(s, pe, i, src, val, ws=False):
        s.E_src[pe, i], s.E_val[pe, i] = src, val
        s.write(1, pe << s.LE | i, (int(val) & 0xffff) << 32 | int(src), ws)
    def set_row(s, v, first, cnt, ws=False):
        s.row[v] = first, cnt
        s.write(2, v, int(cnt) << 32 | int(first), ws)
    def weight_word(s, a, data, only=None, ws=False):
        s.W[a] = data
        f = s.W[a].reshape(-1)
        for n in range(s.K*s.S//8) if only is None else [only]: s.write(3, a << (s.LK + s.LN) | n, s.pack(f[8*n:8*n+8], 8), ws)
    def bias_word(s, a, data, ws=False):
        s.B[a] = data
        for n in range(s.K//2): s.write(4, a << (s.LK - 1) | n, s.pack(s.B[a][2*n:2*n+2], 32), ws)
    def layer(s, l, bi, bo, wb, bb, m, maxi, relu, sa, sr, ws=False):
        s.T[l] = (bi, bo, wb, bb, m, maxi, relu, sa, sr)
        s.write(5, l, (bi-1) << 60 | (bo-1) << 56 | bb << 44 | wb << 32 | m << 16 | maxi << 13 | relu << 12 | sa << 6 | sr, ws)
    def matrix(s, bi, bo, wb, data):                                     # data[input][output]
        for w in range(bo):
            for i in range(bi*s.G):
                s.weight_word((wb + w*bi*s.G + i) % len(s.W), data[i*s.K:(i+1)*s.K, w*s.S:(w+1)*s.S])

    # ---- large areas ----
    def fill(s, sel, mode, n, seed):
        s.op(4, sel << 25, mode << 60 | n << 32 | seed)
        i = np.arange({0: n << (s.LB + s.LN), 1: s.P << s.LE, 2: n}[sel])
        h, g = mix(seed, 2*i).astype(np.int64), mix(seed, 2*i + 1).astype(np.int64)
        if sel == 0:                                                    # random bytes
            b = np.concatenate([(g[:, None] >> 8*np.arange(4)) & 255, (h[:, None] >> 8*np.arange(4)) & 255], 1)
            s.X[:n] = ((b ^ 128) - 128).reshape(n, -1)
        if sel == 1 and mode == 0:                                      # random values, any source
            s.E_val[:] = ((h & 0xffff ^ 0x8000) - 0x8000).reshape(s.P, -1); s.E_src[:] = (g & (1 << s.LV) - 1).reshape(s.P, -1)
        if sel == 1 and mode == 1:                                      # the extreme values, the own first node
            p = np.arange(s.P)[:, None]; s.E_src[:] = p; s.E_val[:] = np.where(p % 2 == 1, 32767, -32768)
        if sel == 2: s.row[:n, 0] = g & (1 << s.LE) - 1; s.row[:n, 1] = (h & 15) % 13     # 0..12 edges
    def signature(s, n, words):
        b = s.X[:n].reshape(-1, 8).astype(np.uint64) & np.uint64(255); sh = np.uint64(8)*np.arange(4, dtype=np.uint64)
        lo, hi = (b[:, :4] << sh).sum(1), (b[:, 4:] << sh).sum(1); i = np.arange(len(b), dtype=np.uint64)
        use = (i >> np.uint64(s.LN)) % np.uint64(1 << s.LB) < np.uint64(words)
        s.op(13, words, n << 32 | int((mix(7, lo ^ i) + mix(8, hi ^ i))[use].sum() & np.uint64(M32)))

    # ---- the function ----
    def aggregate(s, N, bi, maxi):
        A = np.zeros((N, bi*s.S), np.int64)
        for v in range(N):
            f, c = s.row[v]
            if c == 0: continue
            i = (f + np.arange(c)) % (1 << s.LE)
            t = s.X[s.E_src[v % s.P, i], :bi*s.S] * s.E_val[v % s.P, i][:, None]
            A[v] = t.max(0) if maxi else t.sum(0)
        return A
    def quant(s, A, sa): return np.clip((A + ((1 << sa) >> 1)) >> sa, -32768, 32767)
    def weights(s, bi, bo, wb):
        W = np.zeros((bi*s.S, bo*s.S), np.int64)
        for w in range(bo):
            for i in range(bi*s.G): W[i*s.K:(i+1)*s.K, w*s.S:(w+1)*s.S] = s.W[(wb + w*bi*s.G + i) % len(s.W)]
        return W
    def biases(s, bo, bb): return np.concatenate([s.B[(bb + i) % len(s.B)] for i in range(bo*s.G)])
    def compute(s, N, l, count=True):
        bi, bo, wb, bb, m, maxi, relu, sa, sr = s.T[l]
        A = s.aggregate(N, bi, maxi); t = s.quant(A, sa)
        acc = t @ s.weights(bi, bo, wb)
        z = ((acc + s.biases(bo, bb)) * m + ((1 << sr) >> 1)) >> sr
        if relu: z = np.maximum(z, 0)
        Y = np.clip(z, -128, 127)
        if count:
            q, c = s.stat, s.row[:N, 1]
            raw = (A + ((1 << sa) >> 1)) >> sa
            q['layers'] += 1; q['edges'] += int(c.sum()); q['empty'] += int((c == 0).sum()); q['full_rows'] += int((c == 1 << s.LE).sum())
            q['sat_t'] += int((raw > 32767).sum()); q['sat_t_neg'] += int((raw < -32768).sum())
            q['sat_y'] += int((z > 127).sum()); q['sat_y_neg'] += int((z < -128).sum())
            q['relu'] += relu; q['maxi'] += maxi; q['values'] += Y.size
            q['top_sum'] = max(q['top_sum'], int(A.max())); q['low_sum'] = min(q['low_sum'], int(A.min()))
            q['top_acc'] = max(q['top_acc'], int(acc.max())); q['low_acc'] = min(q['low_acc'], int(acc.min()))
        return Y

    # ---- clocks of a layer without collisions, and with every request waiting for all other PEs ----
    def clocks(s, N, l, wait):
        bi, bo = s.T[l][:2]; worst = 0
        for p in range(min(s.P, N)):
            rows = range(p, N, s.P)
            t = 0; free = [-9, -9]; dense = 0                            # t: first waiting clock of a row
            for v in rows:
                c = max(int(s.row[v, 1]), 1)
                desc = max(t + 1, free[0] + 2)                           # clock in which the row word is taken
                end = desc + c*bi*wait                                   # last edge handed over
                ready = end + 9
                dense = max(ready, dense + 1) + bi*bo*s.G - 1            # last clock of the dense part
                free = [free[1], dense]; t = end + 1
            worst = max(worst, dense)
        return worst
    def exchange(s, N, Y):
        """a layer writes nodes 0..N-1 and its own output words into the other buffer, which then takes the place of the first"""
        s.F[1 - s.cur][:N, :Y.shape[1]] = Y; s.cur ^= 1
    def run(s, N, L, busy_access=False, reset_after=None, check=True):
        lo = hi = 0; bi = None
        for l in range(L):
            f = s.collisions(N, l)
            lo += s.clocks(N, l, 1) + 21 + s.LK + s.G                    # the rest is the length of the pipeline
            hi += s.clocks(N, l, s.P if f else 1) + 21 + s.LK + s.G
            if reset_after is None:
                s.exchange(N, s.compute(N, l))
        if reset_after is not None: s.op(8, (L-1) << 24 | N, reset_after); return
        s.stat['runs'] += 1
        s.op(6 if busy_access else 5, (L-1) << 24 | N, hi + 1 << 32 | lo + 1)
        if check: s.read(range(N), s.T[L-1][1])
    def collisions(s, N, l):
        for v in range(N):
            f, c = s.row[v]
            if c and (s.E_src[v % s.P, (f + np.arange(c)) % (1 << s.LE)] % s.P != v % s.P).any():
                s.stat['collisions'] += 1; return True
        return False
    def read(s, nodes, words, with_start=False):
        for v in nodes:
            for w in range(words):
                for n in range(s.WPB):
                    s.op(7 if with_start else 3, (v << s.LB | w) << s.LN | n, s.pack(s.X[v, w*s.S + 8*n:][:8], 8))
    def checks(s):
        n = [1]*len(s.lines); f = [(x >> 92, x >> 64 & (1 << 28) - 1, x & (1 << 64) - 1) for x in s.lines]
        for i, (o, a, d) in enumerate(f):
            if o == 9:
                for j in range(i + 1, i + 1 + a): n[j] = len(range(d & M32, (d >> 32 & 0xffff) + 1, d >> 48))
        return sum(k for k, (o, a, d) in zip(n, f) if o in (3, 7, 13))
    def save(s, name):
        s.op(0, 0, 0); s.stat['NL'] = len(s.lines); s.stat['CHECKS'] = s.checks()
        with open(name, 'w') as f: f.write(''.join('%024x\n' % x for x in s.lines))
        n = os.path.basename(name)[4].upper() + ('S' if os.path.basename(name).startswith('cut') else '')
        Script.sizes.append(f"localparam int NL_{n} = {s.stat['NL']}, CHECKS_{n} = {s.stat['CHECKS']};\n")
        print(os.path.basename(name), len(s.lines), 'lines', s.stat)

    # ---- random material ----
    def bytes_(s, shape):
        k = s.r.integers(4)
        if k == 0: return s.r.integers(-128, 128, shape)
        if k == 1: return s.r.integers(-9, 10, shape)
        if k == 2: return np.where(s.r.integers(2, size=shape) == 1, 127, -128)
        return s.r.integers(-128, 128, shape) * (s.r.integers(4, size=shape) == 0)
    def graph(s, N, local=False, bank=None):
        for p in range(min(s.P, N)):
            rows = np.arange(p, N, s.P); room = 1 << s.LE; pos = int(s.r.integers(room))
            order = s.r.permutation(rows)
            for v in order:
                k = s.r.integers(6)
                c = [0, 1, 2, int(s.r.integers(2, 8)), int(s.r.integers(2, 8)), int(s.r.integers(1, max(2, room // 2)))][k]
                c = min(c, room)
                if room >= c and c:
                    for i in range(c):
                        if local: u = s.r.integers((N - 1 - p) // s.P + 1) * s.P + p
                        elif bank is not None: u = s.r.integers((N - 1 - bank) // s.P + 1) * s.P + bank
                        else: u = s.r.integers(N)
                        s.edge(p, (pos + i) % (1 << s.LE), u, s.r.integers(-32768, 32768) if s.r.integers(3) else s.r.integers(-200, 200))
                    s.set_row(v, pos, c); pos = (pos + c) % (1 << s.LE); room -= c
                else: s.set_row(v, int(s.r.integers(1 << s.LE)), 0)
    def random_layer(s, N, l, bi, bo, maxi=None, wb=None, bb=None):
        """shifts and factor follow the size of the values, so that most results are in range and some are limited"""
        r = s.r
        wb = int(r.integers(len(s.W))) if wb is None else wb; bb = int(r.integers(len(s.B))) if bb is None else bb
        maxi = int(r.integers(3) == 0) if maxi is None else maxi
        big = max(1, int(np.abs(s.aggregate(N, bi, maxi)).max()))
        sa = int(np.clip(big.bit_length() - 15 + r.integers(-1, 4), 0, s.LE + 23))
        s.matrix(bi, bo, wb, s.bytes_((bi*s.S, bo*s.S)))
        s.layer(l, bi, bo, wb, bb, 1, maxi, 0, sa, 0)
        acc = s.quant(s.aggregate(N, bi, maxi), sa) @ s.weights(bi, bo, wb)
        top = max(1, int(np.abs(acc).max()))
        for i in range(bo*s.G): s.bias_word((bb + i) % len(s.B), r.integers(-top // 2 - 1, top // 2 + 1, s.K))
        m = int(r.integers(1, 65536)); sr = int(np.clip((top*m).bit_length() - 7 + r.integers(-2, 2), 0, 48))
        s.layer(l, bi, bo, wb, bb, m, maxi, int(r.integers(2)), sa, sr)
    def random_test(s, N, L, busy=False, reload=True, **kw):
        s.graph(N, **kw)
        while True:                                                     # the layers have to fit into the weight memory
            b = [int(x) for x in s.r.integers(1, (1 << s.LB) + 1, L + 1)]
            if not reload: b[0] = s.last_words
            if sum(b[l]*b[l+1]*s.G for l in range(L)) <= len(s.W) and sum(b[1:])*s.G <= len(s.B): break
        if reload: s.features(range(N), b[0], s.bytes_((N, b[0]*s.S)))
        X0 = s.X.copy(); wb = int(s.r.integers(len(s.W))); bb = int(s.r.integers(len(s.B)))
        for l in range(L):                                              # one after the other from any place, around the end
            s.random_layer(N, l, b[l], b[l+1], None, wb, bb)
            wb = (wb + b[l]*b[l+1]*s.G) % len(s.W); bb = (bb + b[l+1]*s.G) % len(s.B)
            Y = s.compute(N, l, False); s.X[:N, :Y.shape[1]] = Y
        s.X = X0
        s.run(N, L, busy); s.last_words, s.last_N = b[L], N

def extremes(s, few=False):
    """the largest and the smallest value of every sum, and the ends of the shifts"""
    N, F = s.P, s.S << s.LB; n = 1 << s.LE; B = 1 << s.LB
    for sx, se, sw in ((-128, -32768, 127), (127, -32768, 127), (-128, 32767, -128), (-128, -32768, -128), (127, -32768, -128)):
        s.features(range(N), B, np.full((N, F), sx))
        for p in range(s.P):
            for i in range(n): s.edge(p, i, int(s.r.integers(N)), se)
            s.set_row(p, int(s.r.integers(n)), n)
        s.matrix(B, 1, 0, np.full((F, s.S), sw))
        A = int(s.aggregate(N, B, 0)[0, 0]); up = A.bit_length()
        k = 0
        # with the largest shift only the rounding is left of the sum, which then takes one bit more than the sum
        ends = ((65535, 41), (65535, 48), (1, 24), (65535, 40))
        for sa, bias, scale in ((max(0, up - 15), 2**31 - 1, ends), (up - 16, -2**31, ends), (s.LE + 23, 0, ((65535, 24), (1, 6)))):
            for i in range(s.G): s.bias_word(i, np.full(s.K, bias))
            for m, sr in scale:
                k += 1
                if few and k not in (1, 5, 9): continue
                s.features(range(N), B, np.full((N, F), sx))
                s.layer(0, B, 1, 0, 0, m, 0, 0, sa, sr); s.run(N, 1)
    # shifts of 0, every weight and every input on its own place: an identity over the sources of one edge
    s.features(range(N), B, s.r.integers(-128, 128, (N, F)))
    for p in range(s.P): s.edge(p, 0, (p + 1) % N, 1); s.set_row(p, 0, 1)
    I = np.zeros((F, F), np.int64); I[np.arange(F), np.arange(F)] = 1
    if F // s.K * B <= len(s.W):
        s.matrix(B, B, 0, I)
        for i in range(B*s.G): s.bias_word(i, np.zeros(s.K, np.int64))
        s.layer(0, B, B, 0, 0, 1, 0, 0, 0, 0); s.run(N, 1)
        s.matrix(B, B, 0, -I); s.run(N, 1)                              # -128 becomes 127
    # rounding halves of both signs in both places
    s.features(range(N), 1, s.r.integers(-128, 128, (N, s.S)))
    s.matrix(1, 1, 0, I[:s.S, :s.S])
    s.layer(0, 1, 1, 0, 0, 1, 0, 0, 1, 1); s.run(N, 1)

def host_cases(s):
    """accesses around start: each kind of write with start, a read with start, reads while the run begins"""
    N = min(3*s.P + 1, 1 << s.LV)
    s.graph(N); s.features(range(N), 2, s.r.integers(-128, 128, (N, 2*s.S)))
    s.random_layer(N, 0, 2, 2, 0)
    for k in range(6):
        s.features(range(N), 2, s.r.integers(-128, 128, (N, 2*s.S)))
        bi, bo, wb, bb, m, maxi, relu, sa, sr = s.T[0]
        used = [v for v in range(N) if s.row[v, 1]]
        v = int(s.r.choice(used)); f = int(s.row[v, 0]); p = v % s.P
        if k == 0:
            u = int(s.E_src[p, f]); s.X[u, :8] = -s.X[u, :8] // 2 - 5; s.feature_word(u, 0, 0, True)
        if k == 1: s.edge(p, f, s.E_src[p, f], -int(s.E_val[p, f]) // 2 - 9999, True)
        if k == 2: s.set_row(v, f, 0, True)
        if k == 3:
            w = s.W[wb].copy(); w.reshape(-1)[:8] = s.r.integers(-128, 128, 8); s.weight_word(wb, w, 0, True)
        if k == 4:
            b = s.B[bb].copy(); b[:2] = [2**30, -2**30]
            s.B[bb] = b; s.write(4, bb << (s.LK - 1), s.pack(b[:2], 32), True)
        if k == 5: s.layer(0, bi, bo, wb, bb, m ^ 0x5a5a, maxi, 1 - relu, sa, sr, True)
        s.run(N, 1, k % 2 == 1)
    # a start in the done clock, then a write in the done clock
    s.random_layer(N, 0, 2, 2, 0); s.run(N, 1, check=False); s.run(N, 1, check=False)
    s.X[3, :8] = s.r.integers(-128, 128, 8); s.feature_word(3, 0, 0); s.read(range(N), 2)
    # a read in the clock of start, in the done clock and right after a write to the same word
    s.random_layer(N, 0, 2, 1, 0)
    s.op(7, (5 << s.LB | 1) << s.LN, s.pack(s.X[5, s.S:s.S+8], 8))
    s.run(N, 1)
    for i in range(12):
        v = int(s.r.integers(N)); s.X[v, :8] = s.r.integers(-128, 128, 8); s.feature_word(v, 0, 0)
        s.op(3, (v << s.LB) << s.LN, s.pack(s.X[v, :8], 8))

def older(s, tests=12):
    """nodes and words a layer does not write: the host, the next layer and the next run find the older content there"""
    N, r = 2*s.P, s.r
    s.features(range(N), 2, r.integers(-128, 128, (N, 2*s.S)))
    for i in range(tests + 2):
        n = N if i < 2 else int(r.integers(1, N)); L = 1 if i < 2 else int(r.integers(1, min(3, 1 << s.LL) + 1))
        if i > 2 and r.integers(2): s.features(range(N), 2, r.integers(-128, 128, (N, 2*s.S)))
        s.graph(N)                                                      # sources among all N nodes, n of them computed
        F, cur = [x.copy() for x in s.F], s.cur
        for l in range(L):                                              # one or two words, whatever the layer before wrote
            bi, bo = (2, 2) if i < 2 else (int(x) for x in r.integers(1, 3, 2))
            s.random_layer(n, l, bi, bo, None, l*4*s.G, l*2*s.G); s.exchange(n, s.compute(n, l, False))
        s.F, s.cur = F, cur
        s.run(n, L, check=False); s.read(range(N), 2)

def functional(seed, tests, name, few=False, **par):
    s = Script(seed, **par); top = 1 << s.LV
    sizes = [1, s.P - 1, s.P + 1, top] if few else [1, s.P - 1, s.P, s.P + 1, top, top - 1]
    for i in range(tests):
        N = sizes[i] if i < len(sizes) else int(s.r.integers(1, min(top, 6*s.P) + 1))
        L = 1 << s.LL if i == 3 else int(s.r.integers(1, min(4, 1 << s.LL) + 1))
        kw = {0: {}, 1: dict(local=True), 2: dict(bank=int(s.r.integers(min(s.P, N))))}[i % 3]
        s.random_test(N, L, busy=i % 4 == 2, **kw)
        if i % 5 == 4:                                                  # go on from the results
            s.random_test(s.last_N, 1, reload=False)
        if i % 3 == 1: s.op(11, 0, int(s.r.integers(1, 9)))
    host_cases(s); extremes(s, few); older(s)
    s.save(name)

def resets(seed, name, step=1, probes=60, **par):
    """a reset in every clock of a program of two layers, and of a single layer that is started again at once"""
    s = Script(seed, **par); N = 2*s.P + 1
    X = s.r.integers(-128, 128, (N, 2*s.S))
    def program(L):
        s.graph(N); s.features(range(N), 2, X); s.X[:N] = X
        for l in range(L):
            s.random_layer(N, l, 2 - l, 1 + l, l, l*(2*s.G + 1), l*2*s.G); s.X[:N, :(1+l)*s.S] = s.compute(N, l, False)
        s.X[:N] = X
    def sweep(L, last, lines, first=0, step=step):
        """lines() appends what follows each reset; its result has to be the same every time"""
        i = len(s.lines); s.op(9, 0, 0); lines()
        s.lines[i] = 9 << 92 | (len(s.lines) - i - 1) << 64 | step << 48 | last << 32 | first
    program(2); s.run(N, 2); s.op(11, 0, 5)
    hi = max(x >> 32 & M32 for x in s.lines if x >> 92 == 5)
    def again(): s.features(range(N), 2, X); s.run(N, 2); s.op(11, 0, 5)     # the reads come back
    sweep(2, hi + 2, again)
    # one layer: the first buffer keeps the features, so the next run can start in the clock after the reset
    s.op(11, 0, 5); s.op(12, 0, 0); program(1); s.op(12, 0, 0); s.run(N, 1); s.op(11, 0, 5)
    lo, hi = [(x & M32, x >> 32 & M32) for x in s.lines if x >> 92 == 5][-1]
    s.op(12, 0, 0)
    def at_once(): s.X[:N] = X; s.run(N, 1); s.op(11, 0, 5); s.op(12, 0, 0)
    sweep(1, hi - 1, at_once)
    if step > 1: sweep(1, hi - 1, at_once, lo - 3, 1)                    # the end of the run in every clock
    # accesses in the clock of a reset and reads on their way
    s.X[:N] = X
    for i in range(probes):
        s.op(12, 0, 0); s.read([int(s.r.integers(N))], 2); s.op(11, 0, 5)
    for i in range(1, 5):
        s.op(14, i, 0); s.op(11, 0, 8)
    s.read(range(N), 2); s.run(N, 1)
    s.save(name)

def default(seed, name, **par):
    s = Script(seed, **par); V = 1 << s.LV
    # all nodes, sources anywhere, edges in all of the edge memory
    s.fill(0, 0, V, 11); s.fill(1, 0, 0, 12); s.fill(2, 0, V, 13)
    s.random_layer(V, 0, 1, 1, 0, None, None); s.run(V, 1, check=False)
    s.read([int(x) for x in s.r.integers(V, size=40)] + [0, V - 1], 1)
    s.signature(V, 1)                                                    # the results of all nodes
    # after one layer the other words are those of the other buffer: written again before the next use
    s.fill(0, 0, V, 14); s.signature(V, 1 << s.LB)
    # all 256 features in and out, two layers, weights around the end of the memory
    N = 2*s.P + 5; B = 1 << s.LB
    for v in range(N):
        c = int(s.r.integers(0, 5)); s.set_row(v, 40*(v >> s.LP), c)
        for i in range(c): s.edge(v % s.P, 40*(v >> s.LP) + i, int(s.r.integers(N)), int(s.r.integers(-32768, 32768)))
    s.random_layer(N, 0, B, B, 0, len(s.W) - 100, len(s.B) - 9)
    X = s.X.copy(); s.X[:N] = s.compute(N, 0, False)
    s.random_layer(N, 1, B, 2, 1, 1000, 100); s.X = X; s.run(N, 2)
    # the longest rows with the largest sums of either sign
    s.features(range(2), 1, np.full((2, s.S), -128)); s.fill(1, 1, 0, 0)
    for v in range(2): s.set_row(v, 77, 1 << s.LE)
    s.matrix(1, 1, 0, s.r.integers(-128, 128, (s.S, s.S)))
    for i in range(s.G): s.bias_word(i, s.r.integers(-2**15, 2**15, s.K))
    s.layer(0, 1, 1, 0, 0, 40000, 0, 0, s.LE + 17, 25); s.run(2, 1)
    s.save(name)

# ---------------------------------------------------------------- short scripts for the widths of the larger configurations
def cut_wide(seed, name, **par):
    """32 PEs, 8 outputs per clock: all nodes, one word in and two out, weights in the upper half of their memory"""
    s = Script(seed, **par); N = 1 << s.LV
    s.features(range(N), 1, s.r.integers(-128, 128, (N, s.S)))
    for v in range(N):
        c = int(s.r.integers(0, 4)); f = int(s.r.integers(1 << s.LE)) if v < s.P else int(s.row[v - s.P].sum()) % (1 << s.LE)
        s.set_row(v, f, c)
        for i in range(c): s.edge(v % s.P, (f + i) % (1 << s.LE), int(s.r.integers(N)), int(s.r.integers(-32768, 32768)))
    s.random_layer(N, 0, 1, 2, 0, len(s.W) - 5, 1); s.run(N, 1, check=False)
    s.read(range(1, N, 2), 2); s.read(range(0, N, 16), 2)
    s.save(name)

def cut_long(seed, name, **par):
    """8 PEs, 8 words of 32 features: the largest sums of either sign over all inputs, then one word in and all words out"""
    s = Script(seed, **par); N, B, n = 2, 1 << s.LB, 1 << s.LE; F = s.S * B
    s.matrix(B, 1, 0, np.full((F, s.S), -128))
    for i in range(s.G): s.bias_word(i, np.full(s.K, 0))
    for v in (-32768, 32767):                                            # total -32767 * 2^15, then 2^30
        for p in range(N):
            for i in range(n): s.edge(p, i, p, v)
            s.set_row(p, 5, n)
        s.features(range(N), B, np.full((N, F), -128))
        s.layer(0, B, 1, 0, 0, 1, 0, 0, s.LE + 6, 24); s.run(N, 1)
    assert s.stat['top_acc'] == 1 << 30 and s.stat['low_acc'] == -32767 << 15
    N = s.P + 3; s.graph(N); s.features(range(N), B, s.r.integers(-128, 128, (N, F)))
    s.random_layer(N, 0, 1, B, 1, 200, 0); s.run(N, 1)
    # the input word matters: one weight per output, on inputs of every word
    d = np.zeros((F, s.S), np.int64); d[np.arange(s.S) * (s.S * B // s.S) + np.arange(s.S) % B, np.arange(s.S)] = 100
    s.features(range(N), B, s.r.integers(-128, 128, (N, F))); s.matrix(B, 1, 64, d)
    big = max(1, int(np.abs(s.aggregate(N, B, 0)).max())); sa = max(0, big.bit_length() - 15)
    s.layer(0, B, 1, 64, 0, 40000, 0, 0, sa, 30); s.run(N, 1)
    s.save(name)

def cut_default(seed, name, **par):
    """default size: sources among all nodes, edge lists anywhere, all words in and out, two layers, the ends of the memories"""
    s = Script(seed, **par); V, B, N = 1 << s.LV, 1 << s.LB, 2*s.P + 1
    s.fill(0, 0, V, 21); s.fill(1, 0, 0, 22); s.fill(2, 0, V, 23)
    s.set_row(N - 1, (1 << s.LE) - 2, 5)                                 # around the end of the edge memory
    s.read([0, V // 2, V - 1], B)
    # a short run brings up the other buffer, which is then filled too: any source holds a known word in both
    s.random_layer(2, 0, 1, 1, 0, 0, 0); s.layer(0, 1, 1, 0, 0, s.T[0][4], 0, 0, 33, s.T[0][8])       # the sums vanish
    s.run(2, 1); s.fill(0, 0, V, 24)
    X = [x.copy() for x in s.F]
    s.random_layer(N, 0, B, 1, 0, len(s.W) - 30, len(s.B) - 3); s.exchange(N, s.compute(N, 0, False))
    s.random_layer(N, 1, 1, B, 1, 900, 40)
    s.F, s.cur = X, 1; s.run(N, 2, check=False)
    s.signature(N, B); s.read([0, 1, s.P - 1, s.P, N - 1], B)
    s.save(name)

if __name__ == '__main__':
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    functional(1, 14, d + '/vec_a.hex', LP=2, LS=4, LK=1, LV=6, LB=2, LE=6, LW=9, LL=3)
    functional(2, 4, d + '/vec_b.hex', few=True, LP=3, LS=5, LK=2, LV=7, LB=3, LE=7, LW=9, LL=2)
    functional(3, 5, d + '/vec_c.hex', few=True, LP=5, LS=4, LK=3, LV=7, LB=1, LE=5, LW=6, LL=1)
    resets(4, d + '/vec_r.hex', LP=2, LS=4, LK=2, LV=5, LB=1, LE=4, LW=5, LL=1)
    default(5, d + '/vec_d.hex', LP=4, LS=5, LK=2, LV=15, LB=3, LE=15, LW=11, LL=3)
    resets(6, d + '/cut_r.hex', step=7, probes=12, LP=2, LS=4, LK=2, LV=5, LB=1, LE=4, LW=5, LL=1)
    cut_wide(7, d + '/cut_c.hex', LP=5, LS=4, LK=3, LV=7, LB=1, LE=5, LW=6, LL=1)
    cut_long(8, d + '/cut_b.hex', LP=3, LS=5, LK=2, LV=7, LB=3, LE=7, LW=9, LL=2)
    cut_default(9, d + '/cut_d.hex', LP=4, LS=5, LK=2, LV=15, LB=3, LE=15, LW=11, LL=3)
    with open(d + '/tb_sizes.svh', 'w') as f:
        f.write('// lines of the scripts and words they compare, written by gen_vectors.py\n' + ''.join(Script.sizes))
