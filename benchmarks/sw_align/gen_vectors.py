#!/usr/bin/env python3
"""Test vectors + expected Smith-Waterman (Gotoh) scores for tb_sw_align.
Usage: gen_vectors.py [QLEN]. Writes vec<QLEN>/{qry,db,dlen,exp}.hex (read by the TB with $readmemh)."""
import os, random, sys
ARRAYS, NSEQ, MAXL = 8, 7, 800
QLEN = int(sys.argv[1]) if len(sys.argv) > 1 else 64
out = f"vec{QLEN}"; os.makedirs(out, exist_ok=True); os.chdir(out)
CFGS = [(2, 3, 5, 2), (1, 1, 2, 1)]          # (match, mismatch, gap open, gap extend)
rnd = random.Random(99)
qry = [[rnd.randrange(4) for _ in range(QLEN)] for _ in range(ARRAYS)]
dlen = [300, 1, 700, 50, 450, 2, 600]
db = []
for s, L in enumerate(dlen):
    d = [rnd.randrange(4) for _ in range(L)]
    if L > 100:                                # plant a mutated query segment
        src, off = s % ARRAYS, (37 * s) % (QLEN // 2)
        j = 0
        while j < L - 60 and off + j < QLEN:
            b = qry[src][off + j]
            d[30 + j] = (3 - b) if rnd.randrange(32) == 0 else b
            j += 1
    db.append(d)

def sw(q, d, ma, mi, go, ge):
    n = len(q); H = [0] * (n + 1); E = [0] * (n + 1); best = 0
    for c in d:
        Hn = [0] * (n + 1); F = 0
        for i in range(1, n + 1):
            e = max(H[i] - go, E[i] - ge, 0)
            F = max(Hn[i - 1] - go, F - ge, 0)
            hd = H[i - 1] + ma if q[i - 1] == c else max(H[i - 1] - mi, 0)
            h = max(hd, e, F)
            E[i] = e; Hn[i] = h
            if h > best: best = h
        H = Hn
    return best

with open("qry.hex", "w") as f:
    for a in range(ARRAYS):
        for b in qry[a]: f.write(f"{b:x}\n")
with open("db.hex", "w") as f:
    for s in range(NSEQ):
        for j in range(MAXL): f.write(f"{db[s][j] if j < dlen[s] else 0:x}\n")
with open("dlen.hex", "w") as f:
    for L in dlen: f.write(f"{L:x}\n")
with open("exp.hex", "w") as f:
    for cfg in CFGS:
        for s in range(NSEQ):
            for a in range(ARRAYS): f.write(f"{sw(qry[a], db[s], *cfg):x}\n")
