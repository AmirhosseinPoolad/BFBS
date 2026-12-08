#!/usr/bin/env python3
"""Test frames for ldpc_minsum. Usage: gen_vectors.py Z IMAX -> frames_<Z>.hex
Encodes random messages with the QC (3,6) code (shifts.txt mod Z; generator by GF(2)
elimination), BPSK + AWGN at several noise levels, 6-bit LLRs, and runs a bit-exact model of
the offset min-sum decoder. File: count, then per frame: ok, iters, NV LLRs (6-bit two's
complement), NV/32 decoded words."""
import sys, numpy as np
Z, IMAX = int(sys.argv[1]), int(sys.argv[2])
S = [[int(x) % Z for x in l.split()] for l in open("shifts.txt")]
NV, NC = 6 * Z, 3 * Z
H = np.zeros((NC, NV), np.uint8)
for i in range(3):
    for j in range(6):
        for k in range(Z): H[i*Z + k, j*Z + (k + S[i][j]) % Z] = 1
# null space of H over GF(2) -> generator rows
A = H.copy(); piv = []; r = 0
for c in range(NV):
    p = next((x for x in range(r, NC) if A[x, c]), None)
    if p is None: continue
    A[[r, p]] = A[[p, r]]
    for x in range(NC):
        if x != r and A[x, c]: A[x] ^= A[r]
    piv.append(c); r += 1
free = [c for c in range(NV) if c not in piv]
G = np.zeros((len(free), NV), np.uint8)
for t, f in enumerate(free):
    G[t, f] = 1
    for row, pc in enumerate(piv):
        if A[row, f]: G[t, pc] = 1
assert not ((H @ G.T) % 2).any()
rng = np.random.default_rng(9)

def decode(L):
    edges = [(i, j, k, j*Z + (k + S[i][j]) % Z) for i in range(3) for j in range(6) for k in range(Z)]
    q = {(i, j, k): L[v] for (i, j, k, v) in edges}
    for it in range(IMAX):
        r = {}
        for i in range(3):
            for k in range(Z):
                ins = [q[(i, j, k)] for j in range(6)]
                mg = [abs(x) for x in ins]; sg = [x < 0 for x in ins]
                m1 = m2 = 31; ix = 0
                for t in range(6):
                    if mg[t] < m1: m2 = m1; m1 = mg[t]; ix = t
                    elif mg[t] < m2: m2 = mg[t]
                ps = sum(sg) % 2
                o1, o2 = max(m1 - 1, 0), max(m2 - 1, 0)
                for j in range(6):
                    mm = o2 if ix == j else o1
                    r[(i, j, k)] = -mm if (ps ^ sg[j]) else mm
        tot = list(L); cont = {}
        for (i, j, k, v) in edges: tot[v] += r[(i, j, k)]
        hard = [1 if t < 0 else 0 for t in tot]
        ok = not ((H @ np.array(hard)) % 2).any()
        if ok or it == IMAX - 1: return ok, it + 1, hard
        for (i, j, k, v) in edges: q[(i, j, k)] = max(-31, min(31, tot[v] - r[(i, j, k)]))

frames = []
for sigma in (0.5, 0.7, 0.8, 0.85, 0.9, 1.0, 1.2):
    m = rng.integers(0, 2, len(free)); cw = (m @ G) % 2
    y = (1 - 2.0 * cw) + sigma * rng.standard_normal(NV)
    L = [int(max(-31, min(31, round(v * 2 / sigma**2 * 2)))) for v in y]
    ok, its, hard = decode(L)
    errs = int(np.sum(np.array(hard) != cw))
    frames.append((ok, its, L, hard)); print(f"sigma {sigma}: ok={ok} iters={its} bit errors vs codeword={errs}")
with open(f"frames_{Z}.hex", "w") as f:
    f.write("%x\n" % len(frames))
    for ok, its, L, hard in frames:
        f.write("%x\n%x\n" % (int(ok), its))
        for v in L: f.write("%02x\n" % (v & 63))
        for w in range(NV // 32): f.write("%08x\n" % sum(hard[32*w + b] << b for b in range(32)))
