#!/usr/bin/env python3
"""Puzzles for tb_sudoku_solver. Usage: gen_puzzles.py BS -> puzzles_<BS>.hex
Format: count, then per puzzle: status (1 = solvable, 0 = unsat), then N*N cell values (0 = empty).
Solvable puzzles come from shuffled pattern grids with cells removed (solutions need not be
unique, the TB checks validity). Unsat puzzles are verified by an exhaustive DFS here."""
import random, sys
BS = int(sys.argv[1]); N = BS * BS
rnd = random.Random(77 + BS)

def full_grid():
    g = [[(BS * (r % BS) + r // BS + c) % N for c in range(N)] for r in range(N)]
    bands = rnd.sample(range(BS), BS); rows = [b * BS + r for b in bands for r in rnd.sample(range(BS), BS)]
    stacks = rnd.sample(range(BS), BS); cols = [s * BS + c for s in stacks for c in rnd.sample(range(BS), BS)]
    perm = rnd.sample(range(1, N + 1), N)
    return [[perm[g[r][c]] for c in cols] for r in rows]

def peers(i):
    r, c = divmod(i, N); br, bc = r // BS * BS, c // BS * BS
    s = {r * N + k for k in range(N)} | {k * N + c for k in range(N)}
    s |= {(br + a) * N + bc + b for a in range(BS) for b in range(BS)}
    s.discard(i); return s
PE = [peers(i) for i in range(N * N)]

def solve(g, limit=[0]):
    """DFS with MRV; returns True if solvable."""
    best, bc = None, None
    for i in range(N * N):
        if g[i] == 0:
            cand = set(range(1, N + 1)) - {g[p] for p in PE[i]}
            if not cand: return False
            if best is None or len(cand) < len(bc): best, bc = i, cand
    if best is None: return True
    for v in sorted(bc):
        g[best] = v
        if solve(g): g[best] = 0; return True
    g[best] = 0
    return False

puz = []
for k, keep in enumerate([0.6, 0.45, 0.38, 0.33, 0.30, 0.0]):
    sol = [v for row in full_grid() for v in row]
    p = [v if rnd.random() < keep else 0 for v in sol]
    puz.append((1, p))
# unsat puzzles: modify one given so that no direct conflict exists but the puzzle has no solution
tries = 0
while len([1 for s, _ in puz if s == 0]) < (2 if BS <= 3 else 1):
    sol = [v for row in full_grid() for v in row]
    p = [v if rnd.random() < 0.5 else 0 for v in sol]
    i = rnd.choice([j for j in range(N * N) if p[j] == 0])
    used = {p[q] for q in PE[i]}
    opts = [v for v in range(1, N + 1) if v not in used and v != sol[i]]
    if not opts: continue
    p[i] = rnd.choice(opts)
    tries += 1
    if BS > 3 and tries > 50: break
    if not solve(list(p)): puz.append((0, p))
with open(f"puzzles_{BS}.hex", "w") as f:
    f.write("%x\n" % len(puz))
    for s, p in puz:
        f.write("%x\n" % s)
        for v in p: f.write("%x\n" % v)
print(f"BS={BS}: {len(puz)} puzzles, statuses {[s for s, _ in puz]}")
