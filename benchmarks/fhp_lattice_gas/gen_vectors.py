#!/usr/bin/env python3
"""Reference model + vectors for tb_fhp_lattice_gas.
Usage: gen_vectors.py ROWS COLS -> vec<R>x<C>/init.hex, vec<R>x<C>/exp.hex
Values are {obstacle, p[5:0]} per site, listed from the last site down to site 0 (shift order).
exp.hex holds the lattice after the checkpoints in CHECKS (cumulative steps)."""
import os, random, sys
R, C = int(sys.argv[1]), int(sys.argv[2])
RUNS = [1, 7, 40]                       # steps per run; a checkpoint after each
rnd = random.Random(5)
p = [[sum((rnd.random() < 0.3) << d for d in range(6)) for _ in range(C)] for _ in range(R)]
ob = [[int(rnd.random() < 0.05) for _ in range(C)] for _ in range(R)]
rng = [[int(c in ((r * 37 + 11) % C, (r * 101 + 3) % C)) for c in range(C)] for r in range(R)]

def rot(x, k): return ((x << k) | (x >> (6 - k))) & 63
def collide(x, chi, o):
    if o: return rot(x, 3)
    if x in (0b001001, 0b010010, 0b100100): return rot(x, 1) if chi else rot(x, 5)
    if x in (0b010101, 0b101010): return x ^ 63
    return x

def step():
    global p, rng
    post = [[collide(p[r][c], rng[r][c], ob[r][c]) for c in range(C)] for r in range(R)]
    n = [[0] * C for _ in range(R)]
    for r in range(R):
        od, rn, rs = r % 2, (r - 1) % R, (r + 1) % R
        for c in range(C):
            ce, cw, cne, cnw = (c + 1) % C, (c - 1) % C, (c + od) % C, (c + od - 1) % C
            b = [post[r][cw] >> 0 & 1, post[rs][cnw] >> 1 & 1, post[rs][cne] >> 2 & 1,
                 post[r][ce] >> 3 & 1, post[rn][cne] >> 4 & 1, post[rn][cnw] >> 5 & 1]
            n[r][c] = sum(bit << d for d, bit in enumerate(b))
    p = n
    rng = [[rng[r][(c - 1) % C] ^ (rng[r][c] | rng[r][(c + 1) % C]) for c in range(C)] for r in range(R)]

def dump(f):
    for i in reversed(range(R * C)):
        r, c = divmod(i, C)
        f.write(f"{(ob[r][c] << 6) | p[r][c]:02x}\n")

out = f"vec{R}x{C}"; os.makedirs(out, exist_ok=True)
with open(f"{out}/init.hex", "w") as f: dump(f)
with open(f"{out}/exp.hex", "w") as f:
    for n in RUNS:
        for _ in range(n): step()
        dump(f)
tot = sum(bin(p[r][c]).count("1") for r in range(R) for c in range(C))
print(f"{R}x{C}: {tot} particles after {sum(RUNS)} steps")
