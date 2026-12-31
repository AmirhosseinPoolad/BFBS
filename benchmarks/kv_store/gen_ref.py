#!/usr/bin/env python3
"""Writes ref.hex for tb_kv_store.sv: 30 hash masks, 160 keys for the small configurations, then for each
of five configurations 150 keys at chosen buckets, then the 2 hash masks of each of the two smallest
configurations and 8 key differences for the default size.

The masks restate the hash definition of kv_store.sv (successive xorshift64 outputs, table 0 bit 0
first) independently of the RTL; the testbench uses them to check where entries are stored.
Keys, for 8 buckets per table (3 index bits each):
  0..13   all in the same bucket of table 0 and in the same bucket of table 1
  14..33  all in one bucket of table 0, spread over table 1
  34..159 random, the last 16 being single-bit neighbours of earlier ones
Keys at chosen buckets, X being one bucket number, NP = 2 * ways:
  0..17        bucket X in both tables (for 15 index bits, 1 and 2 differ from 0 only in the upper / lower half)
  18..29       bucket X in table 0 and the bucket with all index bits inverted in table 1
  30+j*NP+i    bucket X ^ 2^j in both tables, i < NP: enough to fill all places there
Key differences: number 4*t+s lies within key bits 16*s..16*s+15 and changes no index bit of table t.
"""
import random

M64 = (1 << 64) - 1
LGB = 15
SEED = 0x9E3779B97F4A7C15


def masks(n, x=SEED):
    out = []
    for _ in range(n):
        x ^= (x << 13) & M64
        x ^= x >> 7
        x ^= (x << 17) & M64
        out.append(x)
    return out


def rank(rows):
    rows, r = list(rows), 0
    for bit in range(64):
        piv = next((i for i in range(r, len(rows)) if rows[i] >> bit & 1), None)
        if piv is None:
            continue
        rows[r], rows[piv] = rows[piv], rows[r]
        for i in range(len(rows)):
            if i != r and rows[i] >> bit & 1:
                rows[i] ^= rows[r]
        r += 1
    return r


def index(key, rows):
    return sum((bin(key & m).count("1") & 1) << b for b, m in enumerate(rows))


ms = masks(2 * LGB)
assert rank(ms) == 2 * LGB, "index bits are not independent"
rng = random.Random(63)
t0, t1 = ms[0:3], ms[3:6]


def pick(cond):
    while True:
        k = rng.getrandbits(64)
        if cond(k) and k not in keys:
            return k


keys = []
for _ in range(14):
    keys.append(pick(lambda k: index(k, t0) == 5 and index(k, t1) == 2))
for _ in range(20):
    keys.append(pick(lambda k: index(k, t0) == 3))
for _ in range(110):
    keys.append(pick(lambda k: True))
for i in range(16):
    keys.append(keys[i * 7] ^ (1 << (2 * i)))
assert len(set(keys)) == 160 and len({k & 0xFFFFFFFF for k in keys}) == 160


def xorshift(x):
    return masks(1, x)[0]


def solve(rows, want, kw):
    """random key of kw bits with index bits want[j] under rows[j], by elimination over GF(2)"""
    k = rng.getrandbits(kw)
    todo = [[m, (bin(k & m).count("1") & 1) ^ w] for m, w in zip(rows, want)]
    piv = []
    for r in range(len(todo)):
        assert todo[r][0], "index bits are not independent"
        b = todo[r][0].bit_length() - 1
        for q in range(len(todo)):
            if q != r and todo[q][0] >> b & 1:
                todo[q][0] ^= todo[r][0]
                todo[q][1] ^= todo[r][1]
        piv.append(b)
    for (m, w), b in zip(todo, piv):
        if w:
            k ^= 1 << b
    return k


def key_at(rows, lgb, b0, b1, kw):
    want = [b0 >> j & 1 for j in range(lgb)] + [b1 >> j & 1 for j in range(lgb)]
    k = solve(rows, want, kw)
    assert index(k, rows[:lgb]) == b0 and index(k, rows[lgb:]) == b1
    return k


def null_vector(rows, bits):
    """nonzero difference inside the given bits that changes no index bit"""
    basis = []                                  # (index change, difference)
    for b in bits:
        c, d = index(1 << b, rows), 1 << b
        for bc, bd in basis:
            if c ^ bc < c:
                c, d = c ^ bc, d ^ bd
        if c == 0:
            return d
        basis.append((c, d))
        basis.sort(reverse=True)
    raise AssertionError("no such difference")


NX = 150


def section(rows, lgb, kw, np):
    nb = 1 << lgb
    x = rng.randrange(nb)
    group = [key_at(rows, lgb, x, x, kw) for _ in range(18)]
    if lgb == 15:
        group[1] = group[0] ^ null_vector(rows, range(32, 64))
        group[2] = group[0] ^ null_vector(rows, range(32))
    out = group + [key_at(rows, lgb, x, x ^ (nb - 1), kw) for _ in range(12)]
    for j in range(lgb):
        out += [key_at(rows, lgb, x ^ (1 << j), x ^ (1 << j), kw) for _ in range(np)]
    out += [rng.getrandbits(kw) for _ in range(NX - len(out))]
    assert len(set(out)) == NX
    return out


# Smallest configuration, one index bit per table. TINY_SEED (parameter SEED of u_tiny) gives two masks without
# a common bit: for each key bit there is a table in which two keys that differ only in this bit share a bucket.
# TWIN_SEED (parameter SEED of u_twin) gives, for each table, a mask without a common bit with that table's mask here: in
# one of the two stores two such keys share a bucket of the table, for each key bit and both tables.
TINY_SEED = 0xC6C661ECDF348872
tiny = masks(2, TINY_SEED)
assert tiny[0] and tiny[1] and tiny[0] & tiny[1] == 0


def twin_seed():
    # Both masks are linear in the seed over GF(2): a seed in the null space of the bits that must stay 0.
    basis = []                                  # (forbidden bits set, seed)
    for b in range(64):
        a, c = masks(2, 1 << b)
        v, s = (a & tiny[0]) << 64 | (c & tiny[1]), 1 << b
        for bv, bs in basis:
            if v ^ bv < v:
                v, s = v ^ bv, s ^ bs
        if v == 0:
            if all(masks(2, s)) and masks(2, s)[0] != masks(2, s)[1]:
                return s
        else:
            basis.append((v, s))
            basis.sort(reverse=True)
    raise AssertionError("no such seed")


TWIN_SEED = twin_seed()
assert TWIN_SEED == 0x00002401106842C1
twin = masks(2, TWIN_SEED)
assert twin[0] & tiny[0] == 0 and twin[1] & tiny[1] == 0

chosen = section(ms[0:6], 3, 64, 8)
chosen += section([m >> 32 for m in ms[0:8]], 4, 32, 4)
chosen += section(ms, 15, 64, 8)
chosen += section(tiny, 1, 64, 8)
chosen += section(twin, 1, 64, 8)
diffs = [null_vector(ms[15 * t:15 * t + 15], range(16 * s, 16 * s + 16)) for t in range(2) for s in range(4)]
with open("ref.hex", "w") as f:
    f.writelines(f"{v:016x}\n" for v in ms + keys + chosen + tiny + twin + diffs)
