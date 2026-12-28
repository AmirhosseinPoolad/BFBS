#!/usr/bin/env python3
"""Writes ref.hex for tb_kv_store.sv: 30 hash masks, then 160 keys for the small configurations.

The masks restate the hash definition of kv_store.sv (successive xorshift64 outputs, table 0 bit 0
first) independently of the RTL; the testbench uses them to check where entries are stored.
Keys, for 8 buckets per table (3 index bits each):
  0..13   all in the same bucket of table 0 and in the same bucket of table 1
  14..33  all in one bucket of table 0, spread over table 1
  34..159 random, the last 16 being single-bit neighbours of earlier ones
"""
import random

M64 = (1 << 64) - 1
LGB = 15
SEED = 0x9E3779B97F4A7C15


def masks(n):
    x, out = SEED, []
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
with open("ref.hex", "w") as f:
    f.writelines(f"{v:016x}\n" for v in ms + keys)
