#!/usr/bin/env python3
"""Builds bit-split Aho-Corasick tables and test vectors for bitsplit_dpi.
Usage: gen_vectors.py NT NP
  tables.hex : per tile, per bit b, 256 entries {next0, next1, pmv} (32-bit words)
  roots.hex  : per tile, per bit, root {next0, next1}
  stream.hex : per cycle, per port: {v, sof, byte} as 10-bit words (port 0 first)
  exp.hex    : per port, per tile {count, bitmap} (naive string search reference)"""
import random, sys
from collections import deque
NT, NP = int(sys.argv[1]), int(sys.argv[2])
rnd = random.Random(1234)
ALPHA = b"abcdeACGT\x00\xff"                       # small alphabet so patterns actually occur

def binary_ac(projs):
    """projs: list of bit strings (lists of 0/1). Returns (delta[s][a], pmv[s])."""
    go, out = [[None, None]], [0]
    for i, s in enumerate(projs):
        cur = 0
        for a in s:
            if go[cur][a] is None:
                go.append([None, None]); out.append(0); go[cur][a] = len(go) - 1
            cur = go[cur][a]
        out[cur] |= 1 << i
    fail, delta = [0] * len(go), [[0, 0] for _ in go]
    q = deque()
    for a in (0, 1):
        if go[0][a] is None: delta[0][a] = 0
        else: delta[0][a] = go[0][a]; fail[go[0][a]] = 0; q.append(go[0][a])
    while q:
        s = q.popleft(); out[s] |= out[fail[s]]
        for a in (0, 1):
            t = go[s][a]
            if t is None: delta[s][a] = delta[fail[s]][a]
            else: delta[s][a] = t; fail[t] = delta[fail[s]][a]; q.append(t)
    assert len(go) <= 256
    return delta, out

tiles = []
for t in range(NT):
    pats = [bytes(rnd.choice(ALPHA) for _ in range(rnd.randint(1 if t == 0 else 2, 12))) for _ in range(16)]
    tiles.append(pats)
with open("tables.hex", "w") as ft, open("roots.hex", "w") as fr:
    for pats in tiles:
        for b in range(8):
            delta, pmv = binary_ac([[(c >> b) & 1 for c in p] for p in pats])
            for s in range(256):
                if s < len(delta): ft.write("%08x\n" % (delta[s][0] << 24 | delta[s][1] << 16 | pmv[s]))
                else: ft.write("00000000\n")
            fr.write("%04x\n" % (delta[0][0] << 8 | delta[0][1]))

# streams: packets of random length; embed pattern occurrences; idle gaps
streams = []
for p in range(NP):
    ev = []                       # (v, sof, byte) per cycle
    pkts = []
    for _ in range(12):
        data = bytearray()
        while len(data) < rnd.randint(20, 200):
            if rnd.random() < 0.3: data += rnd.choice(rnd.choice(tiles))
            else: data.append(rnd.choice(ALPHA) if rnd.random() < 0.8 else rnd.randrange(256))
        pkts.append(bytes(data))
        for i, c in enumerate(data):
            ev.append((1, int(i == 0), c))
            if rnd.random() < 0.1: ev.append((0, 0, rnd.randrange(256)))
    streams.append((ev, pkts))
L = max(len(e) for e, _ in streams)
with open("stream.hex", "w") as f:
    f.write("%08x\n" % L)
    for i in range(L):
        for ev, _ in streams:
            v, sof, c = ev[i] if i < len(ev) else (0, 0, 0)
            f.write("%03x\n" % (v << 9 | sof << 8 | c))
tot = 0
with open("exp.hex", "w") as f:
    for ev, pkts in streams:
        for pats in tiles:
            cnt, bm = 0, 0
            for d in pkts:
                for e in range(1, len(d) + 1):
                    m = 0
                    for k, pt in enumerate(pats):
                        if e >= len(pt) and d[e - len(pt):e] == pt: m |= 1 << k
                    if m: cnt += 1
                    bm |= m
            tot += cnt
            f.write("%08x\n" % ((cnt & 0xffff) << 16 | bm))
print(f"NT={NT} NP={NP}: {L} stream cycles, {tot} match positions")
