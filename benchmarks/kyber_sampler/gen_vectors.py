#!/usr/bin/env python3
"""Reference vectors for kyber_sampler: FIPS 203 SampleNTT(rho || j || i) via hashlib SHAKE128.
Usage: gen_vectors.py G  -> seeds.hex (8 x 32-bit words per seed), exp.hex (128 pairs per lane)."""
import hashlib, random, sys
G = int(sys.argv[1]) if len(sys.argv) > 1 else 2
rnd = random.Random(2025)
seeds = [bytes(rnd.randrange(256) for _ in range(32)) for _ in range(G)]

def sample_ntt(msg):
    x = hashlib.shake_128(msg).digest(168 * 20)
    a, p = [], 0
    while len(a) < 256:
        b0, b1, b2 = x[p], x[p + 1], x[p + 2]; p += 3
        d1 = b0 + 256 * (b1 % 16); d2 = b1 // 16 + 16 * b2
        if d1 < 3329: a.append(d1)
        if d2 < 3329 and len(a) < 256: a.append(d2)
    return a, p // 168 + 1

with open("seeds.hex", "w") as f:
    for s in seeds:
        for w in range(8): f.write("%08x\n" % int.from_bytes(s[4*w:4*w+4], "little"))
mx = 0
with open("exp.hex", "w") as f:
    for g in range(G):
        for i in range(4):
            for j in range(4):
                a, nb = sample_ntt(seeds[g] + bytes([j, i])); mx = max(mx, nb)
                for k in range(128): f.write("%06x\n" % (a[2*k] | a[2*k+1] << 12))
print(f"G={G}: {16*G} lanes, max squeeze blocks {mx}")
