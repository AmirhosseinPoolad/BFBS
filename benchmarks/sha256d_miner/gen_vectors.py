#!/usr/bin/env python3
"""Test vectors for sha256d_miner: Bitcoin genesis block header plus a random header.
Computes the midstate (SHA-256 compression of header bytes 0..63), the tail words, and the
set of nonces in the scanned range whose double-SHA256 passes the share test
((H7 & mask) == 0 and bswap(H6) <= target). Writes vectors.svh for the TB."""
import hashlib, struct, random

K = [0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
 0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
 0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
 0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
 0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
 0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
 0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
 0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2]
IV = [0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19]
M = 0xffffffff
ror = lambda x, n: ((x >> n) | (x << (32 - n))) & M

def compress(st, block):
    w = list(struct.unpack(">16I", block))
    for t in range(16, 64):
        s0 = ror(w[t-15], 7) ^ ror(w[t-15], 18) ^ (w[t-15] >> 3)
        s1 = ror(w[t-2], 17) ^ ror(w[t-2], 19) ^ (w[t-2] >> 10)
        w.append((w[t-16] + s0 + w[t-7] + s1) & M)
    a, b, c, d, e, f, g, h = st
    for t in range(64):
        t1 = (h + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & f) ^ (~e & g)) + K[t] + w[t]) & M
        t2 = ((ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c))) & M
        a, b, c, d, e, f, g, h = (t1 + t2) & M, a, b, c, (d + t1) & M, e, f, g
    return [(x + y) & M for x, y in zip(st, [a, b, c, d, e, f, g, h])]

def bswap(x): return struct.unpack("<I", struct.pack(">I", x))[0]

def header_with(h76, nonce): return h76 + struct.pack("<I", nonce)

def golden(h76, nonce, mask, target):
    d = hashlib.sha256(hashlib.sha256(header_with(h76, nonce)).digest()).digest()
    H = struct.unpack(">8I", d)
    return (H[7] & mask) == 0 and bswap(H[6]) <= target

def make(h76, base, ncyc, ncores, mask, target):
    mid = compress(IV, h76[:64])
    tail = struct.unpack(">3I", h76[64:76])
    nonces = [base + c + ncores * k for k in range(ncyc) for c in range(ncores)]
    g = sorted(n & M for n in nonces if golden(h76, n & M, mask, target))
    return mid, tail, g

# genesis block header (first 76 bytes)
gen = (struct.pack("<I", 1) + bytes(32) +
       bytes.fromhex("4a5e1e4baab89f3a32518a88c31bc87f618f76673e2cc77ab2127b7afdeda33b")[::-1] +
       struct.pack("<III", 1231006505, 0x1d00ffff, 0))[:76]
assert hashlib.sha256(hashlib.sha256(header_with(gen, 2083236893)).digest()).digest()[::-1].hex() == \
    "000000000019d6689c085ae165831e934ff763ae46a2a6c172b3f1b60a8ce26f"
random.seed(5)
rnd = bytes(random.getrandbits(8) for _ in range(76))
NC = 4
tests = [
    (gen, 2083236893 - 4 * 300 + 2, 600, 0xffffffff, 0x00ffffff),   # finds the genesis nonce only
    (gen, 2083236893 - 4 * 300 + 2, 600, 0x000000ff, 0xffffffff),   # 1/256 shares
    (rnd, 0xfffffe00, 400, 0x0000007f, 0x7fffffff),                 # wraps around 2^32
]
with open("vectors.svh", "w") as f:
    f.write(f"localparam int NT = {len(tests)};\n")
    f.write("// assigns the TB variables mid, tail, mask, target, base, ncyc, ng, gl\n"
            "task automatic get_test(input int i);\n  case (i)\n")
    for i, (h, base, ncyc, mask, target) in enumerate(tests):
        mid, tail, g = make(h, base, ncyc, NC, mask, target)
        assert len(g) <= 64
        print(f"test {i}: {len(g)} golden nonces")
        f.write(f"    {i}: begin\n")
        for j in range(8): f.write(f"      mid[{j}] = 32'h{mid[j]:08x};\n")
        for j in range(3): f.write(f"      tail[{j}] = 32'h{tail[j]:08x};\n")
        f.write(f"      mask = 32'h{mask:08x}; target = 32'h{target:08x}; base = 32'h{base & M:08x}; ncyc = {ncyc}; ng = {len(g)};\n")
        for j, n in enumerate(g): f.write(f"      gl[{j}] = 32'h{n:08x};\n")
        f.write("    end\n")
    f.write("  endcase\nendtask\n")
