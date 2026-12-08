#!/usr/bin/env python3
"""Searches for tb_aes_keysearch (NC cores, KB = 40): writes vec.hex with per search
{base[4], pt[4], target[4], nkeys, expect_found, expect_core, key[4]} (32-bit words).
Search 0: FIPS-197 C.1 (key found at offset 0); search 1: random key hidden at offset 37;
search 2: target not reachable within the range."""
import os, random
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
NC, KB = 4, 40
enc = lambda k, p: (lambda e: e.update(p) + e.finalize())(Cipher(algorithms.AES(k), modes.ECB()).encryptor())
rnd = random.Random(5)
out = []
def words(b): return [int.from_bytes(b[4*i:4*i+4], "big") for i in range(4)]
def search(key, pt, off, nkeys, found=True):
    k = int.from_bytes(key, "big"); mask = (1 << KB) - 1
    base = (k & ~mask) | (((k & mask) - off) & mask)
    tgt = enc(key, pt)
    out.extend(words(base.to_bytes(16, "big")) + words(pt) + words(tgt) + [nkeys, int(found), off % NC] + words(key))
fk, fp = bytes(range(16)), bytes.fromhex("00112233445566778899aabbccddeeff")
assert enc(fk, fp).hex() == "69c4e0d86a7b0430d8cdb78070b4c55a"
search(fk, fp, 0, 8)
search(bytes(rnd.randrange(256) for _ in range(16)), bytes(rnd.randrange(256) for _ in range(16)), 37, 12)
search(bytes(rnd.randrange(256) for _ in range(16)), bytes(rnd.randrange(256) for _ in range(16)), 200, 12, False)
open("vec.hex", "w").write("".join("%08x\n" % w for w in out))
