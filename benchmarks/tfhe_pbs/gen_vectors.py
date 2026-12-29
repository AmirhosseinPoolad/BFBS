#!/usr/bin/env python3
"""Stimulus and expected results for tb_tfhe_pbs: the function in the header of tfhe_pbs.sv in exact integer arithmetic.

The model has no butterflies. A polynomial is multiplied by a row of the key as the header defines the key: its values at the 1024 odd
powers of psi (a matrix product), times the key words, and back by the inverse matrix, all modulo Q.

vec_<c>.hex, c = a (NLWE = 4, L = 3) and b (NLWE = 3, L = 1), one word per line:
    {kind[3:0], data[59:0]}
    kind 1: new set, data = seed of the generator that fills key and tables (0: all zero)
    kind 2: key word that replaces the generated one, after kind 3 with its address
    kind 3: address for the next kind 2 or 4;  kind 4: table word, the address counts up
    kind 5: input word, data = {table[1:0], word[11:0]};  kind 6: expected output word
    kind 15: end, data = number of lines before it
The generator is x = x * 6364136223846793005 + 1442695040888963407 mod 2^64; a word is x[63:32] mod Q, centred.
Order: i, p, l, o, j, then the tables. Any 1024 words are the spectrum of some polynomial, so random words make a random key.
"""
import numpy as np
from gen_tw import Q, PSI, reverse

N, HALF = 1024, (Q - 1) // 2
power = np.array([pow(PSI, e, Q) for e in range(2 * N)], dtype=np.int64)
odd = np.array([2 * reverse(j) + 1 for j in range(N)])                    # word j of a spectrum is the value at psi^odd[j]
EVAL = power[np.outer(odd, np.arange(N)) % (2 * N)]
BACK = power[-np.outer(np.arange(N), odd) % (2 * N)]
largest = {"spectrum of digits": 0}


def centred(x):
    return (x + HALF) % Q - HALF


def rotate(p, a):
    """X^a p modulo X^1024 + 1."""
    e = (np.arange(N) - a) % (2 * N)
    return np.where(e < N, p[e % N], -p[e % N])


def split(d, L):
    """Signed digits of centred residues, weights 2^19, 2^12, 2^5; the first one takes what is left."""
    v = (d + 2**(25 - 7 * L)) >> (26 - 7 * L)
    out = []
    for _ in range(L - 1):
        low = (v + 64) % 128 - 64
        out.insert(0, low)
        v = (v - low) >> 7
    out.insert(0, v)
    assert abs(v).max() <= 64
    return out


def bootstrap(key, table, words, L):
    """key [i, p, l, o, j]; words a_0 .. a_{n-1}, b in units of 1/4096 turn. Returns the 1025 result words, centred."""
    rot = [((w + 1) >> 1) % 2048 for w in words]
    acc = [np.zeros(N, np.int64), centred(rotate(table, -rot[-1]))]
    for i, a in enumerate(rot[:-1]):
        total = np.zeros((2, N), dtype=np.int64)
        for p in range(2):
            for l, d in enumerate(split(centred(rotate(acc[p], a) - acc[p]), L)):
                f = centred(EVAL @ d)                                      # at most 1024 * 64 * Q
                largest["spectrum of digits"] = max(largest["spectrum of digits"], int(abs(f).max()))
                total += centred(f * key[i, p, l])
        for o in range(2):                                                 # key words contain the factor 1/1024
            acc[o] = centred(acc[o] + (BACK @ centred(total[o])) % Q)      # at most 1024 * Q * Q/2 < 2^63
    return [int(acc[0][0])] + [-int(acc[0][N - j]) for j in range(1, N)] + [int(acc[1][0])]


class Generator:
    def __init__(self, seed):
        self.x = seed

    def words(self, count):
        out = np.zeros(count, dtype=np.int64)
        if self.x:
            for n in range(count):
                self.x = (self.x * 6364136223846793005 + 1442695040888963407) % 2**64
                out[n] = self.x >> 32
        return centred(out)


def make_set(seed, n, L):
    g = Generator(seed)
    key = g.words(n * 2 * L * 2 * N).reshape(n, 2, L, 2, N)
    return key, g.words(4 * N).reshape(4, N)


def digits_with_value(j, want, rng):
    """Digit polynomial with four random coefficients whose spectrum has the value want in word j."""
    d = np.arange(-63, 64)
    while True:
        at = rng.choice(N, 4, replace=False)
        w = EVAL[j, at]
        left = ((d[:, None] * w[0] + d[None, :] * w[1]) % Q).ravel()
        right = ((want - d[:, None] * w[2] - d[None, :] * w[3]) % Q).ravel()
        hit = np.nonzero(np.isin(left, right))[0]
        if len(hit):
            a, b = hit[0], np.nonzero(right == left[hit[0]])[0][0]
            out = np.zeros(N, dtype=np.int64)
            out[at] = d[a // 127], d[a % 127], d[b // 127], d[b % 127]
            assert (EVAL[j] @ out - want) % Q == 0
            return out


def lines(n, L, seed, count):
    rng = np.random.default_rng(seed)
    out = []

    def samples(key, tab, items):
        for m, words in items:
            out.extend((5, m << 12 | int(w)) for w in words)
            out.extend((6, w) for w in bootstrap(key, tab[m], [int(w) for w in words], L))
    # random key and tables; then the borders of the modulus switch, no rotation at all, half turns
    key, tab = make_set(seed, n, L)
    out.append((1, seed))
    items = [(int(rng.integers(4)), rng.integers(0, 4096, n + 1)) for _ in range(count)]
    items.append((1, [0xfff, 0x000, 0x001, 0xffe][:n] + [0x001]))
    items.append((2, [0] * n + [0xfff]))
    items.append((3, [0x800] * n + [0x7ff]))
    samples(key, tab, items)
    # Extreme words. Tables 0 to 3: the digits of the first step give +-(Q - 1) / 2 in one word of the spectrum on every level, and the
    # key words there are +-(Q - 1) / 2 too, so all products of the sum are the largest ones. A half turn makes the difference -2 v.
    # Table words that no rotation touches come out as they are, in A as zeros.
    key, tab = make_set(seed + 1, n, L)
    out.append((1, seed + 1))
    patch = {}
    for m, (j, want) in enumerate([(0, HALF), (1023, -HALF), (597, HALF), (298, -HALF)]):
        digit = digits_with_value(j, want, rng)
        diff = sum(digit << (26 - 7 * l) for l in range(1, L + 1))
        tab[m] = centred(-diff * ((Q + 1) // 2))
        for l in range(L):
            assert (split(centred(-2 * tab[m]), L)[l] == digit).all()
            for o in range(2):
                patch[1 << 13 | l << 11 | o << 10 | j] = HALF if (m // 2 + o) % 2 else -HALF
                key[0, 1, l, o, j] = patch[1 << 13 | l << 11 | o << 10 | j]
    for m, (j, w) in enumerate([(5, HALF), (9, -HALF), (3, HALF), (700, -HALF)]):      # limits of a residue in the tables
        tab[m][j] = w
    for a, w in patch.items():
        out.append((3, a)), out.append((2, w))
    for m in range(4):
        out.append((3, m << 10))
        out.extend((4, int(w)) for w in tab[m])
    items = [(m, [0x800] + [0] * n) for m in range(4)]
    items += [(0, [0] * n + [10]), (1, [0] * n + [18]), (3, [0] * n + [2 * (700 + 1024)]), (2, [0x7ff, 0x801] + [0] * (n - 2) + [6])]
    samples(key, tab, items)
    out.append((15, len(out)))
    return out


if __name__ == "__main__":
    for name, n, L, seed, count in (("a", 4, 3, 1234567, 17), ("b", 3, 1, 7654321, 16)):
        w = lines(n, L, seed, count)
        with open(f"vec_{name}.hex", "w") as f:
            f.write("".join(f"{k << 60 | (v & (2**60 - 1 if k in (1, 3, 5, 15) else 2**26 - 1)):x}\n" for k, v in w))
        print(name, len(w), "lines, largest words:", largest)
