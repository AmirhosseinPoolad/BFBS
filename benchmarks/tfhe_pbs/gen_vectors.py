#!/usr/bin/env python3
"""Stimulus and expected results for tb_tfhe_pbs: the function in the header of tfhe_pbs.sv in exact integer arithmetic.

The model has no butterflies. A polynomial is multiplied by a row of the key as the header defines the key: its values at the 1024 odd
powers of psi (a matrix product), times the key words, and back by the inverse matrix, all modulo Q.

vec_<c>.hex, c = a (NLWE = 4, L = 3), b (NLWE = 3, L = 1) and c (one step, L = 3, for the default size), one word per line:
    {kind[3:0], data[59:0]}
    kind 1: new set, data = seed of the generator that fills key and tables (0: all zero)
    kind 2: key word that replaces the generated one, after kind 3 with its address
    kind 3: address for the next kind 2 or 4;  kind 4: table word, the address counts up
    kind 5: input word, data = {table[1:0], word[11:0]};  kind 6: expected output word
    kind 7: coefficients 1 .. 1023 of the accumulator polynomial B, after the output words of a sample (third set of b, and c)
    kind 15: end, data = number of lines before it
The generator is x = x * 6364136223846793005 + 1442695040888963407 mod 2^64; a word is x[63:32] mod Q, centred.
Order: i, p, l, o, j, then the tables. Any 1024 words are the spectrum of some polynomial, so random words make a random key.
"gen_vectors.py b <n> <L>" writes vec_b.hex for other parameters of the instance b of the bench (BN, BL).
"""
import sys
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
    """key [i, p, l, o, j]; words a_0 .. a_{n-1}, b in units of 1/4096 turn. Returns the 1025 result words, centred, and B."""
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
    return [int(acc[0][0])] + [-int(acc[0][N - j]) for j in range(1, N)] + [int(acc[1][0])], acc[1]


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


def samples(out, key, tab, items, L, whole=False):
    for m, words in items:
        out.extend((5, m << 12 | int(w)) for w in words)
        result, b = bootstrap(key, tab[m], [int(w) for w in words], L)
        out.extend((6, w) for w in result)
        if whole:
            out.extend((7, int(w)) for w in b[1:])


def patches(out, key, tab, patch, tables):
    """Key words (address: value) and whole tables that replace the generated ones."""
    for a, w in patch.items():
        out.append((3, a)), out.append((2, w))
    for m in tables:
        out.append((3, m << 10))
        out.extend((4, int(w)) for w in tab[m])


def largest_step(key, table, j, want, sign, L, rng):
    """Table for which a half turn in step 0 gives the value want in word j of the spectrum of every digit polynomial of B, and key
    words of the largest size there. Returns the table and the key words by address."""
    digit, patch = digits_with_value(j, want, rng), {}
    diff = sum(digit << (26 - 7 * l) for l in range(1, L + 1))
    table = centred(-diff * ((Q + 1) // 2))
    for l in range(L):
        assert (split(centred(-2 * table), L)[l] == digit).all()
        for o in range(2):
            patch[1 << 13 | l << 11 | o << 10 | j] = key[0, 1, l, o, j] = HALF if (sign + o) % 2 else -HALF
    return table, patch


def lines(n, L, seed, count):
    rng = np.random.default_rng(seed)
    out = []
    # random key and tables; then the borders of the modulus switch, no rotation at all, half turns
    key, tab = make_set(seed, n, L)
    out.append((1, seed))
    items = [(int(rng.integers(4)), rng.integers(0, 4096, n + 1)) for _ in range(count)]
    items.append((1, [0xfff, 0x000, 0x001, 0xffe][:n] + [0x001]))
    items.append((2, [0] * n + [0xfff]))
    items.append((3, [0x800] * n + [0x7ff]))
    samples(out, key, tab, items, L)
    # Extreme words. Tables 0 to 3: the digits of the first step give +-(Q - 1) / 2 in one word of the spectrum on every level, and the
    # key words there are +-(Q - 1) / 2 too, so all products of the sum are the largest ones. A half turn makes the difference -2 v.
    # Table words that no rotation touches come out as they are, in A as zeros.
    key, tab = make_set(seed + 1, n, L)
    out.append((1, seed + 1))
    patch = {}
    for m, (j, want) in enumerate([(0, HALF), (1023, -HALF), (597, HALF), (298, -HALF)]):
        tab[m], more = largest_step(key, tab[m], j, want, m // 2, L, rng)
        patch.update(more)
    for m, (j, w) in enumerate([(5, HALF), (9, -HALF), (3, HALF), (700, -HALF)]):      # limits of a residue in the tables
        tab[m][j] = w
    patches(out, key, tab, patch, range(4))
    items = [(m, [0x800] + [0] * n) for m in range(4)]
    items += [(0, [0] * n + [10]), (1, [0] * n + [18]), (3, [0] * n + [2 * (700 + 1024)]), (2, [0x7ff, 0x801] + [0] * (n - 2) + [6])]
    samples(out, key, tab, items, L)
    return out


def short_b(n, L, seed):
    """Sixteen samples that fill the slots, two more and one after a reset. Most have no rotation in the steps: their result is the rotated
    table, and they take little simulation time."""
    rng = np.random.default_rng(seed)
    out = [(1, seed)]
    key, tab = make_set(seed, n, L)
    for m in range(4):                                                     # limits of a residue
        tab[m][rng.choice(N, 4, replace=False)] = [HALF, -HALF, HALF, -HALF]
    patches(out, key, tab, {}, range(4))
    edge = [0x000, 0x001, 0x002, 0x7fd, 0x7fe, 0x7ff, 0x800, 0x801, 0xffd, 0xffe, 0xfff, 0x400]
    items = []
    for q in range(19):
        words = rng.integers(0, 4096, n + 1)
        if q == 1:
            words[:n] = [0xfff, 0x7ff, 0x001][-n:]
        elif q in (3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 14):
            words = [0] * n + [edge.pop(0)]
        elif q == 18:
            words[:n - 1] = 0                                              # the bench runs the last step only
        items.append((q % 4 if q < 16 else q % 4 ^ 2, words))
    samples(out, key, tab, items, L, True)
    return out


def short_c(L, seed):
    """One step. Sample 0: the largest products and sums, table 0. Sample 1: random, table 1."""
    rng = np.random.default_rng(seed)
    out = [(1, seed)]
    key, tab = make_set(seed, 1, L)
    tab[0], patch = largest_step(key, tab[0], 597, HALF, 0, L, rng)
    tab[0][[5, 9]] = HALF, -HALF
    patches(out, key, tab, patch, [0])
    samples(out, key, tab, [(0, [0x800, 0]), (1, rng.integers(0, 4096, 2) | 1)], L, True)
    return out


if __name__ == "__main__":
    bn, bl = (int(v) for v in sys.argv[2:4]) if sys.argv[1:2] == ["b"] else (3, 1)
    files = {"b": lambda: lines(bn, bl, 7654321, 16) + short_b(bn, bl, 24681357)}
    if len(sys.argv) == 1:
        files.update(a=lambda: lines(4, 3, 1234567, 17), c=lambda: short_c(3, 97531))
    for name, make in files.items():
        w = make()
        w.append((15, len(w)))
        with open(f"vec_{name}.hex", "w") as f:
            f.write("".join(f"{k << 60 | (v & (2**60 - 1 if k in (1, 3, 5, 15) else 2**26 - 1)):x}\n" for k, v in w))
        print(name, len(w), "lines, largest words:", largest)
