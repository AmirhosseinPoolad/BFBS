#!/usr/bin/env python3
"""Test vectors for tb_fm_index.sv: small.hex (32 buckets, dense index) and full.hex (default size).

The index is built from the suffix array of the reference text. The expected results do NOT use it:
seeds are found by searching substrings in the text, and the occurrences of a seed are put in suffix
order by comparing the suffixes themselves. Only the expected number of passes needs the ranks.

full.hex belongs to a text of 4718590 bases, the largest the default size takes. Its index has 16 Mbit;
the file holds only the buckets and samples that the reads touch. A design that reads any
other word gets X and fails.

Line format (256 bits, hex): kind[255:252] addr[251:224] data[219:0]
  1 register   2 bucket word   3 suffix array sample
  4 read       data = {length[7:0], id[15:0]} followed by its bases on
  5 bases      data = up to 96 bases, first in bits 1:0
  6 result     data = {passes[31:0], done, id[15:0], strand, pos[31:0], len[7:0], aux[7:0], hits[7:0]}
  7 end of case, addr = mode: 0 stream, 1 one read at a time,
                                    2 like 1, then resets at every clock of a stream
  0 end of file
"""
import random
import numpy as np

B = "ACGT"
CODE = {c: i for i, c in enumerate(B)}
WALKED = []                                       # steps of every located row
COMP = str.maketrans("ACGT", "TGCA")
rc = lambda s: s.translate(COMP)[::-1]


def line(kind, addr, data):
    assert data >> 220 == 0 and addr >> 28 == 0
    return f"{kind:x}{addr:07x}{data:056x}\n"


def suffix_array(text):
    """Prefix doubling; position len(text) is the terminator."""
    a = np.frombuffer(text.encode(), dtype=np.uint8)
    lut = np.zeros(256, dtype=np.int64)
    for c in B:
        lut[ord(c)] = CODE[c] + 1
    rank = np.concatenate([lut[a], [0]])
    n, k = len(rank), 1
    while True:
        second = np.zeros(n, dtype=np.int64)
        second[:n - k] = rank[k:] + 1
        key = rank * (n + 6) + second
        order = np.argsort(key, kind="stable")
        sk = key[order]
        new = np.concatenate([[0], np.cumsum(sk[1:] != sk[:-1])])
        rank = np.empty(n, dtype=np.int64)
        rank[order] = new
        if new[-1] == n - 1:
            return order, rank
        k *= 2


class Index:
    def __init__(self, text, rw):
        self.text, self.rw = text, rw
        self.sa, self.rank = suffix_array(text)
        self.rows = len(text) + 1
        codes = np.array([CODE[c] for c in "ACGT"])
        a = np.frombuffer(text.encode(), dtype=np.uint8)
        t = np.searchsorted(np.frombuffer(b"ACGT", dtype=np.uint8), a)
        self.prim = int(self.rank[0])
        self.bwt = np.where(self.sa == 0, 0, t[self.sa - 1])
        real = np.arange(self.rows) != self.prim
        nb = self.rows // 64 + 1
        self.cum = np.zeros((nb, 4), dtype=np.int64)
        for c in codes:
            m = np.concatenate([[0], np.cumsum((self.bwt == c) & real)])
            self.cum[:, c] = m[np.arange(nb) * 64]
        tot = np.bincount(t, minlength=4)
        self.first = [1 + int(tot[:c].sum()) for c in range(4)]

    def registers(self, minlen, maxocc, report):
        v = self.first + [self.rows, self.prim, minlen, maxocc, report]
        return "".join(line(1, i, x) for i, x in enumerate(v))

    def bucket(self, b):
        w = 0
        for i, x in enumerate(self.bwt[64 * b:64 * b + 64]):
            w |= int(x) << (2 * i)
        for c in range(4):
            w |= int(self.cum[b, c]) << (128 + self.rw * c)
        return line(2, b, w)

    def sample(self, r):
        return line(3, r // 32, int(self.sa[r]))


def expected(ix, read, rid, minlen, maxocc, report, touch=None):
    """Result lines of a read, by searching the text."""
    text, out = ix.text, []
    best = second = hits = 0
    bpos = bstrand = 0
    passes = 1                                    # the final one that reports the read
    for strand, q in ((0, read), (1, rc(read))):
        e = len(q)
        while e > 0:
            i, at = e, 0
            while i > 0:
                # the first copy of the longer word starts at most one base before that of the shorter
                at = text.find(q[i - 1:e], max(at - 1, 0))
                if at < 0:
                    break
                i -= 1
            passes += (e - i) + (1 if i > 0 else 0)
            if touch is not None:
                touch.append((q[i:e], q[i - 1] if i > 0 else None))
            n = e - i
            if n == 0:
                e -= 1
                continue
            if n >= minlen:
                occ, p = [], text.find(q[i:e])
                while p >= 0:
                    occ.append(p)
                    p = text.find(q[i:e], p + 1)
                occ.sort(key=lambda p: text[p:p + 5000])     # suffix order
                for p in occ[:maxocc]:
                    walk = 0
                    while walk < p and ix.rank[p - walk] % 32:
                        walk += 1
                    passes += walk + 1
                    WALKED.append(walk)
                    if touch is not None:
                        touch.append(p)
                    hits = min(hits + 1, 255)
                    pos = p - i
                    new = (pos, strand) != (bpos, bstrand)
                    if n > best:
                        if new:
                            second = best
                        best, bpos, bstrand = n, pos, strand
                    elif new:
                        second = max(second, n)
                    if report:
                        out.append(record(0, 0, rid, strand, pos, n, i, hits))
            e = i
    out.append(record(passes, 1, rid, bstrand, bpos, best, second, hits))
    return out


def record(passes, done, rid, strand, pos, n, aux, hits):
    v = passes
    for x, w in ((done, 1), (rid, 16), (strand, 1), (pos & 0xFFFFFFFF, 32), (n, 8), (aux, 8), (hits, 8)):
        v = v << w | x
    return line(6, 0, v)


def read_lines(read, rid):
    out = [line(4, 0, len(read) << 16 | rid)]
    for i in range(0, len(read), 96):
        v = 0
        for j, c in enumerate(read[i:i + 96]):
            v |= CODE[c] << (2 * j)
        out.append(line(5, 0, v))
    return out


def mutate(rng, s, rate):
    return "".join(rng.choice(B) if rng.random() < rate else c for c in s)


def rand(rng, n):
    return "".join(rng.choice(B) for _ in range(n))


def longest_walk(ix, limit):
    """Position below limit with the most LF steps to a sampled row."""
    stop = ix.rank[:limit] % 32 == 0
    stop[0] = True
    p = np.arange(limit)
    walk = p - np.maximum.accumulate(np.where(stop, p, 0))
    return int(walk.argmax())


def make_reads(rng, text, n, lens):
    out = []
    for k in range(n):
        L = lens(k)
        kind = k % 8
        p = rng.randrange(max(1, len(text) - L + 1))
        s = text[p:p + L]
        if kind in (1, 2, 5):
            s = mutate(rng, s, 0.04)
        elif kind == 3:                           # hangs over the start of the text
            h = min(L, rng.randrange(1, 20))
            s = rand(rng, h) + text[:L - h]
        elif kind == 4:                           # ends with the text
            s = text[-L:] if L else ""
        elif kind == 7:
            s = rand(rng, L)
        s = s[:L]
        out.append(rc(s) if rng.random() < 0.5 else s)
    return out


def case(rng, ix, reads, minlen, maxocc, report, mode, load):
    f = []
    if load:
        f += [ix.bucket(b) for b in range(ix.rows // 64 + 1)]
        f += [ix.sample(r) for r in range(0, ix.rows, 32)]
    f.append(ix.registers(minlen, maxocc, report))
    ids = rng.sample(range(65536), len(reads))
    for r, i in zip(reads, ids):
        f += read_lines(r, i)
        f += expected(ix, r, i, minlen, maxocc, report)
    f.append(line(7, mode, 0))
    return f


def small():
    rng = random.Random(67)
    rw = 11
    mixed = [0, 1, 2, 15, 16, 17, 31, 32, 33, 127, 128]
    lens = lambda k: mixed[k % 11] if k % 3 == 0 else rng.randrange(20, 129)
    f = []
    # 1: 2046 bases, the most that fit, with an interspersed repeat and its reverse complement, and a
    # stretch equal to its own reverse complement: it maps to one position on both strands
    rep = rand(rng, 90)
    half = rand(rng, 30)
    pal = half + rc(half)
    text = rand(rng, 400) + rep + rand(rng, 500) + rc(rep) + rand(rng, 360) + pal + mutate(rng, rep, 0.05)
    text += rand(rng, 2046 - len(text))
    ix = Index(text, rw)
    p = longest_walk(ix, len(text) - 128)
    far = [text[p:p + 60], rc(text[p:p + 128]), pal, pal[5:55]]
    f += case(rng, ix, far + make_reads(rng, text, 24, lens), 12, 8, 1, 1, True)
    f += case(rng, ix, make_reads(rng, text, 260, lens), 14, 4, 1, 0, False)
    f += case(rng, ix, make_reads(rng, text, 60, lens), 1, 3, 0, 0, False)     # every seed counts
    f += case(rng, ix, make_reads(rng, text, 60, lens), 128, 255, 1, 0, False)  # full-length only
    # Empty and very short reads one at a time: a thread must not see anything of the read before.
    tiny = [0, 40, 0, 1, 0, 16, 0, 17]
    f += case(rng, ix, make_reads(rng, text, 160, lambda k: tiny[k % 8]), 8, 2, 1, 2, False)
    # 2: no T at all, long tandem repeats: skipped bases, saturated counts, long walks
    text = "ACACACACAC" * 30 + rand(rng, 60).replace("T", "G") + "G" * 290 + "CA" * 20
    ix = Index(text, rw)
    f += case(rng, ix, make_reads(rng, text, 24, lambda k: rng.randrange(1, 129)), 6, 255, 1, 0, True)
    f += case(rng, ix, make_reads(rng, text, 24, lambda k: rng.randrange(1, 60)), 3, 2, 1, 1, False)
    # 3: very short text; 64 rows, so rows/64 selects a bucket that holds no row
    text = rand(rng, 63)
    ix = Index(text, rw)
    f += case(rng, ix, make_reads(rng, text, 60, lambda k: rng.randrange(0, 64)), 5, 5, 1, 0, True)
    # 4: 32 copies of a period: positions one period apart have adjacent rows, so the row number modulo 32
    # hardly changes along the text and walks get almost as long as the text
    text = rand(rng, 63) * 32
    ix = Index(text, rw)
    f += case(rng, ix, make_reads(rng, text, 16, lambda k: rng.randrange(20, 129)), 20, 2, 1, 0, True)
    # 5: empty reads only: all threads of an engine want to write a record in consecutive clocks
    f += case(rng, ix, [""] * 500, 20, 2, 1, 0, False)
    f.append(line(0, 0, 0))
    open("small.hex", "w").writelines(f)
    return len(f)


def full():
    rng = random.Random(4718590)
    n = 64 * 73728 - 2
    rep = rand(rng, 1300)
    body = "".join(rng.choices(B, k=n - 5 * 1300))
    cut = sorted(rng.sample(range(2000, len(body) - 2000), 5))
    text, last = "", 0
    for c in cut:                                 # five copies of an insertion element
        text += body[last:c] + mutate(rng, rep, 0.01)
        last = c
    text += body[last:]
    ix = Index(text, 23)
    reads = make_reads(rng, text, 28, lambda k: rng.randrange(24, 90) if k else 128)
    for c in (0, 2):                              # reads inside the repeat
        p = cut[c] + 1300 * c + 200
        reads += [text[p:p + 70], rc(text[p + 300:p + 380])]
    p = longest_walk(ix, n - 128)
    reads.append(text[p:p + 40])
    f, touch = [], []
    minlen, maxocc = 20, 4
    for i, r in enumerate(reads):
        f += read_lines(r, i)
        f += expected(ix, r, i, minlen, maxocc, 1, touch)
    # Words needed: both ends of every interval of the search, all rows of the walks.
    b_need, s_need = {0, ix.rows // 64}, set()
    occ = lambda c, i: int(ix.cum[i // 64, c]) + sum(
        1 for r in range(i // 64 * 64, i) if ix.bwt[r] == c and r != ix.prim)
    for t in touch:
        if isinstance(t, int):
            while True:
                r = int(ix.rank[t])
                b_need.add(r // 64)
                s_need.add(r // 32 * 32)
                if t == 0 or r % 32 == 0:
                    break
                t -= 1
        else:
            seed, _ = t
            lo, hi = 0, ix.rows
            for c in reversed(seed):
                b_need |= {lo // 64, hi // 64}
                c = CODE[c]
                lo, hi = ix.first[c] + occ(c, lo), ix.first[c] + occ(c, hi)
            b_need |= {lo // 64, hi // 64}
            assert lo < hi and (not seed or text.startswith(seed, int(ix.sa[lo])))
    head = [ix.bucket(b) for b in sorted(b_need)] + [ix.sample(r) for r in sorted(s_need)]
    head.append(ix.registers(minlen, maxocc, 1))
    f = head + f + [line(7, 0, 0), line(0, 0, 0)]
    open("full.hex", "w").writelines(f)
    return len(b_need), len(s_need), len(f)


if __name__ == "__main__":
    print("small.hex", small(), "lines, longest walk", max(WALKED))
    WALKED.clear()
    print("full.hex", full(), "longest walk", max(WALKED))
