#!/usr/bin/env python3
"""Reference index for tb_vector_search: vs_ref.hex.

Clustered unit vectors of 32 elements are grouped by k-means into 8 lists behind the 8 centroids (E=4, W=16, 2 clocks per vector). The
answers come from numpy: full sorts of (score, slot) over the lists of the best centroids. The script also checks how many of the true
neighbours the index finds, against a floating-point search of all vectors.
File, 64-bit words: {end word address, queries, vectors, lists}; per list its table word; per vector a header and 8 words;
per query a header, 8 words and its results {last, slot, score}; end word.
"""
import numpy as np

E, N, LISTS, VECS, QUERIES, K = 4, 32, 8, 320, 24, 8


def words(v):
    v = [int(a) & 0xFFFF for a in v]
    return [v[i] | v[i + 1] << 16 | v[i + 2] << 32 | v[i + 3] << 48 for i in range(0, N, 4)]


def scores(x, q, l2):
    x, q = x.astype(np.int64), q.astype(np.int64)
    return ((x - q) ** 2).sum(axis=1) if l2 else -(x @ q)


def main():
    rng = np.random.default_rng(108)
    unit = lambda a: a / np.linalg.norm(a, axis=1, keepdims=True)
    fix = lambda a: np.clip(np.round(a * 32767), -32768, 32767).astype(np.int64)
    centre = unit(rng.normal(size=(12, N)))
    data = unit(centre[rng.integers(12, size=VECS)] + 0.12 * rng.normal(size=(VECS, N)))
    cent = data[rng.choice(VECS, LISTS, replace=False)]
    for _ in range(20):
        own = np.argmax(data @ cent.T, axis=1)
        cent = unit(np.array([data[own == c].sum(axis=0) if (own == c).any() else cent[c] for c in range(LISTS)]))
    own = np.argmax(data @ cent.T, axis=1)

    out, table, slots, vecs, tags = [], [], [], [], []
    row = LISTS // E
    for c in range(LISTS):                      # centroid c lies in slot c
        slots.append(c)
        vecs.append(fix(cent[c]))
        tags.append(0)
    flt = {}
    for c in range(LISTS):
        members = np.flatnonzero(own == c)
        rows = (len(members) + E - 1) // E
        table.append(rows << 16 | row)
        for i, m in enumerate(members):
            slots.append(row * E + i)
            vecs.append(fix(data[m]))
            tags.append(int(rng.integers(256)))
            flt[row * E + i] = data[m]
        row += rows
    assert row <= 128
    slots, vecs, tags = np.array(slots), np.array(vecs), np.array(tags)
    order = rng.permutation(len(slots))
    for i in order:
        out += [int(slots[i]) | int(tags[i]) << 32] + words(vecs[i])

    hits = total = 0
    fs = np.array(sorted(flt))
    fv = np.array([flt[s] for s in fs])
    for n in range(QUERIES):
        qf = unit(centre[rng.integers(12)][None] + 0.12 * rng.normal(size=(1, N)))[0]
        q, l2, probes = fix(qf), n % 2, 1 + n % 3
        val, mask = (int(rng.integers(256)), 0x01) if n % 4 == 3 else (0, 0)
        cs = scores(vecs[:LISTS], q, l2)
        best = np.lexsort((slots[:LISTS], cs))[:probes]
        sel = np.zeros(len(slots), dtype=bool)
        for c in best:
            r0, nr = table[c] & 0xFFFF, table[c] >> 16
            sel |= (slots // E >= r0) & (slots // E < r0 + nr) & (((tags ^ val) & mask) == 0)
        s, v = slots[sel], scores(vecs[sel], q, l2)
        res = np.lexsort((s, v))[:K]
        assert len(res) == K
        out += [(K - 1) << 16 | (probes - 1) << 24 | val << 32 | mask << 40 | l2 << 48 | 1 << 49] + words(q)
        out += [(i == K - 1) << 63 | int(s[r]) << 48 | int(v[r]) & (1 << 48) - 1 for i, r in enumerate(res)]
        if probes == 3 and not mask:
            true = set(fs[np.argsort(-(fv @ qf))[:K]].tolist())
            hits += len(true & set(int(s[r]) for r in res))
            total += K
    print("%d of %d true neighbours found with 3 of %d lists" % (hits, total, LISTS))
    assert hits >= 0.9 * total
    body = table + out
    end = 1 + len(body)
    head = LISTS | len(slots) << 16 | QUERIES << 32 | end << 48
    with open("vs_ref.hex", "w") as f:
        f.writelines("%016x\n" % w for w in [head] + body + [0x600DC0DE << 32 | end])


main()
