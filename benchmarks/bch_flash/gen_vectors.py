#!/usr/bin/env python3
"""Vectors for tb_bch_flash.sv: vec_<name>.hex, one file per instance of the bench.

The reference is written apart from the design: the field by logarithm tables, the generator polynomial from the cyclotomic cosets, parity by long division of
Python integers. What a sector was before the errors is known, so up to T errors the expected result does not depend on any decoder. For everything else a
bounded distance decoder by Euclid's algorithm (Sugiyama) decides; it also has to agree in all the other cases.

Format, 44-bit words: bits 43..40 kind, 39..0 contents.
  1  decoder input word   {last, data}             2  decoder output word  {last, data}, belongs to the header before it
  3  decoder header       {nerr, status}           4  encoder input word   {last, data}
  5  encoder output word  {err, last, data}
  15 end: number of words before it
"""
import random

M, N = 14, (1 << 14) - 1
EXP, LOG = [0] * (2 * N), [0] * (N + 1)
x = 1
for i in range(N):
    EXP[i] = EXP[i + N] = x
    LOG[x] = i
    x <<= 1
    if x >> M:
        x ^= 0x402B


def mul(a, b):
    return EXP[LOG[a] + LOG[b]] if a and b else 0


def inv(a):
    return EXP[N - LOG[a]]


def clmul(a, b):
    r = 0
    while b:
        r ^= a << ((b & -b).bit_length() - 1)
        b &= b - 1
    return r


def minimal(j):
    """minimal polynomial of a^j over GF(2), found as the linear dependence of 1, b, b^2, .. (b = a^j)"""
    rows = []
    for k in range(M + 1):
        v, tag = EXP[j * k % N], 1 << k
        for rv, rt in rows:
            if v ^ rv < v:
                v, tag = v ^ rv, tag ^ rt
        if v == 0:
            return tag
        rows.append((v, tag))
        rows.sort(reverse=True)
    raise AssertionError


def generator(t):
    seen, g = set(), 1
    for j in range(1, 2 * t):
        coset = min(j * 2 ** k % N for k in range(M))
        if coset not in seen:
            seen.add(coset)
            g = clmul(g, minimal(j))
    return g


class Code:
    def __init__(self, t):
        self.t, self.g = t, generator(t)
        self.r = self.g.bit_length() - 1
        assert self.r == M * t
        self.pw = (self.r + 31) // 32
        self.pad = 32 * self.pw - self.r

    def parity(self, v):
        """v(x) x^r mod g(x)"""
        v <<= self.r
        g, n = self.g, self.g.bit_length()
        while v.bit_length() >= n:
            v ^= g << (v.bit_length() - n)
        return v

    def encode(self, data):
        """list of data words -> stored sector"""
        v = 0
        for w in data:
            v = v << 32 | w
        p = self.parity(v) << self.pad
        return data + [p >> 32 * k & 0xFFFFFFFF for k in reversed(range(self.pw))]

    def decode(self, sector):
        """(status, nerr, data words) of a stored sector"""
        n, d = len(sector), len(sector) - self.pw
        if d < 1 or n > 511:
            return 3, 0, [0]
        bits = 32 * n - self.pad
        v = 0
        for w in sector:
            v = v << 32 | w
        v >>= self.pad
        zeros = bits - bin(v).count('1')
        if zeros <= self.t:
            return 2, zeros, [0xFFFFFFFF] * d
        pos = self.locate(v, bits)
        if pos is None:
            return 1, 0, sector[:d]
        for p in pos:
            v ^= 1 << p
        v <<= self.pad
        return 0, len(pos), [v >> 32 * k & 0xFFFFFFFF for k in reversed(range(self.pw, n))]

    def locate(self, v, bits):
        """positions (powers of x) of at most t errors, or None"""
        ones = [p for p in range(bits) if v >> p & 1]
        s = []
        for j in range(1, 2 * self.t + 1):
            a = 0
            for p in ones:
                a ^= EXP[p * j % N]
            s.append(a)
        if not any(s):
            return []
        a, b, u, w = [0] * (2 * self.t) + [1], s[:], [0], [1]           # polynomials, lowest coefficient first
        trim(b)
        while len(b) - 1 >= self.t:                                    # degree of the remainder >= t
            q, rem = divide(a, b)
            a, b = b, rem
            u, w = w, add(u, times(q, w))
            if not b:
                break
        lam = trim(w[:])
        if not lam or lam[0] == 0 or len(lam) - 1 > self.t:
            return None
        found = []
        logs = [(k, LOG[c]) for k, c in enumerate(lam) if c]
        for p in range(N):
            z = 0
            for k, l in logs:
                z ^= EXP[(l + (N - p) * k) % N]
            if z == 0:
                found.append(p)
        if len(found) != len(lam) - 1 or any(p >= bits for p in found):
            return None
        return found


def trim(a):
    while a and a[-1] == 0:
        a.pop()
    return a


def add(a, b):
    n = max(len(a), len(b))
    return trim([(a[i] if i < len(a) else 0) ^ (b[i] if i < len(b) else 0) for i in range(n)])


def times(a, b):
    r = [0] * (len(a) + len(b))
    for i, x in enumerate(a):
        for j, y in enumerate(b):
            r[i + j] ^= mul(x, y)
    return trim(r)


def divide(a, b):
    a, q, z = a[:], [0] * max(1, len(a) - len(b) + 1), inv(b[-1])
    while len(a) >= len(b):
        c, k = mul(a[-1], z), len(a) - len(b)
        q[k] = c
        for i, y in enumerate(b):
            a[i + k] ^= mul(c, y)
        trim(a)
    return trim(q), a


def discrepancies(s):
    """Massey's algorithm on the syndromes s[0] = S1, S2, ..; its discrepancies at the odd ones. Only used to choose error positions."""
    lam, old, size, gap, last, out = [1], [1], 0, 1, 1, []
    for n in range(len(s)):
        d = 0
        for i, c in enumerate(lam[:n + 1]):
            d ^= mul(c, s[n - i])
        if n % 2 == 0:
            out.append(d)
        else:
            assert d == 0
        if d == 0:
            gap += 1
            continue
        new = add(lam, times([0] * gap + [mul(d, inv(last))], old))
        if 2 * size <= n:
            old, last, size, gap = lam, d, n + 1 - size, 1
        else:
            gap += 1
        lam = new
    return out


class Script:
    def __init__(self, t, seed):
        self.c, self.rng, self.out, self.stat = Code(t), random.Random(seed), [], {}

    def words(self, n):
        return [self.rng.getrandbits(32) for _ in range(n)]

    def enc(self, data):
        c = self.c
        over = len(data) > 511 - c.pw
        out = c.encode(data)
        self.out += [4 << 40 | (k == len(data) - 1) << 32 | w for k, w in enumerate(data)]
        last = len(out) - 1
        self.out += [5 << 40 | (k == last and over) << 33 | (k == last) << 32 | w for k, w in enumerate(out)]

    def dec(self, sector, known=None):
        """known: (status, nerr, data) that follows from how the sector was made"""
        r = self.c.decode(sector)
        assert known is None or r == known, (r[:2], known[:2])
        st, ne, data = r
        self.stat[st] = self.stat.get(st, 0) + 1
        self.out += [1 << 40 | (k == len(sector) - 1) << 32 | w for k, w in enumerate(sector)]
        self.out.append(3 << 40 | ne << 2 | st)
        self.out += [2 << 40 | (k == len(data) - 1) << 32 | w for k, w in enumerate(data)]

    def flip(self, sector, pos):
        """pos: bit numbers counted from bit 31 of the first word"""
        s = sector[:]
        for p in pos:
            s[p >> 5] ^= 1 << (31 - (p & 31))
        return s

    def errors(self, d, pos, padnoise=True, data=None):
        c = self.c
        data = data or self.words(d)
        good = c.encode(data)
        s = self.flip(good, pos)
        if padnoise and c.pad:
            s[-1] ^= self.rng.getrandbits(c.pad)
        self.dec(s, (0, len(pos), data) if len(pos) <= c.t else None)

    def spread(self, d, n):
        return self.rng.sample(range(32 * (d + self.c.pw) - self.c.pad), n)

    def outside(self, d, inside, out):
        """a sector whose syndromes are those of errors at `inside` and `out`, where `out` lies behind the last bit of the sector"""
        c = self.c
        n = 32 * (d + c.pw)
        # powers of x relative to the last code bit: positions behind it are negative, modulo 2^14 - 1
        e = 0
        for p in out:
            e ^= 1 << ((n - c.pad - 1 - p) % N)
        while e.bit_length() > c.r:
            e ^= c.g << (e.bit_length() - c.g.bit_length())
        s = self.flip(c.encode(self.words(d)), inside)
        e <<= c.pad
        for k in range(c.pw):
            s[-1 - k] ^= e >> 32 * k & 0xFFFFFFFF
        r = c.decode(s)
        assert r[0] == 1, r[0]
        self.dec(s)

    def erased(self, d, zeros, padnoise=True):
        c = self.c
        s = self.flip([0xFFFFFFFF] * (d + c.pw), self.spread(d, zeros))
        if padnoise and c.pad:
            s[-1] ^= self.rng.getrandbits(c.pad)
        self.dec(s, (2, zeros, [0xFFFFFFFF] * d) if zeros <= c.t else None)

    def quiet(self, d, n, third):
        """n error positions whose first syndrome is zero, with `third` the one of a^3 too: the discrepancies of the first steps vanish"""
        bits = 32 * (d + self.c.pw) - self.c.pad
        while True:
            pos = self.rng.sample(range(bits), n - 2)
            s1 = s3 = 0
            for p in pos:
                s1 ^= EXP[p]
                s3 ^= EXP[3 * p % N]
            for i in range(bits):
                y = s1 ^ EXP[i]
                if y == 0 or (third and s3 ^ EXP[3 * i % N] ^ EXP[3 * LOG[y] % N]):
                    continue
                j = LOG[y]
                if j < bits and i != j and i not in pos and j not in pos:
                    return [bits - 1 - p for p in pos + [i, j]]

    def pauses(self, d, n, count):
        """`count` sets of n error positions with a discrepancy that vanishes between two that do not, the first one not zero"""
        t = self.c.t
        bits = 32 * (d + self.c.pw) - self.c.pad
        found = []
        while len(found) < count:
            pos = self.rng.sample(range(bits), n - 1)
            base = [0] * (2 * t + 1)
            for j in range(1, 2 * t + 1):
                for p in pos:
                    base[j] ^= EXP[p * j % N]
            for q in range(bits):
                if q in pos:
                    continue
                z = discrepancies([base[j] ^ EXP[q * j % N] for j in range(1, 2 * t + 1)])
                if z[0] and any(z[k] == 0 and any(z[k + 1:]) for k in range(1, t)):
                    found.append([bits - 1 - p for p in pos + [q]])
                    break
        return found

    def save(self, name):
        with open(name, 'w') as f:
            for w in self.out + [15 << 40 | len(self.out)]:
                f.write('%011x\n' % w)
        print(name, len(self.out), 'words, decoder results by status', dict(sorted(self.stat.items())))


def everything(t, seed, size, extra):
    """size: usual number of data words"""
    q = Script(t, seed)
    c, rng = q.c, q.rng
    top = 511 - c.pw
    q.errors(size, [])
    for n in range(1, t + 1):
        q.errors(size, q.spread(size, n))
    for n in (t + 1, t + 1, t + 2, t + 3, 2 * t, 3 * t):
        q.errors(size, q.spread(size, n))
    end = 32 * (size + c.pw) - c.pad
    q.errors(size, [0])
    q.errors(size, [end - 1])
    q.errors(size, [0, end - 1])
    q.errors(size, [32 * size - 1, 32 * size])
    q.errors(size, list(range(t)))                              # bursts: start, across data and parity, end
    q.errors(size, list(range(32 * size - t // 2, 32 * size - t // 2 + t)))
    q.errors(size, list(range(end - t, end)))
    q.errors(size, [32 * k + rng.randrange(32) for k in range(min(t, size))])      # one in every word
    q.errors(size, rng.sample(range(32 * size, end), t))        # parity only
    for data in ([0] * size, [0xFFFFFFFF] * size):              # not erased although the data are ones
        q.errors(size, [], data=data)
        q.errors(size, q.spread(size, t), data=data)
    for d in (1, 2, 3, top - 1, top):                           # length limits
        for n in (0, 1, t):
            q.errors(d, q.spread(d, n))
        q.errors(d, [0, 32 * (d + c.pw) - c.pad - 1])
    for d in (1, size, top):
        for z in (0, 1, t - 1, t, t + 1, t + 2):
            q.erased(d, z)
        n = 32 * (d + c.pw)
        q.outside(d, q.spread(d, t - 1), [n + rng.randrange(1000 if d < top else N - n)])      # one error behind the sector
        q.outside(d, [], [n])
        q.outside(d, [], [N - 1])
        if c.pad:
            q.outside(d, q.spread(d, t - 1), [n - 1])           # in the pad bits
            q.outside(d, [], [n - c.pad])
    for n in (1, 2, c.pw - 1, c.pw, 512, 513, 600, 1023, 1024, 1025):       # bad lengths
        q.dec(q.words(n), (3, 0, [0]))
        q.errors(3, q.spread(3, rng.randint(0, t)))
    for n in (1, c.pw, 512, 1100):
        q.dec([0xFFFFFFFF] * n, (3, 0, [0]))
    for _ in range(extra):
        d = rng.choice((1, 2, 5, size, rng.randint(1, 3 * size)))
        k = rng.random()
        if k < 0.7:
            q.errors(d, q.spread(d, rng.randint(0, t)))
        elif k < 0.85:
            q.errors(d, q.spread(d, t + rng.randint(1, 4)))
        elif k < 0.95:
            q.erased(d, rng.randint(0, 2 * t))
        else:
            q.dec(q.words(rng.randint(1, c.pw)), (3, 0, [0]))
    for d in (1, 2, size, 1, top, top + 1, 3, 600, 1, 1100, 2):
        q.enc(q.words(d))
    q.enc([0] * size)
    q.enc([0xFFFFFFFF] * size)
    for _ in range(12):
        q.enc(q.words(rng.randint(1, 2 * size)))
    q.errors(top, [32 * k + rng.randrange(32) for k in rng.sample(range(top), t)])      # t words with one error each
    for d in (size, top):                                       # steps of the key equation without a discrepancy
        for n in (3, 4, t - 1, t):
            q.errors(d, q.quiet(d, n, False))
    for n in (5, 6, t) if t > 4 else (5, 6):                    # four errors cannot have both zero
        q.errors(top, q.quiet(top, n, True))
    if t == 8:
        for n in (4, 5, 6, 7, 8):                               # impossible for 3: the code for two errors has distance 5
            for pos in q.pauses(top, n, 2):
                q.errors(top, pos)
        for p in (7269, 9887, 8079, 9675):                      # erased, one zero, and also 8 errors away from a code word
            s = q.flip([0xFFFFFFFF] * 511, [p])
            v = 0
            for w in s:
                v = v << 32 | w
            assert len(q.c.locate(v >> c.pad, 32 * 511 - c.pad)) == 8
            q.dec(s, (2, 1, [0xFFFFFFFF] * top))
    for k in range(9, 14):                                      # so many zeros that the low bits of their number look like an erased sector
        if 1 << k > 2 * t:
            for z in ((1 << k), (1 << k) + rng.randint(1, t)):
                q.erased(max(1, min(top, (z >> 4) - c.pw)), z)
    q.dec([0] * 511)                                            # all zeros: a code word
    return q


def short(t, seed, size, extra):
    """a few dozen sectors for the default run of the bench, the first eight of `size` data words"""
    q = Script(t, seed)
    c, rng = q.c, q.rng
    top = 511 - c.pw
    end = 32 * (size + c.pw) - c.pad
    for n in (0, 1, t // 2 + 3, t, t + 1):
        q.errors(size, q.spread(size, n))
    q.errors(size, [0, end - 1])
    q.errors(size, list(range(32 * size - t // 2, 32 * size - t // 2 + t)))     # burst across data and parity
    q.errors(size, q.spread(size, t), data=[0xFFFFFFFF] * size)                 # not erased although the data are ones
    q.errors(3, rng.sample(range(32 * 3, 32 * (3 + c.pw) - c.pad), t))          # parity only
    q.errors(1, q.spread(1, t))                                 # length limits
    q.errors(top, [32 * k + rng.randrange(32) for k in rng.sample(range(top), t)])
    q.dec(q.words(c.pw), (3, 0, [0]))                           # bad lengths, a good sector behind each
    q.errors(2, q.spread(2, 5))
    q.dec(q.words(512), (3, 0, [0]))
    q.errors(2, q.spread(2, t))
    for z in (0, t, t + 1):
        q.erased(20, z)
    q.erased((4096 >> 4) - c.pw, 4096 + 3)                      # low bits of the number of zeros look like an erased sector
    n = 32 * (5 + c.pw)
    q.outside(5, q.spread(5, t - 1), [n + 100])                 # one error behind the sector
    if c.pad:
        q.outside(5, q.spread(5, t - 1), [n - 1])               # in the pad bits
    q.errors(20, q.quiet(20, t, False))                         # first step of the key equation without a discrepancy
    q.errors(20, q.quiet(20, max(5, t - 1), True))              # nor in the second; four errors cannot have both zero
    for _ in range(extra):
        d = rng.randint(1, size)
        q.errors(d, q.spread(d, rng.randint(0, t + 2)))
    if t == 4:                                                  # erased, two zeros, and also within t errors of a code word
        found = None
        while not found:
            s = q.flip([0xFFFFFFFF] * 511, q.spread(top, 2))
            v = 0
            for w in s:
                v = v << 32 | w
            found = c.locate(v >> c.pad, 32 * 511 - c.pad)
        q.dec(s, (2, 2, [0xFFFFFFFF] * top))
    for d in (1, 2, size, 1, top, top + 1, 3, 1, 40, 2, 5):     # same order as in everything(): the bench picks sectors 4 and 5
        q.enc(q.words(d))
    q.enc([0xFFFFFFFF] * 20)
    return q


# first twelve minimal polynomials of the BCH code of DVB-S2 short frames (ETSI EN 302 307, same field polynomial), lowest power first
DVB = '''110101000000001 100000101001001 111000100110001 100010011010101 101010101101011 100100011100011
101001110011011 100001001111001 111100000110001 100100100101101 100010000001101 111101111010011'''.split()

if __name__ == '__main__':
    for k, p in enumerate(DVB):
        assert minimal(2 * k + 1) == int(p[::-1], 2)
    everything(8, 1, 12, 150).save('vec_a.hex')
    everything(16, 2, 61, 60).save('vec_b.hex')
    everything(40, 3, 260, 6).save('vec_c.hex')
    everything(64, 4, 40, 10).save('vec_d.hex')
    everything(4, 5, 23, 80).save('vec_e.hex')
    short(40, 6, 146, 1).save('vec_quick.hex')
    short(4, 7, 23, 20).save('vec_quick4.hex')
