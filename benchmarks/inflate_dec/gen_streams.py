#!/usr/bin/env python3
"""Writes streams.hex, the compressed streams and expected results for tb_inflate_dec.

Streams come from zlib's compressor and from the bit writer below, which reaches forms a compressor does
not produce. The expected bytes and error codes come from the plain bit-serial decoder below; for every
stream its decision and, if there is no error, its output are compared with zlib's own inflate.

usage: gen_streams.py [seed]

Words of 32 bits: per stream  mode, input bytes, output bytes, error code, clock limit (0: none,
ffffffff: used in the reset test), then the input and the output, 4 bytes per word with the first one in
[7:0], each padded to whole words.
A mode of ffffffff ends the file."""
import random, struct, sys, zlib
from pathlib import Path

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 1
rnd = random.Random(SEED)
LBASE = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258]
LEXT = [0] * 8 + [1] * 4 + [2] * 4 + [3] * 4 + [4] * 4 + [5] * 4 + [0]
DBASE = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073,
         4097, 6145, 8193, 12289, 16385, 24577]
DEXT = [0, 0, 0, 0] + [i // 2 for i in range(2, 28)]
ORDER = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15]
FIX_L = [8] * 144 + [9] * 112 + [7] * 24 + [8] * 8
FIX_D = [5] * 32


# ------------------------------------------------------------------ reference decoder
class Err(Exception):
    pass


class Bits:
    def __init__(self, data):
        self.d, self.p = data, 0

    def left(self):
        return 8 * len(self.d) - self.p

    def bit(self, k):
        k += self.p
        return (self.d[k >> 3] >> (k & 7)) & 1 if k < 8 * len(self.d) else 0

    def get(self, n):
        if n > self.left():
            raise Err(1)
        v = sum(self.bit(k) << k for k in range(n))
        self.p += n
        return v

    def sym(self, tab):
        code = 0
        for n in range(1, 16):
            code = code * 2 + self.bit(n - 1)
            if (n, code) in tab:
                if n > self.left():
                    raise Err(1)
                self.p += n
                return tab[n, code]
        raise Err(5)


def codes(lens):
    """symbol -> (length, code), canonical"""
    out, code = {}, 0
    for n in range(1, 16):
        for s, x in enumerate(lens):
            if x == n:
                out[s] = (n, code)
                code += 1
        code *= 2
    return out


def table(lens, single):
    kraft = sum(2 ** (15 - x) for x in lens if x)
    if kraft > 2 ** 15 or (kraft < 2 ** 15 and not (single and max(lens) <= 1)):
        raise Err(4)
    return {v: k for k, v in codes(lens).items()}


def inflate(mode, data):
    b, out = Bits(data), bytearray()
    try:
        if mode == 1:
            h = b.get(16)
            cmf, flg = h & 255, h >> 8
            if cmf & 15 != 8 or cmf >> 4 > 7 or (cmf * 256 + flg) % 31 or flg & 32:
                raise Err(2)
        if mode == 2:
            h = b.get(32)
            if h & 0xffffff != 0x088b1f or h >> 29:
                raise Err(2)
            flg = h >> 24
            b.get(32), b.get(16)
            if flg & 4:
                for _ in range(b.get(16)):
                    b.get(8)
            for f in (8, 16):
                while flg & f and b.get(8):
                    pass
            if flg & 2:
                b.get(16)
        last = 0
        while not last:
            h = b.get(3)
            last, kind = h & 1, h >> 1
            if kind == 3:
                raise Err(3)
            if kind == 0:
                b.p = (b.p + 7) & ~7
                h = b.get(32)
                if h & 0xffff != (h >> 16) ^ 0xffff:
                    raise Err(3)
                for _ in range(h & 0xffff):
                    out.append(b.get(8))
                continue
            if kind == 1:
                lt, dt = table(FIX_L, False), table(FIX_D, False)
            else:
                h = b.get(14)
                nl, nd, nc = (h & 31) + 257, (h >> 5 & 31) + 1, (h >> 10) + 4
                if nl > 286 or nd > 30:
                    raise Err(4)
                cl = [0] * 19
                for k in range(nc):
                    cl[ORDER[k]] = b.get(3)
                ct, lens = table(cl, False), []
                while len(lens) < nl + nd:
                    s = b.sym(ct)
                    if s < 16:
                        lens.append(s)
                        continue
                    n = {16: 3, 17: 3, 18: 11}[s] + b.get({16: 2, 17: 3, 18: 7}[s])
                    if s == 16 and not lens:
                        raise Err(4)
                    lens += [lens[-1] if s == 16 else 0] * n
                if len(lens) > nl + nd or lens[256] == 0:
                    raise Err(4)
                lt, dt = table(lens[:nl], True), table(lens[nl:], True)
            while True:
                s = b.sym(lt)
                if s < 256:
                    out.append(s)
                    continue
                if s == 256:
                    break
                if s > 285:
                    raise Err(5)
                n = LBASE[s - 257] + b.get(LEXT[s - 257])
                d = b.sym(dt)
                if d > 29:
                    raise Err(5)
                d = DBASE[d] + b.get(DEXT[d])
                if d > len(out):
                    raise Err(6)
                for _ in range(n):
                    out.append(out[-d])
        b.p = (b.p + 7) & ~7
        if mode == 1 and b.get(32) != int.from_bytes(struct.pack(">I", zlib.adler32(out)), "little"):
            raise Err(7)
        if mode == 2:
            c, n = b.get(32), b.get(32)
            if c != zlib.crc32(out) or n != len(out):
                raise Err(7)
    except Err as e:
        return bytes(out), e.args[0]
    return bytes(out), 0


# ------------------------------------------------------------------ streams
recs, count = [], {}
RESET = 0xffffffff


def add(mode, data, limit=0, want=None, hcrc_differs=False):
    """want: the error code this stream was made for"""
    data = bytes(data)
    out, err = inflate(mode, data)
    d = zlib.decompressobj({0: -15, 1: 15, 2: 31, 3: -15}[mode])
    try:
        z = d.decompress(data)
        ok = d.eof
    except zlib.error:
        ok = False
    if hcrc_differs:
        assert err == 0 and not ok
    else:
        assert ok == (err == 0), (mode, err, data.hex()[:200])
        assert not ok or z == out
    assert want is None or err == want, (want, err)
    count[err] = count.get(err, 0) + 1
    recs.append((mode, data, out, err, limit))


class W:
    """bit writer"""
    def __init__(self):
        self.v, self.n, self.out = 0, 0, bytearray()

    def put(self, v, n):
        self.v |= v << self.n
        self.n += n
        while self.n >= 8:
            self.out.append(self.v & 255)
            self.v >>= 8
            self.n -= 8
        return self

    def code(self, c):
        n, v = c
        return self.put(int(format(v, f"0{n}b")[::-1], 2), n)

    def align(self):
        return self.put(0, -self.n % 8)

    def bytes(self):
        self.align()
        return bytes(self.out)

    def stored(self, data, last=0):
        self.put(last, 3).align().put(len(data), 16).put(len(data) ^ 0xffff, 16)
        for x in data:
            self.put(x, 8)
        return self

    def tokens(self, toks, lc, dc, end=True):
        """literal, or (length, distance), or ('l', symbol) / ('d', symbol) / ('b', value, bits)"""
        for t in toks:
            if isinstance(t, int):
                self.code(lc[t])
            elif t[0] == 'l':
                self.code(lc[t[1]])
            elif t[0] == 'd':
                self.code(dc[t[1]])
            elif t[0] == 'b':
                self.put(t[1], t[2])
            else:
                s, d = lsym(t[0]), dsym(t[1])
                self.code(lc[257 + s]).put(t[0] - LBASE[s], LEXT[s])
                self.code(dc[d]).put(t[1] - DBASE[d], DEXT[d])
        if end:
            self.code(lc[256])
        return self

    def fixed(self, toks, last=0, end=True):
        return self.put(last + 2, 3).tokens(toks, codes(FIX_L), codes(FIX_D), end)

    def dyn(self, toks, ll, dl, last=0, end=True, runs=True, cl=None, nc=None, seq=None):
        """ll, dl: code lengths; seq: list of (symbol, extra value) in place of their encoding"""
        self.put(last + 4, 3)
        if seq is None:
            seq, a, i = [], ll + dl, 0
            while i < len(a):
                n = 1
                while i + n < len(a) and a[i + n] == a[i]:
                    n += 1
                if runs and a[i] == 0 and n >= 3:
                    n = min(n, 138 if rnd.random() < .8 else 10)
                    seq.append((17, n - 3) if n <= 10 else (18, n - 11))
                elif runs and i and a[i] == a[i - 1] and n >= 3:
                    n = min(n, 6)
                    seq.append((16, n - 3))
                else:
                    seq.append((a[i], 0))
                    n = 1
                i += n
        if cl is None:
            used = sorted({s for s, _ in seq})
            while len(used) < 2:
                used.append(min(set(range(19)) - set(used)))
            cl = [0] * 19
            for s, n in zip(used, complete(len(used), 7)):
                cl[s] = n
        if nc is None:
            nc = max([4] + [k + 1 for k in range(19) if cl[ORDER[k]]])
        self.put(len(ll) - 257, 5).put(len(dl) - 1, 5).put(nc - 4, 4)
        for k in range(nc):
            self.put(cl[ORDER[k]], 3)
        cc = codes(cl)
        for s, x in seq:
            self.code(cc[s])
            if s > 15:
                self.put(x, {16: 2, 17: 3, 18: 7}[s])
        return self.tokens(toks, codes(ll), codes(dl), end)


def lsym(n):
    return 28 if n == 258 else max(i for i in range(28) if LBASE[i] <= n)


def dsym(d):
    return max(i for i in range(30) if DBASE[i] <= d)


def complete(n, limit=15):
    """n code lengths of a random complete code"""
    a = [0]
    while len(a) < n:
        k = rnd.choice([k for k in range(len(a)) if a[k] < limit])
        a[k] += 1
        a.append(a[k])
    rnd.shuffle(a)
    return a


def lengths(syms, size, limit=15, shape=None):
    a = [0] * size
    for s, n in zip(syms, shape or complete(len(syms), limit)):
        a[s] = n
    return a


def apply(toks, out=b""):
    out = bytearray(out)
    for t in toks:
        if isinstance(t, int):
            out.append(t)
        else:
            for _ in range(t[0]):
                out.append(out[-t[1]])
    return bytes(out)


def frame(mode, body, data, flags=0, extra=b"", name=b"", comment=b"", hcrc=0):
    if mode == 1:
        return b"\x78\x9c" + body + struct.pack(">I", zlib.adler32(data))
    if mode == 2:
        h = b"\x1f\x8b\x08" + bytes([flags]) + rnd.randbytes(6)
        if flags & 4:
            h += struct.pack("<H", len(extra)) + extra
        if flags & 8:
            h += name + b"\0"
        if flags & 16:
            h += comment + b"\0"
        if flags & 2:
            h += struct.pack("<H", (zlib.crc32(h) ^ hcrc) & 0xffff)
        return h + body + struct.pack("<II", zlib.crc32(data), len(data) & 0xffffffff)
    return body


def deflate(data, level=6, strategy=0, mem=8):
    c = zlib.compressobj(level, zlib.DEFLATED, -15, mem, strategy)
    return c.compress(data) + c.flush()


WORDS = "the of and window code length distance block literal table stream copy buffer bit word clock".split()


def text(n):
    s = " ".join(rnd.choice(WORDS) + (str(rnd.randrange(1000)) if rnd.random() < .2 else "") for _ in range(n // 4 + 2))
    return s.encode()[:n]


def noise(n):
    return nonzero(rnd.randbytes(n))


def nonzero(b):
    return bytes(x or 1 for x in b)


# --- empty streams, stored blocks of every small length at every bit position
for m in (0, 1, 2, 3):
    add(m, frame(m, W().fixed([], 1).bytes(), b""), want=0)
    add(m, frame(m, W().stored(b"", 1).bytes(), b""), want=0)
for n in range(1, 18):
    d = noise(n)
    add(n % 4, frame(n % 4, W().stored(d, 1).bytes(), d), want=0)
for k in range(24):
    lits = list(noise(k))
    d2, d3 = noise(rnd.randrange(0, 12)), noise(k % 7)
    w = W().fixed(lits).stored(d2).stored(b"").stored(d3).fixed(lits, 1)
    d = bytes(lits) + d2 + d3 + bytes(lits)
    add(1 + k % 2, frame(1 + k % 2, w.bytes(), d), want=0)

# --- gzip header fields
for f in range(32):
    d = text(20 + f)
    add(2, frame(2, deflate(d), d, f, rnd.randbytes(f % 11), noise(f % 6), noise(f % 5)), want=0)
for n in (0, 1, 2, 3, 4, 5, 8, 300):
    add(2, frame(2, deflate(b"extra"), b"extra", 4, bytes(n)), want=0)
add(2, frame(2, deflate(b"check"), b"check", 2, hcrc=1), want=0, hcrc_differs=True)

# --- every match length, distances 1..20, every offset in a word
lits = list(noise(20))
for d0 in range(1, 21):
    toks = lits[:d0] + [(3 + (d0 * 7 + k) % 31, d0) for k in range(24)] + [rnd.randrange(256)] * (d0 % 8)
    d = apply(toks)
    add(d0 % 3, frame(d0 % 3, W().fixed(toks, 1).bytes(), d), want=0)
toks = list(noise(40))
for n in range(3, 259):
    toks += [(n, rnd.randrange(1, 40)), rnd.randrange(256)]
add(1, frame(1, W().fixed(toks, 1).bytes(), apply(toks)), want=0)

# --- every distance symbol with the least and the largest extra bits, up to 32768, across the window end
base = noise(32768)
toks = []
for s in range(30):
    for x in (0, 2 ** DEXT[s] - 1, rnd.randrange(2 ** DEXT[s])):
        toks += [(rnd.randrange(3, 60), DBASE[s] + x)] + [rnd.randrange(256)] * rnd.randrange(3)
toks += [(258, 32768), (3, 32767), (258, 32761), (17, 32768)]
w = W().stored(base).fixed(toks, 1)
add(2, frame(2, w.bytes(), apply(toks, base)), want=0)

# --- distance limit: exactly the start of the data, and one byte before it
for n in (1, 2, 3, 4, 5, 7, 8, 9, 24, 100, 255, 256, 257, 4096, 32767):
    d = noise(n)
    for over in (0, 1):
        w = W().stored(d)
        w.fixed([(5, n + over)], 1)
        add(0, w.bytes(), want=6 * over)
for toks in ([(3, 1)], [65, 66, (3, 2), (4, 5), (4, 10)], [65, (258, 1), (3, 260)]):
    add(0, W().fixed(toks, 1).bytes(), want=6)

# --- codes of all lengths up to 15, sparse and dense code sets
LADDER = list(range(1, 15)) + [15, 15]
w, data = W().stored(base), base
for k in range(4):
    ls = [256] + rnd.sample([x for x in range(256)] + list(range(257, 286)), 15)
    ds = rnd.sample(range(30), 16)
    sh, sd = LADDER[:], LADDER[:]
    if k & 1:
        sh.reverse()
    if k & 2:
        rnd.shuffle(sh)
        rnd.shuffle(sd)
    ll, dl = lengths(ls, 286, shape=sh), lengths(ds, 30, shape=sd)
    toks, n = [], 32768
    for _ in range(60):
        s = rnd.choice(ls)
        if s < 256:
            toks.append(s)
        elif s > 256:
            e, dd = LEXT[s - 257], rnd.choice(ds)
            toks.append((LBASE[s - 257] + rnd.randrange(2 ** e if s != 284 else 31), DBASE[dd] + rnd.randrange(2 ** DEXT[dd])))
    w.dyn(toks, ll, dl, k == 3, runs=k & 1)
    data = apply(toks, data)
add(2, frame(2, w.bytes(), data), want=0)
for k in range(24):                                 # all symbols, random codes, several blocks
    w, data = W(), noise(64)
    w.stored(data)
    for b in range(3):
        nl, nd = rnd.randrange(257, 287), rnd.randrange(1, 31)
        ls = list(range(nl)) if k % 3 == 0 else sorted({256} | set(rnd.sample(range(nl), rnd.randrange(2, nl))))
        ds = rnd.sample(range(nd), rnd.randrange(2, nd + 1)) if nd > 1 else [0]
        ll = lengths(ls, nl)
        dl = lengths(ds, nd) if nd > 1 else [1]
        toks, have = [], len(data)
        for _ in range(80):
            s = rnd.choice(ls)
            dd = [x for x in ds if DBASE[x] <= have]
            if s < 256:
                toks.append(s)
                have += 1
            elif s > 256 and dd:
                x = rnd.choice(dd)
                n = LBASE[s - 257] + rnd.randrange(2 ** LEXT[s - 257] if s != 284 else 31)
                toks.append((n, min(have, DBASE[x] + rnd.randrange(2 ** DEXT[x]))))
                have += n
        w.dyn(toks, ll, dl, b == 2, runs=rnd.random() < .7)
        data = apply(toks, data)
        if rnd.random() < .5 and b < 2:
            w.fixed([1, 2, (4, 2)])
            data = apply([1, 2, (4, 2)], data)
    add(k % 3, frame(k % 3, w.bytes(), data), want=0)

# --- codes with a single symbol or none
EOB1 = [0] * 256 + [1]
LIT2 = [0] * 65 + [1] + [0] * 190 + [1]
LEN2 = [0] * 65 + [2] + [0] * 190 + [2, 1]          # 'A', end, length 3
add(0, W().dyn([], EOB1, [0], 1).bytes(), want=0)
add(0, W().dyn([], EOB1, [1], 1).bytes(), want=0)
add(0, W().dyn([65] * 9, LIT2, [0], 1).bytes(), want=0)
add(0, W().dyn([65] * 9, LIT2, [0] * 30, 1).bytes(), want=0)
add(0, W().dyn([65, (3, 1), (3, 1)], LEN2, [1], 1).bytes(), want=0)
add(0, W().dyn([65, 65, 65, (3, 3)], LEN2, [0, 0, 1], 1).bytes(), want=0)
add(0, W().dyn([('b', 1, 1), ('b', 0, 32)], EOB1, [0], 1, end=False).bytes(), want=5)
add(0, W().dyn([65, ('l', 257), ('b', 1, 1), ('b', 0, 32)], LEN2, [1], 1, end=False).bytes(), want=5)
add(0, W().dyn([65, ('l', 257), ('b', 0, 32)], LEN2, [0], 1, end=False).bytes(), want=5)

# --- errors, one cause at a time, each after some good data
good = noise(11)
GL, GD = lengths(list(range(286)), 286), lengths(list(range(30)), 30)


def bad(want, make, mode=0):
    w = W().stored(good)
    make(w)
    add(mode, frame(mode, w.bytes() + bytes(8), b""), want=want)


for last in (0, 1):
    bad(3, lambda w: w.put(6 + last, 3))
for k in range(16):
    bad(3, lambda w: w.put(1, 3).align().put(5, 16).put(0xfffa ^ 1 << k, 16).put(0, 40))
for x in (30, 31):
    bad(4, lambda w: w.put(4, 3).put(x, 5).put(3, 5).put(9, 4))
    bad(4, lambda w: w.put(4, 3).put(3, 5).put(x, 5).put(9, 4))
bad(4, lambda w: w.dyn([], GL, GD, cl=[7] * 19, seq=[]))                                    # incomplete
bad(4, lambda w: w.dyn([], GL, GD, cl=[4] * 17 + [0, 0], seq=[]))                           # over-subscribed
bad(4, lambda w: w.dyn([], GL, GD, cl=[1] + [0] * 18, seq=[]))                              # single code
bad(4, lambda w: w.dyn([], GL, GD, cl=[0] * 19, seq=[]))                                    # none
bad(4, lambda w: w.dyn([], GL, GD, seq=[(16, 0), (1, 0)]))                                  # nothing to repeat
for s, x, pre in ((16, 1, 313), (16, 3, 311), (17, 2, 312), (18, 6, 300), (18, 127, 250)):  # beyond the end
    bad(4, lambda w: w.dyn([], GL, GD, seq=[(9, 0)] * pre + [(s, x)]))
bad(4, lambda w: w.dyn([65], [0] * 65 + [1, 1] + [0] * 190, [1], end=False))                # no end code
bad(4, lambda w: w.dyn([], [0] * 65 + [1, 2] + [0] * 189 + [3], [1]))                       # incomplete
bad(4, lambda w: w.dyn([], [0] * 256 + [2], [1]))
bad(4, lambda w: w.dyn([], [0] * 256 + [15], [1]))
bad(4, lambda w: w.dyn([], LIT2, [2, 2, 2]))
bad(4, lambda w: w.dyn([], LIT2, [2]))
bad(4, lambda w: w.dyn([], LIT2, [15]))


def over(lens):                                     # over-subscribed, as raw code lengths
    return lambda w: w.dyn([], lens[0], lens[1], end=False, seq=[(x, 0) for x in lens[0] + lens[1]])


bad(4, over(([0] * 64 + [1, 1] + [0] * 190 + [1], [1])))
bad(4, over((LIT2, [1, 1, 1])))
bad(4, over((LADDER + [15] + [0] * 239 + [15], [1])))
bad(4, over((LIT2, LADDER + [15])))
bad(4, over(([9] * 286, [5] * 30)))
for s in (286, 287):
    bad(5, lambda w: w.fixed([7, ('l', s)], end=False))
for s in (30, 31):
    bad(5, lambda w: w.fixed([7, ('l', 260), ('d', s)], end=False))
for m, h in ((1, b"\x79\x9c"), (1, b"\x77\x85"), (1, b"\x88\x1c"), (1, b"\x78\x9d"), (1, b"\x78\xbb"), (1, b"\x78\x20"),
             (2, b"\x1e\x8b\x08\0"), (2, b"\x1f\x8a\x08\0"), (2, b"\x1f\x8b\x09\0"), (2, b"\x1f\x8b\x08\x20"),
             (2, b"\x1f\x8b\x08\x40"), (2, b"\x1f\x8b\x08\x80")):
    add(m, h + bytes(6) + deflate(b"abc") + bytes(8), want=2)
for c in range(8):                                  # all window sizes in the zlib header
    h = (c * 16 + 8) * 256
    h += 31 - h % 31
    add(1, struct.pack(">H", h) + deflate(b"window") + struct.pack(">I", zlib.adler32(b"window")), want=0)
d = text(37)
for m in (1, 2):
    s = frame(m, deflate(d), d)
    for k in range(32 * m):
        t = bytearray(s)
        t[len(s) - 4 * m + k // 8] ^= 1 << k % 8
        add(m, t, want=7)

# --- input that ends early, at every byte; bytes after the end
d = text(30) + noise(3)
short = [(0, W().dyn(list(b"abc") + [(9, 3)], GL, GD, 1).bytes())]
short += [(1, frame(1, W().fixed(list(d[:9]) + [(5, 4)]).stored(d[:6], 1).bytes(), apply(list(d[:9]) + [(5, 4)]) + d[:6]))]
short += [(2, frame(2, deflate(d), d, 30, b"12345", b"name", b"text"))]
toks = [9] + [(258, 1), (40, 7)]
short += [(2, frame(2, W().fixed(toks, 1).bytes(), apply(toks)))]
short += [(1, frame(1, W().stored(noise(21)).put(7, 3).bytes(), b""))]
for m, s in short:
    add(m, s, limit=RESET)
for m, s in short[:3]:
    for n in range(1, len(s)):
        add(m, s[:n], want=1)
    for n in list(range(1, 14)) + [100]:
        add(m, s + rnd.randbytes(n), want=0)

# --- sums at full scale; the largest intermediate value of the Adler-32 reduction
d = b"\xff" * 66001
add(1, frame(1, deflate(d), d), want=0)
d = d[:9001]
add(2, frame(2, deflate(d, 1), d), want=0)


def adler_peak():
    """data for which b + 8a + ... folds to a value of 2 * 65521 or more"""
    M = 65521
    while True:
        a, b, data = 1, 0, bytearray()
        for _ in range(4000):
            w = rnd.randbytes(8)
            t = 8 * a + sum((8 - i) * x for i, x in enumerate(w))
            t2 = (t & 65535) + (t >> 16) * 15
            data += w
            if b + t2 >= 2 * M:
                return bytes(data)
            a, b = (a + sum(w)) % M, (b + t2) % M


for _ in range(2):
    d = adler_peak()
    w = W()
    for k in range(0, len(d), 65535):
        w.stored(d[k:k + 65535], k + 65535 >= len(d))
    add(1, frame(1, w.bytes(), d), want=0)

# --- speed: clocks from the first word taken to the last word delivered, without stalls
n = 4000
toks = list(noise(n))
ll, dl = lengths(list(range(286)), 286, 10), lengths(list(range(30)), 30)
add(0, W().dyn(toks, ll, dl, 1).bytes(), limit=n + 316 * 2 + 420 + 40, want=0)
toks = list(noise(8)) + [(3 + k % 6, 1 + k % 8) for k in range(1000)]
add(0, W().fixed(toks, 1).bytes(), limit=4 * 1000 + 700 + 40, want=0)
toks = [1] + [(258, 1)] * 200
add(0, W().fixed(toks, 1).bytes(), limit=33 * 200 + 700 + 40, want=0)
w = W()
for _ in range(100):
    w.fixed([5, 6])
add(0, w.fixed([], 1).bytes(), limit=100 * 5 + 700, want=0)

# --- zlib's compressor: levels, strategies, kinds of data
for k, (lev, strat) in enumerate(((1, 0), (6, 0), (9, 0), (6, 1), (6, 2), (6, 3), (6, 4), (0, 0))):
    for d in (text(6000), noise(1500) + text(700) * 2, bytes(rnd.choices(range(4), k=3000))):
        add(k % 3, frame(k % 3, deflate(d, lev, strat, 1 + k % 9), d), want=0)
far = noise(30000)
d = text(30000) + far + text(9000) + far[:20000] + text(5000)
add(2, frame(2, deflate(d, 9), d), want=0)

# --- random damage: one to three changed bytes in short streams
for k in range(1500):
    m = k % 3
    d = text(rnd.randrange(5, 60))
    if k % 4 == 0:
        toks = list(d) + [(rnd.randrange(3, 20), rnd.randrange(1, 6))]
        s = bytearray(W().dyn(toks, GL, GD, 1).bytes())
        d = apply(toks)
    else:
        s = bytearray(deflate(d, 6, rnd.choice((0, 4))))
    s = bytearray(frame(m, bytes(s), d))
    lo = 0 if k % 8 == 1 else (0, 2, 10)[m]
    for _ in range(rnd.randrange(1, 4)):
        s[rnd.randrange(lo, len(s))] = rnd.randrange(256)
    if m == 2 and s[3] & 2:
        s[3] &= ~2
    add(m, s)

# --- Adler-32 sums that end at exactly 0: a after a whole word and after single bytes, b from M and from 2 M
def adler_zero(kind):
    M = 65521
    if kind < 2:                                    # a = 1 + sum of the bytes
        data = bytearray(rnd.choices(range(1, 256), k=8 * 48 + 5 * kind))
        while (gap := M - 1 - sum(data)) > 0:
            data[0:0] = nonzero(rnd.randbytes(8)) if gap > 8 * 255 else bytes(min(255, max(0, gap - 255 * k)) for k in range(8))
        assert zlib.adler32(data) & 65535 == 0 and len(data) % 8 == 5 * kind
        return bytes(data)
    a, b, data = 1, 0, bytearray()
    while True:                                     # the last word is chosen to complete b
        t2 = (kind - 1) * M - b
        for hi in range(9):
            w = (hi << 16) + t2 - 15 * hi - 8 * a
            if 0 <= t2 - 15 * hi < 65536 and 0 <= w <= 36 * 255:
                last = []
                for i in range(8):
                    last.append(min(255, w // (8 - i)))
                    w -= last[-1] * (8 - i)
                if w == 0:
                    data += bytes(last)
                    assert zlib.adler32(data) >> 16 == 0
                    return bytes(data)
        w = rnd.randbytes(8)
        data += w
        t = 8 * a + sum((8 - i) * x for i, x in enumerate(w))
        a, b = (a + sum(w)) % M, (b + t) % M


for kind in range(4):
    d = adler_zero(kind)
    add(1, frame(1, deflate(d), d), want=0)

# --- the input ends just before a code of a table with a single code: missing bits count as 0, so it is a
# known code cut short, whatever the unused bytes of the last word hold
for lens, dl, sym in ((EOB1, [0], []), (LEN2, [1], [('l', 257)])):
    found = 0
    while found < 12:
        w = W().fixed(list(noise(rnd.randrange(12))))
        w.dyn([65] * (rnd.randrange(8) if sym else 0) + sym, lens, dl, 1, end=False)
        if w.n == 0 and len(w.out) % 4:
            add(0, w.bytes(), want=1)
            found += 1

# --- tables that are refused although everything behind the fault would decode
for n in (1, 2, 9):                                 # single code for the code lengths, then only zeros
    w = W().stored(good).dyn([], GL, GD, cl=[1] + [0] * 18, seq=[], end=False)
    add(0, w.bytes() + bytes(n), want=4)
AB = [0] * 65 + [1, 1] + [0] * 190                  # no end code, and the lengths end with a repetition
bad(4, lambda w: w.dyn([65, 66], AB, [2] * 4, 1, end=False))
bad(4, lambda w: w.dyn([65, 66], AB, [1, 1] + [0] * 8, 1, end=False))
bad(4, lambda w: w.dyn([65, 66], AB, [1, 1] + [0] * 28, 1, end=False))
for nl, nd in ((287, 1), (288, 1), (257, 31), (257, 32), (286, 31), (287, 30)):     # too many symbols
    bad(4, lambda w: w.dyn([65] * 9, LIT2 + [0] * (nl - 257), [1] + [0] * (nd - 1), 1))
add(0, W().dyn([65] * 9, LIT2 + [0] * 29, [1] + [0] * 29, 1).bytes(), want=0)       # the most allowed

# --- speed of long copies from far back, after 3000 stored bytes at 2 per clock
d = noise(3000)
for dist in (9, 2999):
    add(0, W().stored(d).fixed([(258, dist)] * 200, 1).bytes(), limit=1500 + 33 * 200 + 700 + 60, want=0)

# --- speed of stored bytes on whole words of the bit buffer: 5 + 2 + 5 bytes precede them
add(0, W().stored(noise(2)).stored(noise(4000), 1).bytes(), limit=1000 + 60, want=0)

words = []
for m, s, o, e, lim in recs:
    words += [m, len(s), len(o), e, lim]
    for x in (s, o):
        x += bytes(-len(x) % 4)
        words += struct.unpack(f"<{len(x) // 4}I", x)
words.append(0xffffffff)
Path(__file__).with_name("streams.hex").write_text("".join(f"{x:x}\n" for x in words))
print(f"{len(recs)} streams, {sum(len(r[1]) for r in recs)} bytes in, {sum(len(r[2]) for r in recs)} bytes out, "
      f"{len(words)} words; per error code {dict(sorted(count.items()))}")
