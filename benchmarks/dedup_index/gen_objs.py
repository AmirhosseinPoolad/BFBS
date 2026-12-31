#!/usr/bin/env python3
"""Test programs for tb_dedup_index (32-bit hex words): small.hex, wide.hex, full.hex for the
standard run, and longer ones for the extended run (ext_small.hex, ext_wide.hex, ext_full.hex).

Objects are described by segments (seed, length); the testbench expands them with the same
generator, so the files stay small. For every object the file lists the expected chunks: the
boundaries come from a plain chunker that restarts the rolling hash at each chunk, the
fingerprints from hashlib.
  1 scenario: min avg max bits_s bits_l flags      flags = gap% | stall% << 8 | releases per 4096 clocks << 16
                                                   | preset << 24 | repeat after reset << 25
                                                   | start with a 3/4 full table << 26
                                                   | hold the output until the buffer of a lane is full << 27
                                                   | that lane << 28 (3 bits)
                                                   | stored fingerprints, counts and Bloom counters
                                                     next to those of the chunks << 31 (with 3/4 full)
  2 object:   lane nseg {seed len}*nseg nchunk {len fp[8]}*nchunk; len bit 31: seed is a byte to repeat
  3 run       0 end of program
"""
import hashlib, random

M64 = (1 << 64) - 1
def splitmix64(i):
    z = (i + 1) * 0x9e3779b97f4a7c15 & M64
    z = (z ^ z >> 30) * 0xbf58476d1ce4e5b9 & M64
    z = (z ^ z >> 27) * 0x94d049bb133111eb & M64
    return z ^ z >> 31
GEAR = [splitmix64(i) for i in range(256)]

def segment(seed, n):
    """seed 0: zero bytes, else low byte of a 32-bit xorshift generator; n from const(): one byte repeated"""
    if n >> 31: return bytes([seed]) * (n & 0x7fffffff)
    if seed == 0: return bytes(n)
    x, out = seed, bytearray()
    for _ in range(n):
        x ^= x << 13 & 0xffffffff; x ^= x >> 17; x ^= x << 5 & 0xffffffff
        out.append(x & 255)
    return bytes(out)

def const(byte, n): return (byte, n | 1 << 31)

def constant_bytes(bs, bl):
    """A constant byte b gives h = -gear[b] from the 64th byte on. Returns a byte that is cut at exactly
    cfg_avg (bl zero bits, not bs) and one that is cut at cfg_max only."""
    top = [(-g & M64) >> 32 for g in GEAR]
    return (next(b for b in range(256) if top[b] >> (32 - bl) == 0 and top[b] >> (32 - bs) != 0),
            next(b for b in range(256) if top[b] >> (32 - bl) != 0))
AT_AVG, AT_MAX = constant_bytes(2, 1)

def chunks(data, mn, avg, mx, bs, bl):
    out, p = [], 0
    while p < len(data):
        h = n = 0
        while True:
            h = (h << 1) + GEAR[data[p + n]] & M64
            n += 1
            if n >= mn and h >> (64 - (bs if n < avg else bl)) == 0: break
            if n == mx or p + n == len(data): break
        out.append(data[p:p + n]); p += n
    return out

class Prog:
    def __init__(self): self.w, self.log = [], []
    def scenario(self, cfg, gap=0, stall=0, rel=0, preset=0, again=0, fill=0, hold=None, near=0):
        self.cfg, self.n, self.uniq, self.bytes = cfg, 0, set(), 0
        self.w += [1, *cfg, gap | stall << 8 | rel << 16 | preset << 24 | again << 25 | fill << 26
                   | (0 if hold is None else 1 << 27 | hold << 28) | near << 31]
    def obj(self, lane, *segs):
        data = b"".join(segment(*s) for s in segs)
        cs = chunks(data, *self.cfg)
        assert b"".join(cs) == data and data
        self.w += [2, lane, len(segs), *(x for s in segs for x in s), len(cs)]
        for c in cs:
            f = hashlib.sha256(c).digest()
            self.w += [len(c), *(int.from_bytes(f[i:i + 4], "big") for i in range(0, 32, 4))]
            self.uniq.add(f)
        self.n += len(cs); self.bytes += len(data)
        return cs
    def run(self):
        self.w.append(3)
        self.log.append("  %5d chunks %5d different %8d bytes" % (self.n, len(self.uniq), self.bytes))
    def write(self, name):
        with open(name, "w") as f: f.writelines("%08x\n" % x for x in self.w + [0])
        print(name, len(self.w) + 1, "words"); print("\n".join(self.log))

def mixed(p, rng, lanes, count, pool, maxseg=600):
    """objects made of new and repeated segments, so that chunks repeat within and across lanes"""
    for i in range(count):
        segs = []
        for _ in range(rng.randint(1, 4)):
            if pool and rng.random() < .6: segs.append(rng.choice(pool))
            else:
                segs.append((rng.randrange(1, 1 << 32) if rng.random() < .93 else 0, rng.randint(1, maxseg)))
                pool.append(segs[-1])
        p.obj(i % lanes if rng.random() < .7 else rng.randrange(lanes), *segs)

# Entry c: a generator state 66 bytes before a hash with exactly c leading zero bits (from a search over all states).
ZEROS = (
    0xa185c9e7, 0xf9d92db, 0x58e034e6, 0x998a2fe, 0x379c1fc0, 0xa52aefbd, 0x4370baa8, 0x8f0abc65,
    0xff688925, 0x3b6e1be2, 0x1e777985, 0xd5a1ab14, 0x9518a069, 0x7b4891b0, 0xe8070df, 0x904ff96e,
    0xf350e795, 0x89df2eb, 0x546cf373, 0x926e761c, 0x853ac17, 0xdd96d5fc, 0x8281408a, 0xc40753fe,
    0x606120a9, 0x95a776c6, 0x3a1da6ee, 0xf2dfc539, 0x149b28ec, 0x72c9f5c3, 0x36cf3f6b, 0xdd07edf1,)
def masks(p):
    # Each length 1 to 31 of both masks: four lanes with a hash that has just enough zero bits, and one with a zero
    # bit less, at the first length at which cfg_bits_s and at the first at which cfg_bits_l applies. So every bit of
    # both masks alone prevents a cut, and no mask is longer than asked for.
    def after(x, n):                         # generator state n bytes later
        for _ in range(n): x ^= x << 13 & 0xffffffff; x ^= x >> 17; x ^= x << 5 & 0xffffffff
        return x
    for bs, bl in [(1, 2)] + [(k + 1, k) for k in range(1, 31)] + [(30, 31)]:
        p.scenario((64, 66, 128, bs, bl))
        n = [[len(c) for c in cs] for cs in (p.obj(0, (after(ZEROS[bs - 1], 2), 65)), p.obj(1, (after(ZEROS[bs], 2), 65)),
                                             p.obj(2, (ZEROS[bl - 1], 67)), p.obj(3, (ZEROS[bl], 67)))]
        assert n == [[65], [64, 1], [67], [66, 1]]
        p.run()

def small(ext):                              # 4 lanes, 8 buckets, 1 KB buffers
    rng, p = random.Random(3), Prog()
    c = (64, 128, 256, 7, 5)
    p.scenario(c)                            # lengths around the SHA padding limits, all in one lane
    for i, n in enumerate((1, 2, 3, 4, 5, 54, 55, 56, 57, 59, 60, 61, 63, 64, 65)): p.obj(0, (1000 + i, n))
    p.run()
    p.scenario((256, 256, 1024, 31, 31))     # length limit = whole buffer; no content boundary
    for l in range(4): p.obj(l, (77 + l, 2048 + 119 + l)); p.obj(l, (0, 1024)); p.obj(l, (0, 1025)); p.obj(l, (77 + l, 1023))
    p.run()
    p.scenario((64, 64, 1024, 1, 1))         # nearly every chunk has the minimum length
    for l in range(4): p.obj(l, (500 + l, 900))
    p.run()
    p.scenario((200, 200, 200, 7, 5))        # fixed-size chunks
    for l in range(4): p.obj(l, (9, 1000))
    p.run()
    for k, (g, s, r) in enumerate(((0, 0, 0), (0, 0, 60), (30, 50, 40), (0, 85, 20), (70, 0, 20), (5, 5, 255))):
        p.scenario(c if k % 2 else (64, 200, 700, 9, 4), g, s, r, again=k in (1, 2))
        mixed(p, rng, 4, 44 if ext else 15, [])   # far more than 32 different chunks: the table fills
        p.run()
    for r in (0, 40, 150):                    # counters preset next to their limits
        p.scenario(c, 0, 0, r, preset=1); mixed(p, rng, 4, 40 if ext else 9, [])
        if not ext:                          # one object many times: counts reach the limit and stay
            for i in range(10): p.obj(i % 4, (4242, 400))
        p.run()
    # content boundaries of 20 and 31 zero bits, below and above cfg_avg, each beside a hash with one zero less
    s20, s19, l20, l19 = 0xf60, 0x3c0d, 0x1c87, 0x17c2          # seeds from a search
    s31, s30, l31, l30 = 0x104e71a, 0x34cd28b, 0x1a46de, 0x16ad368
    for bits, seeds in ((31, 20), (s31, s30, l20, l19)), ((20, 31), (s20, s19, l31, l30)):
        p.scenario((64, 128, 256, *bits))
        n = [len(p.obj(l, (s, 300))[0]) for l, s in enumerate(seeds)]
        assert 64 <= n[0] < 128 <= n[2] < 256 and n[1] == n[3] == 256
        p.run()
    masks(p)
    p.write("ext_small.hex" if ext else "small.hex")

def thresholds(p):
    # Each bit of cfg_min, cfg_avg and cfg_max: the objects are shorter than the limit and stay whole;
    # without the bit the limit is below 256 and they are cut.
    for k in range(7, 17):
        b = 1 << k
        p.scenario((min(b + 64, 65536), min(b + 200, 65536), min(b + 200, 65536), 2, 1))
        assert [len(c) for c in p.obj(0, (7000 + k, 190)) + p.obj(1, const(AT_MAX, 300))] == [190, 300]
        p.run()
        p.scenario((64, min(b + 100, 65536), min(b + 200, 65536), 2, 1))
        assert [len(c) for c in p.obj(0, const(AT_AVG, 190)) + p.obj(1, const(AT_MAX, 300))] == [190, 300]
        p.run()
    p.scenario((127, 255, 511, 2, 1))        # the low bits: cuts at exactly these lengths
    n = [len(c) for c in p.obj(0, (7100, 6000))]; assert n.count(127) > 5 and min(n[:-1]) == 127
    assert [len(c) for c in p.obj(1, const(AT_AVG, 600))] == [255, 255, 90]
    assert [len(c) for c in p.obj(1, const(AT_MAX, 1100))] == [511, 511, 78]
    p.run()

def near(p):
    # Objects for the scenario in which the testbench stores fingerprints that differ in one bit from those
    # of the chunks. The object sent by both lanes is stored beforehand, with counts next to powers of 2
    # and with counts that have a single zero bit.
    p.scenario((64, 64, 1024, 1, 1), fill=1, near=1)
    n, seed = 0, 0
    while n < 8:                              # first of all chunks with the same bucket in both places
        seed += 1
        f = hashlib.sha256(segment(seed, 64)).digest()
        if f[31] == f[27]: p.obj(0, (seed, 64)); n += 1
    for l in range(2): p.obj(l, (8000 + l, 7000)); p.obj(l, (8002, 5200))
    p.run()

def wide(ext):                               # 2 lanes, 256 buckets, 64 KB buffers
    rng, p = random.Random(4), Prog()
    p.scenario((256, 1024, 4096, 12, 8), 0, 0, 8, fill=1); mixed(p, rng, 2, 40 if ext else 5, [], 6000); p.run()
    p.scenario((64, 100, 300, 8, 4), 10, 10, 60); mixed(p, rng, 2, 120 if ext else 16, [], 1500); p.run()
    thresholds(p); near(p)
    p.scenario((64, 0xffff, 0xffff, 2, 1))   # all 16 bits of the length at a cut by cfg_max and in a duplicate
    for l in range(2): assert [len(c) for c in p.obj(l, const(AT_MAX, 0xffff), (0xcafe, 4))] == [0xffff, 4]
    p.run()
    p.write("ext_wide.hex" if ext else "wide.hex")

def full(ext):                               # default size, chunks up to 64 KB
    p = Prog()
    if ext:
        p.scenario((2048, 8192, 65536, 15, 11), rel=8, fill=1, hold=2)
        a = [(0x1234567, 90000), (0x89abcde, 60000), (0x7654321, 50000)]
        p.obj(0, *a)
        p.obj(1, a[0], (5, 1), *a[1:])       # the same with one byte inserted
        p.obj(2, (0, 140000), a[1])          # constant data: chunks of maximum length
        p.obj(3, (0xfeed, 30000), a[2], a[0])
        p.obj(0, a[1], a[0]); p.obj(3, *a)
    else:                                    # lane 2 fills its 128 KB buffer, lane 1 has 69 KB, the others 4 KB
        # cuts at cfg_avg = 0xf7f0 and at cfg_max = 65536; the short objects are one chunk each
        mn, avg = 0xf010, 0xf7f0
        p.scenario((mn, avg, 65536, 2, 1), rel=12, fill=1, hold=2)
        s = [(9000 + i, 70 + 13 * i) for i in range(20)]
        # four that come twice, with an extreme bucket address: the testbench fills the buckets one address bit away
        for i, seed, at, b in ((0, 140505, 26, 0xffff), (9, 63053, 30, 0xffff), (12, 11628, 26, 0), (17, 30892, 30, 0)):
            s[i] = (seed, s[i][1])
            assert int.from_bytes(hashlib.sha256(segment(*s[i])).digest()[at:at + 2], "big") == b
        p.obj(0, s[0]); p.obj(0, (0x1234567, 3000)); p.obj(0, s[1])
        p.obj(1, s[0]); cs = p.obj(1, const(AT_AVG, avg), (0xcafe, 900)); assert [len(c) for c in cs] == [avg, 900]
        p.obj(1, (0x5eed, 5000)); p.obj(1, s[2])     # new data across the middle of the buffer
        assert avg + 1100 < 65536 < avg + 5000
        cs = p.obj(2, const(AT_MAX, 131072), (0xbeef, 1500)); assert len(cs[0]) == 65536 and cs[0] == cs[1]
        for i in (3, 4, 3, 5, 6, 7, 8, 9, 10, 9, 11, 12, 13, 12, 14, 15, 16, 17, 18, 17, 19): p.obj(3, s[i])
    p.run(); p.write("ext_full.hex" if ext else "full.hex")

if __name__ == "__main__":
    for ext in (0, 1): small(ext); wide(ext); full(ext)
