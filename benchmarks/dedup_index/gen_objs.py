#!/usr/bin/env python3
"""Test programs for tb_dedup_index: small.hex, wide.hex, full.hex (32-bit hex words).

Objects are described by segments (seed, length); the testbench expands them with the same
generator, so the files stay small. For every object the file lists the expected chunks: the
boundaries come from a plain chunker that restarts the rolling hash at each chunk, the
fingerprints from hashlib.
  1 scenario: min avg max bits_s bits_l flags      flags = gap% | stall% << 8 | releases per 4096 clocks << 16
                                                   | preset << 24 | repeat after reset << 25
                                                   | start with a 3/4 full table << 26
  2 object:   lane nseg {seed len}*nseg nchunk {len fp[8]}*nchunk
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
    """seed 0: zero bytes, else low byte of a 32-bit xorshift generator"""
    if seed == 0: return bytes(n)
    x, out = seed, bytearray()
    for _ in range(n):
        x ^= x << 13 & 0xffffffff; x ^= x >> 17; x ^= x << 5 & 0xffffffff
        out.append(x & 255)
    return bytes(out)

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
    def scenario(self, cfg, gap=0, stall=0, rel=0, preset=0, again=0, fill=0):
        self.cfg, self.n, self.uniq, self.bytes = cfg, 0, set(), 0
        self.w += [1, *cfg, gap | stall << 8 | rel << 16 | preset << 24 | again << 25 | fill << 26]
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

def small():                                 # 4 lanes, 8 buckets, 1 KB buffers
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
        mixed(p, rng, 4, 44, [])             # far more than 32 different chunks: the table fills
        p.run()
    for r in (0, 40, 150):                    # counters preset next to their limits
        p.scenario(c, 0, 0, r, preset=1); mixed(p, rng, 4, 40, []); p.run()
    p.write("small.hex")

def wide():                                  # 2 lanes, 256 buckets, 16 KB buffers
    rng, p = random.Random(4), Prog()
    p.scenario((256, 1024, 4096, 12, 8), 0, 0, 8, fill=1); mixed(p, rng, 2, 40, [], 6000); p.run()
    p.scenario((64, 100, 300, 8, 4), 10, 10, 60); mixed(p, rng, 2, 120, [], 1500); p.run()
    p.write("wide.hex")

def full():                                  # default size, 2 KB / 8 KB / 64 KB chunks
    p = Prog()
    p.scenario((2048, 8192, 65536, 15, 11), rel=8, fill=1)
    a = [(0x1234567, 90000), (0x89abcde, 60000), (0x7654321, 50000)]
    p.obj(0, *a)
    p.obj(1, a[0], (5, 1), *a[1:])           # the same with one byte inserted
    p.obj(2, (0, 140000), a[1])              # constant data: chunks of maximum length
    p.obj(3, (0xfeed, 30000), a[2], a[0])
    p.obj(0, a[1], a[0]); p.obj(3, *a)
    p.run(); p.write("full.hex")

if __name__ == "__main__": small(); wide(); full()
