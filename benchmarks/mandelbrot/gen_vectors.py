"""Writes vec_<LIMBS>.hex for tb_mandelbrot.sv: configuration writes, frames and the expected pixels in raster order.

Words of 64 bits, first digit: C write {addr[10:0], data[31:0]}, B start {skip[23:0]}, E pixel {kind[1:0], iter[23:0], rgb[23:0]}, D end with the number
of words before it. A write between B and the first E happens while the frame is drawn; there the next frame is prepared.
skip: the bench advances the iteration count by this much once, to see its upper bits at work.
"""
import random
import mandel_model as M


class File:
    def __init__(self, limbs, seed):
        self.w, self.fr, self.rnd, self.words, self.regs = 26 * limbs, 26 * limbs - M.IB, random.Random(seed), [], {}
        self.palette, self.limbs = [0] * 1024, limbs
        for i in range(1024):
            self.entry(i, self.rnd.getrandbits(24))
        self.pending = None

    def entry(self, i, rgb):
        self.palette[i] = rgb
        self.write(0x400 + i, rgb)

    def write(self, addr, data):
        assert 0 <= addr < 2048 and 0 <= data < 1 << 32
        self.words.append(0xC << 60 | addr << 32 | data)

    def reg(self, addr, data):
        if self.regs.get(addr) != data:
            self.regs[addr] = data
            self.write(addr, data)

    def fix(self, v):
        return round(v * 2 ** self.fr)

    def frame(self, name, corner, col, row, size, limit, julia=None, density=4096 * 3, offset=0, inner=0x102030, change=0, skip=0):
        """Coordinates are integers in fixed point. The registers are written while the frame before is drawn."""
        w, rnd = self.w, self.rnd
        first = len(self.words)
        co = [*corner, *col, *row, *(julia or (rnd.getrandbits(w), rnd.getrandbits(w)))]
        for r, v in enumerate(co):
            v &= (1 << w) - 1
            for k in range(4):
                if 32 * k < w:
                    self.reg(4 * r + k, v >> 32 * k & 0xFFFFFFFF)
        self.reg(0x20, limit)
        self.reg(0x21, size[1] - 1 << 12 | size[0] - 1)
        self.reg(0x22, offset)
        self.reg(0x23, density)
        self.reg(0x24, int(julia is not None) << 24 | inner)
        setup, self.words = self.words[first:], self.words[:first]
        rnd.shuffle(setup)
        if self.pending is None:
            self.words += setup
        else:                                           # start of the last frame, these writes, its pixels
            self.words += self.pending[:1] + setup + self.pending[1:]
        for _ in range(change):
            self.entry(rnd.randrange(1024), rnd.getrandbits(24))
        out, count, total = [0xB << 60 | skip], [0, 0, 0], 0
        for py in range(size[1]):
            for px in range(size[0]):
                p = [M.signed(corner[i] + px * col[i] + py * row[i], w) for i in (0, 1)]
                kind, n, m = M.orbit(p, [M.signed(j, w) for j in julia], limit, w) if julia else M.orbit((0, 0), p, limit, w)
                n += skip
                rgb = M.colour(kind, n, m, w, self.palette, density, offset, inner)
                out.append(0xE << 60 | kind << 48 | n << 24 | rgb)
                count[kind] += 1
                total += n + 1 - skip
                M.seen(f"n of kind {kind}, bits", n.bit_length())
        print(f"{self.limbs} limbs, {name}: {size[0]} x {size[1]}, escaped {count[0]}, limit {count[1]}, cycle {count[2]}, {total} iterations")
        self.pending = out
        return [(o >> 48 & 3, o >> 24 & 0xFFFFFF) for o in out[1:]]

    def save(self):
        self.words += self.pending
        self.words.append(0xD << 60 | len(self.words))
        with open(f"vec_{self.limbs}.hex", "w") as f:
            f.write("".join(f"{v:016x}\n" for v in self.words))


def precise(corner, col, row, size, limit, fr, extra):
    """Escape counts of the same frame with extra fraction bits, no cycle search."""
    res = []
    for py in range(size[1]):
        for px in range(size[0]):
            c = [corner[i] + px * col[i] + py * row[i] << extra for i in (0, 1)]
            f, x, y, n = fr + extra, 0, 0, 0
            while n < limit and x * x + y * y < 256 << 2 * f:
                x, y, n = (x * x - y * y >> f) + c[0], (2 * x * y >> f) + c[1], n + 1
            res.append((0 if x * x + y * y >= 256 << 2 * f else 1, n))
    return res


def same(a, b):
    """Share of pixels with the same outcome; a cycle counts as inside."""
    return sum((k == 0) == (l == 0) and (k != 0 or n == m) for (k, n), (l, m) in zip(a, b)) / len(a)


def make(limbs, seed):
    f = File(limbs, seed)
    fix, rnd, one = f.fix, f.rnd, 1 << f.fr
    # known orbits, a row of single points: c = 0, -1, i (cycles), 1 (0 1 2 5 26: escapes at 4), -2 (0 -2 2 2: cycle), 1/4 (creeps to 1/2)
    for c, kind, n in (((0, 0), 2, 1), ((-1, 0), 2, None), ((0, 1), 2, None), ((1, 0), 0, 4), ((-2, 0), 2, None), ((0.25, 0), 1, 300)):
        r = f.frame(f"c = {c}", (fix(c[0]), fix(c[1])), (1, 1), (1, 1), (1, 1), 300)
        assert r[0][0] == kind and n in (None, r[0][1]), r
    # the whole set
    a = ((fix(-2.2), fix(1.25)), (fix(3 / 32), 0), (0, fix(-2.5 / 24)), (32, 24), 150)
    r = f.frame("overview", *a, density=4096 * 7, offset=1000 * 256)
    share = same(r, precise(*a, f.fr, 100))
    # 52 bits are too few for some points on the real axis, where orbits between -2 and -1.4 are chaotic
    assert share == 1 or limbs == 2 and share > 0.99, share
    # turned by 30 degrees, valley between the main body and the disc on its left
    s = 0.0004
    f.frame("turned", (fix(-0.7497), fix(0.0996)), (fix(s * 0.866), fix(s / 2)), (fix(s / 2), fix(-s * 0.866)), (16, 12), 260, density=555, change=10)
    # as deep as the format goes: around c = i, which is not inside any disc; a pixel is 2^10 units of the last place
    st = 1 << 10
    a = ((-8 * st + 12345, one - 6 * st), (st, st // 8), (-st // 8, st), (16, 12), 500)
    r = f.frame("deep", *a, density=65535, offset=77777)
    share = same(r, precise(*a, f.fr, 200))
    print(f"   {100 * share:.1f} % of the counts as with 200 more bits")
    assert share > 0.95
    # Julia set; then one with starting points up to the ends of the number range, many outside at n = 0
    f.frame("Julia", (fix(-1.6), fix(-1.2)), (fix(0.2), 0), (0, fix(0.2)), (16, 12), 250, julia=(fix(-0.8), fix(0.156)), change=10, inner=0xFFFFFF)
    e = 512 * one
    f.frame("Julia, far points", (-e, -e), (e // 8, 1), (1, e // 8), (16, 16), 20, julia=(fix(-255.9), fix(255.9)))
    f.frame("Julia, near 16", (fix(-20), fix(-20)), (fix(2.9), 0), (0, fix(2.7)), (14, 14), 30, julia=(fix(255.99), fix(-255.99)))
    f.frame("far points", (-e, e - 1), (e // 8, 0), (0, -e // 8), (16, 16), 20)
    # low limits, odd shapes, largest limit with an inside that is a cycle
    for limit in (0, 1, 2, 3):
        f.frame(f"limit {limit}", (fix(-2), fix(-1.2)), (fix(0.7), 0), (0, fix(0.7)), (5, 3), limit)
    f.frame("limit 0, Julia", (fix(-20), 5), (fix(7), 0), (0, 1), (7, 1), 0, julia=(0, 0))
    f.frame("column", (fix(-0.1), fix(-1.2)), (1, 1), (0, fix(0.11)), (1, 23), 60)
    f.frame("row", (fix(-2.1), 0), (fix(0.05), 0), (1, 1), (45, 1), 60)
    f.frame("no limit", (fix(-0.3), fix(-0.3)), (fix(0.09), 0), (0, fix(0.09)), (6, 6), 0xFFFFFF)
    f.frame("palette end", (fix(-2), fix(-1)), (fix(0.3), 0), (0, fix(0.3)), (6, 6), 50, density=1, offset=(1 << 18) - 100)
    f.frame("high count", (fix(0.2501), 0), (1, 1), (1, 1), (1, 1), 0xFFFFFF, density=0x9A3D, skip=0x7FFF80)
    # anything
    for i in range(12):
        k = rnd.randrange(f.fr - 20)
        q = lambda v: rnd.randrange(-v, v + 1)
        ju = (q(one), q(one)) if i % 3 == 2 else None
        f.frame(f"random {i}", (q(2 * one), q(2 * one)), (q(one >> k), q(one >> k)), (q(one >> k), q(one >> k)), (rnd.randrange(1, 12), rnd.randrange(1, 12)),
                rnd.choice([30, 100, 200]), ju, rnd.getrandbits(16), rnd.getrandbits(18), rnd.getrandbits(24), rnd.choice([0, 3, 20]))
    f.frame("last", (fix(-0.5), fix(-1)), (fix(0.05), 0), (0, fix(0.05)), (9, 7), 90)
    # limit and cycle at the same n: the limit counts; one step later the cycle does
    for limit, kind in ((1, 1), (2, 2)):
        r = f.frame(f"c = 0, limit {limit}", (0, 0), (0, 0), (0, 0), (2, 1), limit)
        assert r == [(kind, 1)] * 2, r
    # a value saved late: the Julia set of c = 0 from z = 1/2 is 0 from n = 7 on. The count is advanced at n = 3 so that n = 8 becomes 2^23;
    # the 0 saved there is the first saved value that comes again, one step later
    r = f.frame("late save", (fix(0.5), 0), (1, 1), (1, 1), (1, 1), 0xFFFFFF, julia=(0, 0), skip=(1 << 23) - 8)
    assert r == [(2, (1 << 23) + 1)], r
    # two pixels more than 30 units have slots, at the edge of the main body: two pixels escape early and
    # make room for the two that wait, the others run to the limit
    r = f.frame("all units", (fix(-0.525), fix(0.596)), (fix(0.0089), fix(-0.0144)), (fix(-0.0057), fix(-0.0209)), (16, 17), 38)
    assert sorted(k for k, _ in r) == [0] * 2 + [1] * 270
    # both parts of c at the lower end of the range: 2^19, the largest |z|^2 there is
    r = f.frame("largest |z|^2", (-e, -e), (1, 1), (1, 1), (1, 1), 20, density=0x1234)
    assert r == [(0, 1)], r
    # as "deep", around c = -i and with fewer pixels
    a = ((3 * st + 777, -one + 2 * st), (st, st // 8), (-st // 8, st), (8, 6), 500)
    r = f.frame("deep, small", *a, density=43210, offset=12345)
    assert same(r, precise(*a, f.fr, 200)) > 0.95
    # short, all three kinds: the bench repeats it for the resets
    r = f.frame("short", (-one, fix(-0.5)), (one // 2, 0), (0, one // 4), (5, 5), 6)
    assert {k for k, _ in r} == {0, 1, 2}
    f.save()


if __name__ == "__main__":
    for limbs in (2, 3, 4):
        M.SEEN.clear()
        make(limbs, 930 + limbs)
        print("  ", {k: sorted(v) for k, v in M.SEEN.items()})
        assert M.SEEN["size of |z|^2"] == set(range(8, 20)) and M.SEEN["nu below 0"] == {False, True}
        assert M.SEEN["last palette entry"] == {False, True}
