"""Vectors for tb_phase_field.sv: python3 gen_vectors.py writes vec_quick.hex for the default run and vec_a.hex through vec_e.hex for the extended suite.

One 72-bit word per line, kind in bits 71:68.
  1 write      67:48 address, 47:0 data
  2 read       67:48 address, 47:0 expected data
  3 run        start, 31:0 number of clocks busy must be high
  4 run+reset  start as before, but a reset 47:32 clocks after it, with a transfer {write, address (19)} from 67:48 offered in the clock of the reset
  5 call       63:32 number of lines, 31:0 first line: play these earlier lines again (writes and reads only)
  6 read+reset 67:64 clocks from the read to a reset, 63:48 address, 47:0 data, expected only if the reset leaves the time for it
  F end        number of lines before
"""
import numpy as np
from pf_model import Exact, Real, kobayashi_m, table, constants, seed, to_int

REG = ['words', 'rows', 'passes', 'cd', 'cr', 'ct', 'ck', 'ec', 'es']


class Script:
    def __init__(self, p, s, wmax, rmax):
        self.p, self.s = p, s
        self.colbits = int(np.log2(p * wmax))
        self.aw = self.colbits + int(np.log2(rmax))
        self.lines = []
        self.turn = 0

    def add(self, kind, addr, data):
        self.lines.append(kind << 68 | addr << 48 | int(data) & (1 << 48) - 1)

    def reg(self, name, v):
        self.add(1, 1 << self.aw | REG.index(name), int(v) & 0x3FFFF)

    def setup(self, c, m):
        """c: integers; m: 512 (value, difference)"""
        for k, v in c.items():
            assert -131072 <= v <= 131071
            self.reg(k, v)
        for k, (v, d) in enumerate(m):
            assert abs(d) < 8192
            self.add(1, 2 << self.aw | k, (d & 0x3FFF) << 18 | v & 0x3FFFF)
        self.e = Exact(c, m)

    def cells(self, kind, g):
        at = len(self.lines)
        p, t = g
        for r in range(p.shape[0]):
            for c in range(p.shape[1]):
                self.add(kind, r << self.colbits | c, (int(t[r, c]) & 0xFFFFFF) << 24 | int(p[r, c]) & 0xFFFFFF)
        return at, len(self.lines) - at

    def load(self, g):
        """the grid with its size; returns the block of lines"""
        at = len(self.lines)
        rows, cols = g[0].shape
        words = cols // self.p
        assert cols % self.p == 0 and words >= 4 and rows >= 3
        self.reg('words', words)
        self.reg('rows', rows)
        self.size = words, rows
        self.knot = int(np.clip(int(g[1][2, 3]) + (1 << 20), 0, (1 << 22) - 1)) >> 13 if rows > 3 else 0      # of the table, for one cell
        self.cells(1, g)
        return at, len(self.lines) - at

    def clocks(self, n):
        w, r = self.size
        chain = self.s * (w + 34)
        return (n - 1) * (max(w * r, chain + 2) + 1) + w * r + chain + 2

    def run(self, n):
        self.reg('passes', n)
        self.add(3, 0, self.clocks(n))

    def check(self, g):
        b = self.cells(2, g)
        self.count((g[0] >= 1 << 21).sum())
        return b

    def count(self, n):
        """solid cells, read at each of the 16 register addresses in turn"""
        self.add(2, 1 << self.aw | self.turn % 16, n)
        self.turn += 1

    def run_reset(self, clocks, busy, offer):
        """the transfers offered would all change the next run of the grid last loaded, or its result"""
        k = offer % 6
        a = [1 << self.aw | 9, 2 << self.aw | self.knot, 1 << self.colbits | 3, 1 << self.colbits | 2, 1 << self.aw | REG.index('cd'), 1 << self.aw][k]
        self.lines.append(4 << 68 | (k in (0, 1, 2, 4)) << 67 | a << 48 | clocks << 32 | busy)

    def call(self, b):
        self.lines.append(5 << 68 | b[1] << 32 | b[0])

    def case(self, g, n, again=0):
        """load, n passes, check; perhaps `again` more passes from there"""
        self.load(g)
        self.run(n)
        g = self.e.run(*g, n * self.s)
        self.check(g)
        if again:
            self.reg('passes', again)
            self.add(2, 1 << self.colbits | 1, int(g[1][1, 1] & 0xFFFFFF) << 24 | int(g[0][1, 1] & 0xFFFFFF))      # its data come when the run has started
            self.add(3, 0, self.clocks(again))
            g = self.e.run(*g, again * self.s)
            self.check(g)
        return g

    def save(self, name):
        self.lines.append(0xF << 68 | len(self.lines))
        with open(name, 'w') as f:
            f.writelines('%018x\n' % w for w in self.lines)
        print(name, len(self.lines), 'lines')


# ---------------------------------------------------------------- grids
FULL = 1 << 23


def wild(rng, rows, cols):
    """anything 24 bits can hold"""
    return rng.integers(-FULL, FULL, (rows, cols)), rng.integers(-FULL, FULL, (rows, cols))


def rough(rng, rows, cols):
    """a little beyond the physical range, neighbours independent"""
    return to_int(rng.uniform(-0.2, 1.2, (rows, cols)), rng.uniform(-0.6, 1.6, (rows, cols)))


def gentle(rng, rows, cols, a):
    """phase within +-a units of a level: gradients around the smallest that have a direction"""
    return (1 << 21) + rng.integers(-a, a + 1, (rows, cols)), rng.integers(0, 1 << 21, (rows, cols))


def slopes(rows, cols, dx, dy):
    y, x = np.mgrid[0:rows, 0:cols]
    p = np.clip((x - cols // 2) * dx + (y - rows // 2) * dy, -FULL, FULL - 1)
    return p, np.full((rows, cols), 1 << 20)


def board(rows, cols, a, b, across):
    """largest steps: a and b in turn, along rows, along columns, or both"""
    y, x = np.mgrid[0:rows, 0:cols]
    k = {'x': x // 2, 'y': y // 2, 'xy': x // 2 + y // 2, '1': x + y}[across]
    return np.where(k % 2, a, b), np.where((x + y) % 2, a, b)


def one_way(rng, rows, cols, axis):
    """phase varies along one axis only: cos^2 of the direction is 0 or 1, on both sides of the rounding"""
    v = rng.integers(-FULL, FULL, cols if axis == 'x' else rows)
    p = np.broadcast_to(v if axis == 'x' else v[:, None], (rows, cols)).copy()
    return p, rng.integers(-FULL, FULL, (rows, cols))


def random_table(rng):
    v = np.cumsum(rng.integers(-8191, 8192, 513))
    v = np.abs((v + 65535) % 262140 - 131070) - 65535        # folded back into +-1/2
    d = np.diff(v)
    return [(int(v[k]), int(np.clip(d[k], -8191, 8191))) for k in range(512)]


def random_constants(rng):
    e = rng.uniform(0, 0.25)
    a, b = rng.choice([-1, 1], 2)
    f = rng.uniform()
    c = {k: int(rng.integers(-131072, 131072)) for k in ('cd', 'cr', 'ct', 'ck')}
    return dict(c, ec=int(a * e * f * 65536), es=int(b * e * (1 - f) * 65536))


def physics(turn):
    return constants(turn=turn)[1], table(kobayashi_m)


def against_real(turn):
    """the integer model against double precision with atan2 and cos, 200 steps of a growing crystal"""
    r, c = constants(turn=turn)
    e, f = Exact(c, table(kobayashi_m)), Real(r, kobayashi_m)
    p, t = seed(64, 64, 6)
    g = to_int(p, t)
    n0 = (p >= 0.5).sum()
    for _ in range(200):
        g = e.step(*g)
        p, t = f.step(p, t)
    dp, dt = abs(g[0] / 2 ** 22 - p).max(), abs(g[1] / 2 ** 21 - t).max()
    print('turn %.2f: %d solid cells grow to %d, largest difference to double precision: phase %.1e, temperature %.1e' % (turn, n0, (p >= 0.5).sum(), dp, dt))
    assert dp < 3e-4 and dt < 3e-4 and (p >= 0.5).sum() > 4 * n0


# ---------------------------------------------------------------- scripts
def small(name, seed_, p, s, wmax, rmax, resets):
    rng = np.random.default_rng(seed_)
    q = Script(p, s, wmax, rmax)
    q.setup(*physics(0.0))
    q.case(to_int(*seed(20, 5 * p, 3)), 2, again=5)
    q.reg('passes', 0)
    q.add(1, 1 << q.aw | 9, 0)                               # must not start anything
    for k in range(10, 16):
        q.add(1, 1 << q.aw | k, 0x155AA)                     # no such registers
    q.setup(*physics(0.3))
    q.case(to_int(*seed(rmax, wmax * p, 4)), 2)              # the whole memory
    q.case(rough(rng, 5, 7 * p), 3)                          # small sizes
    q.case(rough(rng, 3, 14 * p) if wmax >= 14 else rough(rng, 8, 4 * p), 3)
    for i in range(6):
        q.setup(random_constants(rng), random_table(rng))
        q.case(wild(rng, 9, 6 * p), 1, again=2)
        q.case(rough(rng, 12, 4 * p), 1, again=1)
    # changes of one unit: gradients around the threshold, along the axes, the diagonals and between them
    hi, lo = 131071, -131072
    for i, (ec, es) in enumerate([(16384, 0), (-16384, 0), (0, 16384), (0, -16384), (8000, -8384)]):
        q.setup(dict(cd=(hi, lo)[i % 2], cr=0, ct=0, ck=(lo, hi)[i % 2], ec=ec, es=es), random_table(rng))
        q.case(gentle(rng, 10, 5 * p, 12), 1)
        q.case(gentle(rng, 10, 5 * p, 40), 1)
        q.case(gentle(rng, 10, 5 * p, 3000), 1)
        q.case(one_way(rng, 8, wmax * p, 'x'), 1)
        q.case(one_way(rng, 32, 4 * p, 'y'), 1)
        for dx, dy in [(40000, 0), (0, 40000), (40000, 40000), (-40000, 40000), (40000, 16569), (16, 0), (15, 0), (0, -16), (0, -15), (300000, 3)]:
            q.case(slopes(8, 4 * p, dx, dy), 1)
        for a, b in [(FULL - 1, -FULL), (-FULL, FULL - 1)]:
            for k in ('x', 'y', 'xy', '1'):
                q.case(board(8, 4 * p, a, b, k), 1)
    # each constant alone at both ends
    for k in ('cr', 'ct', 'ck', 'cd'):
        for v in (hi, lo):
            q.setup(dict(dict(cd=0, cr=20000, ct=0, ck=0, ec=0, es=0), **{k: v}), table(kobayashi_m) if v == hi else [(65535 if i & 1 else -65535, 8191 if i & 2 else -8192 + 1) for i in range(512)])
            q.case(wild(rng, 8, 4 * p), 1)
    # resets at every clock of a run of 3 passes; until the first word is written the grid is the old one and can be used at once
    q.setup(*physics(0.6))
    g = rough(rng, 8, 4 * p)
    load = q.load(g)
    q.run(1)
    run = q.e.run(*g, q.s)
    solid = (run[0] >= 1 << 21).sum()
    check = q.check(run)
    first = q.s * 38 + 3                                      # clocks from the start to the first write
    for d in range(1, resets):
        q.reg('passes', 1)
        q.call(load)
        if d % 2:
            q.reg('passes', 3)
        q.run_reset(d, q.clocks(3 if d % 2 else 1), d // 2)
        if d % 2:
            q.reg('passes', 1)
        if d >= first:
            q.call(load)
        q.add(3, 0, q.clocks(1))
        q.call(check)
        q.count(solid)
    # resets just after the end, with the port open and every kind of transfer offered: the grid holds the result and everything else is unchanged
    for d in range(1, 13):
        q.call(load)
        q.run_reset(q.clocks(1) + d, q.clocks(1), d)
        q.call(check)
        q.count(solid)
        q.call(load)
        q.add(3, 0, q.clocks(1))
        q.call(check)
    # reads one to four clocks before a reset
    for d in range(1, 5):
        for r, c in ((1, 1), (2, 3)):
            q.add(6, d << 16 | r << q.colbits | c, (int(run[1][r, c]) & 0xFFFFFF) << 24 | int(run[0][r, c]) & 0xFFFFFF)
            q.call(check)
            q.count(solid)
    # every bit of the number of passes: a reset when the first pass is through, the next one not
    q.setup(*physics(0.1))
    for b in range(2, 16):
        last = solid
        while solid == last:                                 # a count that differs from the one before
            g = rough(rng, 8, 4 * p)
            solid = (q.e.run(*g, q.s)[0] >= 1 << 21).sum()
        q.load(g)
        q.reg('passes', 1 << b)
        q.run_reset(q.clocks(1) + 2, 10000, 5)
        q.count(solid)
    if s == 1:
        many_words(q, rng)
        g = to_int(np.ones((rmax, wmax * p)), np.full((rmax, wmax * p), 0.5))      # all solid: the largest count
        q.case(g, 1)
        assert q.lines[-1] & 0xFFFFFFFF == p * wmax * rmax
        for rows, words in ((9, 4), (10, 4), (11, 4), (7, 6), (8, 5), (41, 4)):       # around the change from one length of a pass to the other
            if rows <= rmax:
                q.case(rough(rng, rows, words * p), 4)
        q.case(rough(rng, 8, 4 * p), 300)
        # largest changes of phase and temperature, both signs: every second cell of every second row against all its neighbours, all terms of one sign
        for cd, cr, centre, side in ((lo, lo, -FULL, FULL - 1), (hi, hi, -FULL, FULL - 1), (lo, hi, -FULL, -FULL), (hi, lo, FULL - 1, FULL - 1)):
            q.setup(dict(cd=cd, cr=cr, ct=lo, ck=lo, ec=-16384, es=0), [(-65535, 0)] * 512)
            y, x = np.mgrid[0:8, 0:4 * p]
            u = np.full((8, 4 * p), -1 - centre)
            u[y % 2 == 1] = side
            u[(y % 2 == 1) & (x % 2 == 1)] = centre
            q.case((u, np.where((x + y) % 2, -1 - centre, centre)), 1)
    smallest(q, rng)
    keep(q, rng)
    q.save(name)


def smallest(q, rng):
    """grids from 4 words by 3 rows upwards, much shorter than the way through the chain"""
    for i in range(2):
        q.setup(*(physics(0.3) if i == 0 else (random_constants(rng), random_table(rng))))
        for rows, words in ((3, 4), (3, 5), (4, 4), (5, 4), (3, 8), (4, 7)):
            q.case(rough(rng, rows, words * q.p), 3, again=2)


def keep(q, rng):
    """a reset changes no register: words, rows, passes, constants and table are written before it only, and the run after it uses them all"""
    q.setup(random_constants(rng), random_table(rng))
    for rows, words, passes in ((9, 5, 3), (6, 7, 2), (3, 4, 5)):
        g = rough(rng, rows, words * q.p)
        q.load(g)
        q.reg('passes', passes)
        grid = q.cells(1, g)
        q.add(3, 0, q.clocks(passes))
        check = q.check(q.e.run(*g, passes * q.s))
        end = q.clocks(passes)
        for k, d in enumerate([1, 2, 3, 7] + [int(x) for x in rng.integers(8, end, 7)] + [end, end + 1, end + 5]):
            q.call(grid)
            q.run_reset(d, end, k)
            q.call(grid)
            q.add(3, 0, end)
            q.call(check)


def many_words(q, rng):
    """resets at every clock of a pass that is longer than the way through the chain, so that reading and writing overlap"""
    q.setup(*physics(0.6))
    g = rough(rng, 20, 4 * q.p)
    load = q.load(g)
    q.run(1)
    run = q.e.run(*g, q.s)
    check = q.check(run)
    solid = (run[0] >= 1 << 21).sum()
    assert solid != (q.e.run(*run, q.s)[0] >= 1 << 21).sum()
    at = len(q.lines)
    for _ in range(140):
        q.count(solid)
    counts = at, 140
    for again in (0, 1):
        for d in range(1, q.clocks(1) + 1):
            # the count of the last complete pass stays, also when the stopped one would have ended; or the next run at once: its length only
            q.run_reset(d, q.clocks(1), d)
            if again:
                q.add(3, 0, q.clocks(1))
            else:
                q.call(counts)
            q.call(load)
            q.add(3, 0, q.clocks(1))
            q.call(check)
            q.count(solid)


def tall(name, seed_):
    """the narrowest memory with as many rows as the default size"""
    rng = np.random.default_rng(seed_)
    q = Script(8, 2, 4, 512)
    q.setup(random_constants(rng), random_table(rng))
    q.case(rough(rng, 8, 32), 2)
    g = rough(rng, 512, 32)
    q.load(g)
    q.run(2)
    p, t = q.e.run(*g, 4)
    for r in list(range(0, 512, 9)) + [255, 256, 510, 511]:
        for c in range(32):
            q.add(2, r << q.colbits | c, (int(t[r, c]) & 0xFFFFFF) << 24 | int(p[r, c]) & 0xFFFFFF)
    q.count((p >= 1 << 21).sum())
    q.save(name)


def flat(name, seed_):
    """the smallest number of rows in memory"""
    rng = np.random.default_rng(seed_)
    q = Script(2, 2, 64, 4)
    for i in range(3):
        q.setup(*(physics(0.3) if i == 0 else (random_constants(rng), random_table(rng))))
        for rows, words in ((3, 14), (4, 10), (4, 64)):
            q.case(rough(rng, rows, words * 2), 3, again=1)
            q.case(wild(rng, rows, words * 2), 1)
    q.save(name)


def quick(name):
    """Default pipeline: a crystal, then a reset during a high-contrast grid with saturated outputs."""
    q = Script(8, 16, 64, 512)
    q.setup(*physics(0.3))
    q.case(to_int(*seed(8, 32, 3)), 1)

    rng = np.random.default_rng(152)
    q.setup(dict(cd=131071, cr=-131072, ct=131071, ck=-131072, ec=8000, es=-8384), random_table(rng))
    g = wild(rng, 5, 32)
    q.load(g)
    q.reg('passes', 1)
    clocks = q.clocks(1)
    q.run_reset(20, clocks, 5)                  # no completed writes yet
    q.add(3, 0, clocks)                         # reuse the resident grid and registers
    result = q.e.run(*g, q.s)
    for field in result:
        interior = field[1:-1, 1:-1]
        assert (interior == -FULL).any() and (interior == FULL - 1).any()
    q.check(result)
    q.save(name)


def default(name, seed_):
    rng = np.random.default_rng(seed_)
    q = Script(8, 16, 64, 512)
    q.setup(*physics(0.3))
    q.case(to_int(*seed(24, 40, 4)), 1, again=1)
    q.setup(random_constants(rng), random_table(rng))
    q.case(rough(rng, 9, 32), 2)
    q.setup(*physics(0.0))
    q.case(rough(rng, 3, 512), 1)
    q.case(rough(rng, 3, 32), 2)
    # cells at the far end of the memory
    far = [(int(r), int(c)) for r, c in zip(rng.integers(256, 512, 60), rng.integers(0, 512, 60))] + [(511, 511), (511, 0), (256, 256)]
    far = list(dict.fromkeys(far))
    v = [int(x) for x in rng.integers(0, 1 << 48, len(far))]
    for k in (1, 2):
        for (r, c), x in zip(far, v):
            q.add(k, r << q.colbits | c, x)
    q.save(name)


if __name__ == '__main__':
    for turn in (0.0, 0.3, np.pi / 4):
        against_real(turn)
    small('vec_a.hex', 1, 2, 1, 8, 32, 130)
    small('vec_b.hex', 2, 4, 3, 16, 32, 160)
    tall('vec_c.hex', 4)
    quick('vec_quick.hex')
    default('vec_d.hex', 3)
    flat('vec_e.hex', 5)
