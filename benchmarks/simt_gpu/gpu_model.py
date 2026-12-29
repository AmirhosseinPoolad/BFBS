"""Assembler and reference model for simt_gpu.

The model runs every thread by itself, one instruction after the other, until it ends or reaches a barrier. It knows
nothing of warps, thread masks or the divergence stack: SSY only remembers a label for the thread, SYNC jumps to it. A
correct SIMT machine gives the same memory for every program without races. Threads run in ascending order, so the
highest thread wins when threads of one warp store to the same word.
"""
import numpy as np
from gen_rom import entry

OPS = dict(NOP=0, EXIT=1, BRA=2, SSY=3, SYNC=4, BAR=5, MOV=8, S2R=9, SEL=10, ADD=16, SUB=17, AND=18, OR=19, XOR=20, SHL=21,
           SHR=22, SAR=23, MIN=24, MAX=25, MAD24=26, ISET=27, FMA=32, FADD=33, FMUL=34, FMIN=35, FMAX=36, FSET=37, I2F=38,
           F2I=39, FRCP=40, FRSQ=41, LDG=48, STG=49, LDL=50, STL=51)
NAME = {v: k for k, v in OPS.items()}
M32 = 0xFFFFFFFF
QNAN, INF = 0x7FC00000, 0x7F800000
REL = dict(eq=0, ne=1, lt=2, le=3, ltu=4, leu=5)
SEED = [entry(i) for i in range(512)]


# ---------------------------------------------------------------- single-precision arithmetic on exact integers
def flush(x):
    return x if x & INF else x & 0x80000000


def is_nan(x):
    return (x & 0x7FFFFFFF) > INF


def is_inf(x):
    return (x & 0x7FFFFFFF) == INF


def unpack(x):
    """value = m * 2**e with signed m"""
    e, m = (x >> 23) & 255, (x & 0x7FFFFF) | 0x800000
    if e == 0:
        return 0, 0
    return (-m if x >> 31 else m), e - 150


def pack(m, e, zero_sign=0):
    """Round to 24 significant bits with unbounded exponent, then flush magnitudes below 2**-126."""
    if m == 0:
        return zero_sign << 31
    s, m = (1, -m) if m < 0 else (0, m)
    n = m.bit_length() - 24
    if n > 0:
        q, rem, half = m >> n, m & ((1 << n) - 1), 1 << (n - 1)
        if rem > half or (rem == half and q & 1):
            q += 1
        if q >> 24:
            q >>= 1
            n += 1
    else:
        q = m << -n
    be = e + n + 150
    if be < 1:
        return s << 31
    if be > 254:
        return s << 31 | INF
    return s << 31 | be << 23 | (q & 0x7FFFFF)


def fma(a, b, c):
    a, b, c = flush(a), flush(b), flush(c)
    sp = (a ^ b) >> 31
    if is_nan(a) or is_nan(b) or is_nan(c):
        return QNAN
    if is_inf(a) or is_inf(b):
        if not (a & 0x7FFFFFFF and b & 0x7FFFFFFF) or (is_inf(c) and c >> 31 != sp):
            return QNAN
        return sp << 31 | INF
    if is_inf(c):
        return c
    ma, ea = unpack(a)
    mb, eb = unpack(b)
    mc, ec = unpack(c)
    mp, ep = ma * mb, ea + eb
    if mp == 0 and mc == 0:
        return (sp & (c >> 31)) << 31
    if mp == 0:
        return c
    if mc == 0:
        return pack(mp, ep)
    if ep - ec > 400:
        ec, mc = ep - 400, (1 if mc > 0 else -1)
    if ec - ep > 400:
        ep, mp = ec - 400, (1 if mp > 0 else -1)
    e = min(ep, ec)
    return pack((mp << (ep - e)) + (mc << (ec - e)), e)


def fmul(a, b):
    a, b = flush(a), flush(b)
    s = (a ^ b) >> 31
    if is_nan(a) or is_nan(b) or is_inf(a) or is_inf(b) or not a & 0x7FFFFFFF or not b & 0x7FFFFFFF:
        return fma(a, b, s << 31)
    return pack((a & 0x7FFFFF | 0x800000) * (b & 0x7FFFFF | 0x800000) * (-1 if s else 1),
                (a >> 23 & 255) + (b >> 23 & 255) - 300)


def key(x):
    """order of finite and infinite numbers; both zeros are 0"""
    x = flush(x)
    v = x & 0x7FFFFFFF
    return -v if x >> 31 else v


def fset(a, b, r):
    if is_nan(a) or is_nan(b):
        return r == 1
    a, b = key(a), key(b)
    return (a == b, a != b, a < b, a <= b)[r]


def fminmax(a, b, big):
    a, b = flush(a), flush(b)
    if is_nan(a):
        return QNAN if is_nan(b) else b
    if is_nan(b):
        return a
    ka, kb = (key(a), -(a >> 31)), (key(b), -(b >> 31))      # -0 is below +0
    return a if (ka > kb if big else ka < kb) else b


def f2i(a):
    if is_nan(a):
        return 0
    m, e = unpack(a)
    if is_inf(a):
        m, e = (-1 if a >> 31 else 1), 40
    v = abs(m) << e if e >= 0 else abs(m) >> -e
    v = -v if m < 0 else v
    return max(-2**31, min(2**31 - 1, v)) & M32


def seed(a, root):
    if is_nan(a):
        return QNAN
    a = flush(a)
    s, e = a & 0x80000000, a >> 23 & 255
    if e == 0:
        return s | INF
    if root and s:
        return QNAN
    if e == 255:
        return s
    if root:
        x = e - 127
        return (126 - (x >> 1)) << 23 | SEED[256 | (x & 1) << 7 | (a >> 16 & 127)] << 11
    magnitude = a & 0x7FFFFFFF
    if magnitude >= 0x7E800000:
        return s | (0x00800000 if magnitude == 0x7E800000 else 0)
    return s | (253 - e) << 23 | SEED[a >> 16 & 127] << 11


def sg(x):
    return x - (1 << 32) if x >> 31 else x


def s24(x):
    x &= 0xFFFFFF
    return x - (1 << 24) if x >> 23 else x


# ---------------------------------------------------------------- assembler
class Asm:
    """k.OP(operands, p=guard); registers and predicates are ints, immediates are wrapped in imm() / fimm()"""

    def __init__(s):
        s.code, s.labels, s.fix = [], {}, []

    def label(s, n):
        s.labels[n] = len(s.code)

    def emit(s, op, rd=0, ra=0, b=0, rc=0, p=None, im=0):
        w = OPS[op] << 58 if isinstance(op, str) else op << 58
        if p is not None:
            w |= 1 << 57 | (p < 0) << 56 | ((-1 - p if p < 0 else p) << 54)
        w |= rd << 49 | ra << 44 | rc << 34
        if isinstance(b, tuple):
            w |= 1 << 33 | (b[1] & M32)
        else:
            w |= b << 39
        if isinstance(im, str):
            s.fix.append((len(s.code), im))
            im = 0
        s.code.append(w | (im & M32))

    def __getattr__(s, op):
        if op not in OPS:
            raise AttributeError(op)
        if op in ("BRA", "SSY"):
            return lambda t, p=None: s.emit(op, im=t, p=p)
        if op in ("NOP", "EXIT", "SYNC", "BAR"):
            return lambda p=None: s.emit(op, p=p)
        if op == "MOV":
            return lambda rd, b, p=None: s.emit(op, rd, 0, b, p=p)
        if op == "S2R":
            return lambda rd, n, p=None: s.emit(op, rd, im=n, p=p)
        if op == "SEL":
            return lambda rd, q, a, b, p=None: s.emit(op, rd, a, b, (4 | -1 - q) if q < 0 else q, p=p)
        if op in ("ISET", "FSET"):
            return lambda pd, a, r, b, p=None: s.emit(op, pd, a, b, REL[r], p=p)
        if op in ("FMA", "MAD24"):
            return lambda rd, a, b, c, p=None: s.emit(op, rd, a, b, c, p=p)
        if op in ("I2F", "F2I", "FRCP", "FRSQ"):
            return lambda rd, a, p=None: s.emit(op, rd, a, p=p)
        if op in ("LDG", "LDL"):
            return lambda rd, a, o=0, p=None: s.emit(op, rd, a, im=o, p=p)
        if op in ("STG", "STL"):
            return lambda a, b, o=0, p=None: s.emit(op, 0, a, b, im=o, p=p)
        return lambda rd, a, b, p=None: s.emit(op, rd, a, b, p=p)

    def words(s):
        c = list(s.code)
        for at, n in s.fix:
            c[at] |= s.labels[n]
        return c


def imm(v):
    return ("i", int(v) & M32)


def fimm(v):
    return ("i", int(np.float32(v).view(np.uint32)))


def NOT(p):
    return -1 - p


# ---------------------------------------------------------------- one thread
def decode(w):
    return (w >> 58, w >> 57 & 1, w >> 56 & 1, w >> 54 & 3, w >> 49 & 31, w >> 44 & 31, w >> 39 & 31, w >> 34 & 31,
            w >> 33 & 1, w & M32)


class Model:
    def __init__(s, cores, lanes, warps, slines, gwords):
        s.lanes, s.warps, s.cores, s.gwords = lanes, warps, cores, gwords
        s.share = slines * lanes // warps
        s.g = [0] * gwords
        s.imem = [decode(0)] * 1024
        s.args = [0] * 8
        s.count = 0
        s.maxssy = 0

    def load(s, code, at=0):
        for i, w in enumerate(code):
            s.imem[at + i] = decode(w)

    def run(s, groups, wlog, entry=0):
        n = s.lanes << wlog
        for gid in range(groups):
            loc = {}
            lsize = s.share << wlog
            th = [s.thread(t, gid, n, groups, loc, lsize, entry) for t in range(n)]
            while th:
                alive = []
                for t in th:
                    if next(t, None) is not None:
                        alive.append(t)
                th = alive

    def thread(s, lid, gid, n, ngroups, loc, lsize, pc):
        """generator: yields at every barrier"""
        R = [None] * 32
        P = [None] * 4
        lab = []
        g, im, gmask = s.g, s.imem, s.gwords - 1
        while True:
            op, gd, gi, gp, rd, ra, rb, rc, bi, i = im[pc]
            pc += 1
            s.count += 1
            if gd and op not in (3, 4, 5):
                if P[gp] is None:
                    raise ValueError("undefined predicate read")
                if P[gp] == gi:
                    continue
            if op == 48:
                R[rd] = g[(R[ra] + i) & gmask]
            elif op == 49:
                g[(R[ra] + i) & gmask] = R[rb]
            elif op == 50:
                R[rd] = loc.get((R[ra] + i) % lsize)
                if R[rd] is None:
                    raise ValueError("undefined scratchpad word read")
            elif op == 51:
                loc[(R[ra] + i) % lsize] = R[rb]
            elif op == 1:
                return
            elif op == 2:
                pc = i
            elif op == 3:
                lab.append(i)
                s.maxssy = max(s.maxssy, len(lab))
            elif op == 4:
                pc = lab.pop()
            elif op == 5:
                yield 1
            elif op == 0:
                pass
            elif op == 9:
                R[rd] = (lid % s.lanes, lid, gid, gid * n + lid, n, ngroups, None, None, *s.args)[i & 15]
                if i & 15 in (6, 7):
                    R[rd] = 0                              # placement: programs must not depend on it
            else:
                b = i if bi else R[rb]
                a = R[ra]
                if op == 8:
                    v = b
                elif op == 10:
                    v = a if P[rc & 3] != rc >> 2 & 1 else b
                elif op == 16:
                    v = a + b & M32
                elif op == 17:
                    v = a - b & M32
                elif op == 18:
                    v = a & b
                elif op == 19:
                    v = a | b
                elif op == 20:
                    v = a ^ b
                elif op == 21:
                    v = a << (b & 31) & M32
                elif op == 22:
                    v = a >> (b & 31)
                elif op == 23:
                    v = sg(a) >> (b & 31) & M32
                elif op == 24:
                    v = min(sg(a), sg(b)) & M32
                elif op == 25:
                    v = max(sg(a), sg(b)) & M32
                elif op == 26:
                    v = s24(a) * s24(b) + R[rc] & M32
                elif op == 27:
                    r = rc & 7
                    x, y = (a, b) if r > 3 else (sg(a), sg(b))
                    P[rd & 3] = int((x == y, x != y, x < y, x <= y, x < y, x <= y)[r])
                    continue
                elif op == 32:
                    v = fma(a, b, R[rc])
                elif op == 33:
                    v = fma(a, 0x3F800000, b)
                elif op == 34:
                    v = fmul(a, b)
                elif op == 35:
                    v = fminmax(a, b, False)
                elif op == 36:
                    v = fminmax(a, b, True)
                elif op == 37:
                    P[rd & 3] = int(fset(a, b, rc & 3))
                    continue
                elif op == 38:
                    v = pack(sg(a), 0)
                elif op == 39:
                    v = f2i(a)
                elif op == 40 or op == 41:
                    v = seed(a, op == 41)
                else:
                    raise ValueError(f"undefined op {op}")
                R[rd] = v


# ---------------------------------------------------------------- the arithmetic against numpy
def selftest(n=20000):
    r = np.random.default_rng(1)
    with np.errstate(all="ignore"):
        a = r.integers(0, 2**32, n, dtype=np.uint32)
        b = r.integers(0, 2**32, n, dtype=np.uint32)
        near = (a & 0xFFFFFF) | r.integers(120, 135, n, dtype=np.uint32) << 23
        a[::2], b[1::2] = near[::2], near[1::2]
        a[::7], b[::7] = near[::7], near[::-1][::7]
        fl = np.vectorize(flush, otypes=[np.uint32])
        a, b = fl(a), fl(b)
        fa, fb = a.view(np.float32), b.view(np.float32)
        for nm, y, f in (("add", fa + fb, lambda x, y: fma(x, 0x3F800000, y)), ("mul", fa * fb, fmul)):
            y = np.asarray(y).view(np.uint32)
            for i in range(n):
                w = int(y[i])
                w = QNAN if is_nan(w) else w
                got = f(int(a[i]), int(b[i]))
                if (w & 0x7FFFFFFF) <= 0x00800000:
                    # The midpoint at 24-bit precision is half a 2**-150 step below the minimum normal.
                    left, right = float(fa[i]), float(fb[i])
                    exact = left + right if nm == "add" else left * right
                    w = (w & 0x80000000) | (0x00800000 if abs(exact) >= 2.0**-126 - 2.0**-151 else 0)
                assert got == w, (nm, hex(a[i]), hex(b[i]), hex(got), hex(w))
        x = r.integers(-2**31, 2**31, n)
        for v in x[:5000]:
            assert pack(int(v), 0) == int(np.float32(v).view(np.uint32))
        rel = [0.0, 0.0]
        for v in near[:5000]:
            t = float(np.uint32(v).view(np.float32))
            t = abs(t)
            v = int(v) & 0x7FFFFFFF
            y = float(np.uint32(seed(v, False)).view(np.float32)) * t - 1
            z = float(np.uint32(seed(v, True)).view(np.float32)) * t**0.5 - 1
            rel = [max(rel[0], abs(y)), max(rel[1], abs(z))]
    print(f"arithmetic agrees with numpy; seed errors 2^{np.log2(rel[0]):.2f} (1/a), 2^{np.log2(rel[1]):.2f} (1/sqrt a)")


if __name__ == "__main__":
    selftest()
