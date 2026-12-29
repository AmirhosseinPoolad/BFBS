#!/usr/bin/env python3
"""Kernels and expected results for tb_simt_gpu.sv (model: gpu_model.py).

Writes quick_<cfg>.hex (ordinary) and vec_<cfg>.hex (extended). Each line is one operation, all numbers hex:
  i at n w..       write n instructions through the host port
  c a data         write host selection 2, address a
  m base n w..     write global memory through the host port (base and n even);  M: straight into the memory
  f base n w       fill global memory with one word, straight into the memory
  g err            wait until busy falls, compare err
  v base n w..     read global memory through the host port and compare;         V: straight from the memory
  h base n w..     like v, while a kernel runs; busy must still be high afterwards
  H base n h       hash of n words of global memory, straight from the memory
  k n data         launch pending: reset for one clock n clocks later, launch again in the very next clock
  T k              keep the clocks of the last kernel as time k (0, 1);   D lo hi: time 1 - time 0 must be in lo..hi
  t n              clocks allowed for one kernel from now on
  l data           launch and do not wait (used before h, w, C, I and k)
  w base n w..     like m, while a kernel runs; busy must still be high afterwards
  C a data         like c, sent while a kernel runs: must be held off until busy has fallen;    I at w: the same for an instruction
  E n              end of the script, n operations before it
  r a n            host read of word pair a, reset for one clock n clocks after it was accepted: no answer may follow
"""
import sys
sys.dont_write_bytecode = True
import numpy as np
from gpu_model import Asm, Model, NOT, fimm, imm, selftest


VERBOSE = False


class Cfg:
    def __init__(s, name, seed, cores, lanes, warps, slines, sdepth, gbanks, glines):
        s.name, s.cores, s.lanes, s.warps, s.sdepth = name, cores, lanes, warps, sdepth
        s.words = gbanks * glines * lanes
        s.m = Model(cores, lanes, warps, slines, s.words)
        s.rng = np.random.default_rng(seed)
        s.out = []
        s.wmax = warps.bit_length() - 1

    def put(s, op, *a):
        s.out.append(op + " " + " ".join("%x" % int(x) for x in a))

    def code(s, k, at=0):
        w = k.words() if isinstance(k, Asm) else k
        s.m.load(w, at)
        s.put("i", at, len(w), *w)

    def args(s, *a):
        a = [int(x) & 0xFFFFFFFF for x in a]
        a += [0] * (len(a) % 2)
        for i in range(0, len(a), 2):
            s.m.args[i:i + 2] = a[i:i + 2]
            s.put("c", 4 + i // 2, a[i] | a[i + 1] << 32)

    def mem(s, base, w, port=False):
        w = [int(x) & 0xFFFFFFFF for x in w]
        w += [0] * (len(w) % 2)
        assert base % 2 == 0 and base + len(w) <= s.words, (base, len(w))
        s.m.g[base:base + len(w)] = w
        s.put("m" if port else "M", base, len(w), *w)

    def fill(s, base, n, w):
        s.m.g[base:base + n] = [w] * n
        s.put("f", base, n, w)

    def launch(s, groups, wlog, entry=0):
        return entry << 48 | wlog << 32 | groups

    def run(s, groups, wlog, entry=0, err=0, model=True):
        if model:
            s.m.run(groups, wlog, entry)
        s.put("c", 0, s.launch(groups, wlog, entry))
        s.put("g", err)
        if VERBOSE:
            print(len(s.out), groups, wlog, s.m.count)

    def check(s, base, n, port=False):
        n += n % 2
        s.put("v" if port else "V", base, n, *s.m.g[base:base + n])

    def hash(s, base, n):
        h = 0
        for w in s.m.g[base:base + n]:
            h = h * 0x01000193 + w & 0xFFFFFFFF
        s.put("H", base, n, h)

    def host_ends(s):
        """last words of the memory through the host port, addressed directly and with wrapping"""
        s.mem(s.words - 4, s.rng.integers(0, 2**32, 4, dtype=np.uint64), port=True)
        s.check(s.words - 4, 4)
        w = s.rng.integers(0, 2**32, 2, dtype=np.uint64)
        s.m.g[s.words - 6:s.words - 4] = [int(x) for x in w]
        s.put("m", 6 * s.words - 6, 2, *w)
        s.put("v", 4 * s.words - 6, 6, *s.m.g[s.words - 6:s.words])

    def threads(s, groups, wlog):
        return groups * (s.lanes << wlog)


# register use in all kernels: r31 = global thread number
def k_alu():
    """every integer operation on two operands from memory; arguments: operands, results, count"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.S2R(2, 9); k.S2R(3, 10)
    k.ADD(4, 1, 31); k.LDG(10, 4); k.ADD(5, 4, 3); k.LDG(11, 5); k.ADD(6, 5, 3); k.LDG(12, 6)
    k.MAD24(7, 31, imm(24), 2)
    n = 0
    for op in ("ADD", "SUB", "AND", "OR", "XOR", "SHL", "SHR", "SAR", "MIN", "MAX"):
        getattr(k, op)(20 + n % 4, 10, 11)
        k.STG(7, 20 + n % 4, n)
        n += 1
    k.MAD24(20, 10, 11, 12); k.STG(7, 20, n); n += 1
    k.MOV(20, imm(0))
    for i, r in enumerate(("eq", "ne", "lt", "le", "ltu", "leu")):
        k.ISET(i % 4, 10, r, 11)
        k.ADD(20, 20, imm(1 << i), p=i % 4)
        k.ISET(i % 4, 10, r, 10)
        k.ADD(20, 20, imm(256 << i), p=NOT(i % 4))
    k.STG(7, 20, n); n += 1
    k.ISET(2, 10, "lt", imm(0))
    k.SEL(21, 2, 10, 11); k.STG(7, 21, n); n += 1
    k.SEL(22, NOT(2), 10, imm(0x12345678)); k.STG(7, 22, n); n += 1
    k.SUB(23, 10, imm(0x80000001)); k.STG(7, 23, n); n += 1
    k.SHR(23, 10, imm(37)); k.STG(7, 23, n); n += 1
    k.I2F(24, 10); k.STG(7, 24, n); n += 1
    k.F2I(24, 10); k.STG(7, 24, n); n += 1
    k.NOP(); k.EXIT()
    assert n <= 24
    return k


FPN = 14


def k_fp():
    """every floating-point operation on three operands; arguments: operands, results, count"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.S2R(2, 9); k.S2R(3, 10)
    k.ADD(4, 1, 31); k.LDG(10, 4); k.ADD(5, 4, 3); k.LDG(11, 5); k.ADD(6, 5, 3); k.LDG(12, 6)
    k.MAD24(7, 31, imm(FPN), 2)
    k.FMA(20, 10, 11, 12); k.STG(7, 20, 0)
    k.FADD(21, 10, 11); k.STG(7, 21, 1)
    k.FMUL(22, 10, 11); k.STG(7, 22, 2)
    k.FMIN(23, 10, 11); k.STG(7, 23, 3)
    k.FMAX(24, 10, 11); k.STG(7, 24, 4)
    k.F2I(25, 10); k.STG(7, 25, 5)
    k.I2F(26, 10); k.STG(7, 26, 6)
    k.FRCP(27, 10); k.STG(7, 27, 7)
    k.FRSQ(28, 10); k.STG(7, 28, 8)
    k.MOV(20, imm(0))
    for i, r in enumerate(("eq", "ne", "lt", "le")):
        k.FSET(i, 10, r, 11); k.ADD(20, 20, imm(1 << i), p=i)
        k.FSET(i, 11, r, 10); k.ADD(20, 20, imm(16 << i), p=i)
        k.FSET(i, 10, r, 10); k.ADD(20, 20, imm(256 << i), p=i)
    k.STG(7, 20, 9)
    k.XOR(13, 22, imm(0x80000000)); k.FMA(14, 10, 11, 13); k.STG(7, 14, 10)     # rounding error of the product
    k.FMA(14, 10, 10, 13); k.STG(7, 14, 11)
    k.FADD(14, 21, 13); k.STG(7, 14, 12)
    k.FMA(14, 10, fimm(1.5), 10); k.STG(7, 14, 13)
    k.EXIT()
    return k


def fp_operands(rng, n):
    """groups of cases that a uniform draw never meets"""
    sp = np.array([0, 0x80000000, 0x7F800000, 0xFF800000, 0x7FC00000, 0xFF800001, 0x3F800000, 0xBF800000, 0x00800000, 0x80800000,
                   0x007FFFFF, 0x80000001, 0x7F7FFFFF, 0xFF7FFFFF, 0x3F7FFFFF, 0x3F800001, 0x4B000000, 0x4B800000, 0x4F000000,
                   0xCF000000, 0x4EFFFFFF, 0x7E800000, 0x7E7FFFFF, 0x00FFFFFF], dtype=np.uint64)
    u = lambda: rng.integers(0, 2**32, n, dtype=np.uint64)
    a, b, c = u(), u(), u()
    near = lambda x, lo, hi: (x & 0x807FFFFF) | rng.integers(lo, hi, n, dtype=np.uint64) << 23
    few = lambda x: x & (0xFF800000 | 0x7FFFFF & ~((1 << rng.integers(12, 24)) - 1))
    kind = np.arange(n) % 8
    ea, eb = rng.integers(60, 190, n), rng.integers(60, 190, n)
    near_c = (c & 0x807FFFFF) | (np.clip(ea + eb - 127 + rng.integers(-30, 31, n), 0, 255)).astype(np.uint64) << 23
    na = (a & 0x807FFFFF) | ea.astype(np.uint64) << 23
    nb = (b & 0x807FFFFF) | eb.astype(np.uint64) << 23
    a = np.select([kind == 0, kind == 1, kind == 2, kind == 3, kind == 4, kind == 5],
                  [rng.choice(sp, n), near(a, 120, 134), na, few(na), near(a, 0, 70), near(a, 185, 255)], a)
    b = np.select([kind == 0, kind == 1, kind == 2, kind == 3, kind == 4, kind == 5],
                  [rng.choice(sp, n), near(b, 120, 134), nb, few(nb), near(b, 0, 70), near(b, 185, 255)], b)
    c = np.select([kind == 0, kind == 1, kind == 2, kind == 3, kind == 4, kind == 5],
                  [rng.choice(sp, n), near(c, 120, 134), near_c, few(near_c), near(c, 0, 40), near(c, 185, 255)], c)
    return [int(x) & 0xFFFFFFFF for x in np.concatenate([a, b, c])]


def k_fphash():
    """24 rounds of FMA on pseudo-random operands, all result bits folded into one word per thread"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 9); k.S2R(5, 10); k.S2R(6, 11); k.S2R(7, 12); k.S2R(8, 13)
    k.MAD24(10, 31, imm(0x9E377), 7); k.XOR(10, 10, imm(0x5BD1E995)); k.MOV(20, imm(0)); k.MOV(21, imm(24))
    k.SSY("end"); k.label("loop")
    for r in (11, 12, 13):
        k.SHL(9, 10, imm(13)); k.XOR(10, 10, 9); k.SHR(9, 10, imm(17)); k.XOR(10, 10, 9)
        k.SHL(9, 10, imm(5)); k.XOR(10, 10, 9)
        k.AND(r, 10, 5); k.OR(r, r, 6)
    k.XOR(13, 13, 8)
    k.FMA(14, 11, 12, 13)
    k.SHL(9, 20, imm(5)); k.SHR(20, 20, imm(27)); k.OR(20, 20, 9); k.XOR(20, 20, 14)
    k.SUB(21, 21, imm(1)); k.ISET(0, 21, "ne", imm(0)); k.BRA("loop", p=0); k.SYNC()
    k.label("end"); k.ADD(2, 1, 31); k.STG(2, 20); k.EXIT()
    return k


def k_special():
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.MAD24(2, 31, imm(16), 1)
    for i in (0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15):
        k.S2R(10 + (i & 3), i); k.STG(2, 10 + (i & 3), i)
    # core and slot depend on the schedule: only their range and the position in the group are checked
    k.S2R(3, 6); k.S2R(4, 7); k.S2R(5, 14); k.S2R(6, 15)
    k.ISET(0, 3, "ltu", 5); k.ISET(1, 4, "ltu", 6)
    k.MOV(7, imm(0)); k.ADD(7, 7, imm(1), p=0); k.ADD(7, 7, imm(2), p=1); k.STG(2, 7, 6)
    k.S2R(8, 4); k.S2R(9, 13); k.SHR(8, 8, 9); k.SUB(8, 8, imm(1)); k.AND(8, 8, 4)       # slot modulo group size
    k.S2R(10, 1); k.SHR(10, 10, 9); k.ISET(2, 8, "eq", 10)
    k.MOV(11, imm(0)); k.MOV(11, imm(1), p=2); k.STG(2, 11, 7)
    k.EXIT()
    return k


def k_mandel(it):
    """iteration count of points in the complex plane: loop with a data-dependent exit"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8)
    k.AND(3, 31, imm(15)); k.SHR(4, 31, imm(4)); k.I2F(3, 3); k.I2F(4, 4)
    k.S2R(10, 10); k.S2R(11, 11); k.S2R(12, 12)
    k.FMA(5, 3, 10, 11); k.FMA(6, 4, 10, 12)
    k.MOV(7, imm(0)); k.MOV(8, imm(0)); k.MOV(20, imm(0))
    k.SSY("end"); k.label("loop")
    k.FMUL(13, 7, 7); k.FMUL(14, 8, 8); k.FADD(15, 13, 14)
    k.FSET(0, 15, "le", fimm(4.0)); k.BRA("out", p=NOT(0))
    k.FMUL(16, 7, 8); k.XOR(14, 14, imm(0x80000000)); k.FADD(7, 13, 14); k.FADD(7, 7, 5)
    k.FMA(8, 16, fimm(2.0), 6)
    k.ADD(20, 20, imm(1)); k.ISET(1, 20, "lt", imm(it)); k.BRA("loop", p=1)
    k.label("out"); k.SYNC()
    k.label("end"); k.ADD(2, 1, 31); k.STG(2, 20); k.EXIT()
    return k


def k_sort():
    """odd-even transposition sort of one word per thread in the scratchpad, a barrier after every step"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 1); k.S2R(2, 4); k.S2R(3, 8); k.S2R(4, 9)
    k.ADD(5, 3, 31); k.LDG(6, 5); k.STL(1, 6); k.BAR()
    k.MOV(7, imm(0)); k.SUB(8, 2, imm(1))
    k.label("loop")
    k.XOR(9, 7, 1); k.AND(9, 9, imm(1)); k.ISET(0, 9, "eq", imm(0)); k.ISET(1, 1, "lt", 8)
    k.SSY("next"); k.BRA("skip", p=NOT(0)); k.BRA("skip", p=NOT(1))
    k.LDL(10, 1); k.LDL(11, 1, 1); k.MIN(12, 10, 11); k.MAX(13, 10, 11); k.STL(1, 12); k.STL(1, 13, 1)
    k.label("skip"); k.SYNC()
    k.label("next"); k.BAR(); k.ADD(7, 7, imm(1)); k.ISET(2, 7, "lt", 2); k.BRA("loop", p=2)
    k.LDL(6, 1); k.ADD(5, 4, 31); k.STG(5, 6); k.EXIT()
    return k


def k_matmul(n):
    """C = A * B, one element per thread, FMA loop with strided loads"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.S2R(2, 9); k.S2R(3, 10)
    k.ISET(3, 31, "ltu", imm(n * n)); k.EXIT(p=NOT(3))
    lg = n.bit_length() - 1
    k.SHR(4, 31, imm(lg)); k.SHL(4, 4, imm(lg)); k.AND(5, 31, imm(n - 1)); k.ADD(4, 4, 1); k.ADD(5, 5, 2)
    k.MOV(6, fimm(0)); k.MOV(7, imm(n)); k.label("loop")
    k.LDG(8, 4); k.LDG(9, 5); k.FMA(6, 8, 9, 6); k.ADD(4, 4, imm(1)); k.ADD(5, 5, imm(n)); k.SUB(7, 7, imm(1))
    k.ISET(0, 7, "ne", imm(0)); k.BRA("loop", p=0)
    k.ADD(3, 3, 31); k.STG(3, 6); k.EXIT()
    return k


def k_gather():
    """indexed loads from global memory and scratchpad with random and equal indices, then a store on shared words"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.S2R(2, 9); k.S2R(3, 10); k.S2R(4, 1); k.S2R(5, 4)
    k.ADD(6, 1, 31); k.LDG(7, 6)                                    # index
    k.ADD(8, 2, 7); k.LDG(9, 8)                                     # gather
    k.STL(4, 9)
    k.BAR()
    k.SUB(10, 5, imm(1)); k.AND(11, 7, 10); k.LDL(12, 11)           # gather from the scratchpad
    k.ADD(13, 11, 5); k.LDL(14, 11, 0x40000000)                     # wraps to the same word
    k.MAD24(15, 31, imm(4), 3); k.STG(15, 9); k.STG(15, 12, 1); k.STG(15, 14, 2)
    k.S2R(16, 0); k.SHR(17, 16, imm(1)); k.SUB(18, 31, 16); k.ADD(18, 18, 17); k.S2R(19, 11); k.ADD(18, 18, 19)
    k.STG(18, 7)                                                    # threads 2i and 2i+1 of a warp: the higher one wins
    k.AND(20, 16, imm(3)); k.BAR(); k.STL(4, 31); k.BAR(); k.SUB(21, 4, 20); k.LDL(22, 21); k.STG(15, 22, 3)
    k.EXIT()
    return k


def k_local(rounds, stride, gwords):
    """writes the group's whole scratchpad share, first to last word, and reads it back as another thread. Several groups do
    this on one core at the same time. Results go to the top of the global memory, addressed with and without wrapping."""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 1); k.S2R(2, 4); k.S2R(3, 8)
    k.MOV(5, 1); k.MAD24(6, 31, imm(0x10DCD), 31); k.MOV(7, imm(rounds)); k.label("w")
    k.STL(5, 6); k.MAD24(6, 6, imm(5), 31); k.MAD24(5, 2, imm(stride), 5)
    k.SUB(7, 7, imm(1)); k.ISET(0, 7, "ne", imm(0)); k.BRA("w", p=0); k.BAR()
    k.SUB(5, 2, 1); k.SUB(5, 5, imm(1)); k.MOV(8, imm(0)); k.MOV(7, imm(rounds)); k.label("r")
    k.LDL(6, 5); k.MAD24(8, 8, imm(3), 6); k.MAD24(5, 2, imm(stride), 5)
    k.SUB(7, 7, imm(1)); k.ISET(0, 7, "ne", imm(0)); k.BRA("r", p=0)
    k.ADD(4, 3, 31); k.STG(4, 8, -gwords); k.LDG(9, 4); k.ADD(9, 9, imm(1)); k.STG(4, 9, gwords)
    k.EXIT()
    return k


def k_nbody(n):
    """softened gravity on n bodies {x, y, z, m}: 1/sqrt with two Newton steps, 1/x with two"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.S2R(2, 9)
    k.ISET(3, 31, "ltu", imm(n)); k.EXIT(p=NOT(3))
    k.MAD24(3, 31, imm(4), 1); k.LDG(4, 3); k.LDG(5, 3, 1); k.LDG(6, 3, 2)
    for r in (7, 8, 9, 10):
        k.MOV(r, imm(0))
    k.MOV(11, imm(0)); k.MOV(12, 1); k.label("loop")
    for a, b, o in ((13, 4, 0), (14, 5, 1), (15, 6, 2)):
        k.LDG(a, 12, o); k.XOR(16, b, imm(0x80000000)); k.FADD(a, a, 16)
    k.LDG(17, 12, 3)
    k.FMUL(18, 13, 13); k.FMA(18, 14, 14, 18); k.FMA(18, 15, 15, 18); k.FADD(18, 18, fimm(0.01))
    k.FRSQ(19, 18); k.FMUL(20, 18, fimm(-0.5)); k.MOV(24, fimm(1.5))
    for _ in range(2):
        k.FMUL(21, 19, 19); k.FMA(21, 21, 20, 24); k.FMUL(19, 19, 21)
    k.FRCP(22, 18); k.XOR(23, 18, imm(0x80000000)); k.MOV(25, fimm(2.0))
    for _ in range(2):
        k.FMA(21, 22, 23, 25); k.FMUL(22, 22, 21)
    k.FMUL(26, 17, 19); k.FMUL(27, 26, 22)
    k.FMA(7, 27, 13, 7); k.FMA(8, 27, 14, 8); k.FMA(9, 27, 15, 9); k.FMA(10, 26, fimm(1), 10)
    k.ADD(12, 12, imm(4)); k.ADD(11, 11, imm(1)); k.ISET(0, 11, "lt", imm(n)); k.BRA("loop", p=0)
    k.MAD24(3, 31, imm(4), 2)
    for i in range(4):
        k.STG(3, 7 + i, i)
    k.EXIT()
    return k


class Rand:
    """random structured program: arithmetic, guards, nested if / else and loops, early exits, memory, barriers.
    arguments: input table (64 words), results (12 words per thread)"""

    def __init__(s, rng, size, depth):
        s.r, s.k, s.n, s.maxd = rng, Asm(), 0, depth
        k = s.k
        k.S2R(31, 3); k.S2R(30, 1); k.S2R(29, 4); k.S2R(28, 8); k.S2R(27, 9); k.MAD24(27, 31, imm(12), 27)
        k.SHL(26, 30, imm(1))                              # two scratchpad words per thread
        for i in range(10):
            k.MAD24(i, 31, imm(int(rng.integers(1, 2**24))), 30); k.XOR(i, i, imm(int(rng.integers(2**32))))
        for i in range(4):
            k.ISET(i, i, "lt", i + 4)
        k.STL(26, 0); k.STL(26, 1, 1)
        for _ in range(size):
            s.block(0)
            if rng.random() < 0.35:                        # exchange with a neighbour in the group
                k.STL(26, s.g()); k.BAR(); k.ADD(20, 26, imm(2 * int(rng.integers(0, 8))))
                k.SHL(21, 29, imm(1)); k.SUB(21, 21, imm(1)); k.AND(20, 20, 21)
                k.LDL(s.g(), 20); k.BAR()
        for i in range(10):
            k.STG(27, i, i)
        k.MOV(20, imm(0))
        for i in range(4):
            k.ADD(20, 20, imm(1 << i), p=i)
        k.STG(27, 20, 10); k.EXIT()

    def g(s):
        return int(s.r.integers(10))

    def pr(s):
        q = int(s.r.integers(4))
        return q if s.r.random() < 0.5 else NOT(q)

    def lab(s):
        s.n += 1
        return f"L{s.n}"

    def alu(s):
        r, k = s.r, s.k
        p = s.pr() if r.random() < 0.3 else None
        b = imm(int(r.integers(2**32)) >> int(r.integers(32))) if r.random() < 0.3 else s.g()
        t = r.integers(20)
        if t < 9:
            op = ("ADD", "SUB", "AND", "OR", "XOR", "SHL", "SHR", "SAR", "MIN", "MAX")[r.integers(10)]
            getattr(k, op)(s.g(), s.g(), b, p=p)
        elif t < 11:
            k.MAD24(s.g(), s.g(), b, s.g(), p=p)
        elif t < 13:
            k.FMA(s.g(), s.g(), b, s.g(), p=p)
        elif t < 14:
            getattr(k, ("FADD", "FMUL", "FMIN", "FMAX")[r.integers(4)])(s.g(), s.g(), b, p=p)
        elif t < 15:
            getattr(k, ("I2F", "F2I", "FRCP", "FRSQ")[r.integers(4)])(s.g(), s.g(), p=p)
        elif t < 17:
            k.ISET(int(r.integers(4)), s.g(), ("eq", "ne", "lt", "le", "ltu", "leu")[r.integers(6)], b, p=p)
        elif t < 18:
            k.FSET(int(r.integers(4)), s.g(), ("eq", "ne", "lt", "le")[r.integers(4)], b, p=p)
        elif t < 19:
            k.SEL(s.g(), s.pr(), s.g(), b, p=p)
        else:
            k.MOV(s.g(), b, p=p)

    def memop(s):
        r, k = s.r, s.k
        t, p = r.integers(4), s.pr() if r.random() < 0.3 else None
        if t == 0:
            k.AND(20, s.g(), imm(63)); k.ADD(20, 20, 28); k.LDG(s.g(), 20, p=p)
        elif t == 1:
            k.STG(27, s.g(), 11, p=p)
        elif t == 2:
            k.STL(26, s.g(), 1, p=p)
        else:
            k.LDL(s.g(), 26, 1, p=p)

    def block(s, d):
        r, k = s.r, s.k
        for _ in range(int(r.integers(1, 5))):
            t = r.random()
            if t < 0.55 or d >= s.maxd:
                s.alu()
            elif t < 0.68:
                s.memop()
            elif t < 0.70:
                k.EXIT(p=s.pr()) if r.random() < 0.5 else k.NOP()
            elif t < 0.86:                                 # if / else
                a, b = s.lab(), s.lab()
                k.SSY(b); k.BRA(a, p=s.pr()); s.block(d + 1); k.SYNC()
                k.label(a)
                if r.random() < 0.7:
                    s.block(d + 1)
                k.SYNC(); k.label(b)
            else:                                          # loop with a count per thread, sometimes left from inside
                a, b, c = s.lab(), s.lab(), 22 + d
                k.AND(c, s.g(), imm(3)); k.SSY(b); k.label(a); s.block(d + 1)
                if r.random() < 0.3:
                    e = s.lab()
                    k.BRA(e, p=s.pr()); s.alu(); k.BRA(e + "x"); k.label(e); k.SYNC(); k.label(e + "x")
                k.SUB(c, c, imm(1)); k.ISET(3, c, "lt", imm(0)); k.BRA(a, p=NOT(3)); k.SYNC(); k.label(b)


def k_groups():
    """every 16th group stores its number"""
    k = Asm()
    k.S2R(1, 2); k.S2R(2, 0); k.AND(3, 1, imm(15)); k.OR(3, 3, 2); k.ISET(0, 3, "ne", imm(0)); k.EXIT(p=0)
    k.S2R(4, 8); k.S2R(5, 3); k.SHR(6, 1, imm(4)); k.ADD(6, 6, 4); k.SHL(5, 5, imm(8)); k.ADD(5, 5, 1); k.STG(6, 5); k.EXIT()
    return k


def err_prog(bad):
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.ADD(1, 1, 31); k.S2R(2, 2); k.AND(2, 2, imm(1)); k.ISET(0, 2, "eq", imm(0)); k.BRA("ok", p=0)
    bad(k)
    k.STG(1, 31); k.EXIT()
    k.label("ok"); k.ADD(3, 31, imm(1000)); k.STG(1, 3); k.EXIT()
    return k


def nest(n):
    def f(k):
        for i in range(n):
            k.SSY("e%d" % i)
        for i in reversed(range(n)):
            k.SYNC(); k.label("e%d" % i); k.ADD(31, 31, imm(3))
    return f


def k_min():
    """fits the smallest machine: 16 words of global memory, one scratchpad word per thread, two stack entries. Inputs in the
    upper half of the memory, results in the lower half; exchange with two neighbours, one two-sided branch"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 1); k.S2R(2, 4); k.S2R(3, 8)
    k.ADD(4, 31, 3); k.LDG(5, 4); k.STL(1, 5); k.BAR(); k.XOR(6, 1, imm(1)); k.LDL(7, 6)
    k.ISET(0, 5, "lt", 7); k.SSY("end"); k.BRA("less", p=0)
    k.MAD24(8, 5, 7, 31); k.SYNC()
    k.label("less"); k.I2F(8, 7); k.FMA(8, 8, fimm(0.3), 8); k.SYNC()
    k.label("end"); k.BAR(); k.STL(1, 8); k.BAR(); k.SUB(6, 2, 1); k.SUB(6, 6, imm(1)); k.LDL(9, 6); k.XOR(9, 9, 5)
    k.STG(31, 9); k.EXIT()
    return k


def k_full(rounds):
    """long enough to fill every warp slot of the machine: a loop of FMA and MAD24, exchange through the scratchpad"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 1); k.S2R(2, 4); k.S2R(3, 8); k.MAD24(10, 31, imm(0x9E377), 31); k.MOV(20, imm(0)); k.I2F(11, 10)
    k.MOV(21, imm(rounds)); k.label("loop")
    k.FMA(11, 11, fimm(0.7), 11); k.MAD24(10, 10, imm(0x5BD1), 31); k.XOR(20, 20, 11); k.ADD(20, 20, 10)
    k.SUB(21, 21, imm(1)); k.ISET(0, 21, "ne", imm(0)); k.BRA("loop", p=0)
    k.STL(1, 20); k.BAR(); k.SUB(4, 2, 1); k.LDL(5, 4, -1); k.MAD24(20, 20, imm(3), 5); k.ADD(6, 3, 31); k.STG(6, 20); k.EXIT()
    return k


def k_deep(n, key):
    """ends with n stack entries that hold only ended threads, long after its last store: a warp or store left over from
    before a reset has the time to disturb the next run. The results depend on key."""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 1); k.S2R(3, 8); k.MAD24(4, 31, imm(0x10DCD), 31); k.STL(1, 4); k.ADD(5, 3, 31); k.STG(5, 4)
    k.LDL(6, 1); k.XOR(6, 6, imm(key)); k.STG(5, 6)
    for _ in range(n):
        k.SSY("end")
    k.label("end"); k.EXIT()
    return k


# a, b, c of k_fp, results known by hand: the rounding carry decides between zero and the smallest normal number, or between the
# largest number and infinity
EDGE = [
    (0x00800001, 0x3F7FFFFE, 0x00000000, 0x00800000),      # 2^-126 (1 - 2^-46), rounds up to 2^-126
    (0x80800001, 0x3F7FFFFE, 0x80000000, 0x80800000),
    (0x00800001, 0xBF7FFFFE, 0x00000000, 0x80800000),
    (0x3F7FFFFF, 0x00800001, 0x00000000, 0x00800000),      # just above 2^-126
    (0x00800000, 0x3F7FFFFF, 0x00000000, 0x00000000),      # 2^-126 (1 - 2^-24) exactly
    (0x80800000, 0x3F7FFFFF, 0x80000000, 0x80000000),
    (0x00FFFFFF, 0x3F000000, 0x00000000, 0x00000000),
    (0x01000000, 0x3F800000, 0x80800001, 0x00000000),      # difference of two normal numbers, below 2^-126
    (0x81000000, 0x3F800000, 0x00800001, 0x80000000),
    (0x00800000, 0x3F800000, 0x00000000, 0x00800000),
    (0x7F000001, 0x3FFFFFFE, 0x00000000, 0x7F800000),      # 2^128 (1 - 2^-46)
    (0xFF000001, 0x3FFFFFFE, 0x80000000, 0xFF800000),
    (0x7F7FFFFF, 0x3F800000, 0x73000000, 0x7F800000),      # half a unit above the largest number
    (0x7F7FFFFF, 0x3F800000, 0x72FFFFFF, 0x7F7FFFFF),
    (0xFF7FFFFF, 0x3F800000, 0xF3000000, 0xFF800000),
    (0x7F7FFFFE, 0x3F800000, 0x73000000, 0x7F7FFFFE),      # tie to even
]
ZEROS = [(x, y, 0) for x in (0, 0x80000000) for y in (0, 0x80000000)]      # FMIN: 0 only for (+0, +0); FMAX: -0 only for (-0, -0)


def k_guard():
    """SSY, SYNC and BAR with a guard that some threads or none pass: the guard must be ignored"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 8); k.AND(2, 31, imm(1)); k.ISET(0, 2, "eq", imm(0)); k.AND(3, 31, imm(2)); k.ISET(1, 3, "eq", imm(0))
    k.SSY("end", p=0); k.BRA("then", p=1)
    k.MOV(5, imm(100)); k.SYNC(p=1)                        # passed by none
    k.label("then"); k.MOV(5, imm(200)); k.SYNC(p=0)
    k.label("end"); k.ADD(5, 5, 31); k.ADD(4, 1, 31); k.STG(4, 5); k.EXIT()
    return k


def k_guard_bar():
    """groups of two warps exchange words. Only the first warp passes the guard of the barrier, and it writes late"""
    k = Asm()
    k.S2R(31, 3); k.S2R(1, 1); k.S2R(2, 4); k.S2R(3, 8); k.S2R(4, 0); k.SHR(2, 2, imm(1))
    k.MOV(6, imm(7)); k.STL(1, 6); k.BAR()
    k.ISET(0, 1, "eq", 4)
    k.MOV(5, imm(1)); k.MOV(5, imm(30), p=0); k.label("wait"); k.SUB(5, 5, imm(1)); k.ISET(1, 5, "ne", imm(0)); k.BRA("wait", p=1)
    k.ADD(6, 31, imm(1000)); k.STL(1, 6); k.BAR(p=0)
    k.XOR(7, 1, 2); k.LDL(8, 7); k.ADD(9, 3, 31); k.STG(9, 8); k.EXIT()
    return k


def k_place():
    """marks word base + core and word base + 16 + warp slot"""
    k = Asm()
    k.S2R(3, 6); k.S2R(4, 7); k.S2R(1, 8); k.MOV(21, imm(40)); k.label("loop")
    k.SUB(21, 21, imm(1)); k.ISET(0, 21, "ne", imm(0)); k.BRA("loop", p=0)
    k.MOV(6, imm(1)); k.ADD(5, 1, 3); k.STG(5, 6); k.ADD(5, 1, 4); k.STG(5, 6, 16); k.EXIT()
    return k


def fbits(x):
    return [int(v) for v in np.asarray(x, dtype=np.float32).view(np.uint32)]


def deep(s, gr, base):
    """resets of k_deep. The run that is cut off writes other values, so results of its own cannot pass for those of the next"""
    w = k_deep(s.sdepth, 0x5A5A).words()
    s.code(w); s.code(k_deep(s.sdepth, 0xA5A5A5), at=len(w)); s.args(base)
    resets(s, gr, 0, base, gr * s.lanes, first=len(w))


def resets(s, gr, wl, base, n, first=0):
    """the kernel at address first is reset at every offset in s.resets; the launch of the one at address 0 in the next clock
    must give all results"""
    s.m.run(gr, wl)
    for off in s.resets:
        s.fill(base, n, 0)
        s.put("l", s.launch(gr, wl, first)); s.put("k", off, s.launch(gr, wl)); s.put("g", 0)
        s.m.run(gr, wl)
        s.hash(base, n)
    s.check(base, n)


def k_rate(kind, n):
    """n equal instructions: 0 independent, 1 each needs the result before it, 2 scratchpad loads of one line,
    3 global loads that touch one line per thread, all in one bank"""
    k = Asm()
    k.S2R(31, 0); k.MOV(1, imm(0)); k.MAD24(2, 31, imm(k_rate.stride), 1)
    for i in range(n):
        if kind == 0:
            k.ADD(4 + i % 24, 1, imm(i))
        elif kind == 1:
            k.ADD(1, 1, imm(1))
        elif kind == 2:
            k.LDL(4 + i % 24, 31)
        else:
            k.LDG(4 + i % 24, 2, i)
    k.EXIT()
    return k


def rates(s):
    """clocks per instruction, from the difference of two kernels that differ in length only"""
    k_rate.stride = s.lanes * (s.words // s.lanes // s.lanes if s.words // s.lanes >= s.lanes else 1)
    full = s.warps * s.cores
    n, L, W, C = 48, s.lanes, s.warps, s.cores
    want = ((0, 0, 5 * n // 2), (0, 1, W * n), (1, 0, 14 * n), (2, 0, 3 * n), (2, 1, 3 * W * n), (3, 0, 2 * L * n), (3, 1, C * W * L * n))
    for kind, gr, clocks in want:
        for j, n in enumerate((24, 72)):
            s.code(k_rate(kind, n)); s.run(full if gr else 1, 0, model=False); s.put("T", j)
        s.put("D", clocks - clocks // 100 - 2, clocks + clocks // 100 + 2)


def mini(s):
    """machines at the ends of the parameter ranges"""
    rng, L, W = s.rng, s.lanes, s.warps
    s.fill(0, s.words, 0)
    s.host_ends()
    half = 8 if s.name == "c" else 512
    s.code(k_min()); s.args(half)
    for i in range(24):
        wl = i & 1
        gr = (2 >> wl) if s.name == "c" else (int(rng.integers(1, 17)) if wl == 0 else int(rng.integers(1, 9)))
        n = s.threads(gr, wl)
        s.mem(half, rng.integers(0, 2**32, n, dtype=np.uint64) >> int(rng.integers(0, 20)), port=i < 4)
        s.run(gr, wl); s.check(0, n)
    resets(s, 1, 1, 0, 2 * L)
    for bad, err in ((nest(s.sdepth), 0), (nest(s.sdepth + 1), 1), (lambda k: k.SYNC(), 2), (lambda k: k.emit(6), 4)):
        if s.sdepth * 2 > 100:
            continue
        s.code(err_prog(bad)); s.args(0); s.fill(0, 2 * L, 7)
        if err:
            for t in range(2 * L):
                s.m.g[t] = 7 if (t // L) & 1 else t + 1000
        s.run(2, 0, err=err, model=not err); s.check(0, 2 * L)
    s.put("l", s.launch(2, 0)); s.put("k", 300, s.launch(2, 0)); s.put("g", 4); s.check(0, 2 * L)
    if s.name == "e":
        per = s.m.share // L
        s.code(k_local(per, 1, s.words))
        for wl in (0, 1):
            n = s.threads(3, wl)
            s.args(s.words - n); s.run(3, wl); s.check(s.words - n, n)
        s.code(k_sort()); s.args(0, 512)
        for wl in (0, 1):
            n = s.threads(5, wl)
            s.mem(0, rng.integers(0, 2**32, n, dtype=np.uint64)); s.run(5, wl); s.check(512, n)
    deep(s, W, 0)


def suite(s, big=False):
    rng = s.rng
    L, W = s.lanes, s.warps
    s.fill(0, s.words, 0)
    # special registers for every group size; the first one through the host port
    for wl in range(s.wmax + 1) if not big else (1, 4):
        gr = max(1, min(2 * W * s.cores >> wl, 512 // (L << wl))) if wl else 3
        w = k_special().words()
        at = 1024 - len(w) if wl == s.wmax else 0          # once up to the last instruction address
        s.code(w, at)
        s.args(16, 0x11111111, 0x22222222, 0x33333333, 0x44444444, L.bit_length() - 1, s.cores, W)
        n = s.threads(gr, wl)
        s.fill(16, 16 * n, 0xDEADBEEF)
        s.m.run(gr, wl)
        for t in range(n):
            s.m.g[16 + 16 * t + 6], s.m.g[16 + 16 * t + 7] = 3, 1
        s.run(gr, wl, entry=at, model=False)
        s.check(16, 16 * n, port=wl == 0)
    # integer and floating-point operations
    n = 256 if not big else 512
    batches = 2 if not big else 1
    for b in range(batches):
        a = rng.integers(0, 2**32, 3 * n, dtype=np.uint64)
        a[::3] = (a[::3].astype(np.int64) << 32 >> 32) >> rng.integers(0, 30, n)
        a[n:n + 32] = a[0:32]
        a[1:7] = [0x4F000000, 0xCF000000, 0x7FFFFFFF, 0x80000000, 0, 0xFFFFFFFF]
        s.code(k_alu()); s.args(0, 3 * n, n)
        s.mem(0, a, port=b == 0 and not big)
        s.run(n // L, 0); s.check(3 * n, 24 * n) if not big else s.check(3 * n, 2048)
    s.code(k_fp(), at=512)
    for b in range(4 if s.name == 'a' else 1):
        s.args(0, 3 * n, n)
        s.mem(0, fp_operands(rng, n))
        s.run(n // L // 2, 1, entry=512)
        s.check(3 * n, FPN * n if not big else 2048)
    if not big:
        s.code(k_fphash())
        for a, o in ((0x81FFFFFF, 0x3E000000), (0x80FFFFFF, 0x3F000000), (0x83FC01FF, 0x3C000000), (0xFFFFFFFF, 0), (0x807FFFFF, 0x3F800000))[: 5 if s.name == 'a' else 2]:
            s.args(0, 64, a, o, int(rng.integers(2**31)), 0x80000000 if o == 0x3F000000 else 0)
            s.run(4 * s.cores, 1); s.check(64, 8 * s.cores * L)
    # divergent loop
    it = 40 if not big else 24
    s.code(k_mandel(it)); s.args(32, 0, *fbits([0.16, -2.0, -1.25]))
    gr = max(4, 256 // L) if not big else 3 * s.cores
    s.run(gr, 0); s.check(32, gr * L)
    assert len(set(s.m.g[32:32 + gr * L])) > 8
    # whole scratchpad, last lines of the global memory; one group in the slots of a full machine or more
    per = s.m.share // L                                   # words per thread
    rounds, stride = (per, 1) if not big else (8, per // 8)
    s.code(k_local(rounds, stride, s.words))
    for wl in range(s.wmax + 1) if not big else (s.wmax,):
        gr = (W * s.cores >> wl) + 1 if not big else 3
        n = s.threads(gr, wl)
        s.args(s.words - n); s.run(gr, wl); s.check(s.words - n, n)
    if big:
        s.code(k_sort()); s.args(0, 1024); s.mem(0, rng.integers(0, 2**32, 64, dtype=np.uint64))
        s.run(1, 1); s.check(1024, 64, port=True)
        s.code(Rand(rng, 6, 2).k); s.args(0, 64); s.mem(0, rng.integers(0, 2**32, 64, dtype=np.uint64)); s.fill(64, 12 * 2048, 0x5A5A5A5A)
        s.run(32, 1); s.check(64, 12 * 2048)
        for bad, err in ((nest(s.sdepth), 0), (nest(s.sdepth + 1), 1)):
            s.code(err_prog(bad)); s.args(64); s.fill(64, 4 * L, 7)
            if err:
                for t in range(4 * L):
                    s.m.g[64 + t] = 7 if (t // L) & 1 else t + 1000
            s.run(4, 0, err=err, model=not err); s.check(64, 4 * L)
        s.host_ends()
        gr = 2 * W * s.cores + 76                          # twice the machine
        s.code(k_full(12)); s.args(1024); s.fill(1024, gr * L, 0)
        s.run(gr, 0); s.hash(1024, gr * L)
        s.fill(1024, gr * L, 0)                            # reset in the middle, then the whole kernel again
        s.put("l", s.launch(gr, 0)); s.put("k", 700, s.launch(gr, 0)); s.put("g", 0)
        s.m.run(gr, 0); s.hash(1024, gr * L)
        return
    # scratchpad, barriers, all group sizes; more groups than fit at once
    s.code(k_sort())
    for wl in range(s.wmax + 1):
        gr = (W * s.cores >> wl) + 2 if s.name == 'a' or wl == 0 else s.cores + 1
        n = s.threads(gr, wl)
        s.args(0, 1024); s.mem(0, rng.integers(0, 2**32, n, dtype=np.uint64))
        s.run(gr, wl); s.check(1024, n)
    # matrix product, n-body: strided loads, bank conflicts, guarded exit
    a = fbits(rng.normal(0, 1, 512))
    s.code(k_matmul(16)); s.args(0, 256, 512); s.mem(0, a); s.run(-(-256 // (2 * L)), 1); s.check(512, 256)
    s.code(k_nbody(16)); s.args(0, 64); s.mem(0, fbits(rng.normal(0, 2, 64))); s.run(-(-16 // L), 0); s.check(64, 64, port=True)
    # random and equal addresses
    s.code(k_gather())
    for wl in range(s.wmax + 1):
        gr = (W * s.cores >> wl) + 1
        n = s.threads(gr, wl)
        idx = rng.integers(0, 256, n)
        idx[: n // 4] = idx[0]
        s.args(0, 512, 1024, 768); s.mem(0, idx); s.mem(512, rng.integers(0, 2**32, 256, dtype=np.uint64))
        s.fill(768, 256, 0)
        s.run(gr, wl); s.check(1024, 4 * n); s.check(768, min(n, 256))
    # random programs
    cnt = 0
    for i in range(40):
        s.m.maxssy = 0
        k = Rand(rng, int(rng.integers(2, 9)), int(rng.integers(1, 4))).k
        w = k.words()
        if len(w) > 1024:
            continue
        s.longest = max(getattr(s, "longest", 0), len(w))
        cnt += 1
        s.code(w)
        wl = int(rng.integers(0, s.wmax + 1))
        gr = max(1, min(384 // (L << wl), int(rng.integers(1, (3 * W * s.cores >> wl) + 2))))
        n = s.threads(gr, wl)
        s.args(0, 64); s.mem(0, rng.integers(0, 2**32, 64, dtype=np.uint64)); s.fill(64, 12 * n, 0x5A5A5A5A)
        s.run(gr, wl); s.check(64, 12 * n)
        assert s.m.maxssy + L - 1 <= s.sdepth
    print(f"  {cnt} random programs, longest {s.longest} instructions")
    # stack: SDEPTH entries are fine, one more is an error; SYNC without an entry; undefined ops. A second warp type
    # (thread number >= limit) runs normally next to the failing ones.
    gr = 2 * W * s.cores
    n = gr * L
    for bad, err in ((nest(s.sdepth), 0), (nest(s.sdepth + 1), 1), (lambda k: k.SYNC(), 2), (lambda k: k.emit(6), 4), (lambda k: k.emit(63), 4),
                     (lambda k: k.emit(11), 4), (lambda k: k.emit(28), 4), (lambda k: k.emit(42), 4), (lambda k: k.emit(52), 4)):
        s.code(err_prog(bad)); s.args(64); s.fill(64, n, 7)
        if err:
            for t in range(n):
                s.m.g[64 + t] = 7 if (t // L) & 1 else t + 1000
        s.run(gr, 0, err=err, model=not err); s.check(64, n)
    # overflow of a divergence push with a full stack
    def full_div(k):
        nest(0)(k)
        for i in range(s.sdepth):
            k.SSY("ok")
        k.S2R(4, 0); k.ISET(1, 4, "eq", imm(0)); k.BRA("ok", p=1)
    s.code(err_prog(full_div)); s.fill(64, n, 7)
    for t in range(n):
        s.m.g[64 + t] = 7 if (t // L) & 1 else t + 1000
    s.run(gr, 0, err=1, model=False); s.check(64, n)
    # no groups at all, then the sticky error is gone
    s.run(0, 0); s.check(64, n)
    rates(s)
    # host reads while a kernel runs, and resets in the middle of a kernel
    s.code(k_mandel(60)); s.args(2048, 0, *fbits([0.05, -1.0, -0.3]))
    s.mem(0, rng.integers(0, 2**32, 64, dtype=np.uint64))
    gr = 4 * W * s.cores
    s.m.run(gr, 0)
    s.put("l", s.launch(gr, 0)); s.put("h", 0, 16, *s.m.g[0:16])
    w = [int(x) for x in rng.integers(0, 2**32, 32, dtype=np.uint64)]
    s.m.g[64:96] = w
    s.put("w", 64, 32, *w); s.put("C", 4, 1024); s.put("g", 0); s.check(2048, gr * L); s.check(64, 32)
    s.m.args[0:2] = [1024, 0]                              # the write that had to wait moves the results of the next run
    s.fill(1024, gr * L, 0)
    s.m.run(gr, 0)
    s.put("l", s.launch(gr, 0)); s.put("I", 0, 1 << 58); s.put("g", 0); s.check(1024, gr * L)
    # a read is dropped by reset
    for off in range(16):
        s.put("r", off, off); s.check(2 * off, 2, port=True)
    s.host_ends()
    # reset with an error pending
    s.code(err_prog(lambda k: k.SYNC())); s.args(64)
    s.put("l", s.launch(4, 0)); s.put("k", 400, s.launch(4, 0)); s.put("g", 2)
    # many groups, up to the largest number
    gr = 65535 if s.name == "a" else 1000
    s.code(k_groups()); s.args(512); s.fill(512, 4096, 0); s.put("t", 3000000); s.run(gr, 0); s.put("t", 200000)
    s.check(512, 128); s.hash(512, 4096)
    # reset: one clock at every offset of a short kernel with loads, stores, barriers and divergence; then run it whole
    s.code(k_sort())
    wl, gr = 1, 3 * s.cores
    n = s.threads(gr, wl)
    s.args(0, 1024); s.mem(0, rng.integers(0, 2**32, n, dtype=np.uint64))
    resets(s, gr, wl, 1024, n)
    deep(s, W * s.cores, 1024)
    edges(s)


def arithmetic_boundaries(s):
    """Check FRCP, FMUL and fused multiply-add with zero addend against independent boundary values."""
    # The last three products straddle the 24-bit rounding midpoint. At the center,
    # (31/16) * (1082401/2097152) = 1 - 2**-25, so nearest-even rounds to the minimum normal.
    pairs = [
        (0x7E7FFFFF, 0x3F800000), (0x7E800000, 0x3F800000), (0x7E800001, 0x3F800000),
        (0x00800000, 0x3F7FFFFF), (0x00FFFFFF, 0x3F000000), (0x00800001, 0x3F7FFFFE),
        (0x00800000, 0x3F7FFFFE), (0x00800000, 0x3F800000), (0x00800001, 0x3F800000),
        (0x00F80000, 0x3F042107), (0x00F80000, 0x3F042108), (0x00F80000, 0x3F042109),
    ]
    rows = [(a | sign, b, sign) for sign in (0, 0x80000000) for a, b in pairs]
    n = len(rows)
    assert n % s.lanes == 0
    s.code(k_fp())
    s.args(0, 3 * n, n)
    s.mem(0, [row[i] for i in range(3) for row in rows])
    s.fill(3 * n, FPN * n, 0xDEADBEEF)
    s.run(n // s.lanes, 0)
    for i, (a, b, sign) in enumerate(rows):
        x = float(np.uint32(a).view(np.float32))
        y = float(np.uint32(b).view(np.float32))
        product = x * y  # binary64 holds the exact product of two binary32 significands
        expected = int(np.float32(product).view(np.uint32))
        if abs(product) < 2.0**-126:
            expected = sign | (0x00800000 if abs(product) >= 2.0**-126 - 2.0**-151 else 0)
        base = 3 * n + FPN * i
        assert s.m.g[base] == s.m.g[base + 2] == expected, (hex(a), hex(b), hex(expected))
        reciprocal = s.m.g[base + 7]
        if abs(x) >= 2.0**126:
            assert reciprocal == sign | (0x00800000 if abs(x) == 2.0**126 else 0)
        else:
            r = float(np.uint32(reciprocal).view(np.float32))
            assert abs(r * x - 1.0) < 2.0**-7.9, (hex(a), hex(reciprocal))
    s.check(3 * n, FPN * n, port=True)


def edges(s):
    """limits of the number range, guards that must be ignored, core and slot numbers"""
    L, W = s.lanes, s.warps
    arithmetic_boundaries(s)
    rows = [r[:3] for r in EDGE] + ZEROS * 2
    n = len(rows)
    s.code(k_fp()); s.args(0, 3 * n, n); s.mem(0, [r[i] for i in range(3) for r in rows])
    s.run(n // L, 0); s.check(3 * n, FPN * n)
    assert [s.m.g[3 * n + FPN * i] for i in range(len(EDGE))] == [r[3] for r in EDGE]
    assert [s.m.g[3 * n + FPN * i + j] >> 31 for j in (3, 4) for i in range(len(EDGE), len(EDGE) + 4)] == [0, 1, 1, 1, 0, 0, 0, 1]
    for k, wl in ((k_guard(), 0), (k_guard(), 1), (k_guard_bar(), 1)):
        n = s.threads(4 * s.cores, wl)
        s.code(k); s.args(64); s.fill(64, n, 7); s.run(4 * s.cores, wl); s.check(64, n)
    # as many groups of one warp as there are slots, all under way together: every number must be seen, whoever gets which group
    s.code(k_place()); s.args(64); s.fill(64, 32, 0)
    for i in [*range(s.cores), *range(16, 16 + W)]:
        s.m.g[64 + i] = 1
    s.run(W * s.cores, 0, model=False); s.check(64, 32)


def every_operation(s):
    """one checked pass over all opcodes, special registers, error bits and host accesses during a kernel"""
    rng, L, W = s.rng, s.lanes, s.warps
    # special registers, entry at the end of the instruction memory
    w = k_special().words()
    at = 1024 - len(w)
    s.code(w, at)
    s.args(16, 0x11111111, 0x22222222, 0x33333333, 0x44444444, L.bit_length() - 1, s.cores, W)
    n = s.threads(3, 1)
    s.fill(16, 16 * n, 0xDEADBEEF)
    s.m.run(3, 1, at)
    for t in range(n):
        s.m.g[16 + 16 * t + 6], s.m.g[16 + 16 * t + 7] = 3, 1
    s.run(3, 1, entry=at, model=False)
    s.check(16, 16 * n)
    # integer operations: random operands of all magnitudes, equal ones, and the ends of the range
    n = 32
    a = rng.integers(0, 2**32, 3 * n, dtype=np.uint64)
    a[::3] = (a[::3].astype(np.int64) << 32 >> 32) >> rng.integers(0, 30, n)
    a[n:n + 4] = a[0:4]
    a[5:11] = [0x4F000000, 0xCF000000, 0x7FFFFFFF, 0x80000000, 0, 0xFFFFFFFF]
    s.code(k_alu()); s.args(0, 3 * n, n)
    s.mem(0, a)
    s.run(n // L, 0); s.check(3 * n, 24 * n)
    # gather, scatter and equal addresses, then the whole scratchpad
    n = s.threads(W * s.cores + 1, 0)
    idx = rng.integers(0, 256, n)
    idx[: n // 4] = idx[0]
    s.code(k_gather())
    s.args(0, 512, 1024, 768); s.mem(0, idx); s.mem(512, rng.integers(0, 2**32, 256, dtype=np.uint64)); s.fill(768, 256, 0)
    s.run(W * s.cores + 1, 0); s.check(1024, 4 * n); s.check(768, min(n, 256))
    n = s.threads(3, s.wmax)
    s.code(k_local(s.m.share // L, 1, s.words)); s.args(s.words - n)
    s.run(3, s.wmax); s.check(s.words - n, n)
    # stack overflow and SYNC without an entry
    for bad, err in ((nest(s.sdepth + 1), 1), (lambda k: k.SYNC(), 2)):
        s.code(err_prog(bad)); s.args(64); s.fill(64, 4 * L, 7)
        for t in range(4 * L):
            s.m.g[64 + t] = 7 if (t // L) & 1 else t + 1000
        s.run(4, 0, err=err, model=False); s.check(64, 4 * L)
    # host reads and writes of the global memory during a kernel; an argument write waits for its end and moves the
    # results of the next run, during which an instruction write waits
    gr = 4 * W * s.cores
    s.code(k_mandel(60)); s.args(2048, 0, *fbits([0.05, -1.0, -0.3]))
    s.mem(0, rng.integers(0, 2**32, 64, dtype=np.uint64))
    s.fill(2048, gr * L, 0)
    s.m.run(gr, 0)
    s.put("l", s.launch(gr, 0)); s.put("h", 0, 16, *s.m.g[0:16])
    w = [int(x) for x in rng.integers(0, 2**32, 32, dtype=np.uint64)]
    s.m.g[64:96] = w
    s.put("w", 64, 32, *w); s.put("C", 4, 1024); s.put("g", 0); s.check(2048, gr * L); s.check(64, 32)
    s.m.args[0:2] = [1024, 0]
    s.fill(1024, gr * L, 0)
    s.m.run(gr, 0)
    s.put("l", s.launch(gr, 0)); s.put("I", 0, 1 << 58); s.put("g", 0); s.check(1024, gr * L)
    # instruction 0 is EXIT now: the write has arrived and a run stores nothing
    s.fill(1024, gr * L, 5)
    s.run(gr, 0, model=False); s.check(1024, gr * L)
    # reads dropped by a reset
    for off in range(0, 16, 5):
        s.put("r", off, off); s.check(2 * off, 2, port=True)


def ordinary(s):
    """Short regression for each implemented geometry, using the same scalar oracle as the extended suite."""
    lanes = s.lanes
    slots = s.warps * s.cores
    threads = lanes * slots
    if s.name == "d":
        # A full group per core, including the last word of the final bank.
        base = s.words - threads
        s.code(k_full(1))
        s.args(base)
        s.fill(base, threads, 0xFEEDCAFE)
        s.run(s.cores, s.wmax)
        s.check(base, threads)
        return

    s.fill(0, s.words, 0)
    s.host_ends()
    if s.name in ("a", "b"):
        edges(s)
        s.code(k_sort())
        s.args(0, 1024)
        s.mem(0, s.rng.integers(0, 2**32, threads, dtype=np.uint64))
        s.run(s.cores, s.wmax)
        s.check(1024, threads)
    else:
        s.code(k_min())
        s.args(2 * lanes)
        s.mem(2 * lanes, s.rng.integers(0, 2**32, 2 * lanes, dtype=np.uint64), port=True)
        s.run(1, 1)
        s.check(0, 2 * lanes)

    # The first group stores a result. The second traps on an illegal instruction
    # and leaves its output sentinel in place. Reset clears the error for relaunch.
    s.code(err_prog(lambda k: k.emit(6)))
    s.args(0)
    s.fill(0, 2 * lanes, 7)
    for lane in range(lanes):
        s.m.g[lane] = lane + 1000
    launch = s.launch(2, 0)
    s.put("l", launch)
    s.put("k", 300, launch)
    s.put("g", 4)
    s.check(0, 2 * lanes)
    s.resets = (1, 26, 65, 96)
    deep(s, slots, 0)
    if s.name == "a":
        every_operation(s)


CFG = dict(
    a=dict(seed=1, cores=2, lanes=4, warps=4, slines=64, sdepth=16, gbanks=2, glines=1024),
    b=dict(seed=2, cores=3, lanes=8, warps=8, slines=32, sdepth=16, gbanks=4, glines=512),
    c=dict(seed=4, cores=1, lanes=4, warps=2, slines=2, sdepth=2, gbanks=2, glines=2),
    e=dict(seed=5, cores=1, lanes=16, warps=2, slines=512, sdepth=32, gbanks=2, glines=32),
    d=dict(seed=3, cores=32, lanes=32, warps=16, slines=1024, sdepth=64, gbanks=8, glines=2048),
)

if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--mode", choices=("ordinary", "extended", "both"), default="both")
    parser.add_argument("configs", nargs="*", metavar="CFG", help="configuration(s) a through e; default: all")
    args = parser.parse_args()
    for name in args.configs:
        if name not in CFG:
            parser.error(f"unknown configuration: {name}")

    selftest(4000)
    for nm in args.configs or CFG:
        modes = ("ordinary", "extended") if args.mode == "both" else (args.mode,)
        for mode in modes:
            s = Cfg(nm, **CFG[nm])
            if mode == "ordinary":
                ordinary(s)
                prefix = "quick"
            else:
                s.resets = range(5, 400, 37) if nm == "b" else range(1, 321)
                mini(s) if nm in "ce" else suite(s, nm == "d")
                prefix = "vec"
            s.put("E", len(s.out))
            with open(f"{prefix}_{nm}.hex", "w") as stream:
                stream.write("\n".join(s.out) + "\n")
            print(f"{mode} {nm}: {len(s.out)} operations, {s.m.count} thread instructions in the model")
