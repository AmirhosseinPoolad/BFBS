#!/usr/bin/env python3
"""gen_rvv.py: writes the programs and expected results for tb_rvv_core.sv (directed, random, encoding, wide, reset, default, cold .hex).

A vector file is a list of 32-bit words, a sequence of commands for the bench:
  1 addr n seed mode      fill n words from byte address addr on with the generator below
  2 pc n words...         load a program
  3 pc cause halt_pc max  run it; max > 0: limit for the clocks from start to halted
  4 addr n hashes...      compare n blocks of 128 bytes with their hashes
  5 pc clocks             start and reset (one clock) after the given number of clocks
  6                       reset for one clock while halted
  7                       sweep resets across a host DMEM write commit
  f n                     end; n = number of commands before
Expected values come from rvv_model.py. Memory and registers live on from one program to the next."""

import random
import sys
from rvv_model import Model, Unknown, M32

# ------------------------------------------------------------------------------------------------ encodings


def r_type(op, rd, f3, rs1, rs2, f7):
    return f7 << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 | rd << 7 | op


def i_type(op, rd, f3, rs1, imm):
    return (imm & 0xfff) << 20 | rs1 << 15 | f3 << 12 | rd << 7 | op


def addi(rd, rs1, imm): return i_type(0x13, rd, 0, rs1, imm)
def lui(rd, v): return (v & 0xfffff) << 12 | rd << 7 | 0x37
def lw(rd, rs1, imm): return i_type(0x03, rd, 2, rs1, imm)
def store(f3, rs2, rs1, imm): return (imm >> 5 & 127) << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 | (imm & 31) << 7 | 0x23
def sw(rs2, rs1, imm): return store(2, rs2, rs1, imm)


def branch(f3, rs1, rs2, off):
    return (off >> 12 & 1) << 31 | (off >> 5 & 63) << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 | (off >> 1 & 15) << 8 | (off >> 11 & 1) << 7 | 0x63


def jal(rd, off):
    return (off >> 20 & 1) << 31 | (off >> 1 & 1023) << 21 | (off >> 11 & 1) << 20 | (off >> 12 & 255) << 12 | rd << 7 | 0x6f


def li(rd, v):
    v &= M32
    if v < 2048 or v >= M32 - 2047:
        return [addi(rd, 0, v)]
    return [lui(rd, (v + 0x800) >> 12)] + ([addi(rd, rd, v)] if v & 0xfff else [])


def csrw(csr, rs1): return i_type(0x73, 0, 1, rs1, csr)
def csrr(rd, csr): return i_type(0x73, rd, 2, 0, csr)


ECALL = 0x73
LM = {1: 0, 2: 1, 4: 2, 8: 3, 0.5: 7, 0.25: 6}


def vtype(sew, lmul, ta=0): return ta << 6 | {8: 0, 16: 1, 32: 2}[sew] << 3 | LM[lmul]
# vsetvli(30, 0, ...): vl = VLMAX. With rd = rs1 = 0 vl is kept, and another VLMAX sets vill
def vsetvli(rd, rs1, sew, lmul, ta=0): return vtype(sew, lmul, ta) << 20 | rs1 << 15 | 7 << 12 | rd << 7 | 0x57
def vsetivli(rd, n, sew, lmul): return 3 << 30 | vtype(sew, lmul) << 20 | n << 15 | 7 << 12 | rd << 7 | 0x57
def vop(f6, f3, vd, vs2, s1, vm=1): return f6 << 26 | vm << 25 | vs2 << 20 | (s1 & 31) << 15 | f3 << 12 | vd << 7 | 0x57


VV, VI, VX, MVV, MVX = 0, 3, 4, 2, 6
W = {8: 0, 16: 5, 32: 6}


def vmem(load, eew, v, rs1, mop=0, rs2=0, vm=1, nf=0):
    return nf << 29 | mop << 26 | vm << 25 | rs2 << 20 | rs1 << 15 | W[eew] << 12 | v << 7 | (0x07 if load else 0x27)


# ------------------------------------------------------------------------------------------------ data


def xorshift(s):
    s ^= s << 13 & M32
    s ^= s >> 17
    s ^= s << 5 & M32
    return s


def fill_words(n, seed, mode):
    """mode 0: random; 1: a quarter of the bytes replaced by 00, 7f, 80 or ff; 2: words of extreme halves"""
    s, out = seed, []
    for _ in range(n):
        s = xorshift(s)
        w = s
        s = xorshift(s)
        if mode == 1:
            for k in range(4):
                if s >> (4 * k) & 3 == 0:
                    w = w & ~(255 << 8 * k) | [0, 0x7f, 0x80, 0xff][s >> (4 * k + 2) & 3] << 8 * k
        elif mode == 2:
            w = [0, 0x7fff, 0x8000, 0xffff][s & 3] << 16 | [0, 0x7fff, 0x8000, 0xffff, 1, 0xff00, 0x7f80, 0x80ff][s >> 2 & 7]
        out.append(w & M32)
    return out


def hash_block(ws):
    h = 0x811c9dc5
    for w in ws:
        h = ((h << 5 | h >> 27) & M32) ^ w
        h = h * 0x9e3779b1 & M32
    return h


class File:
    def __init__(self, lanes, dmem_words, seed):
        self.m = Model(lanes, dmem_words)
        self.out, self.cmds, self.rnd = [], 0, random.Random(seed)
        self.progs = []
        self.lanes = lanes

    def cmd(self, *w):
        self.out += [x & M32 for x in w]
        self.cmds += 1

    def fill(self, addr, n, mode=1):
        seed = self.rnd.randrange(1, 1 << 32)
        self.cmd(1, addr, n, seed, mode)
        for k, w in enumerate(fill_words(n, seed, mode)):
            self.m.wr(addr + 4 * k, 4, w)

    def load(self, words, pc=0):
        self.cmd(2, pc, len(words), *words)
        for k, w in enumerate(words):
            self.m.imem[(pc // 4 + k) % len(self.m.imem)] = w

    def run(self, pc=0, limit=0):
        cause, at = self.m.run(pc)
        self.cmd(3, pc, cause, at, limit)
        return cause

    def check(self, addr, nbytes):
        n = nbytes // 128
        hs = []
        for k in range(n):
            hs.append(hash_block([self.m.rd(addr + 128 * k + 4 * i, 4) for i in range(32)]))
        self.cmd(4, addr, n, *hs)

    def abort(self, clocks, pc=0):
        self.cmd(5, pc, clocks)
        self.m.reset()

    def reset(self):
        self.cmd(6)
        self.m.reset()

    def write(self, name):
        self.out += [15, self.cmds]
        with open(name, "w") as f:
            f.write("".join("%08x\n" % w for w in self.out))
        print(name, len(self.out), "words,", self.cmds, "commands")


# ------------------------------------------------------------------------------------------------ random programs

ALU_VV = [0, 2, 4, 5, 6, 7, 9, 10, 11, 23, 24, 25, 26, 27, 28, 29, 32, 33, 34, 35, 37, 40, 41, 42, 43, 44, 45, 46, 47]
ALU_VX = ALU_VV + [3, 12, 14, 15, 30, 31]
ALU_VI = [0, 3, 9, 10, 11, 12, 14, 15, 23, 24, 25, 28, 29, 30, 31, 32, 33, 37, 40, 41, 42, 43, 44, 45, 46, 47, 39]
MUL = [36, 37, 38, 39, 41, 43, 45, 47]
WIDE = [48, 49, 50, 51, 52, 53, 54, 55, 56, 58, 59, 60, 61, 62, 63]


class Prog:
    """Builds a program and runs it on a copy of the model at the same time, so that only legal instructions are chosen."""

    def __init__(self, f):
        self.f, self.m, self.rnd = f, f.m, f.rnd
        self.words = []

    def legal(self, w):
        m = self.m
        keep = (list(m.x), m.vl, m.sew, m.lmul8, m.vtype, m.vill, m.vxrm, m.vxsat)
        old = m.get, m.put, m.wr, m.putbit, m.note, m.v, m.rd, m.bit
        # a dry run: no element is stored, vl = 0 keeps it short
        m.vl = 0
        m.note = lambda name: None
        m.v = [bytearray(v) for v in m.v] if (w >> 26 == 39 or w & 127 in (7, 0x27)) else m.v
        mem = None
        if w & 127 == 0x27:
            m.wr = lambda a, n, v: None
        try:
            m.execute(w, 0)
            ok = True
        except Exception as e:
            if type(e).__name__ != "Illegal":
                raise
            ok = False
        m.get, m.put, m.wr, m.putbit, m.note, m.v, m.rd, m.bit = old
        m.x, m.vl, m.sew, m.lmul8, m.vtype, m.vill, m.vxrm, m.vxsat = keep
        return ok

    def add(self, *ws):
        """append and execute"""
        for w in ws:
            pc = self.base + 4 * len(self.words)
            self.m.imem[pc // 4 % len(self.m.imem)] = w
            self.words.append(w)
            r = self.m.step(pc)
            assert r is None, "%08x at %x" % (w, pc)

    def vreg(self, n=1):
        """registers in use are few, so that instructions depend on each other"""
        return self.rnd.choice(self.pool) // n * n

    def config(self):
        r = self.rnd
        sew = r.choice([8, 16, 32])
        lmul = r.choice([x for x in LM if sew <= 32 * x] + [1, 1, 2, 4])
        vm = self.m.vlenb * 8 * lmul // sew
        k = r.random()
        if k < 0.45:
            avl = vm + r.choice([0, 0, 1, 1000])
        elif k < 0.55:
            avl = r.choice([0, 1, 2, vm - 1])
        else:
            avl = r.randrange(1, int(vm) + 1)
        k = r.random()
        if k < 0.1:
            self.add(vsetvli(r.choice([1, 2]), 0, sew, lmul, r.randrange(4)))
        elif k < 0.2:
            self.add(vsetivli(r.choice([0, 1]), r.randrange(32), sew, lmul))
        elif k < 0.3:
            self.add(*li(2, int(avl)), *li(3, vtype(sew, lmul)), r_type(0x57, 1, 7, 2, 3, 0x40))
        else:
            self.add(*li(2, int(avl)), vsetvli(r.choice([0, 1]), 2, sew, lmul, r.randrange(4)))

    def scalar(self):
        r = self.rnd
        k = r.random()
        rd = r.randrange(4, 16)
        if k < 0.35:
            self.add(*li(rd, r.choice([r.getrandbits(32), r.randrange(0, 200), r.choice([0, 0x7f, 0x80, 0xff, 0x7fff, 0x8000, 0xffff,
                                                                                         0x7fffffff, 0x80000000, 0xffffffff])])))
        elif k < 0.6:
            f3 = r.randrange(8)
            self.add(r_type(0x33, rd, f3, r.randrange(32), r.randrange(32), r.choice([0, 32]) if f3 in (0, 5) else 0))
        elif k < 0.75:
            f3 = r.randrange(8)
            imm = r.randrange(32) | (r.choice([0, 0x400]) if f3 == 5 else 0) if f3 in (1, 5) else r.randrange(4096)
            self.add(i_type(0x13, rd, f3, r.randrange(32), imm))
        elif k < 0.83:
            self.add(i_type(0x03, rd, r.choice([0, 1, 2, 4, 5]), r.randrange(32), r.randrange(4096)))
        elif k < 0.91:
            self.add(store(r.randrange(3), r.randrange(32), r.randrange(32), r.randrange(4096)))
        elif k < 0.93:
            self.add(r.randrange(1 << 20) << 12 | rd << 7 | 0x17)
        elif k < 0.95:
            self.add(0x0ff0000f)
        elif k < 0.97:
            self.add(i_type(0x73, rd, r.choice([1, 2, 3, 5, 6, 7]), r.randrange(32), r.choice([9, 10, 15])))
        elif k < 0.98:
            self.add(csrr(rd, r.choice([0xc20, 0xc21, 0xc22])))
        else:
            # forward jump or branch over words that must not run
            n = r.randrange(1, 4)
            here = self.base + 4 * len(self.words)
            j = r.randrange(3)
            if j == 0:
                ws = [jal(rd, 4 * n + 4)]
            elif j == 1:
                ws = [0x17 | 16 << 7, i_type(0x67, rd, 0, 16, 4 * n + 8 + r.randrange(2))]
            else:
                ws = [branch(r.choice([0, 1, 4, 5, 6, 7]), r.randrange(32), r.randrange(32), 4 * n + 4)]
            skipped = [addi(r.randrange(4, 16), r.randrange(32), r.randrange(4096)) for _ in range(n)]
            pc = here
            for k, w in enumerate(ws + skipped):
                self.m.imem[(pc // 4 + k) % len(self.m.imem)] = w
            end = here + 4 * len(ws + skipped)
            self.words += ws + skipped
            while pc != end:
                assert self.m.step(pc) is None
                pc = self.m.next

    def vector(self):
        r, m = self.rnd, self.m
        for _ in range(200):
            vm = r.choice([1, 1, 0])
            vd, s2, s1 = self.vreg(), self.vreg(), self.vreg()
            e = max(1, m.lmul8 // 8)
            if r.random() < 0.9:
                vd, s2, s1 = vd // e * e, s2 // e * e, s1 // e * e
            xs = r.choice([r.randrange(32), r.randrange(4, 16), r.choice([17, 18, 19])])
            k = r.random()
            if k < 0.12:
                w = vop(r.choice(ALU_VV), VV, vd, s2, s1, vm)
            elif k < 0.24:
                w = vop(r.choice(ALU_VX), VX, vd, s2, xs, vm)
            elif k < 0.34:
                w = vop(r.choice(ALU_VI), VI, vd, s2, r.randrange(32), vm)
            elif k < 0.48:
                w = vop(r.choice(MUL), r.choice([MVV, MVV, MVX]), vd, s2, r.choice([s1, xs]), vm)
            elif k < 0.58:
                w = vop(r.choice(WIDE), r.choice([MVV, MVX]), self.vreg(2 * e), r.choice([s2, self.vreg(2 * e)]), r.choice([s1, xs]), vm)
            elif k < 0.64:
                w = vop(r.randrange(8), MVV, self.vreg(), s2, self.vreg(), vm)
            elif k < 0.69:
                w = vop(r.choice([14, 15]), MVX, vd, s2, xs, vm)
            elif k < 0.72:
                w = r.choice([vop(16, MVX, self.vreg(), 0, xs), vop(16, MVV, r.randrange(4, 16), self.vreg(), 0)])
            elif k < 0.75:
                w = vop(16, MVV, r.randrange(4, 16), self.vreg(), r.choice([16, 17]), vm)
            elif k < 0.78:
                w = vop(18, MVV, vd, r.choice([s2, self.vreg()]), r.choice([4, 5, 6, 7]), vm)
            elif k < 0.82:
                w = r.choice([vop(20, MVV, self.vreg(), self.vreg(), r.choice([1, 2, 3]), vm), vop(20, MVV, vd, self.vreg(), 16, vm),
                              vop(20, MVV, vd, 0, 17, vm)])
            elif k < 0.86:
                w = vop(r.randrange(24, 32), MVV, self.vreg(), self.vreg(), self.vreg())
            else:
                load = r.random() < 0.55
                mop = r.choice([0, 0, 0, 1, 2, 2, 3])
                eew = r.choice([8, 16, 32])
                if mop == 0 and r.random() < 0.25:
                    nf = r.choice([0, 1, 3, 7])
                    w = r.choice([vmem(load, 8, self.vreg(nf + 1), xs, 0, 8, 1, nf), vmem(load, 8, self.vreg(), xs, 0, 11)])
                    if load and w >> 20 & 31 == 8:
                        w |= r.choice([0, 5, 6]) << 12
                else:
                    g = max(1, m.lmul8 * eew // m.sew // 8)
                    data = vd if mop & 1 else self.vreg(min(g, 8))
                    w = vmem(load, eew, data, xs, mop, self.vreg(min(g, 8)) if mop & 1 else xs if mop == 0 else r.randrange(32), vm)
                    if mop == 0:
                        w &= ~(31 << 20)
            if self.legal(w):
                break
        else:
            return
        self.add(w)

    def attempt(self, what):
        """drop an instruction that loads from memory without defined contents (default size only)"""
        m = self.m
        keep = [bytearray(v) for v in m.v], list(m.x), len(self.words)
        try:
            what()
        except Unknown:
            m.v, m.x = keep[0], keep[1]
            del self.words[keep[2]:]

    def dump(self, area):
        """all vector and scalar registers to memory; uses x31"""
        self.add(*li(31, area))
        for g in range(4):
            self.add(vmem(False, 8, 8 * g, 31, 0, 8, 1, 7), addi(31, 31, 2047), addi(31, 31, 8 * self.m.vlenb - 2047))
        for k in range(1, 31):
            self.add(sw(k, 31, 4 * k))
        for k, c in enumerate([9, 10, 0xc20, 0xc21]):
            self.add(csrr(1, c), sw(1, 31, 128 + 4 * k))


def random_program(f, n, pc, size, area, scalar=0.2, check=True):
    """n instructions, then the registers to `area`; the generator executes them while choosing, the bench gets the finished program"""
    m = f.m
    if f.rnd.random() < 0.5:
        f.fill(f.rnd.randrange(size // 4) * 4, 128, f.rnd.randrange(3))
    state = snapshot(m)
    p = Prog(f)
    p.base = pc
    p.pool = f.rnd.choice([list(range(32)), [0, 1, 2, 3, 4, 8, 9, 16], [0, 4, 8, 12, 16, 20, 24, 28], [0, 8, 16, 24], [0, 1, 2, 3, 6, 7]])
    p.add(*li(17, f.rnd.randrange(size)), *li(18, f.rnd.randrange(size)), *li(19, f.rnd.randrange(8)))
    if f.rnd.random() < 0.3:
        p.add(i_type(0x73, 0, 5, f.rnd.randrange(8), 15))
    p.config()
    for _ in range(n):
        k = f.rnd.random()
        if k < 0.12:
            p.config()
        elif k < 0.12 + scalar:
            p.attempt(p.scalar)
        else:
            p.attempt(p.vector)
    p.dump(area)
    words = p.words + [ECALL]
    seen = m.seen
    restore(m, state)
    f.load(words, pc)
    assert f.run(pc) == 1
    # memory lives on, so stores of the programs between two complete comparisons are seen, too
    if check:
        f.check(0, size)
    else:
        f.check(area, 34 * m.vlenb // 128 * 128)


def snapshot(m):
    return ([bytearray(v) for v in m.v], bytearray(m.mem), list(m.imem), list(m.x), m.vl, m.sew, m.lmul8, m.vtype, m.vill, m.vxrm, m.vxsat,
            dict(m.seen), bytearray(m.known))


def restore(m, s):
    m.v, m.mem, m.imem = [bytearray(v) for v in s[0]], bytearray(s[1]), list(s[2])
    m.x, m.vl, m.sew, m.lmul8, m.vtype, m.vill, m.vxrm, m.vxsat, m.seen = list(s[3]), *s[4:11], dict(s[11])
    m.known = bytearray(s[12])


def dump_program(f, pc, area):
    p = Prog(f)
    p.base = pc
    state = snapshot(f.m)
    p.dump(area)
    restore(f.m, state)
    return p.words + [ECALL]


def random_encodings(f, count, size, area):
    """single vector instruction words with random fields: legal or not is up to the model; the registers are compared after each lot"""
    r = f.rnd
    dump = dump_program(f, 0x1000, area)
    f.load(dump, 0x1000)
    for lot in range(count):
        for _ in range(6):
            sew = r.choice([8, 16, 32])
            lmul = r.choice([x for x in LM if sew <= 32 * x])
            ws = [vsetvli(30, 0, sew, lmul)] if r.random() < 0.93 else [vsetvli(30, 0, 32, 0.5)]
            f.m.setx(0, 0)
            for _ in range(6):
                k = r.random()
                if k < 0.75:
                    w = r.getrandbits(25) << 7 | 0x57
                    if w >> 12 & 7 in (1, 5, 7):
                        w ^= 1 << 12 if w >> 12 & 7 != 7 else 3 << 12
                    if r.random() < 0.5:
                        w |= 1 << 25
                    if r.random() < 0.5:                                 # aligned registers
                        w &= ~(7 << 7 | 7 << 20 | (7 << 15 if w >> 12 & 7 in (0, 2) and w >> 26 not in (16, 18, 20) else 0))
                elif k < 0.85:
                    w = r.getrandbits(25) << 7 | r.choice([0x07, 0x27])
                    if r.random() < 0.8:
                        w &= ~(0xf << 28)
                    if r.random() < 0.5:
                        w &= ~(31 << 20 | 3 << 26)
                    if r.random() < 0.8:
                        w = w & ~(7 << 12) | r.choice([0, 5, 6]) << 12
                elif k < 0.93:
                    w = r.getrandbits(25) << 7 | r.choice([0x33, 0x13, 0x03, 0x23, 0x73, 0x0f, 0x57 | 7 << 12])
                    if r.random() < 0.6 and w & 127 == 0x33:
                        w &= ~(0x5f << 25)
                    if w & 0x7f == 0x73:
                        w = w & 0xfffff | r.choice([9, 10, 15, 8, 0xc20, 0xc21, 0xc22, 0, 1, 0x105]) << 20
                    if w >> 20 == 0xc00 and w & 127 == 0x73:
                        w = 0x100073
                else:
                    w = r.getrandbits(32)
                    if w & 127 in (0x63, 0x6f, 0x67) or (w & 127 == 0x73 and w >> 20 == 0xc00):
                        w = 0
                ws.append(w)
            f.load(ws + [ECALL], 0)
            f.run(0)
        f.run(0x1000)
        f.check(0, size)


# ------------------------------------------------------------------------------------------------ directed programs


def load_registers(f, addr):
    """the register file has no reset: give every vector register a value from memory"""
    ws = li(1, addr) + li(2, 8 * f.m.vlenb)
    for g in range(4):
        ws += [vmem(True, 8, 8 * g, 1, 0, 8, 1, 7), r_type(0x33, 1, 0, 1, 2, 0)]
    f.load(ws + [ECALL])
    f.run()


def every_form(f, size, area, once=False):
    """each arithmetic instruction form at each element width, masked and not, on data rich in extreme values; six results, then a dump;
    once: each form at one element width where it is legal, masked or not"""
    r = f.rnd
    forms = [(x, VV) for x in ALU_VV] + [(x, VX) for x in ALU_VX] + [(x, VI) for x in ALU_VI if x != 39]
    forms += [(x, k) for x in MUL + WIDE for k in (MVV, MVX) if (x, k) != (62, MVV)]
    forms += [(x, MVV) for x in range(8)] + [(14, MVX), (15, MVX)] + [((18, k), MVV) for k in (4, 5, 6, 7)]
    forms += [((20, k), MVV) for k in (1, 2, 3, 16, 17)] + [((16, k), MVV) for k in (0, 16, 17)] + [((16, 0), MVX)]
    todo = [(x, k, sew, vm) for x, k in forms for sew in (8, 16, 32) for vm in (1, 0)]
    r.shuffle(todo)
    p = Prog(f)
    p.base = 0
    if once:
        kept = {}
        for x, k, sew, vm in todo:
            n, sub = x if isinstance(x, tuple) else (x, None)
            # the registers used below are even, so the element width decides
            p.m.vill, p.m.sew, p.m.lmul8 = False, sew, 8
            if (x, k) not in kept and p.legal(vop(n, k, 24 if n == 16 else 2, 0 if n == 23 or (n, k) == (16, MVX) or sub == 17 and n == 20 else 16,
                                                  sub if sub is not None and k == MVV else 20, 1 if n in (16, 23) else vm)):
                kept[x, k] = (x, k, sew, vm)
        assert len(kept) == len(forms)
        todo = list(kept.values())
    lots = 0
    while todo:
        f.fill(r.randrange(size // 4 - 1024) * 4, 256, r.choice([1, 2, 2]))
        f.fill(0x800, 256, lots % 3)
        ws = li(1, r.randrange(size // 128) * 128) + li(2, 8 * f.m.vlenb)
        for g in range(4):
            ws += [vmem(True, 8, 8 * g, 1, 0, 8, 1, 7), r_type(0x33, 1, 0, 1, 2, 0)]
        ws += li(21, r.choice([0x7fffffff, 0x80000000, 0x8080, 0x7f7f, 0xffffffff, r.getrandbits(32)])) + li(22, r.getrandbits(32)) + li(23, r.randrange(40))
        ws += [i_type(0x73, 0, 5, lots % 4 << 1, 15)]
        for vd in (2, 4, 6, 8, 10, 12):                                  # even: also the widened group
            while todo:
                x, k, sew, vm = todo.pop()
                sub = None
                if isinstance(x, tuple):
                    x, sub = x
                vm = 1 if (x, sub) in ((16, 0),) else vm
                s1 = r.randrange(32) if k == VI else r.choice([21, 21, 22, 23]) if k in (VX, MVX) else r.randrange(14, 32)
                if x in (12, 14, 15) and k == VX:
                    s1 = r.choice([23, 23, 22])
                if sub is not None and k == MVV:
                    s1 = sub
                s2 = r.randrange(14, 32) & (30 if 44 <= x < 56 else 31)
                if x == 23 and vm or (x, sub) in ((20, 17),) or (x, k) == (16, MVX):
                    s2 = 0
                d = 24 + vd // 2 if x == 16 and k == MVV else vd
                w = vop(x, k, d, s2, s1, vm)
                p.m.vill, p.m.sew, p.m.lmul8 = False, sew, 8
                if p.legal(w):
                    n = f.m.vlenb * 8 // sew
                    ws += li(20, r.choice([n, n, n - 1, r.randrange(1, n)])) + [vsetvli(0, 20, sew, 1), w]
                    break
        lots += 1
        f.load(ws + [ECALL])
        assert f.run() == 1
        f.load(dump_program(f, 0x1000, area), 0x1000)
        f.run(0x1000)
        f.check(area, 34 * f.m.vlenb // 128 * 128)


def every_access(f, size, area):
    """each vector load and store form with each element and index width, then mask logic and whole register moves; all of memory is compared"""
    r = f.rnd
    f.fill(0, size // 4, 0)
    forms = [(load, eew, mop, 0, sew) for load in (True, False) for mop in (1, 3) for eew in (8, 16, 32) for sew in (8, 16, 32)]
    forms += [(load, eew, 2, 0, eew) for load in (True, False) for eew in (8, 16, 32)]
    forms += [(load, eew, 0, 0, eew) for load in (True, False) for eew in (8, 16, 32)]
    r.shuffle(forms)
    for at in range(0, len(forms), 8):
        ws = li(1, 0x400) + li(2, size // 2 - 1) + li(3, r.choice([3, 5, 12, M32 - 6])) + li(4, 256) + [vsetvli(30, 0, 8, 8), vmem(True, 8, 8, 4)]
        for k, (load, eew, mop, nf, sew) in enumerate(forms[at:at + 8]):
            # index register v8..v15, data in v16 or v24, a group of four registers at most
            ws += li(5, 0x40 * k + 0x410 + r.randrange(4))
            lmul = min(1, 4 * sew // eew) if mop & 1 else 1
            if mop & 1:
                ws += [vsetvli(30, 0, eew, 4), vop(9, VX, 8, 8, 2), vsetvli(30, 0, sew, lmul)]
            else:
                ws += [vsetvli(30, 0, sew, 2)]
            ws += [vmem(load, eew, 16 + 8 * (k % 2), 5, mop, 8 if mop & 1 else 3 if mop == 2 else 0, r.choice([0, 1]))]
        f.load(ws + [ECALL])
        assert f.run() == 1
        f.load(dump_program(f, 0x1000, area), 0x1000)
        f.run(0x1000)
        f.check(0, size)
    f.fill(0, 1024, 0)
    ws = li(1, 0x100) + li(2, 77) + [vsetvli(30, 0, 8, 8)] + [w for g in range(4) for w in (vmem(True, 8, 8 * g, 1), addi(1, 1, 0x180))]
    ws += [vsetvli(30, 2, 8, 1)] + [vop(24 + k, MVV, 1 + k, 16 + k, 24 + k) for k in range(8)]
    ws += [vmem(True, 8, 10, 1, 0, 11), vmem(False, 8, 3, 1, 0, 11), addi(1, 0, 0x40)]
    for n in (1, 2, 4, 8):
        ws += [vop(39, VI, 16, 24, n - 1), vmem(False, 8, 16, 1, 0, 8, 1, n - 1), addi(1, 1, 0x155), vmem(True, 8, 24, 1, 0, 8, 1, n - 1)]
    f.load(ws + [ECALL])
    assert f.run() == 1
    f.load(dump_program(f, 0x1000, area), 0x1000)
    f.run(0x1000)
    f.check(0, size)


def from_the_end(f, size):
    """a long unit-stride access with one behind it that begins at its far end: strided and indexed, store behind load and load behind store.
    The base address lies outside the range of the first access, so only the kind of the second one tells that they may meet"""
    n = 2 * f.m.vlenb                                                    # 32-bit elements in 8 registers
    f.fill(0, size // 4, 0)
    lo, other, out, far = 0x100, 0x900, 0x1000, 0x1800
    ws = li(1, lo) + li(2, lo + 4 * n) + li(9, far) + li(10, (lo - far) & M32) + li(3, M32 - 3) + li(5, other) + li(6, n - 1) + li(7, out) + li(8, 4 * n)
    ws += [vsetvli(30, 0, 32, 8), vmem(True, 32, 16, 5), vop(20, MVV, 24, 0, 17), vop(3, VX, 24, 24, 6), vop(37, VI, 24, 24, 2),
           vop(0, VX, 24, 24, 10)]
    save = lambda v: [vmem(False, 32, v, 7), r_type(0x33, 7, 0, 7, 8, 0)]
    ws += [vmem(True, 32, 8, 1), vmem(False, 32, 16, 9, 1, 24)] + save(8)
    ws += [vmem(True, 32, 8, 1), vmem(False, 32, 8, 5), vmem(True, 32, 8, 1), vmem(False, 32, 16, 2, 2, 3)] + save(8)
    ws += [vmem(False, 32, 16, 1), vmem(True, 32, 8, 9, 1, 24)] + save(8)
    ws += [vmem(False, 32, 8, 1), vmem(True, 32, 16, 2, 2, 3)] + save(16)
    f.load(ws + [ECALL])
    assert f.run() == 1
    f.check(0, size)


def jumps(f, size):
    """jal, jalr, each branch with a smaller, an equal and a larger operand; then a jump to a misaligned target"""
    ws = [jal(3, 8), ECALL, i_type(0x67, 4, 0, 3, 16), ECALL, ECALL] + li(1, M32) + li(2, 1) + [addi(5, 0, 0)]
    for f3 in (0, 1, 4, 5, 6, 7):
        for a, b in ((1, 2), (1, 1), (2, 1)):
            ws += [r_type(0x33, 5, 0, 5, 5, 0), branch(f3, a, b, 8), addi(5, 5, 1)]
    f.load(ws + [sw(3, 0, 0x40), sw(4, 0, 0x44), sw(5, 0, 0x48), ECALL])
    assert f.run() == 1
    f.check(0, 128)
    single(f, jal(3, 6))
    f.check(0, size)


def reset_state(f, size, area):
    """what a reset leaves: x = 0, vill, vl = 0, vxrm = vxsat = 0, a cycle count from 0 (more than 2047 clocks passed before);
    a vector instruction stops the core, whole registers still work"""
    f.load([vsetvli(1, 0, 16, 2), i_type(0x73, 0, 5, 7, 15), ECALL])      # nothing at its reset value
    f.run()
    assert f.m.vl and f.m.vtype and not f.m.vill and f.m.vxrm and f.m.vxsat
    f.reset()
    f.load([vop(0, VI, 8, 8, 1), ECALL])
    f.run()
    f.load([csrr(1, 0xc20), csrr(2, 0xc21), csrr(3, 15), vsetvli(4, 0, 8, 8), csrr(5, 0xc21), vsetvli(0, 0, 16, 8), csrr(6, 0xc21),
            vsetivli(7, 31, 32, 1), csrr(8, 0xc20)] + li(9, 0x100) + [vmem(False, 8, 0, 9, 0, 8, 1, 7), vsetvli(30, 0, 8, 0.25),
            csrr(10, 0xc20), vsetvli(30, 0, 16, 0.5), csrr(11, 0xc20), csrr(12, 0xc00), i_type(0x13, 12, 3, 12, 2047), ECALL])
    f.run()
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(0, size)


def corners(f, size, area):
    """the cycle CSR, a program across the end of IMEM, a scalar load behind each kind of vector store"""
    f.load([csrr(4, 0xc00)] + [addi(5, 5, 1)] * 9 + [csrr(6, 0xc00), r_type(0x33, 7, 0, 6, 4, 32), addi(4, 0, 0), addi(6, 0, 0), ECALL])
    f.run()
    end = 4 * len(f.m.imem)
    f.load([addi(8, 0, 77), jal(9, 8), 0, addi(10, 8, 1), i_type(0x67, 11, 0, 9, 16), 0, ECALL], end - 12)
    assert f.run(end - 12) == 1
    ws = li(20, 0x700) + li(21, 0x708) + [vsetvli(30, 0, 16, 4), addi(22, 0, 2), vop(20, MVV, 8, 0, 17), vmem(False, 16, 16, 20), lw(12, 21, 0),
                                          vmem(False, 16, 8, 20, 2, 22), lw(13, 21, 0), vmem(False, 16, 16, 20, 1, 8), lw(14, 21, 0),
                                          sw(14, 21, 4), vmem(True, 16, 24, 20), ECALL]
    f.load(ws)
    f.run()
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(0, size)


def timing(f, size, area):
    """clock limits of the statements in the file header. Beat counts are the same for all LANES; only the byte rotator of the slides
    has a depth that depends on them, and the next slide starts when the one before has left it"""
    B = f.m.vlenb
    rotator = ((B // 4 - 1).bit_length() + 2) // 3                       # clocks: three address bits of a DB-byte word in each
    head = li(1, 0) + li(2, 8 * B // 2) + li(3, 0x55) + [vsetvli(30, 0, 8, 8)]
    n = len(head) + 1
    # scalar: one clock each, taken branches two
    f.load([addi(1, 0, 100), addi(1, 1, -1), branch(1, 1, 0, -4), ECALL])
    f.run(0, 3 * 100 + 8)
    f.load([addi(4, 4, 1)] * 100 + [ECALL])
    f.run(0, 100 + 6)
    # one unit busy for 8 instructions of 32 beats
    for unit, more in ((lambda d: vop(0, VX, d, 16, 3), 0), (lambda d: vop(37, MVX, d, 16, 3), 0),
                       (lambda d: vop(15, VI, d, 16, 5), 8 * (rotator - 2))):
        f.load(head + [unit(8 + 16 * (k % 2)) for k in range(8)] + [ECALL])
        f.run(0, 8 * 32 + n + 54 + more)
    # chain of load, multiply, add, store: each starts with the first words of the one before
    f.load(head + [vmem(True, 8, 8, 1), vop(37, MVX, 16, 8, 3), vop(0, VI, 24, 16, 3), vmem(False, 8, 24, 2), ECALL])
    f.run(0, 32 + n + 45)
    # three units at the same time without dependences
    f.load(head + [vmem(True, 8, 8, 1), vop(37, MVX, 16, 0, 3), vop(0, VI, 24, 0, 3), ECALL])
    f.run(0, 32 + n + 17)
    # load beside a store with disjoint ranges
    f.load(head + [vsetvli(30, 0, 8, 4), vmem(False, 8, 8, 1), vmem(True, 8, 16, 2), ECALL])
    f.run(0, 16 + n + 14)
    # one element per clock
    f.load(head + [vsetvli(30, 0, 32, 8), addi(4, 0, 12), vmem(True, 32, 8, 1, 2, 4), ECALL])
    f.run(0, 8 * B // 4 + n + 14)
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(0, size)


def hazards(f, size, area):
    """every pair of units, second instruction reading (RAW), overwriting (WAW) or overwriting the source (WAR) of the first"""
    r = f.rnd
    f.fill(0, size // 4, 0)
    rs = {"alu": lambda d, a, b: vop(0, VV, d, a, b), "mul": lambda d, a, b: vop(45, MVV, d, a, b), "slide": lambda d, a, b: vop(15, VI, d, a, 3),
          "wide": lambda d, a, b: vop(37, MVV, d, a, b), "load": lambda d, a, b: vmem(True, 16, d, 20), "store": lambda d, a, b: vmem(False, 16, a, 21),
          "gather": lambda d, a, b: vmem(True, 16, d, 20, 1, a), "red": lambda d, a, b: vop(0, MVV, d, a, b), "cmp": lambda d, a, b: vop(26, VV, d, a, b)}
    for sew, lmul in ((16, 8), (16, 1), (16, 2)):
        for u1 in rs:
            ws = li(20, r.randrange(size // 2)) + li(21, size // 2 + r.randrange(100)) + [vsetvli(30, 0, sew, lmul)]
            for u2 in rs:
                for kind in range(4):
                    A, B, Cc, Dd = r.sample([0, 8, 16, 24], 4)
                    first = rs[u1](A, B, Cc)
                    ws += [first, [rs[u2](Dd, A, Cc), rs[u2](A, Cc, Dd), rs[u2](B, Dd, Cc), rs[u2](Cc, Dd, A)][kind]]
            f.load(ws + [ECALL])
            f.run()
            f.load(dump_program(f, 0x1000, area), 0x1000)
            f.run(0x1000)
            f.check(0, size)


def memory_order(f, size, area):
    """loads after stores and stores after loads with ranges that overlap by a few bytes, touch, wrap or are disjoint; scalar accesses between"""
    r = f.rnd
    for lot in range(12):
        ws = [vsetvli(30, 0, 8, r.choice([1, 2, 4, 8]))]
        for _ in range(24):
            base = r.choice([r.randrange(size), size - r.randrange(1, 80), 0])
            near = base + r.choice([0, 1, -1, 31, 32, 33, -32, -31, r.randrange(-600, 600)])
            ws += li(20, base) + li(21, near & 0xfffff)
            k = r.randrange(8)
            v = r.choice([0, 8, 16, 24])
            w = (v + 8) % 32
            if k < 2:
                ws += [vmem(False, 8, v, 20), vmem(True, 8, w, 21)]
            elif k < 4:
                ws += [vmem(True, 8, v, 20), vmem(False, 8, w, 21)]
            elif k == 4:
                ws += [vmem(False, 8, v, 20), lw(4 + r.randrange(8), 21, 0)]
            elif k == 5:
                ws += [vmem(True, 8, v, 20), sw(4 + r.randrange(8), 21, 0), vmem(True, 8, w, 21)]
            elif k == 6:
                ws += [vmem(False, 8, v, 20), addi(22, 0, r.randrange(64)), vmem(True, 8, w, 21, 2, 22)]
            else:
                ws += [sw(4 + r.randrange(8), 20, 0), vmem(True, 8, v, 21), vmem(False, 8, v, 20, 0, 0, 1)]
        f.load(ws + [ECALL])
        f.run()
        f.load(dump_program(f, 0x1000, area), 0x1000)
        f.run(0x1000)
        f.check(0, size)


def aborts(f, size, area, offsets):
    """reset after every number of clocks of a program that keeps all units busy; a program that needs nothing from before follows at once"""
    data = 0
    f.fill(0, 1024, 1)
    setup = li(20, data) + [addi(21, 0, 5), vsetvli(30, 0, 8, 8), vmem(True, 8, 0, 20, 0, 8, 1, 7), addi(20, 20, 512), vmem(True, 8, 8, 20, 0, 8, 1, 7),
                            addi(20, 20, 512), vmem(True, 8, 16, 20, 0, 8, 1, 7), addi(20, 20, 512), vmem(True, 8, 24, 20, 0, 8, 1, 7)]
    setup = [w if w != addi(20, 20, 512) else addi(20, 20, 8 * f.m.vlenb) for w in setup]
    mix = [i_type(0x73, 0, 5, 7, 15), vsetvli(5, 0, 8, 2), vop(45, MVV, 8, 4, 6), vop(33, VV, 10, 8, 12), vop(14, VI, 14, 10, 5), vop(0, MVV, 16, 14, 1),
           vop(26, VV, 0, 4, 6), vop(20, MVV, 18, 0, 16), vop(1 + 31, VI, 20, 18, 7, 0), vop(16, MVV, 6, 0, 16), vsetvli(5, 0, 16, 1),
           vop(59, MVV, 22, 4, 5), vop(47, VI, 24, 22, 3), vop(20, MVV, 1, 0, 1), vop(16, MVV, 7, 0, 17), vop(15, MVX, 25, 24, 21), vop(16, MVV, 8, 25, 0)]
    out = li(23, area) + [vmem(False, 16, 25, 23), addi(24, 0, 6), vmem(False, 16, 24, 23, 2, 24), vmem(True, 16, 26, 23), vmem(True, 8, 27, 23, 1, 1),
                          sw(8, 23, 4), lw(9, 23, 4)]
    first = setup + mix + out + mix + [ECALL]
    f.load(first, 0)
    f.load(setup + mix + out + dump_program(f, 0x1000, area), 0x1000)
    f.run(0)
    for t in offsets:
        f.abort(t, 0)
        # the model forgets what the aborted program did: everything compared is written again by the next one
        f.run(0x1000)
        f.check(area, 34 * f.m.vlenb // 128 * 128)


def single(f, w, setup=()):
    """one instruction in front of ecall: stops with cause 2 where it is not legal"""
    f.load([*setup, w, ECALL, ECALL])
    f.run()


def scalar_legality(f, size, area):
    """encodings and jump targets that must stop the core, each beside its legal neighbours"""
    base = li(1, 0x40) + li(2, 5)
    for imm in (0, 1, 2, 3):                                             # jalr clears bit 0; bit 1 is a misaligned target
        f.load([addi(1, 0, 8 + imm), i_type(0x67, 3, 0, 1, 0), ECALL, ECALL])
        f.run()
        f.load([addi(1, 0, 7), i_type(0x67, 3, 0, 1, 1 + imm), ECALL, ECALL])
        f.run()
    for off in (4, 6, 8):
        single(f, jal(3, off))
        for f3 in range(8):
            single(f, branch(f3, 1, 1, off), base)                       # taken: 0, 5, 7
            single(f, branch(f3, 1, 2, off), base)
    for csr in (9, 10, 15, 0xc00, 0xc20, 0xc21, 0xc22, 0, 0xc01, 0x300):
        for f3 in (1, 2, 3, 5, 6, 7, 4):
            for rs1 in (0, 2):
                w = i_type(0x73, 3, f3, rs1, csr)
                if csr == 0xc00 and rs1 == 0 and f3 in (2, 3, 6, 7):
                    continue                                             # legal, but the value is a clock count
                single(f, w, base)
    for f3 in range(8):
        for w in (i_type(0x03, 3, f3, 1, 0), store(f3, 2, 1, 0), i_type(0x67, 3, f3, 0, 16), i_type(0x0f, 0, f3, 0, 0)):
            single(f, w, base)
        for f7 in (0, 1, 0x20, 0x21, 0x40, 0x60):
            single(f, r_type(0x33, 3, f3, 1, 2, f7), li(1, 0x80000040) + li(2, 5))
            single(f, r_type(0x13, 3, f3, 1, 7, f7), li(1, 0x80000040))
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(area, 34 * f.m.vlenb // 128 * 128)


def configurations(f, area):
    """every vtype in every vset form, wrong bits above it, and all changes of vtype that keep vl"""
    out = area
    ws = li(31, out)
    n = 0

    def flush():
        nonlocal ws, n
        f.load(ws + [ECALL])
        f.run()
        f.check(out, 128 * ((n + 31) // 32))
        ws, n = li(31, out), 0

    def show(w):
        nonlocal ws, n
        ws += [w, csrr(5, 0xc20), sw(5, 31, 4 * n), csrr(5, 0xc21), sw(5, 31, 4 * n + 4)]
        n += 2
        if n >= 128:
            flush()

    ws += li(2, 77)
    for vt in list(range(256)) + [256, 512, 1024, 1024 + 9]:
        ws += li(2, 77) + li(3, vt)
        show(vt << 20 | 2 << 15 | 7 << 12 | 4 << 7 | 0x57)               # vsetvli
        if vt < 1024:
            show(3 << 30 | vt << 20 | 9 << 15 | 7 << 12 | 4 << 7 | 0x57)
        show(r_type(0x57, 4, 7, 2, 3, 0x40))
    for vt in (0x100, 0x800, 0x10000, 0x80000000, 0x80000009):
        ws += li(2, 77) + li(3, vt)
        show(r_type(0x57, 4, 7, 2, 3, 0x40))
    legal = [(s, x) for s in (8, 16, 32) for x in LM if s <= 32 * x]
    for old in legal:
        for new in legal:
            ws += li(2, 13)
            show(vsetvli(0, 2, *old))
            show(vsetvli(0, 0, *new))
    flush()


def overlaps(f, size, area, count):
    """instructions of all source and destination widths with registers close to each other; whether they are legal is the question"""
    r = f.rnd
    lmuls = [(s, x) for s in (8, 16, 32) for x in LM if s <= 32 * x]
    f.load(li(20, 0x100) + li(21, 3) + [ECALL])
    f.run()
    for k in range(count):
        if k % 12 == 0:
            single(f, vsetivli(30, r.choice([0, 1, 1, 2]), *r.choice(lmuls)))
        vd = r.randrange(16)
        a, b = (max(0, min(31, vd + r.choice([-4, -2, -1, 0, 0, 1, 2, 3, 4, 6, 7]))) for _ in range(2))
        vm = r.choice([1, 1, 0])
        e = r.choice([8, 16, 32])
        single(f, r.choice([
            vop(r.choice([0, 23, 40]), VV, vd, a, b, vm), vop(r.choice([48, 51, 56, 61]), MVV, vd, a, b, vm),
            vop(r.choice([52, 55]), MVV, vd, a, b, vm), vop(r.choice([48, 59, 53]), MVX, vd, a, 21, vm),
            vop(r.choice([44, 47]), VV, vd, a, b, vm), vop(r.choice([45, 46]), VI, vd, a, 3, vm), vop(18, MVV, vd, a, r.choice([4, 5, 6, 7]), vm),
            vop(r.choice([24, 27, 29]), VV, vd, a, b, vm), vop(r.choice([30, 25]), VI, vd, a, 3, vm), vop(12, VI, vd, a, 1, vm),
            vop(14, r.choice([VI, MVX]), vd, a, 1, vm), vop(15, r.choice([VI, MVX]), vd, a, 1, vm),
            vop(20, MVV, r.choice([vd, 0]), a, r.choice([1, 2, 3]), vm), vop(20, MVV, vd, a, 16, vm), vop(45, MVV, vd, a, b, vm),
            vop(r.choice([0, 7]), MVV, vd, a, b, vm), vmem(True, e, vd, 20, 1, a, vm), vmem(False, e, vd, 20, 3, a, vm),
            vmem(True, e, vd, 20, 0, 0, vm), vmem(True, e, vd, 20, 2, 21, vm), vop(39, VI, vd, a, r.choice([0, 1, 3, 7])),
            vmem(True, 8, vd, 20, 0, 8, 1, r.choice([0, 1, 3, 7]))]))
    for sew, lmul in lmuls:                                              # the source at every place in the destination group
        if sew > 8:
            single(f, vsetivli(30, 1, sew, lmul))
            for form in (4, 6):
                for vd in (8, 9):
                    for s2 in range(vd, vd + 8):
                        single(f, vop(18, MVV, vd, s2, form))
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(0, size)


def offsets(f, size, area):
    """slides and vrgather at the limits of the offset, and masked slides whose first mask word is not word 0"""
    B = f.m.vlenb
    for sew, lmul in ((8, 8), (16, 8), (32, 8), (8, 1), (16, 0.5), (8, 0.25), (32, 2)):
        vm = int(B * 8 * lmul // sew)
        ws = [vsetvli(30, 0, sew, lmul), vsetvli(30, 0, sew, lmul)]
        n = 0
        for off in (vm - 1, vm, vm + 1, 0x10000, 0x10003, 0x80000000, 0xffffffff, vm // 2, vm // 2 + 1, vm * 3 // 4 + 1, vm // 4 + 1):
            ws += li(9, off)
            for f6, mask in ((14, 1), (14, 0), (15, 1), (15, 0), (12, 1), (12, 0)):
                d = 8 if n % 2 else 16
                ws += [vop(f6, VX, d, 24, 9, mask), vop(11, VV, 0 if mask and n % 5 == 0 else d, d, 24)]
                n += 1
        f.load(ws + [ECALL])
        f.run()
        f.load(dump_program(f, 0x1000, area), 0x1000)
        f.run(0x1000)
        f.check(area, 34 * B // 128 * 128)


def mask_words(f, size, area):
    """mask instructions on several register file words: the first bit in each word, two instructions back to back, vl = 0, vlm sizes"""
    B = f.m.vlenb                                                        # bytes of a mask, 4 words
    f.fill(0, size // 4, 0)
    big, out = 0x800, area
    r = f.rnd
    for lot in range(16):
        pos = [r.randrange(32) + 32 * k for k in (0, B // 16 - 1, B // 16, B // 8, 3 * B // 16, B // 4 - 1)][lot % 6]
        vl = [8 * B, 8 * B - 1, 8 * B - 9, 8 * B - 300, 5 * B + 3, 2 * B + 1, 1, 0][lot % 8]
        ws = li(1, big) + li(2, vl) + [vsetvli(30, 0, 8, 8), vop(23, VI, 8, 0, 0), vmem(False, 8, 8, 1)]
        ws += li(3, big + pos // 32 * 4) + li(4, 1 << pos % 32) + [sw(4, 3, 0)]
        # v1: one bit; v2: random; v0: random mask
        ws += [vmem(True, 8, 1, 1, 0, 11), vmem(True, 8, 2, 0, 0, 11)] + li(5, 256) + [vmem(True, 8, 0, 5, 0, 11), vsetvli(30, 2, 8, 8)]
        for m in (1, 0):
            ws += [vop(20, MVV, 3, 1, 1, m), vop(20, MVV, 4, 1, 3, m), vop(20, MVV, 5, 1, 2, m), vop(20, MVV, 6, 2, 1, m), vop(20, MVV, 7, 1, 1, m)]
            ws += [vop(16, MVV, 6 + k, v, k, m) for v, k in ((1, 16), (1, 17), (2, 16), (2, 17))]
            ws += [vop(16, MVV, 26, 1, 17, m), vop(16, MVV, 27, 2, 16, m), vop(16, MVV, 28, 3, 16, m), vop(16, MVV, 29, 5, 17, m)]
            ws += [vop(20, MVV, 8, 2, 16, m), vop(20, MVV, 16, 1, 16, m), vop(20, MVV, 24, 2, 16, m)]
        ws += li(5, out) + li(6, B) + [vmem(True, 8, 7, 0, 0, 11), vmem(False, 8, 2, 5, 0, 11)]
        f.load(ws + [ECALL])
        f.run()
        f.load(dump_program(f, 0x1000, area), 0x1000)
        f.run(0x1000)
        f.check(0, size)


def saturation_order(f, size, area):
    """vxsat read, cleared or set by the instruction after a long saturating one, of which only the last or a masked-off element saturates"""
    B = f.m.vlenb
    n = 4 * B                                                            # 16-bit elements in 8 registers
    ws = li(1, 0x7ffe) + li(2, n - 1) + [vsetvli(30, 0, 16, 8), vop(23, VI, 8, 0, 0), vop(20, MVV, 16, 0, 17), vop(24, VX, 0, 16, 2), addi(29, 0, 9),
                                         vop(23, VX, 16, 8, 1, 0), vop(33, VV, 24, 16, 16), csrr(4, 9)]
    ws += [i_type(0x73, 0, 5, 0, 9), csrr(5, 9), vop(33, VV, 24, 16, 16), i_type(0x73, 0, 5, 0, 9), csrr(6, 15), vop(35, VX, 24, 16, 1), csrr(7, 9)]
    ws += [i_type(0x73, 0, 5, 0, 15), vop(32, VV, 24, 16, 16), csrr(8, 15), vop(34, VX, 24, 16, 29), csrr(9, 15), i_type(0x73, 0, 5, 0, 9)]
    ws += [vop(25, VX, 0, 8, 0), vop(33, VV, 24, 16, 16, 0), csrr(10, 9), vsetvli(30, 0, 8, 4), vop(47, VI, 24, 16, 0), csrr(11, 9), ECALL]
    f.load(ws)
    assert f.run() == 1
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(0, size)


def element_order(f, size, area):
    """strided and indexed accesses beside unit-stride ones: the second instruction meets what the first one does last"""
    B = f.m.vlenb
    f.fill(0, size // 4, 0)
    n = 8 * B                                                            # bytes in 8 registers
    for base in (3, size // 2 + 16):
        ws = li(1, base) + li(2, base + n - 4) + li(3, M32 - 3) + li(4, base + n - 8 * 4) + [vsetvli(30, 0, 32, 8), vop(20, MVV, 24, 0, 17),
              vop(37, VI, 24, 24, 2)]
        ws += [vmem(True, 32, 8, 1), vmem(False, 32, 16, 2, 2, 3), vmem(True, 32, 16, 1)]                 # load, store from the end, load
        ws += [vmem(False, 32, 8, 2, 2, 3), vmem(True, 32, 8, 1), vmem(False, 32, 8, 1, 1, 24), vmem(True, 32, 16, 2, 2, 3)]
        ws += [vmem(True, 32, 16, 1, 1, 24), vmem(False, 32, 8, 1), vmem(True, 32, 8, 2, 2, 3), vmem(False, 32, 16, 1), ECALL]
        f.load(ws)
        f.run()
        f.load(dump_program(f, 0x1000, area), 0x1000)
        f.run(0x1000)
        f.check(0, size)


def empty_counts(f, size, area):
    """vcpop and vfirst with vl = 0 write 0 and -1 to registers that hold something else"""
    f.load(li(1, 256) + [vsetvli(30, 0, 8, 1), vmem(True, 8, 0, 1, 0, 11), vmem(True, 8, 2, 1, 0, 11)] + [addi(k, 0, 0x123 + k) for k in range(10, 14)] +
           [vsetivli(30, 0, 8, 1)] + [vop(16, MVV, 10 + k, 2, 16 + k % 2, 1 - k // 2) for k in range(4)] + [ECALL])
    assert f.run() == 1
    f.load(dump_program(f, 0, area))
    f.run()
    f.check(0, size)


def first_bits(f, area):
    """vmsbf, vmsif, vmsof, vfirst with the first bit in every group of eight lanes and in every register file word, and a second bit behind
    it; the results are counted by vcpop"""
    B = f.m.vlenb
    r = f.rnd
    pos = [256 * (k % (B // 128)) + 32 * (k % 8) + r.randrange(32) + 2 * B * (k * 5 % 4) for k in range(2 * B // 128)]
    ws = li(1, area) + li(2, area + B) + [vsetvli(30, 0, 8, 8), vop(23, VI, 8, 0, 0), vmem(False, 8, 8, 1)]
    for k, p in enumerate(pos):
        p2 = min(p + r.choice([1, 40, 300, 1000]), 8 * B - 1)
        a, b = p // 32, p2 // 32
        w = [(a, 1 << p % 32 | 1 << p2 % 32)] if a == b else [(a, 1 << p % 32), (b, 1 << p2 % 32)]
        for at, bits in w:
            ws += li(3, area + 4 * at) + li(4, bits) + [sw(4, 3, 0)]
        ws += [vmem(True, 8, 1, 1, 0, 11), vop(20, MVV, 3, 1, 1), vop(20, MVV, 4, 1, 3), vop(20, MVV, 5, 1, 2), vop(16, MVV, 6, 1, 17),
               vop(16, MVV, 7, 3, 16), vop(16, MVV, 8, 4, 16), vop(16, MVV, 9, 5, 16), vop(16, MVV, 10, 5, 17)]
        ws += [sw(6 + j, 2, 4 * j) for j in range(5)] + [addi(2, 2, 20)]
        for at, _ in w:
            ws += li(3, area + 4 * at) + [sw(0, 3, 0)]
    f.load(ws + [ECALL])
    assert f.run() == 1
    f.check(area + B, (20 * len(pos) + 127) // 128 * 128)


def aborts_first(f, area, offsets):
    """resets in the middle of operations that keep something from one register file word to the next; the program behind the reset begins
    with a scalar load or with an instruction that would use what is left"""
    B = f.m.vlenb
    f.fill(0, 512, 0)
    f.fill(2048, 1, 0)
    # the first bit of v1 is not in its first word: vmsbf has ones there, unless a bit found before the reset is still remembered
    f.load([sw(0, 0, 4 * k) for k in range(B // 16)] + [ECALL], 0)
    f.run(0)
    loads = [vmem(True, 8, 1, 0, 0, 8), addi(1, 0, B), vmem(True, 8, 2, 1, 0, 8)]
    ops = [vop(20, MVV, 3, 1, 1), vop(16, MVV, 5, 1, 16), vop(16, MVV, 6, 1, 17), vop(20, MVV, 8, 1, 16), vop(0, MVV, 4, 16, 1), lw(7, 0, 64),
           vop(28, MVV, 4, 1, 2)]
    f.load([lw(9, 0, 0)] + loads + [vsetvli(30, 0, 8, 8)] + ops * 6 + [ECALL], 0)
    out = li(20, area) + [vmem(False, 8, 3, 20, 0, 8), sw(5, 20, 4 * B), sw(6, 20, 4 * B + 4), sw(7, 20, 4 * B + 8), addi(20, 20, B),
                          vmem(False, 8, 4, 20, 0, 8), addi(20, 20, B), vmem(False, 8, 8, 20, 0, 8), addi(20, 20, B), vmem(False, 8, 10, 20, 0, 8), ECALL]
    # results that the instruction under test does not write come from memory
    known = [vmem(True, 8, 3, 0, 0, 8), vmem(True, 8, 4, 0, 0, 8), vmem(True, 8, 8, 0, 0, 8, 1, 7), vmem(True, 8, 16, 0, 0, 8, 1, 7)]
    head = [lw(7, 0, 32)] + loads + known + [vsetvli(30, 0, 8, 8)]
    # no scalar load in front for the others: it would hide a second fault, not cause one
    pcs = []
    for k in range(6):
        pc = 0x400 + 0x100 * k
        f.load((head if k == 0 else head[1:]) + [ops[k - 1 if k else 5]] + out, pc)
        pcs.append(pc)
    f.run(0)
    for t in offsets:
        for pc in pcs:
            f.abort(t, 0)
            assert f.run(pc) == 1
            f.check(area, 4 * B + 128)


def aborts_saturating(f, area, offsets):
    """resets inside a row of instructions that saturate in every clock: vxsat must read 0 in the program that starts at once"""
    f.fill(area, 32, 0)
    f.load(li(3, 0x7f) + [vsetvli(30, 0, 8, 8), vop(23, VX, 8, 0, 3)] + [vop(33, VV, 16, 8, 8)] * 4 + [ECALL], 0)
    f.load([csrr(5, 9), csrr(6, 15)] + li(20, area) + [sw(5, 20, 0), sw(6, 20, 4), ECALL], 0x400)
    f.run(0)
    for t in offsets:
        f.abort(t, 0)
        assert f.run(0x400) == 1
        f.check(area, 128)


# ------------------------------------------------------------------------------------------------ kernels for the default size


def filter_rows(f, n, src, dst, lmul=2):
    """strip-mined filter over six rows of n 8-bit elements"""
    # y[i] = clip((sum_k c[k] * x[k][i] + round) >> 7), 8-bit data in 16-bit sums, 6 rows
    ws = li(1, n) + li(2, src) + li(3, dst) + [i_type(0x73, 0, 5, 1, 10)]
    for k in range(6):
        ws += li(8 + k, [37, -90, 127, -128, 55, 3][k])
    loop = [vsetvli(4, 1, 8, lmul), addi(5, 2, 0)]
    for k in range(6):
        loop += [vmem(True, 8, 8, 5), vop(59 if k == 0 else 61, MVX, 16, 8, 8 + k)] + ([addi(5, 5, 2047), addi(5, 5, n - 2047)] if n > 2047 else [addi(5, 5, n)])
    loop += [vop(47, VI, 24, 16, 7), vmem(False, 8, 24, 3), r_type(0x33, 2, 0, 2, 4, 0), r_type(0x33, 3, 0, 3, 4, 0), r_type(0x33, 1, 0, 1, 4, 32)]
    return ws + loop + [branch(1, 1, 0, -4 * len(loop))]


def kernels(f, size):
    """strip-mined filter over 8-bit rows, dot product and maximum, gather through generated indices"""
    VL = f.m.vlenb
    n = VL + 77                                                          # elements per row, not a multiple of anything
    src, dst = 0, 40 * VL
    ws = filter_rows(f, n, src, dst)
    # dot product of two 16-bit rows with 32-bit sums, and the position of the largest element
    ws += li(1, n) + li(2, src) + li(3, src + 2 * n + 2) + [vsetvli(30, 0, 32, 8), vop(23, VI, 24, 0, 0), vsetvli(30, 0, 32, 1), vop(16, MVX, 7, 0, 0)]
    loop = [vsetvli(4, 1, 16, 4), vmem(True, 16, 8, 2), vmem(True, 16, 12, 3), vop(59, MVV, 16, 8, 12), vsetvli(0, 4, 32, 8), vop(0, MVV, 7, 16, 7),
            i_type(0x13, 5, 1, 4, 1), r_type(0x33, 2, 0, 2, 5, 0), r_type(0x33, 3, 0, 3, 5, 0), r_type(0x33, 1, 0, 1, 4, 32)]
    ws += loop + [branch(1, 1, 0, -4 * len(loop)), vop(16, MVV, 20, 7, 0)] + li(6, dst - 64) + [sw(20, 6, 0)]
    ws += li(2, src) + [vsetvli(30, 0, 32, 8), vmem(True, 32, 8, 2), vop(16, MVX, 4, 0, 0), vop(7, MVV, 4, 8, 4), vop(16, MVV, 21, 4, 0),
                        vop(24, VX, 0, 8, 21), vop(16, MVV, 22, 0, 17), sw(21, 6, 4), sw(22, 6, 8)]
    # gather through generated indices: every third element where the source is negative
    ws += [vsetvli(4, 0, 16, 2), vop(20, MVV, 8, 0, 17), addi(5, 0, 6), vop(37, MVX, 8, 8, 5), vmem(True, 16, 12, 2, 1, 8), vop(27, VX, 0, 12, 0),
           vop(20, MVV, 16, 0, 16), vop(16, MVV, 23, 0, 16), sw(23, 6, 12)] + li(7, dst + 4 * VL) + [vmem(False, 16, 12, 7, 0, 0, 0),
           vop(14, MVX, 20, 12, 5), vop(15, VI, 24, 20, 9)] + li(7, dst + 8 * VL) + [vmem(False, 16, 24, 7), ECALL]
    f.load(ws)
    f.run()
    f.check(dst - 128, 16 * VL)


def far_indices(f):
    """16-bit indices are unsigned: gather and scatter with indices from 32768 on"""
    VL = f.m.vlenb
    ws = li(1, 40000) + [vsetvli(30, 0, 16, 2), vop(20, MVV, 8, 0, 17), addi(2, 0, 7), vop(37, MVX, 8, 8, 2), vop(0, VX, 8, 8, 1)]
    ws += [vmem(True, 16, 12, 0, 1, 8)] + li(3, 0x80000) + [vmem(False, 16, 12, 3, 1, 8)] + li(4, 0x80000 + 40000) + [vmem(True, 16, 16, 4)]
    ws += li(5, 0x90000 + 0x4000) + [vmem(False, 16, 12, 5), ECALL]
    f.fill(40000, (7 * VL + 1024) // 4, 0)
    f.fill(0x80000 + 40000 & ~127, (7 * VL + 1024) // 4, 0)
    f.load(ws)
    f.run()
    f.check(0x90000 + 0x4000, 2 * VL)
    f.check(0x80000 + 40000 & ~127, 7 * VL)


def cold_start(f):
    """resets around the commit of a host write; then, with no vector store before it, a scalar store directly in front of a vector load"""
    # All lane configurations support VL=16. The scalar store changes the first
    # four loaded bytes; the other twelve and the guard bytes at dst stay distinct.
    src, dst = 0x100, 0x200
    f.cmd(7)
    f.fill(src, 4, 0)
    f.fill(dst, 32, 0)
    f.load([addi(1, 0, src), addi(2, 0, dst), vsetivli(0, 16, 8, 1),
            sw(0, 1, 0), vmem(True, 8, 1, 1), vmem(False, 8, 1, 2), ECALL])
    cause = f.run(limit=128)
    assert cause == 1
    f.check(dst, 128)


def main():
    """short, directed, random and encoding: LANES = 8; wide: 16; short_default, default: 128"""
    which = sys.argv[1:] or ["short", "short_default", "directed", "random", "encoding", "wide", "reset", "default", "cold"]
    seen = {}

    def new(lanes, seed, words):
        f = File(lanes, 2048 if lanes == 128 else 256, seed)
        f.fill(0, words, 0)
        load_registers(f, 0)
        return f

    def end(f, name):
        f.write(name + ".hex")
        for k, v in f.m.seen.items():
            seen[k] = seen.get(k, 0) + v

    if "cold" in which:
        f = File(8, 256, 7)
        cold_start(f)
        end(f, "cold")
    if "short" in which:
        f = new(8, 8, 2048)
        every_form(f, 8192, 0x1000, once=True)
        every_access(f, 8192, 0x1000)
        from_the_end(f, 8192)
        jumps(f, 8192)
        reset_state(f, 8192, 0x1000)
        saturation_order(f, 8192, 0x1000)
        element_order(f, 8192, 0x1000)
        random_encodings(f, 3, 8192, 0x1000)                             # legal and illegal words
        for k in range(12):
            random_program(f, 30, f.rnd.choice([0, 0x400]), 8192, 0x1000, check=k % 4 == 3)
        aborts(f, 8192, 0x1000, range(30, 616, 90))
        end(f, "short")
    if "short_default" in which:
        f = File(128, 2048, 9)
        cold_start(f)
        n = f.m.vlenb + 77
        f.fill(0, (6 * n + 3) // 4, 1)
        f.fill(0x8000, 17 * 32, 0)                                       # behind the result nothing may change
        f.load(filter_rows(f, n, 0, 0x8000, 1) + [ECALL])               # two strips
        assert f.run() == 1
        f.check(0x8000, 17 * 128)
        end(f, "short_default")
    if "directed" in which:
        f = new(8, 1, 2048)
        reset_state(f, 8192, 0x1000)
        corners(f, 8192, 0x1000)
        timing(f, 8192, 0x1000)
        hazards(f, 8192, 0x1000)
        memory_order(f, 8192, 0x1000)
        scalar_legality(f, 8192, 0x1000)
        configurations(f, 0x1000)
        overlaps(f, 8192, 0x1000, 3000)
        offsets(f, 8192, 0x1000)
        mask_words(f, 8192, 0x1000)
        saturation_order(f, 8192, 0x1000)
        element_order(f, 8192, 0x1000)
        empty_counts(f, 8192, 0x1000)
        end(f, "directed")
    if "random" in which:
        f = new(8, 2, 2048)
        for k in range(200):
            random_program(f, f.rnd.choice([10, 30, 60]), f.rnd.choice([0, 0x400]), 8192, 0x1000, check=k % 4 == 3)
        end(f, "random")
    if "encoding" in which:
        f = new(8, 3, 2048)
        every_form(f, 8192, 0x1000)
        random_encodings(f, 60, 8192, 0x1000)
        end(f, "encoding")
    if "wide" in which:
        f = new(16, 4, 4096)
        for k in range(50):
            random_program(f, f.rnd.choice([30, 60]), 0, 16384, 0x2000, check=k % 4 == 3)
        random_encodings(f, 10, 16384, 0x2000)
        end(f, "wide")
    if "reset" in which:
        f = new(8, 5, 2048)
        aborts(f, 8192, 0x1000, range(1, 616))                          # the program takes 614 clocks
        aborts_first(f, 0x1000, range(60, 170))
        aborts_saturating(f, 0x1000, range(10, 80))
        end(f, "reset")
    if "default" in which:
        size = 0x10000 + 34 * 2048
        f = new(128, 6, size // 4)
        kernels(f, 1 << 20)
        timing(f, size, 0x10000)
        far_indices(f)
        for k in range(4):
            random_program(f, 80, 0, size, 0x10000, scalar=0.1, check=False)
        first_bits(f, 0x10000)
        end(f, "default")
    print(len(seen), "instruction forms; rarest:", sorted(seen.items(), key=lambda t: t[1])[:16])


if __name__ == "__main__":
    main()
