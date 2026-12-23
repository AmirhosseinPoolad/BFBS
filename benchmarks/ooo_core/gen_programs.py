#!/usr/bin/env python3
"""Writes programs.hex: directed RV32IM test programs and the output each one must produce.

Every program sends a list of words to the output port (0x80000004) and then writes the exit port
(0x8000000c). The expected words are computed here with plain Python arithmetic, hashlib and zlib, so
they do not depend on any RISC-V model. Program k occupies words k*8192 .. k*8192+8191 of the file:
words 0..4095 are the memory image from address 0, word 4096 is the number of expected outputs and
the expected outputs follow.
"""
import hashlib, random, struct, zlib

M = 0xFFFFFFFF
REG = {f"x{i}": i for i in range(32)}
REG.update({n: i for i, n in enumerate(
    "zero ra sp gp tp t0 t1 t2 s0 s1 a0 a1 a2 a3 a4 a5 a6 a7 s2 s3 s4 s5 s6 s7 s8 s9 s10 s11 t3 t4 t5 t6".split())})
CSR = dict(mstatus=0x300, misa=0x301, mie=0x304, mtvec=0x305, mscratch=0x340, mepc=0x341, mcause=0x342, mtval=0x343, mip=0x344,
           mcycle=0xb00, minstret=0xb02, mcycleh=0xb80, minstreth=0xb82, cycle=0xc00, instret=0xc02, mhartid=0xf14, time=0xc01)

OPR = dict(add=(0, 0), sub=(0x20, 0), sll=(0, 1), slt=(0, 2), sltu=(0, 3), xor=(0, 4), srl=(0, 5), sra=(0x20, 5), or_=(0, 6), and_=(0, 7),
           mul=(1, 0), mulh=(1, 1), mulhsu=(1, 2), mulhu=(1, 3), div=(1, 4), divu=(1, 5), rem=(1, 6), remu=(1, 7))
OPI = dict(addi=0, slti=2, sltiu=3, xori=4, ori=6, andi=7)
SHI = dict(slli=(0, 1), srli=(0, 5), srai=(0x20, 5))
LD = dict(lb=0, lh=1, lw=2, lbu=4, lhu=5)
ST = dict(sb=0, sh=1, sw=2)
BR = dict(beq=0, bne=1, blt=4, bge=5, bltu=6, bgeu=7)
CS = dict(csrrw=1, csrrs=2, csrrc=3, csrrwi=5, csrrsi=6, csrrci=7)


class Asm:
    def __init__(self):
        self.w, self.lab, self.fix = [], {}, []

    def here(self):
        return 4 * len(self.w)

    def label(self, n):
        assert n not in self.lab, n
        self.lab[n] = self.here()

    def word(self, *v):
        self.w += [x & M for x in v]

    def org(self, a):
        assert a >= self.here()
        self.w += [0] * (a // 4 - len(self.w))

    def __getattr__(self, op):
        def f(*a):
            self.ins(op, *a)
        return f

    def ins(self, op, *a):
        r = lambda x: REG[x]
        if op in OPR:
            f7, f3 = OPR[op]
            self.word(f7 << 25 | r(a[2]) << 20 | r(a[1]) << 15 | f3 << 12 | r(a[0]) << 7 | 0x33)
        elif op in OPI:
            assert -2048 <= a[2] < 2048
            self.word((a[2] & 0xFFF) << 20 | r(a[1]) << 15 | OPI[op] << 12 | r(a[0]) << 7 | 0x13)
        elif op in SHI:
            f7, f3 = SHI[op]
            self.word(f7 << 25 | a[2] << 20 | r(a[1]) << 15 | f3 << 12 | r(a[0]) << 7 | 0x13)
        elif op in LD:      # lw rd, off, rs1
            assert -2048 <= a[1] < 2048
            self.word((a[1] & 0xFFF) << 20 | r(a[2]) << 15 | LD[op] << 12 | r(a[0]) << 7 | 0x03)
        elif op in ST:      # sw rs2, off, rs1
            assert -2048 <= a[1] < 2048
            i = a[1] & 0xFFF
            self.word((i >> 5) << 25 | r(a[0]) << 20 | r(a[2]) << 15 | ST[op] << 12 | (i & 31) << 7 | 0x23)
        elif op in BR:
            self.fix.append((len(self.w), "b", a[2]))
            self.word(r(a[1]) << 20 | r(a[0]) << 15 | BR[op] << 12 | 0x63)
        elif op == "jal":
            self.fix.append((len(self.w), "j", a[1]))
            self.word(r(a[0]) << 7 | 0x6F)
        elif op == "jalr":  # jalr rd, off, rs1
            self.word((a[1] & 0xFFF) << 20 | r(a[2]) << 15 | r(a[0]) << 7 | 0x67)
        elif op == "lui":
            self.word(a[1] << 12 | r(a[0]) << 7 | 0x37)
        elif op == "auipc":
            self.word(a[1] << 12 | r(a[0]) << 7 | 0x17)
        elif op in CS:      # csrrw rd, csr, rs1|zimm
            n = CSR.get(a[1], a[1])
            s = a[2] if op.endswith("i") else r(a[2])
            self.word(n << 20 | s << 15 | CS[op] << 12 | r(a[0]) << 7 | 0x73)
        elif op == "li":
            v = a[1] & M
            s = v - (1 << 32) if v >> 31 else v
            if -2048 <= s < 2048:
                self.addi(a[0], "x0", s)
            else:
                lo = ((v & 0xFFF) ^ 0x800) - 0x800
                self.lui(a[0], ((v - lo) & M) >> 12)
                if lo:
                    self.addi(a[0], a[0], lo)
        elif op == "la":    # always lui+addi
            self.fix.append((len(self.w), "a", a[1]))
            self.word(r(a[0]) << 7 | 0x37, r(a[0]) << 15 | r(a[0]) << 7 | 0x13)
        elif op == "mv":
            self.addi(a[0], a[1], 0)
        elif op == "j":
            self.jal("x0", a[0])
        elif op == "call":
            self.jal("ra", a[0])
        elif op == "ret":
            self.jalr("x0", 0, "ra")
        elif op in FIXED:
            self.word(FIXED[op])
        else:
            raise ValueError(op)

    def done(self):
        for i, k, t in self.fix:
            t = self.lab[t] if isinstance(t, str) else 4 * i + t
            o = t - 4 * i
            if k == "b":
                assert -4096 <= o < 4096
                self.w[i] |= (o >> 12 & 1) << 31 | (o >> 5 & 63) << 25 | (o >> 1 & 15) << 8 | (o >> 11 & 1) << 7
            elif k == "j":
                self.w[i] |= (o >> 20 & 1) << 31 | (o >> 1 & 1023) << 21 | (o >> 11 & 1) << 20 | (o >> 12 & 255) << 12
            else:
                lo = ((t & 0xFFF) ^ 0x800) - 0x800
                self.w[i] |= ((t - lo) & M) >> 12 << 12
                self.w[i + 1] |= (lo & 0xFFF) << 20
        self.fix = []
        return self.w


FIXED = dict(ecall=0x73, ebreak=0x100073, mret=0x30200073, wfi=0x10500073, fence=0x0FF0000F, fence_i=0x100F, nop=0x13)


def self_test():
    """encodings as printed by standard disassemblers"""
    a = Asm()
    a.addi("sp", "sp", -16); a.sw("ra", 12, "sp"); a.lw("ra", 12, "sp"); a.ret(); a.nop(); a.lui("a0", 0x12345)
    a.auipc("ra", 0); a.jalr("ra", 0, "ra"); a.mul("a0", "a0", "a1"); a.csrrs("a0", "mhartid", "x0")
    a.beq("a0", "x0", 8); a.jal("x0", 0); a.slli("a0", "a0", 2); a.srai("a0", "a0", 31); a.sub("a0", "a0", "a1")
    a.divu("a0", "a0", "a1"); a.bne("a5", "a4", -4); a.jal("ra", -8)
    assert a.done() == [0xFF010113, 0x00112623, 0x00C12083, 0x00008067, 0x00000013, 0x12345537, 0x00000097, 0x000080E7, 0x02B50533,
                        0xF1402573, 0x00050463, 0x0000006F, 0x00251513, 0x41F55513, 0x40B50533, 0x02B55533, 0xFEE79EE3, 0xFF9FF0EF]


def s32(x):
    return x - (1 << 32) if x >> 31 else x


def start(a):
    """gp = output port, sp = stack top"""
    for i in range(1, 32):
        a.addi(f"x{i}", "x0", 0)
    a.li("gp", 0x80000004)
    a.li("sp", 0x2F00)


def finish(a):
    a.sw("x0", 8, "gp")
    a.label("hang")
    a.j("hang")


def out(a, r):
    a.sw(r, 0, "gp")


CORNER = [0, 1, 7, 31, 0x7FFFFFFF, 0x80000000, M, M - 1, 0x12345678, 0xDEADBEEF]


def table_prog(ops, f):
    """apply register-register ops to all pairs of corner operands"""
    a, e = Asm(), []
    start(a)
    a.la("s0", "tab"); a.la("s2", "end")
    a.label("lo"); a.la("s1", "tab")
    a.label("li"); a.lw("a0", 0, "s0"); a.lw("a1", 0, "s1")
    for i, o in enumerate(ops):
        a.ins(o, f"x{20 + i % 8}", "a0", "a1")
        if i % 8 == 7 or i == len(ops) - 1:
            for j in range(i % 8 + 1):
                out(a, f"x{20 + j}")
    a.addi("s1", "s1", 4); a.bne("s1", "s2", "li")
    a.addi("s0", "s0", 4); a.bne("s0", "s2", "lo")
    finish(a)
    a.label("tab"); a.word(*CORNER); a.label("end")
    for x in CORNER:
        for y in CORNER:
            e += [f(o, x, y) & M for o in ops]
    return a, e


def f_alu(o, x, y):
    n = y & 31
    return dict(add=x + y, sub=x - y, sll=x << n, slt=int(s32(x) < s32(y)), sltu=int(x < y), xor=x ^ y, srl=x >> n, sra=s32(x) >> n,
                or_=x | y, and_=x & y)[o]


def f_md(o, x, y):
    sx, sy = s32(x), s32(y)
    if o == "mul": return x * y
    if o == "mulh": return sx * sy >> 32
    if o == "mulhsu": return sx * y >> 32
    if o == "mulhu": return x * y >> 32
    if o == "divu": return x // y if y else M
    if o == "remu": return x % y if y else x
    q = abs(sx) // abs(sy) if sy else 1             # signed: truncate towards zero
    if sy == 0: return M if o == "div" else x
    if (sx < 0) != (sy < 0): q = -q
    return q if o == "div" else sx - q * sy


def p_imm():
    """immediate forms, shifts, LUI, AUIPC, all branch conditions both ways, x0 writes"""
    a, e = Asm(), []
    start(a)
    for x in (0, 5, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFF, 0xA5A5F00F):
        a.li("a0", x)
        for i in (0, 1, -1, 2047, -2048, 0x555):
            for o in OPI:
                a.ins(o, "a1", "a0", i); out(a, "a1")
                u = i & M
                e.append({"addi": x + u, "slti": int(s32(x) < i), "sltiu": int(x < u), "xori": x ^ u, "ori": x | u, "andi": x & u}[o] & M)
        for n in (0, 1, 15, 31):
            for o in SHI:
                a.ins(o, "a1", "a0", n); out(a, "a1")
                e.append({"slli": x << n, "srli": x >> n, "srai": s32(x) >> n}[o] & M)
    p = a.here(); a.auipc("a2", 0xFFFFF); out(a, "a2"); e.append((p + 0xFFFFF000) & M)
    a.li("a0", 77); a.add("x0", "a0", "a0"); a.lw("x0", 0, "x0"); a.jal("x0", 4); out(a, "x0"); e.append(0)
    finish(a)
    return a, e


def p_branch():
    a, e = Asm(), []
    start(a)
    a.la("s0", "tab"); a.la("s2", "end")
    a.label("lo"); a.la("s1", "tab")
    a.label("li"); a.lw("a0", 0, "s0"); a.lw("a1", 0, "s1"); a.li("a2", 0)
    for i, o in enumerate(BR):
        a.ins(o, "a0", "a1", f"t{i}"); a.ori("a2", "a2", 1 << i); a.label(f"t{i}")
    out(a, "a2")
    a.addi("s1", "s1", 4); a.bne("s1", "s2", "li")
    a.addi("s0", "s0", 4); a.bne("s0", "s2", "lo")
    finish(a)
    a.label("tab"); a.word(*CORNER); a.label("end")
    for x in CORNER:
        for y in CORNER:
            t = [x == y, x != y, s32(x) < s32(y), s32(x) >= s32(y), x < y, x >= y]
            e.append(sum((not v) << i for i, v in enumerate(t)))
    return a, e


def p_crc():
    """bitwise CRC-32 of 32 bytes"""
    d = bytes(random.Random(1).randrange(256) for _ in range(32))
    a = Asm(); start(a)
    a.la("s0", "dat"); a.addi("s1", "s0", 32); a.li("a0", M); a.li("s2", 0xEDB88320)
    a.label("by"); a.lbu("t0", 0, "s0"); a.xor("a0", "a0", "t0"); a.li("t1", 8)
    a.label("bi"); a.andi("t2", "a0", 1); a.srli("a0", "a0", 1); a.beq("t2", "x0", "sk"); a.xor("a0", "a0", "s2")
    a.label("sk"); a.addi("t1", "t1", -1); a.bne("t1", "x0", "bi")
    a.addi("s0", "s0", 1); a.bltu("s0", "s1", "by")
    a.xori("a0", "a0", -1); out(a, "a0"); finish(a)
    a.label("dat"); a.word(*struct.unpack("<8I", d))
    return a, [zlib.crc32(d)]


def p_sort():
    """recursive quicksort of 40 signed words"""
    r = random.Random(2); d = [r.randrange(1 << 32) if r.random() < .8 else 5 for _ in range(40)]
    a = Asm(); start(a)
    a.la("a0", "dat"); a.addi("a1", "a0", 4 * 39); a.call("qs")
    a.la("s0", "dat"); a.addi("s1", "s0", 160)
    a.label("pr"); a.lw("t0", 0, "s0"); out(a, "t0"); a.addi("s0", "s0", 4); a.bne("s0", "s1", "pr"); finish(a)
    a.label("qs"); a.bgeu("a0", "a1", "qr")
    a.addi("sp", "sp", -16); a.sw("ra", 0, "sp"); a.sw("a1", 4, "sp")
    a.lw("t0", 0, "a1"); a.mv("t1", "a0"); a.mv("t2", "a0")         # pivot, store index, scan
    a.label("ql"); a.lw("t3", 0, "t2"); a.bge("t3", "t0", "qn")
    a.lw("t4", 0, "t1"); a.sw("t3", 0, "t1"); a.sw("t4", 0, "t2"); a.addi("t1", "t1", 4)
    a.label("qn"); a.addi("t2", "t2", 4); a.bne("t2", "a1", "ql")
    a.lw("t4", 0, "t1"); a.sw("t0", 0, "t1"); a.sw("t4", 0, "a1")
    a.sw("t1", 8, "sp"); a.addi("a1", "t1", -4); a.call("qs")
    a.lw("a0", 8, "sp"); a.lw("a1", 4, "sp"); a.addi("a0", "a0", 4); a.call("qs")
    a.lw("ra", 0, "sp"); a.addi("sp", "sp", 16)
    a.label("qr"); a.ret()
    a.label("dat"); a.word(*d)
    return a, [x & M for x in sorted(map(s32, d))]


def p_matmul():
    r = random.Random(3); n = 8
    A = [[r.randrange(1 << 32) for _ in range(n)] for _ in range(n)]
    B = [[r.randrange(1 << 32) for _ in range(n)] for _ in range(n)]
    a = Asm(); start(a)
    a.la("s0", "A"); a.li("s3", n)
    a.label("i"); a.la("s1", "B"); a.li("s4", n)
    a.label("j"); a.mv("t0", "s0"); a.mv("t1", "s1"); a.li("t2", n); a.li("a0", 0)
    a.label("k"); a.lw("t3", 0, "t0"); a.lw("t4", 0, "t1"); a.mul("t5", "t3", "t4"); a.add("a0", "a0", "t5")
    a.addi("t0", "t0", 4); a.addi("t1", "t1", 4 * n); a.addi("t2", "t2", -1); a.bne("t2", "x0", "k")
    out(a, "a0"); a.addi("s1", "s1", 4); a.addi("s4", "s4", -1); a.bne("s4", "x0", "j")
    a.addi("s0", "s0", 4 * n); a.addi("s3", "s3", -1); a.bne("s3", "x0", "i"); finish(a)
    a.label("A"); a.word(*sum(A, [])); a.label("B"); a.word(*sum(B, []))
    return a, [sum(A[i][k] * B[k][j] for k in range(n)) & M for i in range(n) for j in range(n)]


def p_sieve():
    """primes below 200, byte flags, then trial division check with REM"""
    N = 200
    a = Asm(); start(a)
    a.li("s0", 0x2000); a.li("s1", N); a.li("t0", 2)
    a.label("cl"); a.add("t1", "s0", "t0"); a.sb("x0", 0, "t1"); a.addi("t0", "t0", 1); a.bne("t0", "s1", "cl")
    a.li("t0", 2)
    a.label("o"); a.add("t1", "s0", "t0"); a.lbu("t2", 0, "t1"); a.bne("t2", "x0", "nx"); out(a, "t0")
    a.mul("t3", "t0", "t0"); a.li("t4", 1)
    a.label("in"); a.bgeu("t3", "s1", "nx"); a.add("t5", "s0", "t3"); a.sb("t4", 0, "t5"); a.add("t3", "t3", "t0"); a.j("in")
    a.label("nx"); a.addi("t0", "t0", 1); a.bne("t0", "s1", "o")
    finish(a)
    return a, [p for p in range(2, N) if all(p % q for q in range(2, p))]


def p_fib():
    """doubly recursive Fibonacci: return stack, stack store/load forwarding"""
    a = Asm(); start(a)
    a.li("a0", 11); a.call("fib"); out(a, "a0"); finish(a)
    a.label("fib"); a.li("t0", 2); a.blt("a0", "t0", "fr")
    a.addi("sp", "sp", -12); a.sw("ra", 0, "sp"); a.sw("a0", 4, "sp"); a.addi("a0", "a0", -1); a.call("fib")
    a.sw("a0", 8, "sp"); a.lw("a0", 4, "sp"); a.addi("a0", "a0", -2); a.call("fib")
    a.lw("t1", 8, "sp"); a.add("a0", "a0", "t1"); a.lw("ra", 0, "sp"); a.addi("sp", "sp", 12)
    a.label("fr"); a.ret()
    f = [0, 1]
    while len(f) < 12: f.append(f[-1] + f[-2])
    return a, [f[11]]


def p_sha():
    """SHA-256 of 'abc'"""
    pr = [p for p in range(2, 312) if all(p % q for q in range(2, p))]
    def frac(p, k):                             # 32 fractional bits of the k-th root of p
        n = p << (32 * k); lo, hi = 0, 1 << 40
        while hi - lo > 1:
            m = (lo + hi) // 2
            if m ** k <= n: lo = m
            else: hi = m
        return lo & M
    K = [frac(p, 3) for p in pr[:64]]; H = [frac(p, 2) for p in pr[:8]]
    a = Asm(); start(a)
    def rot(d, s, n, t):
        a.srli(t, s, n); a.slli(d, s, 32 - n); a.or_(d, d, t)
    a.la("s0", "W"); a.li("s1", 48)
    a.label("ex")
    a.lw("t0", 4, "s0"); rot("t1", "t0", 7, "t6"); rot("t2", "t0", 18, "t6"); a.srli("t3", "t0", 3); a.xor("t1", "t1", "t2"); a.xor("t1", "t1", "t3")
    a.lw("t0", 56, "s0"); rot("t4", "t0", 17, "t6"); rot("t2", "t0", 19, "t6"); a.srli("t3", "t0", 10); a.xor("t4", "t4", "t2"); a.xor("t4", "t4", "t3")
    a.lw("t2", 0, "s0"); a.lw("t3", 36, "s0"); a.add("t1", "t1", "t4"); a.add("t1", "t1", "t2"); a.add("t1", "t1", "t3"); a.sw("t1", 64, "s0")
    a.addi("s0", "s0", 4); a.addi("s1", "s1", -1); a.bne("s1", "x0", "ex")
    v = ["a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7"]
    a.la("s2", "H")
    for i, r in enumerate(v): a.lw(r, 4 * i, "s2")
    a.la("s0", "W"); a.la("s3", "K"); a.li("s1", 64)
    a.label("rd")
    rot("t0", "a4", 6, "t6"); rot("t1", "a4", 11, "t6"); a.xor("t0", "t0", "t1"); rot("t1", "a4", 25, "t6"); a.xor("t0", "t0", "t1")
    a.and_("t1", "a4", "a5"); a.xori("t2", "a4", -1); a.and_("t2", "t2", "a6"); a.xor("t1", "t1", "t2")
    a.lw("t2", 0, "s0"); a.lw("t3", 0, "s3")
    for r in ("t0", "t1", "t2", "t3"): a.add("a7", "a7", r)
    rot("t0", "a0", 2, "t6"); rot("t1", "a0", 13, "t6"); a.xor("t0", "t0", "t1"); rot("t1", "a0", 22, "t6"); a.xor("t0", "t0", "t1")
    a.and_("t1", "a0", "a1"); a.and_("t2", "a0", "a2"); a.and_("t3", "a1", "a2"); a.xor("t1", "t1", "t2"); a.xor("t1", "t1", "t3")
    a.add("t0", "t0", "t1"); a.mv("t5", "a7")
    a.mv("a7", "a6"); a.mv("a6", "a5"); a.mv("a5", "a4"); a.add("a4", "a3", "t5"); a.mv("a3", "a2"); a.mv("a2", "a1"); a.mv("a1", "a0"); a.add("a0", "t5", "t0")
    a.addi("s0", "s0", 4); a.addi("s3", "s3", 4); a.addi("s1", "s1", -1); a.bne("s1", "x0", "rd")
    for i, r in enumerate(v): a.lw("t0", 4 * i, "s2"); a.add("t0", "t0", r); out(a, "t0")
    finish(a)
    a.label("H"); a.word(*H); a.label("K"); a.word(*K)
    a.label("W"); a.word(*struct.unpack(">16I", b"abc\x80" + bytes(59) + b"\x18")); a.word(*[0] * 48)
    return a, list(struct.unpack(">8I", hashlib.sha256(b"abc").digest()))


def p_bytes():
    """overlapping byte/halfword/word stores and loads: forwarding from several stores plus memory"""
    a, e, r = Asm(), [], random.Random(5)
    start(a)
    m = bytearray(64)
    a.li("s0", 0x2000)
    for i in range(16):
        x = r.randrange(1 << 32); a.li("t0", x); a.sw("t0", 4 * i, "s0"); m[4 * i:4 * i + 4] = x.to_bytes(4, "little")
    a.fence()
    for _ in range(90):
        for _ in range(r.randrange(1, 5)):
            o = r.choice(["sb", "sb", "sh", "sw"]); n = {"sb": 1, "sh": 2, "sw": 4}[o]
            p = r.randrange(0, 12 // n) * n; x = r.randrange(1 << 32)
            a.li("t0", x); a.ins(o, "t0", p, "s0"); m[p:p + n] = (x & ((1 << 8 * n) - 1)).to_bytes(n, "little")
        o = r.choice(list(LD)); n = {"lb": 1, "lbu": 1, "lh": 2, "lhu": 2, "lw": 4}[o]
        p = r.randrange(0, 12 // n) * n
        a.ins(o, "t1", p, "s0"); out(a, "t1")
        e.append(int.from_bytes(m[p:p + n], "little", signed=not o.endswith("u")) & M)
    finish(a)
    return a, e


def p_trap():
    """every exception cause with mepc, mcause, mtval; CSR behaviour; the three interrupts, vectored"""
    a, e = Asm(), []
    start(a)
    a.la("t0", "vec"); a.ori("t0", "t0", 1); a.csrrw("x0", "mtvec", "t0")
    def trap(cause, val, f):
        """f() assembles one trapping instruction; s11 must not change"""
        a.li("s11", 0x5A5); f(); e.extend([cause, a.here() - 4, val & M]); out(a, "s11"); e.append(0x5A5)
    trap(11, 0, lambda: a.ecall())
    trap(3, 0, lambda: a.ebreak())
    # reserved: zero, ones, branch f3 2/3, load f3 3/6/7, store f3 3/4, OP f7 2, SLL/SLLI/SRLI bad f7, SRET, MRET with rd,
    # JALR f3 1, MISC-MEM f3 2, SYSTEM f3 4
    for w in (0, M, 0x2063, 0x3063, 0x3003, 0x6003, 0x7003, 0x3023, 0x4023, 0x04000033, 0x40001033, 0x40001013, 0x02005013,
              0x10200073, 0x30200173, 0x1067, 0x200F, 0x34004DF3):
        trap(2, 0, lambda: a.word(w))
    a.li("a0", 0x2001)
    trap(4, 0x2001, lambda: a.lh("s11", 0, "a0"))
    trap(4, 0x2005, lambda: a.lhu("s11", 4, "a0"))
    trap(4, 0x2002, lambda: a.lw("s11", 1, "a0"))
    trap(6, 0x2003, lambda: a.sh("a0", 2, "a0"))
    trap(6, 0x2001, lambda: a.sw("a0", 0, "a0"))
    a.la("a1", "hang")
    trap(0, 0, lambda: a.jalr("s11", 2, "a1")); e[-2] = "hang+2"
    p = a.here() + 4; trap(0, p + 6, lambda: a.jal("s11", 6))
    p = a.here() + 4; trap(0, p + 10, lambda: a.beq("x0", "x0", 10))
    a.bne("x0", "x0", 10)                       # not taken: no exception
    trap(2, 0, lambda: a.csrrs("s11", "time", "x0"))
    trap(2, 0, lambda: a.csrrw("s11", "mhartid", "x0"))
    trap(2, 0, lambda: a.csrrs("s11", "instret", "a0"))
    # CSR read-modify-write
    a.li("t0", 0xF0F0F0F0); a.csrrw("x0", "mscratch", "t0"); a.li("t1", 0x0FF00FF0)
    a.csrrs("t2", "mscratch", "t1"); out(a, "t2"); e.append(0xF0F0F0F0)
    a.csrrc("t2", "mscratch", "t0"); out(a, "t2"); e.append(0xFFF0FFF0)
    a.csrrwi("t2", "mscratch", 21); out(a, "t2"); e.append(0x0F000F00)
    a.csrrsi("t2", "mscratch", 10); out(a, "t2"); e.append(21)
    a.csrrci("t2", "mscratch", 3); out(a, "t2"); e.append(31)
    a.csrrs("t2", "mscratch", "x0"); out(a, "t2"); e.append(28)
    a.csrrs("t2", "misa", "x0"); out(a, "t2"); e.append(1 << 30 | 1 << 8 | 1 << 12)
    a.li("t0", M); a.csrrw("x0", "mepc", "t0"); a.csrrs("t2", "mepc", "x0"); out(a, "t2"); e.append(M - 3)
    a.csrrw("x0", "mie", "t0"); a.csrrw("t2", "mie", "x0"); out(a, "t2"); e.append(0x888)
    # retired instruction count of a known sequence; the count includes neither the first read ...
    a.csrrs("t0", "minstret", "x0"); a.nop(); a.nop(); a.nop(); a.csrrs("t1", "instret", "x0")
    a.sub("t1", "t1", "t0"); out(a, "t1"); e.append(4)          # ... nor the second: read + 3 nops
    a.csrrw("x0", "minstret", "x0"); a.nop(); a.csrrs("t1", "minstret", "x0"); out(a, "t1"); e.append(1)
    a.li("t0", M); a.csrrw("x0", "minstret", "t0"); a.nop(); a.nop(); a.csrrs("t1", "minstret", "x0"); out(a, "t1"); e.append(1)
    a.csrrs("t1", "minstreth", "x0"); out(a, "t1"); e.append(1)
    a.csrrs("t0", "mcycle", "x0"); a.csrrs("t1", "mcycle", "x0"); a.sltu("t2", "t0", "t1"); out(a, "t2"); e.append(1)
    # writing the cycle counter: the high half keeps the value, the low half restarts from zero
    a.csrrwi("x0", "mcycleh", 5); a.csrrw("x0", "mcycle", "x0"); a.csrrs("t0", "mcycle", "x0"); a.csrrs("t1", "mcycleh", "x0")
    a.sltiu("t0", "t0", 1000); out(a, "t0"); out(a, "t1"); e.extend([1, 5])
    # interrupts: raise all three lines with MIE clear, see mip, then enable: 11, 3, 7 in priority order
    a.li("t0", 7); a.sw("t0", 4, "gp"); a.fence(); a.nop(); a.nop(); a.csrrs("t2", "mip", "x0"); out(a, "t2"); e.append(0x888)
    a.li("t0", 0x888); a.csrrw("x0", "mie", "t0")
    a.csrrsi("x0", "mstatus", 8); a.label("ii"); a.nop()
    e.extend([1 << 31 | 11, "ii", "irq", 1 << 31 | 3, "ii", "irq", 1 << 31 | 7, "ii", "irq"])
    a.csrrs("t2", "mstatus", "x0"); out(a, "t2"); e.append(0x1888)
    a.csrrci("t2", "mstatus", 8); a.csrrs("t2", "mstatus", "x0"); out(a, "t2"); e.append(0x1880)
    a.wfi(); out(a, "x0"); e.append(0)
    finish(a)
    a.org((a.here() + 63) & ~63)                # vector table
    a.label("vec"); a.j("exc")
    for c in range(1, 12):
        a.j({3: "i3", 7: "i7", 11: "i11"}.get(c, "bad"))
    a.label("bad"); a.li("t3", 0xBAD); out(a, "t3"); a.j("hang")
    a.label("exc"); a.csrrs("t3", "mcause", "x0"); out(a, "t3"); a.csrrs("t3", "mepc", "x0"); out(a, "t3"); a.addi("t3", "t3", 4); a.csrrw("x0", "mepc", "t3")
    a.csrrs("t3", "mtval", "x0"); out(a, "t3"); a.mret()
    for c, bit in ((3, 1), (7, 2), (11, 4)):
        a.label(f"i{c}"); a.csrrs("t3", "mcause", "x0"); out(a, "t3"); a.csrrs("t3", "mepc", "x0"); out(a, "t3")
        a.lw("t4", 4, "gp"); a.xori("t4", "t4", bit); a.sw("t4", 4, "gp"); a.fence(); a.nop(); a.csrrs("t3", "mtval", "x0"); out(a, "t3"); a.mret()
    e = [a.lab["hang"] + 2 if x == "hang+2" else a.lab[x] if x == "ii" else 0 if x == "irq" else x for x in e]
    return a, e


def p_smc():
    """self-modifying code with FENCE.I, and indirect calls through a table"""
    a, e = Asm(), []
    start(a)
    a.la("s0", "patch"); a.la("s1", "src"); a.li("s2", 6)
    a.label("lp"); a.lw("t0", 0, "s1"); a.sw("t0", 0, "s0"); a.fence_i()
    a.li("a0", 100)
    a.label("patch"); a.nop(); out(a, "a0")
    a.addi("s1", "s1", 4); a.addi("s2", "s2", -1); a.bne("s2", "x0", "lp")
    a.li("s3", 12); a.la("s4", "tbl"); a.li("a0", 1)
    a.label("ic"); a.andi("t0", "s3", 3); a.slli("t0", "t0", 2); a.add("t0", "t0", "s4"); a.lw("t0", 0, "t0"); a.jalr("ra", 0, "t0")
    out(a, "a0"); a.addi("s3", "s3", -1); a.bne("s3", "x0", "ic")
    finish(a)
    a.label("f0"); a.slli("a0", "a0", 1); a.ret()
    a.label("f1"); a.addi("a0", "a0", 7); a.ret()
    a.label("f2"); a.xori("a0", "a0", 0x55); a.ret()
    a.label("f3"); a.sub("a0", "x0", "a0"); a.ret()
    a.label("src"); a.addi("a0", "a0", 1); a.addi("a0", "a0", 2); a.jal("x0", 4); a.slli("a0", "a0", 3); a.beq("x0", "x0", 8); a.addi("a0", "a0", -1)
    e += [101, 102, 100, 800, 99]
    # the taken branch skips the output instruction, so that iteration prints nothing
    a.label("tbl"); a.word(*[a.lab[f"f{i}"] for i in range(4)])
    v = 1
    for n in range(12, 0, -1):
        v = [v * 2, v + 7, v ^ 0x55, -v][n & 3] & M
        e.append(v)
    return a, e


def p_ilp():
    """independent ALU work in a loop, four instructions wide"""
    a = Asm(); start(a)
    a.li("s11", 200)
    a.org((a.here() + 15) & ~15)
    a.label("l")
    for i in range(11):
        a.addi(f"x{10 + i}", f"x{10 + i}", i + 1)
    a.nop(); a.nop(); a.nop(); a.addi("s11", "s11", -1); a.bne("s11", "x0", "l")
    for i in range(11): out(a, f"x{10 + i}")
    finish(a)
    return a, [200 * (i + 1) for i in range(11)]


def p_squash():
    """mispredicted branches with loads in flight: the correct path writes ten registers at once, reusing the physical
    registers and ROB entries of the squashed loads, and reads them only after late responses had time to arrive"""
    a, e, r = Asm(), [], random.Random(7)
    n = 24; bits = [r.randrange(2) for _ in range(n)]
    tab = [r.randrange(1 << 32) for _ in range(10)]
    a_regs = [f"x{10 + i}" for i in range(10)]
    start(a)
    a.la("s4", "tab"); a.la("s5", "bits"); a.li("s6", n); a.li("s7", 3)
    a.label("lp"); a.lw("t0", 0, "s5")
    a.mul("t0", "t0", "s7"); a.divu("t0", "t0", "s7")           # the condition arrives late
    a.and_("t1", "t0", "x0"); a.add("t1", "t1", "s4")           # table address, ready before the branch resolves
    for _ in range(3): a.addi("t0", "t0", 1); a.addi("t0", "t0", -1)
    a.bne("t0", "x0", "tk")
    for i, x in enumerate(a_regs): a.lw(x, 4 * i, "t1")
    a.j("jn")
    a.label("tk")
    for i, x in enumerate(a_regs): a.addi(x, "s6", 100 * i)
    a.label("jn")
    a.divu("t2", "s7", "s7"); a.divu("t2", "t2", "s7")          # wait, then use all ten: rotate and add
    a.mv("t3", "t2")
    for x in a_regs: a.slli("t4", "t3", 5); a.srli("t3", "t3", 27); a.or_("t3", "t3", "t4"); a.add("t3", "t3", x)
    out(a, "t3")
    a.addi("s5", "s5", 4); a.addi("s6", "s6", -1); a.bne("s6", "x0", "lp"); finish(a)
    a.label("tab"); a.word(*tab); a.label("bits"); a.word(*bits)
    for k, b in enumerate(bits):
        h = 0
        for i in range(10):
            h = ((h << 5 | h >> 27) + ((n - k) + 100 * i if b else tab[i])) & M
        e.append(h)
    return a, e


def main():
    self_test()
    progs = [("alu", table_prog([o for o in OPR if OPR[o][0] != 1], f_alu)), ("muldiv", table_prog([o for o in OPR if OPR[o][0] == 1], f_md)),
             ("imm", p_imm()), ("branch", p_branch()), ("crc32", p_crc()), ("quicksort", p_sort()), ("matmul", p_matmul()), ("sieve", p_sieve()),
             ("fib", p_fib()), ("sha256", p_sha()), ("bytes", p_bytes()), ("trap", p_trap()), ("smc", p_smc()), ("ilp", p_ilp()),
             ("squash", p_squash())]
    with open("programs.hex", "w") as f:
        for k, (n, (a, e)) in enumerate(progs):
            w = a.done()
            assert len(w) <= 2048, (n, len(w))          # data scratch area starts at 0x2000
            f.write(f"// {k}: {n}\n@{8192 * k:x}\n")
            for x in (w, [len(e)] + e):
                if x is not w: f.write(f"@{8192 * k + 4096:x}\n")
                for i in range(0, len(x), 12): f.write(" ".join(f"{v:x}" for v in x[i:i + 12]) + "\n")
            print(f"{k:2d} {n:10s} {len(w)} words, {len(e)} outputs")


main()
