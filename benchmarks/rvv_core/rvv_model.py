"""Instruction-level model of the core, written from the RISC-V unprivileged specification (RV32I) and the vector extension 1.0.

Every vector instruction is executed element by element on Python integers. Register groups are sets of register numbers, and
the overlap rules are checked on these sets. Tail and inactive elements keep their value."""

M32 = 0xffffffff


def sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


class Illegal(Exception):
    pass


class Unknown(Exception):
    """a load from memory that nobody has written"""


class Model:
    def __init__(self, lanes, dmem_words, imem_words=2048):
        self.vlenb = 16 * lanes
        self.v = [bytearray(self.vlenb) for _ in range(32)]
        self.mem = bytearray(4 * lanes * dmem_words)
        self.known = bytearray(len(self.mem))
        self.imem = [0] * imem_words
        self.clock = 0
        self.seen = {}                                                   # executed instructions by name
        self.reset()

    def reset(self):
        self.x = [0] * 32
        self.vl, self.sew, self.lmul8, self.vtype, self.vill = 0, 8, 8, 0, True
        self.vxrm = self.vxsat = 0
        self.clock = 0

    # ---- memory, addresses wrap
    def rd(self, a, n):
        if not all(self.known[(a + k) % len(self.mem)] for k in range(n)):
            raise Unknown
        return int.from_bytes(bytes(self.mem[(a + k) % len(self.mem)] for k in range(n)), "little")

    def wr(self, a, n, val):
        for k in range(n):
            self.mem[(a + k) % len(self.mem)] = val >> (8 * k) & 255
            self.known[(a + k) % len(self.mem)] = 1

    # ---- vector registers: element i of the group starting at r
    def get(self, r, i, bits):
        b = bits // 8
        q, o = divmod(i * b, self.vlenb)
        return int.from_bytes(self.v[(r + q) % 32][o:o + b], "little")

    def put(self, r, i, bits, val):
        b = bits // 8
        q, o = divmod(i * b, self.vlenb)
        self.v[(r + q) % 32][o:o + b] = (val & ((1 << bits) - 1)).to_bytes(b, "little")

    def bit(self, r, i):
        return self.v[r][i // 8] >> (i % 8) & 1

    def putbit(self, r, i, val):
        self.v[r][i // 8] = self.v[r][i // 8] & ~(1 << i % 8) | (val & 1) << i % 8

    # ---- register groups. emul8 = 8 * EMUL
    def group(self, r, emul8):
        if emul8 > 64 or emul8 < 1:
            raise Illegal
        n = max(1, emul8 // 8)
        if r % n:
            raise Illegal
        return set(range(r, r + n))

    def emul8(self, eew):
        t = self.lmul8 * eew
        if t % self.sew:
            raise Illegal                                                # below 1/8
        return t // self.sew

    def check(self, vd, deew, demul8, srcs, vm, dest_is_mask=False):
        """deew = 1 for masks; srcs: (register, eew, emul8, may_overlap)"""
        dst = self.group(vd, demul8)
        for r, eew, em, may in srcs:
            s = self.group(r, em)
            if not dst & s:
                continue
            if not may:
                raise Illegal
            if deew < eew and min(dst) != min(s):
                raise Illegal
            if deew > eew and (em < 8 or max(dst) != max(s)):
                raise Illegal
        if not vm and not dest_is_mask and 0 in dst:
            raise Illegal

    def vlmax(self, sew=None, lmul8=None):
        return self.vlenb * (lmul8 or self.lmul8) // (sew or self.sew)

    # ---- one instruction; returns None, or the reason to stop
    def step(self, pc):
        w = self.imem[pc // 4 % len(self.imem)]
        self.clock += 1                                                  # right for differences within straight scalar code
        self.next = (pc + 4) & M32
        if w == 0x73:
            return 1
        try:
            self.execute(w, pc)
        except Illegal:
            return 2
        return None

    def run(self, pc, limit=200000):
        self.count = 0
        while True:
            r = self.step(pc)
            if r:
                return r, pc
            pc = self.next
            self.count += 1
            assert self.count < limit, "program does not end"

    def setx(self, r, v):
        if r:
            self.x[r] = v & M32

    def note(self, name):
        self.seen[name] = self.seen.get(name, 0) + 1

    def execute(self, w, pc):
        op, rd, f3, rs1, rs2, f7 = w & 127, w >> 7 & 31, w >> 12 & 7, w >> 15 & 31, w >> 20 & 31, w >> 25
        a, b = self.x[rs1], self.x[rs2]
        imm = sx(w >> 20, 12)
        if op == 0x33 or op == 0x13:
            if op == 0x33:
                if f7 not in (0, 32) or (f7 == 32 and f3 not in (0, 5)):
                    raise Illegal
                y, alt = b, f7 == 32
            else:
                if (f3 == 1 and f7) or (f3 == 5 and f7 not in (0, 32)):
                    raise Illegal
                y, alt = imm & M32, f3 == 5 and f7 == 32
            sh = y & 31
            r = [a - y if alt else a + y, a << sh, sx(a, 32) < sx(y, 32), a < y, a ^ y,
                 sx(a, 32) >> sh if alt else a >> sh, a | y, a & y][f3]
            self.setx(rd, int(r))
            self.note("scalar")
        elif op == 0x37:
            self.setx(rd, w & 0xfffff000)
        elif op == 0x17:
            self.setx(rd, pc + (w & 0xfffff000))
        elif op in (0x6f, 0x67, 0x63):
            taken = True
            if op == 0x6f:
                off = sx((w >> 31) << 20 | (w >> 12 & 255) << 12 | (w >> 20 & 1) << 11 | (w >> 21 & 1023) << 1, 21)
                t = pc + off
            elif op == 0x67:
                if f3:
                    raise Illegal
                t = (a + imm) & ~1
            else:
                if f3 in (2, 3):
                    raise Illegal
                off = sx((w >> 31) << 12 | (w >> 7 & 1) << 11 | (w >> 25 & 63) << 5 | (w >> 8 & 15) << 1, 13)
                t = pc + off
                sa, sb = sx(a, 32), sx(b, 32)
                taken = {0: a == b, 1: a != b, 4: sa < sb, 5: sa >= sb, 6: a < b, 7: a >= b}[f3]
            if taken:
                if t & 2:
                    raise Illegal
                self.next = t & M32
            if op != 0x63:
                self.setx(rd, pc + 4)
            self.note("jump" if op != 0x63 else "branch")
        elif op == 0x03:
            if f3 in (3, 6, 7):
                raise Illegal
            n = 1 << (f3 & 3)
            v = self.rd(a + imm, n)
            self.setx(rd, v if f3 & 4 else sx(v, 8 * n))
            self.note("load")
        elif op == 0x23:
            if f3 > 2:
                raise Illegal
            self.wr(a + sx(f7 << 5 | rd, 12), 1 << f3, b)
            self.note("store")
        elif op == 0x0f:
            if f3:
                raise Illegal
        elif op == 0x73:
            self.csr(w, f3, rs1, rd, a)
        elif op == 0x57 and f3 == 7:
            self.vset(w, rd, rs1, a, b)
        elif op == 0x57:
            self.vector(w)
        elif op in (0x07, 0x27):
            self.vmem(w, op == 0x07, a, b)
        else:
            raise Illegal

    def csr(self, w, f3, rs1, rd, a):
        n = w >> 20
        write = f3 & 3 == 1 or rs1 != 0
        if f3 & 3 == 0:
            raise Illegal
        if n == 0x009:
            old = self.vxsat
        elif n == 0x00a:
            old = self.vxrm
        elif n == 0x00f:
            old = self.vxrm << 1 | self.vxsat
        elif n in (0xc20, 0xc21, 0xc22) and not write:
            old = {0xc20: self.vl, 0xc21: 1 << 31 if self.vill else self.vtype, 0xc22: self.vlenb}[n]
        elif n == 0xc00 and not write:
            old = self.clock
        else:
            raise Illegal
        src = rs1 if f3 & 4 else a
        new = {1: src, 2: old | src, 3: old & ~src}[f3 & 3]
        if write:
            if n == 0x009:
                self.vxsat = new & 1
            elif n == 0x00a:
                self.vxrm = new & 3
            else:
                self.vxrm, self.vxsat = new >> 1 & 3, new & 1
        self.setx(rd, old)
        self.note("csr")

    def vset(self, w, rd, rs1, a, b):
        if w >> 31 == 0:
            vt, avl = w >> 20 & 0x7ff, a
        elif w >> 30 == 3:
            vt, avl = w >> 20 & 0x3ff, rs1
        elif w >> 25 == 0x40:
            vt, avl = b, a
        else:
            raise Illegal
        imm = w >> 30 == 3
        lmul8 = {0: 8, 1: 16, 2: 32, 3: 64, 5: 1, 6: 2, 7: 4}.get(vt & 7)
        sew = 8 << (vt >> 3 & 7)
        good = vt >> 8 == 0 and lmul8 is not None and sew <= 32 and sew * 8 <= 32 * lmul8
        if good:
            vm = self.vlmax(sew, lmul8)
            if not imm and rs1 == 0 and rd == 0:
                good = not self.vill and self.vlmax() == vm
                vl = self.vl
            elif not imm and rs1 == 0:
                vl = vm
            else:
                vl = min(avl, vm)
        if good:
            self.vl, self.sew, self.lmul8, self.vtype, self.vill = vl, sew, lmul8, vt & 255, False
        else:
            self.vl, self.sew, self.lmul8, self.vtype, self.vill = 0, 8, 8, 0, True
        self.setx(rd, self.vl)
        self.note("vset" if good else "vset vill")

    # ---- vector memory
    def vmem(self, w, load, base, stride):
        vd, f3, rs2, vm, mop, mew, nf = w >> 7 & 31, w >> 12 & 7, w >> 20 & 31, w >> 25 & 1, w >> 26 & 3, w >> 28 & 1, w >> 29
        if f3 not in (0, 5, 6) or mew:
            raise Illegal
        eew = {0: 8, 5: 16, 6: 32}[f3]
        if mop == 0 and rs2 == 8:                                        # whole registers, no use of vtype
            if nf not in (0, 1, 3, 7) or not vm or (not load and eew != 8):
                raise Illegal
            self.group(vd, 8 * (nf + 1))
            for i in range((nf + 1) * self.vlenb):
                if load:
                    self.put(vd, i, 8, self.rd(base + i, 1))
                else:
                    self.wr(base + i, 1, self.get(vd, i, 8))
            self.note("vl%dr" % (nf + 1) if load else "vs%dr" % (nf + 1))
            return
        if self.vill or nf:
            raise Illegal
        if mop == 0 and rs2 == 11:
            if not vm or eew != 8:
                raise Illegal
            for i in range((self.vl + 7) // 8):
                if load:
                    self.put(vd, i, 8, self.rd(base + i, 1))
                else:
                    self.wr(base + i, 1, self.get(vd, i, 8))
            self.note("vlm" if load else "vsm")
            return
        if mop == 0 and rs2:
            raise Illegal
        if mop & 1:
            data, srcs = self.sew, [(rs2, eew, self.emul8(eew), True)]
            self.group(rs2, self.emul8(eew))
        else:
            data, srcs = eew, []
        if load:
            self.check(vd, data, self.emul8(data), srcs, vm)
        else:
            self.group(vd, self.emul8(data))
        off = [self.get(rs2, i, eew) if mop & 1 else i * stride if mop == 2 else i * eew // 8 for i in range(self.vl)]
        act = [vm or self.bit(0, i) for i in range(self.vl)]
        for i in range(self.vl):
            if act[i]:
                if load:
                    self.put(vd, i, data, self.rd(base + off[i], data // 8))
                else:
                    self.wr(base + off[i], data // 8, self.get(vd, i, data))
        self.note(("vl" if load else "vs") + ["e", "uxei", "se", "oxei"][mop] + (str(eew) if mop & 1 else "") + " sew%d" % data)

    # ---- vector arithmetic
    def round(self, v, d):
        """v >> d with the rounding mode vxrm (v signed or unsigned Python integer)"""
        if d == 0:
            return v
        low, r = v & ((1 << d) - 1), v >> d
        half = 1 << (d - 1)
        inc = [low >= half, low > half or (low == half and r & 1), 0, low != 0 and not r & 1][self.vxrm]
        return r + int(inc)

    def clip(self, v, lo, hi):
        if v < lo or v > hi:
            self.vxsat = 1
        return min(max(v, lo), hi)

    def vector(self, w):
        vd, f3, s1, s2, vm, f6 = w >> 7 & 31, w >> 12 & 7, w >> 15 & 31, w >> 20 & 31, w >> 25 & 1, w >> 26
        if self.vill or f3 in (1, 5):
            raise Illegal
        sew, vl, L = self.sew, self.vl, self.lmul8
        form = {0: "vv", 3: "vi", 4: "vx", 2: "vv", 6: "vx"}[f3]
        rs = self.x[s1]
        act = lambda i: vm or self.bit(0, i)
        if f3 in (2, 6):
            return self.opm(w, form, vd, s1, s2, vm, f6, rs)
        name = {0: "add", 2: "sub", 3: "rsub", 4: "minu", 5: "min", 6: "maxu", 7: "max", 9: "and", 10: "or", 11: "xor", 12: "rgather",
                14: "slideup", 15: "slidedown", 23: "merge", 24: "mseq", 25: "msne", 26: "msltu", 27: "mslt", 28: "msleu", 29: "msle",
                30: "msgtu", 31: "msgt", 32: "saddu", 33: "sadd", 34: "ssubu", 35: "ssub", 37: "sll", 39: "mvnr", 40: "srl", 41: "sra",
                42: "ssrl", 43: "ssra", 44: "nsrl", 45: "nsra", 46: "nclipu", 47: "nclip"}.get(f6)
        forms = {"sub": "vv vx", "rsub": "vx vi", "minu": "vv vx", "min": "vv vx", "maxu": "vv vx", "max": "vv vx", "rgather": "vx vi",
                 "slideup": "vx vi", "slidedown": "vx vi", "msltu": "vv vx", "mslt": "vv vx", "msgtu": "vx vi", "msgt": "vx vi",
                 "ssubu": "vv vx", "ssub": "vv vx", "mvnr": "vi"}.get(name, "vv vx vi")
        if name is None or form not in forms:
            raise Illegal
        top = (1 << sew) - 1
        if name == "mvnr":
            if s1 not in (0, 1, 3, 7) or not vm:
                raise Illegal
            self.group(vd, 8 * (s1 + 1))
            self.group(s2, 8 * (s1 + 1))
            for k in range(s1 + 1):
                self.v[vd + k][:] = self.v[s2 + k]
            self.note("vmv%dr" % (s1 + 1))
            return
        unsigned_imm = name in ("rgather", "slideup", "slidedown", "sll", "srl", "sra", "ssrl", "ssra", "nsrl", "nsra", "nclipu", "nclip")
        scalar = (s1 if unsigned_imm else sx(s1, 5) & M32) if form == "vi" else rs
        one = [(s1, sew, L, True)] if form == "vv" else []
        self.note("v" + name + "." + form)
        if name in ("rgather", "slideup", "slidedown"):
            self.check(vd, sew, L, [(s2, sew, L, name == "slidedown")], vm)
            src = [self.get(s2, i, sew) for i in range(self.vlmax())]
            pick = lambda i: src[i] if i < len(src) else 0
            for i in range(vl):
                if act(i):
                    if name == "rgather":
                        self.put(vd, i, sew, pick(scalar))
                    elif name == "slidedown":
                        self.put(vd, i, sew, pick(i + scalar))
                    elif i >= scalar:
                        self.put(vd, i, sew, src[i - scalar])
            return
        y = lambda i: self.get(s1, i, sew) if form == "vv" else scalar & top
        if name == "merge":
            if vm and s2:
                raise Illegal
            self.check(vd, sew, L, one + ([(s2, sew, L, True)] if not vm else []), vm)
            r = [y(i) if act(i) else self.get(s2, i, sew) for i in range(vl)]
            for i in range(vl):
                self.put(vd, i, sew, r[i])
        elif name[0] == "m" and name[1] == "s":
            self.check(vd, 1, 8, one + [(s2, sew, L, True)], vm, dest_is_mask=True)
            r = []
            for i in range(vl):
                p, q = self.get(s2, i, sew), y(i)
                if name[-1] != "u":
                    p, q = sx(p, sew), sx(q, sew)
                r.append({"eq": p == q, "ne": p != q, "lt": p < q, "le": p <= q, "gt": p > q}[name[2:4]] if act(i) else self.bit(vd, i))
            for i in range(vl):
                self.putbit(vd, i, int(r[i]))
        elif name[0] == "n":                                             # narrowing: vs2 has 2*SEW
            if sew == 32:
                raise Illegal
            self.check(vd, sew, L, one + [(s2, 2 * sew, 2 * L, True)], vm)
            r = {}
            for i in range(vl):
                if act(i):
                    d = (self.get(s1, i, sew) if form == "vv" else scalar) & (2 * sew - 1)
                    v = self.get(s2, i, 2 * sew)
                    if name in ("nsra", "nclip"):
                        v = sx(v, 2 * sew)
                    if name == "nclipu":
                        v = self.clip(self.round(v, d), 0, top)
                    elif name == "nclip":
                        v = self.clip(self.round(v, d), -(top + 1) // 2, top // 2)
                    else:
                        v >>= d
                    r[i] = v
            for i in r:
                self.put(vd, i, sew, r[i])
        else:
            self.check(vd, sew, L, one + [(s2, sew, L, True)], vm)
            for i in range(vl):
                if act(i):
                    p, q = self.get(s2, i, sew), y(i)
                    sp, sq, d = sx(p, sew), sx(q, sew), q & (sew - 1)
                    lo, hi = -(top + 1) // 2, top // 2
                    f = {"add": lambda: p + q, "sub": lambda: p - q, "rsub": lambda: q - p, "minu": lambda: min(p, q),
                         "min": lambda: min(sp, sq), "maxu": lambda: max(p, q), "max": lambda: max(sp, sq), "and": lambda: p & q,
                         "or": lambda: p | q, "xor": lambda: p ^ q, "sll": lambda: p << d, "srl": lambda: p >> d, "sra": lambda: sp >> d,
                         "ssrl": lambda: self.round(p, d), "ssra": lambda: self.round(sp, d), "saddu": lambda: self.clip(p + q, 0, top),
                         "sadd": lambda: self.clip(sp + sq, lo, hi), "ssubu": lambda: self.clip(p - q, 0, top),
                         "ssub": lambda: self.clip(sp - sq, lo, hi)}[name]
                    self.put(vd, i, sew, f())

    def opm(self, w, form, vd, s1, s2, vm, f6, rs):
        sew, vl, L = self.sew, self.vl, self.lmul8
        vv = form == "vv"
        act = lambda i: vm or self.bit(0, i)
        if f6 < 8:                                                       # reductions
            if not vv:
                raise Illegal
            self.group(s2, L)
            name = ["sum", "and", "or", "xor", "minu", "min", "maxu", "max"][f6]
            self.note("vred" + name)
            conv = (lambda v: sx(v, sew)) if name in ("min", "max") else (lambda v: v)
            r = conv(self.get(s1, 0, sew))
            for i in range(vl):
                if act(i):
                    e = conv(self.get(s2, i, sew))
                    r = {"sum": r + e, "and": r & e, "or": r | e, "xor": r ^ e, "minu": min(r, e), "min": min(r, e),
                         "maxu": max(r, e), "max": max(r, e)}[name]
            if vl:
                self.put(vd, 0, sew, r)
        elif f6 in (14, 15):                                             # slide1
            if vv:
                raise Illegal
            self.check(vd, sew, L, [(s2, sew, L, f6 == 15)], vm)
            src = [self.get(s2, i, sew) for i in range(vl)]
            res = [rs] + src[:-1] if f6 == 14 else src[1:] + [rs]
            for i in range(vl):
                if act(i):
                    self.put(vd, i, sew, res[i])
            self.note("vslide1up" if f6 == 14 else "vslide1down")
        elif f6 == 16 and not vv:
            if s2 or not vm:
                raise Illegal
            if vl:
                self.put(vd, 0, sew, rs)
            self.note("vmv.s.x")
        elif f6 == 16:
            if s1 == 0:
                if not vm:
                    raise Illegal
                self.setx(vd, sx(self.get(s2, 0, sew), sew))
                self.note("vmv.x.s")
            elif s1 in (16, 17):
                on = [i for i in range(vl) if act(i) and self.bit(s2, i)]
                self.setx(vd, len(on) if s1 == 16 else on[0] if on else -1)
                self.note("vcpop" if s1 == 16 else "vfirst")
            else:
                raise Illegal
        elif f6 == 18:
            if not vv or s1 not in (4, 5, 6, 7):
                raise Illegal
            f = 4 if s1 < 6 else 2
            if sew // f < 8:
                raise Illegal
            src = sew // f
            self.check(vd, sew, L, [(s2, src, self.emul8(src), True)], vm)
            r = [self.get(s2, i, src) for i in range(vl)]
            for i in range(vl):
                if act(i):
                    self.put(vd, i, sew, sx(r[i], src) if s1 & 1 else r[i])
            self.note("vsext" if s1 & 1 else "vzext")
        elif f6 == 20:
            if not vv:
                raise Illegal
            if s1 in (1, 2, 3):
                self.check(vd, 1, 8, [(s2, 1, 8, False)], 1)
                if not vm and vd == 0:
                    raise Illegal
                before = False
                for i in range(vl):
                    if act(i):
                        b = self.bit(s2, i)
                        self.putbit(vd, i, int({1: not before and not b, 2: not before and b, 3: not before}[s1]))
                        before = before or bool(b)
                self.note(["", "vmsbf", "vmsof", "vmsif"][s1])
            elif s1 in (16, 17):
                if s1 == 17 and s2:
                    raise Illegal
                self.check(vd, sew, L, [(s2, 1, 8, False)] if s1 == 16 else [], vm)
                n = 0
                for i in range(vl):
                    if act(i):
                        self.put(vd, i, sew, n if s1 == 16 else i)
                        n += self.bit(s2, i) if s1 == 16 else 0
                self.note("viota" if s1 == 16 else "vid")
            else:
                raise Illegal
        elif 24 <= f6 < 32:
            if not vv or not vm:
                raise Illegal
            for i in range(vl):
                p, q = self.bit(s2, i), self.bit(s1, i)
                self.putbit(vd, i, [p & ~q, p & q, p | q, p ^ q, p | ~q, ~(p & q), ~(p | q), ~(p ^ q)][f6 - 24])
            self.note("v" + ["mandn", "mand", "mor", "mxor", "morn", "mnand", "mnor", "mxnor"][f6 - 24])
        elif f6 in (36, 37, 38, 39, 41, 43, 45, 47):
            self.check(vd, sew, L, ([(s1, sew, L, True)] if vv else []) + [(s2, sew, L, True)], vm)
            for i in range(vl):
                if act(i):
                    p, q, d = self.get(s2, i, sew), self.get(s1, i, sew) if vv else rs & ((1 << sew) - 1), self.get(vd, i, sew)
                    sp, sq = sx(p, sew), sx(q, sew)
                    self.put(vd, i, sew, {36: (p * q) >> sew, 37: p * q, 38: (sp * q) >> sew, 39: (sp * sq) >> sew, 41: q * d + p,
                                          43: p - q * d, 45: q * p + d, 47: d - q * p}[f6])
            self.note({36: "vmulhu", 37: "vmul", 38: "vmulhsu", 39: "vmulh", 41: "vmadd", 43: "vnmsub", 45: "vmacc", 47: "vnmsac"}[f6] + "." + form)
        elif 48 <= f6 < 56 or f6 in (56, 58, 59, 60, 61, 62, 63):
            if sew == 32 or (f6 == 62 and vv):
                raise Illegal
            wide2 = 52 <= f6 < 56
            self.check(vd, 2 * sew, 2 * L, ([(s1, sew, L, True)] if vv else []) + [(s2, 2 * sew if wide2 else sew, 2 * L if wide2 else L, True)], vm)
            g2 = f6 in (49, 51, 53, 55, 58, 59, 61, 62)                  # signed vs2, vs1
            g1 = f6 in (49, 51, 53, 55, 59, 61, 63)
            r = {}
            for i in range(vl):
                if act(i):
                    n2 = 2 * sew if wide2 else sew
                    p, q = self.get(s2, i, n2), self.get(s1, i, sew) if vv else rs & ((1 << sew) - 1)
                    p, q = sx(p, n2) if g2 else p, sx(q, sew) if g1 else q
                    d = self.get(vd, i, 2 * sew) if f6 >= 60 else 0
                    r[i] = d + p * q if f6 >= 56 else p - q if f6 & 2 else p + q
            for i in r:
                self.put(vd, i, 2 * sew, r[i])
            self.note({48: "vwaddu", 49: "vwadd", 50: "vwsubu", 51: "vwsub", 52: "vwaddu.w", 53: "vwadd.w", 54: "vwsubu.w", 55: "vwsub.w",
                       56: "vwmulu", 58: "vwmulsu", 59: "vwmul", 60: "vwmaccu", 61: "vwmacc", 62: "vwmaccus", 63: "vwmaccsu"}[f6] + "." + form)
        else:
            raise Illegal
