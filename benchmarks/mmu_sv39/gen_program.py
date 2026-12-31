#!/usr/bin/env python3
"""Reference model (privileged architecture, Sv39 with Svade) and test programs for tb_mmu_sv39.sv.

usage: gen_program.py        writes tiny.hex, small.hex, full.hex

A program is a list of 64-bit words; the bench executes the commands in order:
  1 resets n, n x ppn      new section: reset, memory cleared, page-table frame i has page number ppn;
                           the section is cut short by a reset `resets` times before it runs to its end
  2 index data err         write a PTE (index = frame * 512 + entry); err: reading it gives an access error
  3 priv va exp alt        fetch; exp = {fault, ppn}; alt = expected if accepted after the satp write in flight
  4 ctl va exp             data port; ctl = op | priv << 2 | sum << 4 | mxr << 5 | rs1 << 6 | rs2 << 7 | asid << 8
  5                        wait until everything is answered
  6 n                      wait; the memory port was read n times since the last command 6 (all ones: do not compare)
  7 gap stall latency      input gaps %, memory stalls %, largest memory latency
  9 ctl va exp alt         data port, either answer is right (old or new mapping, no fence between them)
  8 port n                 wait; the last n accesses of the port were accepted in n consecutive clocks
  0                        end
"""
import random

V, R, W, X, U, G, A, D = (1 << i for i in range(8))
ALL = (1 << 64) - 1
def leaf(ppn, fl): return ppn << 10 | fl
def ptr(ppn): return ppn << 10 | V

class Model:
    """Translation as the architecture describes it, straight from memory, without any cache."""
    def __init__(s): s.mem = {}; s.err = set(); s.satp = 0
    def translate(s, va, priv, kind, sm=0, mxr=0, satp=None):
        satp = s.satp if satp is None else satp
        if priv == 3 or satp >> 60 == 0:
            return (2, 0) if va >> 56 else (0, va >> 12)
        top = va >> 38
        if top not in (0, (1 << 26) - 1): return 1, 0
        a = (satp & (1 << 44) - 1) << 12
        for i in (2, 1, 0):
            at = a + 8*(va >> 12 + 9*i & 511)
            if at in s.err or at >> 12 not in s.frames: return 2, 0
            p = s.mem.get(at, 0)
            if not p & V or (p & W and not p & R) or p >> 54: return 1, 0
            if p & (R | X): break
            if p & (D | A | U): return 1, 0
            a = (p >> 10 & (1 << 44) - 1) << 12
        else: return 1, 0
        if kind == 'x' and not p & X: return 1, 0
        if kind == 'r' and not (p & R or mxr and p & X): return 1, 0
        if kind == 'w' and not p & W: return 1, 0
        if priv == 0 and not p & U: return 1, 0
        if priv == 1 and p & U and (kind == 'x' or not sm): return 1, 0
        ppn = p >> 10 & (1 << 44) - 1; low = (1 << 9*i) - 1
        if ppn & low: return 1, 0
        if not p & A or kind == 'w' and not p & D: return 1, 0
        return 0, ppn | va >> 12 & low

class Gen(Model):
    def __init__(s, seed, IE, DE, L2, CP1, CP2):
        super().__init__(); s.r = random.Random(seed); s.w = []; s.cfg = IE, DE, L2, CP1, CP2; s.cnt = {}
    def section(s, nframes, resets=0):
        s.mem = {}; s.err = set(); s.satp = 0
        hi = s.r.sample(range(1 << 36), nframes)
        s.fr = [h << 8 | i for i, h in enumerate(hi)]; s.frames = {f: i for i, f in enumerate(s.fr)}
        s.w += [1, resets, nframes] + s.fr
    def put(s, frame, idx, pte, err=0):
        at = (s.fr[frame] << 12) + 8*idx
        s.mem[at] = pte; (s.err.add if err else s.err.discard)(at)
        s.w += [2, frame*512 + idx, pte, err]
    def mode(s, gap, stall, lat): s.w += [7, gap, stall, lat]
    def sync(s): s.w.append(5)
    def reads(s, n=None): s.w += [6, ALL if n is None else n]
    def note(s, e): s.cnt[e[0]] = s.cnt.get(e[0], 0) + 1; return e[0] << 44 | e[1]
    def fetch(s, va, priv=1, other=None):
        e = s.note(s.translate(va, priv, 'x'))
        o = e if other is None else (lambda t: t[0] << 44 | t[1])(s.translate(va, priv, 'x', satp=other))
        s.w += [3, priv, va, e, o]
    def data(s, va, st=0, priv=1, sm=0, mxr=0):
        s.w += [4, st | priv << 2 | sm << 4 | mxr << 5 | s.r.getrandbits(18) << 6, va, s.note(s.translate(va, priv, 'rw'[st], sm, mxr))]
    def fence(s, va=None, asid=None):
        s.w += [4, 2 | s.r.choice((0, 1, 3)) << 2 | (va is not None) << 6 | (asid is not None) << 7
                | (s.r.getrandbits(16) if asid is None else asid) << 8, s.r.getrandbits(64) if va is None else va, 0]
    def set_satp(s, asid, frame, mode=8):
        v = mode << 60 | asid << 44 | s.fr[frame]
        if mode in (0, 8): s.satp = v
        s.w += [4, 3 | 1 << 2 | s.r.getrandbits(18) << 6, v, 0]
        return v

def sext(vpn, off=0): return (vpn << 12 | off) | (ALL ^ (1 << 39) - 1 if vpn >> 26 else 0)

# ------------------------------------------------------------------ random address spaces
def random_leaf(g, lv, glob):
    r = g.r; ppn = r.getrandbits(44)
    if lv and r.random() < .93: ppn &= ~((1 << 9*lv) - 1)
    elif lv and r.random() < .7: ppn = ppn & ~((1 << 9*lv) - 1) | 1 << r.randrange(9*lv)
    fl = V | r.choice((R, R | W, R | W, R | W | X, R | W | X, X, R | X, W, W | X))
    fl |= (U if r.random() < .5 else 0) | (A if r.random() < .92 else 0) | (D if r.random() < .8 else 0) | (G if glob else 0) | r.getrandbits(2) << 8
    p = leaf(ppn, fl)
    if r.random() < .04: p &= ~V
    if r.random() < .05: p |= 1 << r.randrange(54, 64)
    return p
def random_section(g, rounds, resets):
    r = g.r; g.section(110, resets); g.mode(0, 0, 0)
    asids = r.sample((0, 1, 2, 5, 0x8000, 0xffff, 0x7fff, 0x0100), 3)
    nf = 3; spots = []; where = []                    # spots: (frame, idx, level, space or None, vpn prefix, original PTE)
    v2 = (0, 1, 255, 256, 511, 7); v1 = (0, 1, 256, 511, 42); v0 = (0, 1, 2, 255, 256, 511, 16, 17)
    shared = nf; nf += 1
    def table(frame, lv, space, prefix, keys):
        nonlocal nf
        for k in keys:
            vpn = prefix << 9 | k
            if lv and r.random() < (.8 if lv == 2 else .6):
                t = nf; nf += 1; p = ptr(g.fr[t]) | r.getrandbits(2) << 8
                if r.random() < .05: p |= r.choice((A, D, U, 1 << 54, 1 << 63))
                table(t, lv-1, space, vpn, r.sample(v1, 3) if lv == 2 else r.sample(v0, 5))
            else:
                p = random_leaf(g, lv, space is None)
                if lv == 0 and r.random() < .03: p = ptr(r.getrandbits(44))
            spots.append((frame, k, lv, space, vpn, p)); g.put(frame, k, p, r.random() < .02)
            where.append((vpn, lv))
    for a in range(3):
        table(a, 2, a, 0, r.sample(v2, 3))
        g.put(a, 300, ptr(g.fr[shared]))                # subtree with global pages: must be, and stay, the same in all spaces
    table(shared, 1, None, 300, r.sample(v1, 4))
    assert nf <= 110
    def addr():
        vpn, lv = r.choice(where[-120:]) if r.random() < .95 else (r.getrandbits(27), 0)
        if lv and r.random() < .7:
            vpn, lv = r.choice([w for w in where if w[1] <= lv and w[0] >> 9*(lv - w[1]) == vpn] or [(vpn, lv)])
        va = sext(vpn << 9*lv | r.getrandbits(9*lv), r.getrandbits(12))
        if r.random() < .03: va ^= 1 << r.randrange(39, 64)
        return va
    hot = [addr() for _ in range(12)]
    def access(n, ports='id', other=None):
        for _ in range(n):
            va = r.choice(hot) if r.random() < .6 else addr()
            if r.random() < .75:                        # three of four: an access that succeeds, if there is one
                for _ in range(6):
                    ways = [(kd, pv, sm, mx) for kd in 'xrw' for pv in (0, 1) for sm in (0, 1) for mx in (0, 1)
                            if g.translate(va, pv, kd, sm, mx)[0] == 0 and ('i' if kd == 'x' else 'd') in ports]
                    if ways: break
                    va = r.choice(hot) if r.random() < .5 else addr()
                if ways:
                    kd, pv, sm, mx = r.choice(ways)
                    if kd == 'x': g.fetch(va, pv, other)
                    else: g.data(va, int(kd == 'w'), pv, sm, mx)
                    continue
            if 'i' in ports and (r.random() < .5 or ports == 'i'): g.fetch(va, r.choice((0, 0, 1, 1, 1, 3) if r.random() < .5 else (0, 1)), other)
            else: g.data(va, r.getrandbits(1), r.choice((0, 0, 1, 1, 1, 3) if r.random() < .5 else (0, 1)), r.getrandbits(1), r.getrandbits(1))
    def satp_of(a): return 8 << 60 | asids[a] << 44 | g.fr[a]
    access(12); g.sync()                                # bare after the reset
    cur = 0; g.set_satp(asids[0], 0); g.sync()
    for n in range(rounds):
        g.mode(*r.choice(((0, 0, 0), (0, 0, 0), (30, 40, 3), (0, 70, 12), (80, 0, 1), (5, 5, 30))))
        if r.random() < .3: hot = [addr() for _ in range(12)]
        access(r.randrange(10, 60)); g.sync()
        k = r.random()
        if k < .3:                                      # other space, fetches running across the satp write
            cur = r.randrange(3); old = g.satp
            f0 = len(g.w); access(r.randrange(0, 12), 'i', satp_of(cur))
            g.set_satp(asids[cur], cur); new = g.satp
            g.satp = old; access(r.randrange(0, 12), 'i', new); g.satp = new; g.sync()
        elif k < .36:
            g.set_satp(r.getrandbits(16), 0, r.choice((1, 7, 9, 10, 15))); access(4); g.sync()      # ignored
        elif k < .42:
            g.set_satp(asids[cur], cur, 0); g.sync(); access(10); g.sync(); g.set_satp(asids[cur], cur); g.sync()
        elif k < .5:                                    # needless fences, also without effect
            g.fence(r.choice(hot) ^ (1 << 50 if r.random() < .5 else 0), r.choice(asids + [None])); access(6)
        elif k < .9:                                    # edits with exactly the fences they need
            for _ in range(r.randrange(1, 4)):
                f, i, lv, sp, vpn, orig = r.choice(spots); at = (g.fr[f] << 12) + 8*i
                old = g.mem[at]; olderr = at in g.err; oldptr = not olderr and old & V and not old & (R | W | X)
                new = r.choice((orig, random_leaf(g, lv, sp is None), old ^ r.choice((V, A, D, U, X))))
                newerr = r.random() < .05
                g.put(f, i, new, newerr)
                va = sext(vpn << 9*lv | r.getrandbits(9*lv), r.getrandbits(12)); a = None if sp is None else asids[sp]
                forms = [(None, None)] if sp is None or a is None else [(None, a), (None, None)]
                if not oldptr: forms += [(va, None)] + ([] if a is None else [(va, a)]*3)
                g.fence(*r.choice(forms))
            access(8, 'd'); g.sync()
        else:                                           # new rights and new pages take effect without a fence
            for _ in range(4):
                g.sync()
                f, i, lv, sp, vpn, orig = r.choice(spots); at = (g.fr[f] << 12) + 8*i; old = g.mem[at]
                if at in g.err: g.put(f, i, old)
                elif not old & V: g.put(f, i, old | V)
                elif old & (R | X) and not old >> 54: g.put(f, i, old | A | D | R | r.choice((0, W, X, W | X)))
                va = sext(vpn << 9*lv | r.getrandbits(9*lv), r.getrandbits(12))
                g.data(va, r.getrandbits(1), r.getrandbits(1), 1, 0)
            g.sync()
    g.sync()

# ------------------------------------------------------------------ directed: what is kept, in memory reads
RWX = V | R | W | X | A | D
def directed(g):
    r = g.r; IE, DE, L2, CP1, CP2 = g.cfg; sets = 1 << L2
    g.section(60); g.mode(0, 0, 1)
    pp = lambda: r.getrandbits(44); sp = lambda: r.getrandbits(35) << 9
    # frames: roots 0, 1; 2: second level for vpn2 = 5; 3..18: last level for vpn1 = 0..15; 20..: vpn2 = 10..
    giga = leaf(r.getrandbits(26) << 18, RWX | G)           # the same in both spaces
    for root, base in ((0, 2), (1, 40)):
        g.put(root, 5, ptr(g.fr[base])); g.put(root, 6, ptr(g.fr[19]))
        g.put(root, 7, leaf(r.getrandbits(26) << 18, RWX)); g.put(root, 8, giga)
    for k in range(16):
        g.put(2, k, ptr(g.fr[3+k]))
        for j in range(512 if k in (8, 9) else 6): g.put(3+k, j, leaf(pp(), RWX | (G if j == 5 else 0)))
    for k in range(200): g.put(2, 100+k, leaf(sp(), RWX))
    g.put(40, 0, ptr(g.fr[41]))
    for j in range(5): g.put(41, j, leaf(pp(), RWX))
    g.put(41, 5, g.mem[(g.fr[3] << 12) + 40])               # the global page
    g.put(40, 100, leaf(sp(), RWX))
    g.put(19, 0, leaf(sp(), RWX | G))
    a = lambda k, j: sext((5 << 9 | k) << 9 | j, r.getrandbits(12))
    big = lambda k: sext((5 << 9 | 100+k) << 9 | r.getrandbits(9), r.getrandbits(12))
    gig = lambda v: sext(v << 18 | r.getrandbits(18), r.getrandbits(12))
    def cost(n, f, *args): g.reads(); f(*args); g.reads(n)
    g.set_satp(3, 0); g.sync()
    # walk caches: 3 reads for the first page, 1 in the same table, 2 in the next table
    cost(3, g.data, a(0, 0)); cost(1, g.data, a(0, 1)); cost(2, g.data, a(1, 0)); cost(0, g.data, a(0, 0))
    cost(0, g.fetch, a(0, 1)); cost(1, g.fetch, big(0)); cost(1, g.data, big(0)); cost(0, g.fetch, big(0)); cost(1, g.data, gig(7))
    for k in range(CP1): g.data(a(k, 2)); g.sync()
    for k in range(CP1): cost(1, g.data, a(k, 3))
    cost(2, g.data, a(CP1, 3))
    # what a fence removes: load one page, fence, count the reads of the next access
    p0, p1, pg, b1, g7, g8 = a(0, 0), a(0, 1), a(0, 5), big(1), gig(7), gig(8)      # 4 KB, 4 KB, 4 KB global, 2 MB, 1 GB, 1 GB global
    full = {p0: 3, p1: 3, pg: 3, b1: 2, g7: 1, g8: 1}
    def after(fva, fas, *gone):
        for va in full:
            for load, probe in ((g.data, g.data), (g.fetch, g.fetch)) + (((g.data, g.fetch),) if full[va] == 3 else ()):
                g.fence(); g.sync(); load(va); g.sync(); g.fence(fva, fas); g.sync()
                cost(full[va] if va in gone else 0, probe, va)
    after(p0, 3, p0)
    after(p0, None, p0)
    after(p0, 4)
    after(p0 ^ 1 << 45, None)
    after(p0 ^ 1 << 38, None)
    after(pg, 3)
    after(pg, None, pg)
    after(big(1), 3, b1)
    after(big(1), 2)
    after(gig(7), 3, g7)
    after(gig(8), 3)
    after(gig(8), None, g8)
    after(None, 2)
    after(None, 3, p0, p1, b1, g7)
    after(None, None, *full)
    # another space: own pages, same global pages; back again: everything still there
    g.fence(); g.data(p0); g.data(pg); g.data(g8); g.set_satp(4, 1); g.sync()
    cost(0, g.data, g8); cost(0, g.fetch, pg); cost(0, g.data, pg); cost(3, g.data, p0); cost(1, g.data, big(0))
    g.set_satp(3, 0); g.sync(); cost(0, g.fetch, p0); cost(0, g.data, pg)
    # L2 capacity: 4 pages in every set, then all of them again
    g.fence(); g.sync(); n = min(4*sets, 1024)
    seq = [a(8 + (j >> 9), j & 511) for j in range(n)]
    for va in seq: g.data(va)
    g.reads()
    for va in seq: g.data(va)
    g.reads(0)
    # L1 capacity at one access per clock, on both ports; the entry used last is never replaced
    for port, N, f in ((1, DE, g.data), (0, IE, g.fetch)):
        g.fence(); g.sync()
        for k in range(N): f(big(k))
        g.sync(); g.reads()
        for q in range(6):
            for k in r.sample(range(N), N): f(big(k))
        g.w += [8, port, 6*N]; g.reads(0)
        g.fence(); g.sync(); f(big(190)); g.sync(); g.reads()
        for k in range(150): f(big(k)); f(big(190))
        g.reads(150)
    # the hole left by a fence is filled before a live entry is replaced
    for f in (g.data, g.fetch):
        N = DE if f == g.data else IE
        g.fence(); g.sync()
        for k in range(N): f(big(k)); g.sync()
        g.fence(big(N-1)); g.sync(); f(big(N)); g.sync(); g.reads()
        for k in range(N-1): f(big(k))
        g.reads(0)
    # tables replaced by a 2 MB page without a fence: a 4 KB entry and the new one match the same address
    n = min(DE//2, 5); g.fence(); g.sync(); old = [g.translate(a(2, j), 1, 'r') for j in range(n)]
    for j in range(n): g.data(a(2, j)); g.sync()
    g.fence(p0); g.sync()                               # empties the walk caches, which still point to the old table
    g.put(2, 2, leaf(sp(), RWX)); g.data(a(2, 300)); g.sync()
    for j in list(range(n))*2:
        va = a(2, j); g.data(va); g.w[-4] = 9; g.w.append(old[j][1])
    g.sync(); g.fence(a(2, 0))
    g.fence(); g.sync()
    for j in range(3): g.data(a(2, j))
    g.sync()
    # both ports miss all the time
    for k in range(120): g.data(big(k % 100)); g.fetch(big((k + 50) % 100))
    g.sync()
    g.reads()

def every_bit(g):
    """Each bit that a check looks at, alone: alignment, reserved bits, canonical and physical addresses."""
    r = g.r; g.section(6); g.mode(0, 0, 2)
    for b in range(64): g.data(1 << b | r.getrandbits(12), b & 1); g.fetch(1 << b | r.getrandbits(12), r.choice((0, 1, 3)))
    g.sync()
    g.put(0, 0, ptr(g.fr[1])); g.put(1, 0, ptr(g.fr[2])); g.put(2, 0, leaf(r.getrandbits(44), RWX)); g.put(0, 511, ptr(g.fr[1])); g.put(1, 511, ptr(g.fr[2])); g.put(2, 511, leaf(r.getrandbits(44), RWX))
    g.put(0, 256, ptr(g.fr[1]))
    g.set_satp(1, 0)
    for low in (0, ALL ^ (1 << 38) - 1, ALL):
        for b in range(38, 64): g.data(low ^ 1 << b); g.sync(); g.fetch(low ^ 1 << b); g.sync()
        g.data(low); g.fetch(low)
    for b in range(18): g.put(0, 10 + b, leaf(r.getrandbits(26) << 18 | 1 << b, RWX)); g.data(sext((10 + b) << 18 | r.getrandbits(18)))
    for b in range(9): g.put(1, 10 + b, leaf(r.getrandbits(35) << 9 | 1 << b, RWX)); g.data(sext((10 + b) << 9 | r.getrandbits(9)))
    for b in range(54, 64):
        g.put(2, b, leaf(r.getrandbits(44), RWX) | 1 << b); g.data(sext(b))
        g.put(1, b, ptr(g.fr[2]) | 1 << b); g.data(sext(b << 9)); g.put(0, b, ptr(g.fr[1]) | 1 << b); g.data(sext(b << 18))
    for b in (4, 6, 7):
        g.put(1, 100 + b, ptr(g.fr[2]) | 1 << b); g.data(sext((100 + b) << 9)); g.put(0, 100 + b, ptr(g.fr[1]) | 1 << b); g.data(sext((100 + b) << 18))
    # every combination of the permission bits, privilege, SUM and MXR
    for fl in range(64):
        g.put(2, 100 + fl, leaf(r.getrandbits(44), V | (fl & 15) << 1 | (fl >> 4) << 6))
        for pv in (0, 1):
            g.fetch(sext(100 + fl), pv)
            for q in range(8): g.data(sext(100 + fl), q & 1, pv, q >> 1 & 1, q >> 2)
    g.sync()

def new_rights(g):
    """A cached entry that denies the access is itself replaced, in the L1 and in the L2 TLB."""
    r = g.r; g.section(4); g.mode(0, 0, 1)
    g.put(0, 0, ptr(g.fr[1])); g.put(1, 0, ptr(g.fr[2])); g.set_satp(9, 0); g.sync()
    def cost(n, f, *args): g.reads(); f(*args); g.reads(n)
    for first, second in ((R, W | X), (X, R | W)):
        for q in range(3):
            g.fence(); g.sync(); ppn = r.getrandbits(44); g.put(2, 0, leaf(ppn, V | A | D | first)); g.put(2, 1, leaf(r.getrandbits(44), RWX))
            f, h = (g.data, g.fetch) if first == R else (g.fetch, g.data)
            f(0); g.sync(); f(1 << 12); g.sync()        # the entry to be replaced is not the oldest and has a free one behind it
            g.put(2, 0, leaf(ppn, RWX)); cost(1, h, 0)
            cost(0, h, 0)
            if f == g.data: cost(0, g.data, 0, 1); cost(0, g.data, 0, 1); cost(0, g.data, 1 << 12, 1)
    # both ports: one TLB entry with too few rights, then the full ones
    for st, sm in ((0, 0), (1, 0)):
        g.fence(); g.sync(); ppn = r.getrandbits(44); g.put(2, 2, leaf(ppn, V | A | R | W | X))
        g.data(2 << 12); g.data(1 << 12); g.fetch(2 << 12); g.sync(); g.put(2, 2, leaf(ppn, RWX))
        cost(1 if st else 0, g.data, 2 << 12, st); cost(0, g.data, 2 << 12, st); cost(0, g.fetch, 2 << 12)
    g.sync()

if __name__ == "__main__":
    for name, seed, cfg, n in (("tiny.hex", 1, (2, 2, 1, 2, 2), 60), ("small.hex", 2, (4, 8, 3, 4, 2), 120), ("full.hex", 3, (32, 32, 8, 8, 4), 200)):
        g = Gen(seed, *cfg)
        directed(g); every_bit(g)
        for k in range(4): random_section(g, n, 12 if k == 1 else 0)
        new_rights(g)
        g.w.append(0); print(name, len(g.w), "words; answers ok/page fault/access fault", g.cnt)
        open(name, "w").write("\n".join("%x" % v for v in g.w) + "\n")
