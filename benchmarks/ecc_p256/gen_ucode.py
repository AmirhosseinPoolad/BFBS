#!/usr/bin/env python3
"""Microcode generator for ecc_p256.

Schedules the field operations of each program segment on the two field units, allocates
registers, runs the finished microcode on a cycle model and compares the result with affine
curve arithmetic, and then rewrites the tables between the BEGIN/END markers in ecc_p256.sv.

    python3 gen_ucode.py            check only, print the statistics
    python3 gen_ucode.py --write    also update ecc_p256.sv

Timing of a field unit, relative to the clock t in which a word presents ra/rb:
    t+1  operands at the register file outputs; `mload` or `sub` acts on them
    t+3  add/sub result on the result bus, for one clock
    t+13 product on the result bus, stays for at least 8 clocks
A value written by the word in clock w can be read by the word in clock w+1.
"""
import os
import random
import re
import sys

P = 2**256 - 2**224 + 2**192 + 2**96 - 1
B = 0x5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B
N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
GX = 0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296
GY = 0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5
R = 2**256

ADD_RES, MUL_RES, MUL_HOLD, MUL_II = 3, 13, 8, 8

# register file map; everything from TEMP up is free for the scheduler
REG = dict(SX=0, SY=1, SZ=2, ZERO=3, DX=4, DY=5, DZ=6, ONE=7, B=8, ONEM=9, R2=10, X=11, Y=12,
           FX=13, FY=14, FZ=15, T=16, E2=17, E3=18, E6=19, E12=20, E15=21, E30=22, E32=23)
CONST = dict(ZERO=0, ONE=1, B=B * R % P, ONEM=R % P, R2=R * R % P)
TEMP = 13


class Op:
    """One field operation. srcs: value names; '?DX' reads D or S depending on the scalar bits."""

    def __init__(self, unit, kind, dst, a, b, bc=False, flag=None):
        self.unit, self.kind, self.dst, self.a, self.b = unit, kind, dst, a, b
        self.bc, self.flag = bc, flag


def prog(unit, text, fixed=()):
    """Turn 'd = a * b' lines with reused names into single-assignment operations."""
    ver, ops = {}, []
    lines = [l.split() for l in text.strip().splitlines()]
    last = {l[0]: i for i, l in enumerate(lines)}
    for i, (d, _, a, k, b) in enumerate(lines):
        a, b = ver.get(a, a), ver.get(b, b)
        if d in fixed and last[d] == i:
            name, bc = fixed[d], True
        else:
            name, bc = f"{unit}.{d}.{i}", False
        ops.append(Op(unit, k, name, a, b, bc))
        ver[d] = name
    return ops


ADD = """
t0 = SX * DX
t1 = SY * DY
t2 = SZ * DZ
t3 = SX + SY
t4 = DX + DY
t3 = t3 * t4
t4 = t0 + t1
t3 = t3 - t4
t4 = SY + SZ
X3 = DY + DZ
t4 = t4 * X3
X3 = t1 + t2
t4 = t4 - X3
X3 = SX + SZ
Y3 = DX + DZ
X3 = X3 * Y3
Y3 = t0 + t2
Y3 = X3 - Y3
Z3 = B * t2
X3 = Y3 - Z3
Z3 = X3 + X3
X3 = X3 + Z3
Z3 = t1 - X3
X3 = t1 + X3
Y3 = B * Y3
t1 = t2 + t2
t2 = t1 + t2
Y3 = Y3 - t2
Y3 = Y3 - t0
t1 = Y3 + Y3
Y3 = t1 + Y3
t1 = t0 + t0
t0 = t1 + t0
t0 = t0 - t2
t1 = t4 * Y3
t2 = t0 * Y3
Y3 = X3 * Z3
Y3 = Y3 + t2
X3 = t3 * X3
X3 = X3 - t1
Z3 = t4 * Z3
t1 = t3 * t0
Z3 = Z3 + t1
"""
DBL = """
t0 = ?DX * ?DX
t1 = ?DY * ?DY
t2 = ?DZ * ?DZ
t3 = ?DX * ?DY
t3 = t3 + t3
Z3 = ?DX * ?DZ
Z3 = Z3 + Z3
Y3 = B * t2
Y3 = Y3 - Z3
X3 = Y3 + Y3
Y3 = X3 + Y3
X3 = t1 - Y3
Y3 = t1 + Y3
Y3 = X3 * Y3
X3 = X3 * t3
t3 = t2 + t2
t2 = t2 + t3
Z3 = B * Z3
Z3 = Z3 - t2
Z3 = Z3 - t0
t3 = Z3 + Z3
Z3 = Z3 + t3
t3 = t0 + t0
t0 = t3 + t0
t0 = t0 - t2
t0 = t0 * Z3
Y3 = Y3 + t0
t0 = ?DY * ?DZ
t0 = t0 + t0
Z3 = t0 * Z3
X3 = X3 - Z3
Z3 = t0 * t1
Z3 = Z3 + Z3
Z3 = Z3 + Z3
"""


def segments():
    """(name, operations, repeat count, shift the scalar after each pass)"""
    segs = []
    init = [Op(0, '*', 'SX', 'X', 'R2', True), Op(1, '*', 'SY', 'Y', 'R2', True),
            Op(0, '+', 'SZ', 'ONEM', 'ZERO', True), Op(0, '+', 'DX', 'ZERO', 'ZERO', True),
            Op(0, '+', 'DY', 'ONEM', 'ZERO', True), Op(0, '+', 'DZ', 'ZERO', 'ZERO', True),
            Op(1, '*', 'yy', 'SY', 'SY'), Op(1, '*', 'xx', 'SX', 'SX'), Op(1, '*', 'xxx', 'xx', 'SX'),
            Op(1, '+', 'x2', 'SX', 'SX'), Op(1, '+', 'x3', 'x2', 'SX'), Op(1, '-', 'r0', 'xxx', 'x3'),
            Op(1, '+', 'r1', 'r0', 'B'), Op(1, '-', 'r2', 'r1', 'yy', flag='tz')]
    segs.append(('check', init, 1, False))
    step = prog(0, ADD, dict(X3='SX', Y3='SY', Z3='SZ')) + prog(1, DBL, dict(X3='DX', Y3='DY', Z3='DZ'))
    # both programs read the old S and D, so the operations that replace them go to the end of the list
    segs.append(('ladder', sorted(step, key=lambda o: o.dst in REG), 256, True))
    # the ladder result, then Z^(p-2)
    segs.append(('pick', [Op(1, '+', 'FX', '?DX', 'ZERO', True), Op(1, '+', 'FY', '?DY', 'ZERO', True),
                          Op(1, '+', 'FZ', '?DZ', 'ZERO', True, flag='tz')], 1, False))

    def sqr(src, n):
        segs.append((f'{src}^2', [Op(0, '*', 'T', src, src)], 1, False))
        if n > 1:
            segs.append(('T^2', [Op(0, '*', 'T', 'T', 'T')], n - 1, False))

    def mul(dst, src):
        segs.append((f'{dst}=T*{src}', [Op(0, '*', dst, 'T', src)], 1, False))

    for dst, src, n, by in (('E2', 'FZ', 1, 'FZ'), ('E3', 'E2', 1, 'FZ'), ('E6', 'E3', 3, 'E3'),
                            ('E12', 'E6', 6, 'E6'), ('E15', 'E12', 3, 'E3'), ('E30', 'E15', 15, 'E15'),
                            ('E32', 'E30', 2, 'E2'), ('T', 'E32', 32, 'FZ'), ('T', 'T', 128, 'E32'),
                            ('T', 'T', 32, 'E32'), ('T', 'T', 30, 'E30'), ('T', 'T', 2, 'FZ')):
        sqr(src, n)
        mul(dst, by)
    # 1/Z leaves the Montgomery domain first, so that the last two products are plain numbers
    segs.append(('affine', [Op(0, '*', 'FZ', 'T', 'ONE', True),
                            Op(0, '*', 'x', 'FX', 'FZ', flag='ox'), Op(1, '*', 'y', 'FY', 'FZ', flag='oy')],
                 1, False))
    return segs


def alias(s):
    """Registers a source may read."""
    return [s[1:], 'S' + s[2:]] if s[0] == '?' else [s]


def schedule(ops, prio):
    """Greedy list scheduling. Returns (issue, write) times per operation."""
    made = {}
    for i, o in enumerate(ops):
        made[o.dst] = i
    # a source refers to the value made in this segment if that operation stands earlier in the list
    deps = [[made[r] for s in (o.a, o.b) for r in alias(s) if r in made and made[r] < i]
            for i, o in enumerate(ops)]
    old = [[r for s in (o.a, o.b) for r in alias(s) if r in REG and not (r in made and made[r] < i)]
           for i, o in enumerate(ops)]
    issue, write = {}, {}
    port = [set(), set()]
    wport = [set(), set()]
    lastmul = [-99, -99]
    t = 0
    while len(issue) < len(ops):
        for i in sorted((i for i in range(len(ops)) if i not in issue), key=lambda i: -prio[i]):
            o = ops[i]
            u = o.unit
            if t in port[u] or any(d not in write or write[d] >= t for d in deps[i]):
                continue
            if o.kind == '*' and t - lastmul[u] < MUL_II:
                continue
            # an old register content must have been read by everybody before it is replaced
            readers = [j for j in range(len(ops)) if o.dst in old[j] and j != i]
            if any(j not in issue for j in readers):
                continue
            lo = max([issue[j] + 1 for j in readers], default=0)
            res = MUL_RES if o.kind == '*' else ADD_RES
            units = (0, 1) if o.bc else (u,)
            for w in range(t + res, t + res + (MUL_HOLD if o.kind == '*' else 1)):
                if w >= lo and all(w not in wport[v] for v in units):
                    break
            else:
                continue
            issue[i], write[i] = t, w
            port[u].add(t)
            for v in units:
                wport[v].add(w)
            if o.kind == '*':
                lastmul[u] = t
        t += 1
        if t > 2000:
            return None
    return issue, write


def best(ops, tries, rng):
    made = {o.dst: i for i, o in enumerate(ops)}
    h = [0] * len(ops)
    for i in reversed(range(len(ops))):
        lat = (MUL_RES if ops[i].kind == '*' else ADD_RES) + 1
        h[i] = lat + max((h[j] for j in range(i + 1, len(ops))
                          if any(made.get(r) == i for s in (ops[j].a, ops[j].b) for r in alias(s))), default=0)
    top = None
    for k in range(tries):
        pr = [x + (rng.uniform(0, 30) if k else 0) for x in h]
        s = schedule(ops, pr)
        if s and (top is None or max(s[1].values()) < max(top[1].values())):
            top = s
    return top


def assemble(ops, sched, shift):
    issue, write = sched
    # the segment ends with its last write: the next one may read everything
    n = max(write.values()) + 1
    words = [dict(tz=0, ksh=0, ox=0, oy=0, u=[dict(ml=0, sub=0, ra=0, rb=0, fa=0, fb=0, we=0, wm=0, bc=0, wa=0)
                                              for _ in range(2)]) for _ in range(n)]
    where = dict(REG)
    busy = [{}, {}]
    # temporaries: lowest register that is free from the write to the last read
    last = {}
    for i, o in enumerate(ops):
        for s in (o.a, o.b):
            if s not in REG and s[0] != '?':
                last[s] = max(last.get(s, 0), issue[i])
    used = 0
    for i in sorted(range(len(ops)), key=lambda i: write[i]):
        o = ops[i]
        if o.dst in REG or o.dst not in last:
            continue
        a = TEMP
        while busy[o.unit].get(a, -1) >= write[i]:
            a += 1
        assert a < 32
        busy[o.unit][a] = last[o.dst]
        where[o.dst] = a
        used = max(used, a - TEMP + 1)
    for i, o in enumerate(ops):
        t, w = issue[i], write[i]
        f = words[t]['u'][o.unit]
        f['ra'], f['fa'] = where[o.a.lstrip('?')], int(o.a[0] == '?')
        f['rb'], f['fb'] = where[o.b.lstrip('?')], int(o.b[0] == '?')
        g = words[t + 1]['u'][o.unit]
        g['ml'], g['sub'] = int(o.kind == '*'), int(o.kind == '-')
        h = words[w]['u'][o.unit]
        h['wm'] = int(o.kind == '*')
        if o.dst in where:
            h['we'], h['bc'], h['wa'] = 1, int(o.bc), where[o.dst]
        if o.flag:
            words[w][o.flag] = 1
    words[-1]['ksh'] = int(shift)
    return words, used


def pack(w):
    """MSB first: oy ox ksh tz, unit 1 (22 bits), unit 0 (22 bits)"""
    v = w['oy'] << 3 | w['ox'] << 2 | w['ksh'] << 1 | w['tz']
    for f in reversed(w['u']):
        v = v << 1 | f['fb']
        v = v << 1 | f['fa']
        v = v << 1 | f['ml']
        v = v << 1 | f['sub']
        v = v << 5 | f['ra']
        v = v << 5 | f['rb']
        v = v << 1 | f['we']
        v = v << 1 | f['wm']
        v = v << 1 | f['bc']
        v = v << 5 | f['wa']
    return v


def run(rom, segs, k, x, y):
    """Execute the microcode. Returns (ok, inf, x, y, clocks)."""
    rf = [[None] * 32, [None] * 32]
    for m in rf:
        for r, v in CONST.items():
            m[REG[r]] = v
        m[REG['X']], m[REG['Y']] = x, y
    prev, flag, out, clocks = 0, {}, {}, 0
    ri = pow(R, -1, P)
    for si, (first, lastw, rep) in enumerate(segs):
        for _ in range(rep):
            addq, mulq, ops = [{}, {}], [[], []], [None, None]
            for t in range(first, lastw + 1):
                w = rom[t]
                clocks += 1
                flip = (k >> 255) ^ prev
                res, writes = [None, None], []
                for u in range(2):
                    f = w['u'][u]
                    if ops[u]:
                        a, b = ops[u]
                        if f['ml']:
                            assert not mulq[u] or t - mulq[u][-1][0] >= MUL_II
                            mulq[u].append((t, a * b * ri % P if None not in (a, b) else None))
                        elif None not in (a, b):
                            addq[u][t + ADD_RES - 1] = (a - b if f['sub'] else a + b) % P
                    ops[u] = (rf[u][f['ra'] ^ (4 * (f['fa'] & flip))], rf[u][f['rb'] ^ (4 * (f['fb'] & flip))])
                    if f['wm']:
                        done = [m for m in mulq[u] if m[0] + MUL_RES - 1 <= t]
                        res[u] = done[-1][1]
                    else:
                        res[u] = addq[u].get(t)
                    if f['we']:
                        assert res[u] is not None
                        for v in ((0, 1) if f['bc'] else (u,)):
                            writes.append((v, f['wa'], res[u]))
                assert len({v for v, _, _ in writes}) == len(writes)
                for v, a, d in writes:
                    rf[v][a] = d
                if w['tz']:
                    flag[si] = res[1] == 0
                if w['ox']:
                    out['x'] = res[0]
                if w['oy']:
                    out['y'] = res[1]
                if w['ksh']:
                    prev, k = k >> 255, k << 1 & R - 1
    return flag[0], flag[2], out['x'], out['y'], clocks


def affine_add(p, q):
    if p is None or q is None:
        return q if p is None else p
    if p[0] == q[0]:
        if (p[1] + q[1]) % P == 0:
            return None
        s = (3 * p[0] * p[0] - 3) * pow(2 * p[1], -1, P)
    else:
        s = (q[1] - p[1]) * pow(q[0] - p[0], -1, P)
    x = (s * s - p[0] - q[0]) % P
    return x, (s * (p[0] - x) - p[1]) % P


def affine_mul(k, p):
    r = None
    for bit in bin(k)[2:]:
        r = affine_add(r, r)
        if bit == '1':
            r = affine_add(r, p)
    return r


def main():
    rng = random.Random(256)
    # word 0 is a no-operation and not used; at rest the address is the first word of segment 0
    rom = [assemble([Op(0, '+', 'none', 'ZERO', 'ZERO')], ({0: 0}, {0: 3}), False)[0][3]]
    table, seen = [], {}
    for name, ops, rep, shift in segments():
        if name not in seen:
            words, used = assemble(ops, best(ops, 4000 if len(ops) > 20 else 50, rng), shift)
            seen[name] = (len(rom), len(rom) + len(words) - 1)
            rom += words
            print(f"{name:10s} {len(words):4d} clocks, {len(ops):3d} operations, {used} temporaries")
        table.append((*seen[name], rep))
    print(f"{len(rom)} words, {len(table)} segments")
    pts = [(GX, GY), affine_mul(rng.getrandbits(256), (GX, GY))]
    clocks = set()
    for k in [0, 1, 2, 3, N - 1, N, N + 1, 2**256 - 1, 2**255] + [rng.getrandbits(256) for _ in range(8)]:
        for pt in pts:
            ok, inf, x, y, c = run(rom, table, k, *pt)
            clocks.add(c)
            assert ok and ((x, y) == (affine_mul(k, pt) or (0, 0))) and inf == (k % N == 0), hex(k)
    assert not run(rom, table, 1, GX, GY ^ 1)[0]
    assert len(clocks) == 1
    print(f"cycle model agrees with affine arithmetic, {clocks.pop()} microcode clocks")
    if '--write' in sys.argv:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ecc_p256.sv')
        src = open(path).read()
        body = ''.join(f"            9'd{i}: word <= 48'h{pack(w):012x};\n" for i, w in enumerate(rom) if pack(w))
        segt = ''.join(f"            6'd{i}: seg = {{1'b{int(i == len(table) - 1)}, 9'd{a}, 9'd{b - a}, 8'd{r - 1}}};\n"
                       for i, (a, b, r) in enumerate(table))
        for tag, text in (('UCODE', body), ('SEGMENTS', segt)):
            src, n = re.subn(rf"(// BEGIN {tag}[^\n]*\n).*?( *// END {tag})", lambda m: m[1] + text + m[2],
                             src, flags=re.S)
            assert n == 1
        open(path, 'w').write(src)
        print('updated', path)


if __name__ == '__main__':
    main()
