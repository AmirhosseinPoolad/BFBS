#!/usr/bin/env python3
"""Writes the test vectors of tb_cabac_dec.sv.

  bytes.hex   {last, byte} of every slice, one after the other
  cmds.hex    {op[4:0], arg[8:0]}
  beats.hex   {magnitude, negative, err, last, pos[5:0]} of every expected beat
  slices.hex  per slice: first byte, first command, first beat, clocks at full speed from the command after START to
              the next START (0 = not checked)

Kinds of slices:
  real      s_*.264, encoded by x264 (libx264 build 164) from a synthetic moving picture and parsed by h264.py
  coded     random elements, binarised here from tables 9-34 to 9-39 and coded by the encoder of cabac_model.py; the
            expected values are the ones that went in, the decoder model is not involved
  bad       coded slices with an illegal element, a missing stop bit, a cut end, an early START or trailing bytes
  noise     random bytes under random commands; expected values from the decoder model
"""
import random, sys, os, collections
from cabac_model import *
import h264
here = os.path.dirname(os.path.abspath(__file__))
rnd = random.Random(264)

def beat(v, last=1, pos=0, err=0): return (abs(v) << 9) | (int(v < 0) << 8) | (int(err) << 7) | (int(last) << 6) | pos

def resid_beats(v): return [beat(0)] if v is None else [beat(l, i == len(v) - 1, p) for i, (p, l) in enumerate(v)]

# ---------------------------------------------------------------- binarisation, written out as strings
I_STR = {0: '0', 25: '1T'}
for v in range(1, 25):
    luma, chroma, pred = (v - 1) // 12, (v - 1) // 4 % 3, (v - 1) % 4
    I_STR[v] = '1t' + str(luma) + ['0', '10', '11'][chroma] + format(pred, '02b')
B_STR = '0 100 101 110000 110001 110010 110011 110100 110101 110110 110111 111110 1110000 1110001 1110010 1110011 1110100 1110101 1110110 1110111 1111000 1111001 111111'.split()
P_STR = ['000', '011', '010', '001']
SP_STR = ['1', '00', '011', '010']
SB_STR = '0 100 101 11000 11001 11010 11011 111000 111001 111010 111011 11110 11111'.split()

class Writer:
    def __init__(s, qp, idc): s.e = Enc(); s.e.start(qp, idc)
    def table(s, bins, ctx):
        "ctx: function of (binIdx, bins so far); t and T are the terminating bin 0 and 1"
        for i, b in enumerate(bins):
            if b in 'tT': s.e.term(int(b == 'T'))
            else: s.e.reg(ctx(i, bins), int(b))
    def itype(s, v, first, o, suffix):
        def ctx(i, b):
            if i == 0: return first
            if suffix: return o + (1 if i == 2 else 2 if i == 3 else (2 if b[3] != '0' else 3) if i == 4 else 3)
            return o + (3 if i == 2 else 4 if i == 3 else (5 if b[3] != '0' else 6) if i == 4 else (6 if b[3] != '0' else 7) if i == 5 else 7)
        s.table(I_STR[v], ctx)
    def unary(s, n, ctx):
        for i in range(n): s.e.reg(ctx(i), 1)
        s.e.reg(ctx(n), 0)
    def eg(s, v, k):
        while v >= 1 << k: s.e.byp(1); v -= 1 << k; k += 1
        s.e.byp(0)
        for j in range(k - 1, -1, -1): s.e.byp(v >> j & 1)
    def put(s, name, arg, v):
        r = s.e.reg; inc = arg & 3
        if name in ('SKIP_P', 'SKIP_B', 'FIELD', 'T8'): r({'SKIP_P': 11, 'SKIP_B': 24, 'FIELD': 70, 'T8': 399}[name] + inc, v)
        elif name == 'MB_SI':
            r(inc, int(v > 0))
            if v: s.itype(v - 1, 3 + (arg >> 2), 3, 0)
        elif name == 'MB_I': s.itype(v, 3 + inc, 3, 0)
        elif name == 'MB_P':
            if v < 5: s.table(P_STR[v], lambda i, b: 14 + (i if i < 2 else 3 if b[1] == '1' else 2))
            else: r(14, 1); s.itype(v - 5, 17, 17, 1)
        elif name == 'MB_B':
            s.table(B_STR[v] if v < 23 else '111101', lambda i, b: 27 + (inc if i == 0 else 3 if i == 1 else (4 if b[1] == '1' else 5) if i == 2 else 5))
            if v >= 23: s.itype(v - 23, 32, 32, 1)
        elif name == 'SUB_P': s.table(SP_STR[v], lambda i, b: 21 + i)
        elif name == 'SUB_B': s.table(SB_STR[v], lambda i, b: 36 + (i if i < 2 else (2 if b[1] == '1' else 3) if i == 2 else 3))
        elif name == 'REF': s.unary(v, lambda i: 54 + (inc if i == 0 else 4 if i == 1 else 5))
        elif name == 'QPD': s.unary(2 * v - 1 if v > 0 else -2 * v, lambda i: 60 + ((arg & 1) if i == 0 else 2 if i == 1 else 3))
        elif name in ('MVDX', 'MVDY'):
            o = 40 if name == 'MVDX' else 47; ctx = lambda i: o + ([0, 1, 2][(arg > 2) + (arg > 32)] if i == 0 else min(i + 2, 6))
            a = abs(v)
            for i in range(min(a, 9)): r(ctx(i), 1)
            if a < 9: r(ctx(a), 0)
            else: s.eg(a - 9, 3)
            if a: s.e.byp(int(v < 0))
        elif name == 'IPRED':
            r(68, int(v == 8))
            if v < 8: [r(69, v >> j & 1) for j in range(3)]
        elif name == 'ICHROMA': [r(64 + (inc if i == 0 else 3), int(b)) for i, b in enumerate(['0', '10', '110', '111'][v])]
        elif name == 'CBP':
            t = [arg >> j & 1 for j in range(9)]; z = [int(not v >> j & 1) for j in range(4)]
            for j, (a, b) in enumerate(((t[0], t[2]), (z[0], t[3]), (t[1], z[0]), (z[2], z[1]))): r(73 + a + 2 * b, v >> j & 1)
            if t[8]:
                r(77 + t[4] + 2 * t[5], int(v >= 16))
                if v >= 16: r(81 + t[6] + 2 * t[7], int(v >= 32))
        elif name == 'EOS': s.e.term(v)
        elif name == 'RESID': s.resid(arg, v)
        else: raise KeyError(name)
    def resid(s, arg, v):
        r = s.e.reg; cat = arg & 15; fld = arg >> 4 & 1; coded = arg >> 7 & 1; c422 = arg >> 8
        if coded: r(CBF[cat] + (arg >> 5 & 3), int(v is not None))
        if v is None: return
        n = 8 if cat == 3 and c422 else NC[cat]; lev = dict(v); top = max(lev)
        for i in range(min(top + 1, n - 1)):
            if cat == 3: a = b = min(i // (n // 4), 2)
            elif n == 64: a = (SIG8I if fld else SIG8F)[i]; b = LAST8[i]
            else: a = b = i
            r((SIGF if fld else SIG)[cat] + a, int(i in lev))
            if i in lev: r((LASF if fld else LAS)[cat] + b, int(i == top))
        g = q = 0
        for p in sorted(lev, reverse=True):
            m = abs(lev[p]) - 1; o = ABS[cat]
            c0 = o + (0 if g else min(4, 1 + q)); c1 = o + 5 + min(4 - (cat == 3), g)
            for i in range(min(m, 14)): r(c1 if i else c0, 1)
            if m < 14: r(c1 if m else c0, 0)
            else: s.eg(m - 14, 0)
            s.e.byp(int(lev[p] < 0))
            if m: g += 1
            else: q += 1
    def bytes(s):
        b = s.e.bits + [0] * (-len(s.e.bits) % 8)
        return bytes(int(''.join(map(str, b[i:i + 8])), 2) for i in range(0, len(b), 8))

# ---------------------------------------------------------------- random elements
MAXLEV = 15 + 2 ** 22 - 2; MAXMVD = 2 ** 22
def level():
    x = rnd.random()
    m = 1 if x < .5 else rnd.randint(1, 4) if x < .8 else rnd.randint(1, 20) if x < .94 else rnd.randint(14, 200) if x < .985 else rnd.randint(1, 1 << rnd.randint(5, 22))
    return m if rnd.random() < .5 else -m
def block(n):
    d = rnd.choice((.03, .1, .3, .6, 1.0)); k = rnd.choice((n, n, max(1, n // 4), rnd.randint(1, n)))
    pos = [i for i in range(k) if rnd.random() < d] or [rnd.randrange(n)]
    return [(p, level()) for p in reversed(pos)]
def element(name=None):
    name = name or rnd.choice('SKIP_P SKIP_B FIELD MB_SI MB_I MB_P MB_B SUB_P SUB_B REF MVDX MVDX MVDY MVDY QPD IPRED IPRED ICHROMA CBP CBP T8 EOS'.split() + ['RESID'] * 16)
    inc3 = rnd.randrange(3); inc4 = rnd.randrange(4)
    if name in ('SKIP_P', 'SKIP_B', 'FIELD', 'T8'): return name, inc3, rnd.randrange(2)
    if name == 'MB_SI': return name, inc3 | rnd.randrange(3) << 2, rnd.randrange(26)
    if name == 'MB_I': return name, inc3, rnd.randrange(25)
    if name == 'MB_P': return name, 0, rnd.choice([0, 1, 2, 3, 0, 1, 2, 3] + list(range(5, 30)))
    if name == 'MB_B': return name, inc3, rnd.randrange(48)
    if name == 'SUB_P': return name, 0, rnd.randrange(4)
    if name == 'SUB_B': return name, 0, rnd.randrange(13)
    if name == 'REF': return name, inc4, rnd.choice((0, 0, 1, 1, 2, 3, rnd.randrange(32)))
    if name == 'QPD': return name, inc4 & 1, rnd.choice((0, 0, 1, -1, 2, -2, rnd.randint(-44, 44)))
    if name in ('MVDX', 'MVDY'):
        x = rnd.random(); m = rnd.randrange(9) if x < .6 else rnd.randrange(6, 40) if x < .9 else rnd.randrange(1 << rnd.randint(4, 22))
        return name, rnd.choice((0, 2, 3, 32, 33, 127, rnd.randrange(128))), m if rnd.random() < .5 else -m
    if name == 'IPRED': return name, 0, rnd.randrange(9)
    if name == 'ICHROMA': return name, inc3, rnd.randrange(4)
    if name == 'CBP': a = rnd.randrange(512); return name, a, rnd.randrange(48 if a >> 8 else 16)
    if name == 'EOS': return name, 0, 0
    cat = rnd.randrange(14); coded = int(rnd.random() < .7); c422 = rnd.randrange(2); a = cat | rnd.randrange(2) << 4 | inc4 << 5 | coded << 7 | c422 << 8
    return name, a, None if coded and rnd.random() < .2 else block(8 if cat == 3 and c422 else NC[cat])

out = dict(bytes=[], cmds=[], beats=[], slices=[]); used = set(); stats = collections.Counter(); opsn = collections.Counter()
def emit(kind, data, cmds, beats, clocks=0):
    out['slices'] += [len(out['bytes']), len(out['cmds']), len(out['beats']), clocks]
    out['bytes'] += list(data[:-1]) + [data[-1] | 256]
    out['cmds'] += [o << 9 | a for o, a in cmds]; out['beats'] += beats; stats[kind] += 1
    for o, a in cmds: opsn[OPS[o] if o < len(OPS) else 'BAD'] += 1
def pack(qp, idc): return qp & 127 | idc << 7

def coded(elems, qp, idc, kind='coded', tail=None):
    """encode, end with EOS = 1; tail(writer, cmds, beats) may add something else instead"""
    w = Writer(qp, idc); cmds = [(OP['START'], pack(qp, idc))]; beats = [beat(0)]
    for name, arg, v in elems:
        if name == 'PCM':
            for x in v: w.e.pcm(x); cmds.append((OP['PCM'], 0)); beats.append(beat(x))
            w.e.engine(); cmds.append((OP['ENGINE'], 0)); beats.append(beat(0)); continue
        w.put(name, arg, v); cmds.append((OP[name], arg)); beats += resid_beats(v) if name == 'RESID' else [beat(v)]
    if tail: tail(w, cmds, beats)
    else: w.put('EOS', 0, 1); cmds.append((OP['EOS'], 0)); beats.append(beat(1))
    used.update(w.e.used); d = w.bytes()
    assert model(d, cmds)[0] == beats                           # encoder and decoder model agree
    emit(kind, d, cmds, beats); return d, cmds, beats

# ---- decoder model for slices whose outcome is not known beforehand
def model(data, cmds):
    """Arithmetic decoding is over after a terminating 1, so an ENGINE command is put into cmds before the next element."""
    s = SE(data); e = s.e; beats = []; k = 0
    while k < len(cmds):
        if e.ended and OPS[min(cmds[k][0], 21)] not in ('START', 'ENGINE', 'PCM'): cmds.insert(k, (OP['ENGINE'], 0))
        o, a = cmds[k]; k += 1
        name = OPS[o] if o < len(OPS) else 'BAD'; inc = a & 3; e.stopbad = False
        try:
            if name == 'START':
                q = a & 127; e.start(q - 128 if q > 63 else q, a >> 7); beats.append(beat(0, err=e.over or e.o >= 510)); continue
            if name == 'ENGINE': x = e.engine(); beats.append(beat(0, err=x or e.over)); continue
            if name == 'PCM': v = e.pcm(); beats.append(beat(v, err=e.over)); continue
            if name == 'BAD' or (name == 'RESID' and a & 15 > 13): beats.append(beat(0, err=1)); continue
            if name == 'RESID':
                v = s.resid(a & 15, a >> 4 & 1, a >> 5 & 3, a >> 7 & 1, a >> 8)
                beats += [beat(0, err=e.over)] if v is None else [beat(l, i == len(v) - 1, p, ov) for i, (p, l, ov) in enumerate(s.res)]; continue
            v = {'SKIP_P': lambda: e.reg(11 + inc), 'SKIP_B': lambda: e.reg(24 + inc), 'FIELD': lambda: e.reg(70 + inc), 'T8': lambda: e.reg(399 + inc),
                 'MB_SI': lambda: s.mb_si(inc, a >> 2 & 3), 'MB_I': lambda: s.mb_i(inc), 'MB_P': s.mb_p, 'MB_B': lambda: s.mb_b(inc), 'SUB_P': s.sub_p, 'SUB_B': s.sub_b,
                 'REF': lambda: s.ref(inc), 'QPD': lambda: s.qpd(a & 1), 'MVDX': lambda: s.mvd(40, a & 127), 'MVDY': lambda: s.mvd(47, a & 127), 'IPRED': s.ipred,
                 'ICHROMA': lambda: s.ichroma(inc), 'CBP': lambda: s.cbp(*[a >> j & 1 for j in range(9)]), 'EOS': e.term}[name]()
            beats.append(beat(v, err=e.over or e.stopbad))
        except Limit as x:
            if name == 'RESID': beats += [beat(l, 0, p, ov) for p, l, ov in s.res]
            beats.append(beat(x.args[0], err=1))
    return beats, e

def main():
    # real streams
    for f in sorted(os.listdir(here)):
        if not f.endswith('.264'): continue
        for sl in h264.parse(os.path.join(here, f)):
            e = sl.se.e; used.update(e.used)
            cmds = [(o, a if o else pack(sl.qp, sl.idc)) for o, a, _ in sl.log]
            beats = [b for o, _, v in sl.log for b in (resid_beats(v) if o == OP['RESID'] else [beat(v)])]
            plain = not any(o in (OP['PCM'], OP['ENGINE']) for o, _ in cmds)
            emit('real', sl.data, cmds, beats, e.bins + len(cmds) - 1 if plain else 0)
    nreal = len(used)
    # coded slices: random, every context of every table, and the extremes of each range
    for i in range(24):
        el = [element() for _ in range(rnd.randint(20, 90))]
        if i % 4 == 0:
            k = rnd.randrange(len(el))
            el[k:k] = [('MB_I', rnd.randrange(3), 25), ('PCM', 0, [rnd.randrange(256) for _ in range(rnd.randint(1, 12))])]
        coded(el, rnd.choice((-64, -36, -1, 0, 51, 52, 63, rnd.randint(0, 51), rnd.randint(0, 51))), i & 3)
    for idc in range(4):
        for fld in (0, 1):                                      # full 8x8 maps, all blocks of all categories
            el = [('RESID', cat | fld << 4 | inc << 5 | 128 | (cat == 3 and k) << 8, [(p, level()) for p in range((8 if cat == 3 and k else NC[cat]) - 1, -1, -1 - k)])
                  for cat in range(14) for inc, k in ((rnd.randrange(4), 0), (rnd.randrange(4), 1))]
            el += [('RESID', cat | fld << 4 | inc << 5 | 128, None) for cat in range(14) for inc in range(4)]
            # levels 1 1 1 1 1 2 3 2 3 2 walk through all contexts of the level prefix
            el += [('RESID', cat | fld << 4 | (cat == 3) << 8, [(9 - i, l) for i, l in enumerate((1, -1, 1, 1, -1, 2, 3, -2, 3, 2))][2 * (cat == 3):]) for cat in range(14)]
            el += [('RESID', 3 | 256, [(7 - i, 3) for i in range(8)])]
            rnd.shuffle(el); coded(el, 10 + 9 * idc + fld, idc)
    for idc in range(4):
        el = [('MB_I', i, v) for i in range(3) for v in (0, 1 + rnd.randrange(24))] + [('MB_I', 0, v) for v in range(25)] + [('MB_SI', i | j << 2, v) for i in range(3) for j in range(3) for v in (0, rnd.randint(1, 25))]
        el += [('MB_P', 0, v) for v in [0, 1, 2, 3] + list(range(5, 30))] + [('MB_B', rnd.randrange(3), v) for v in range(48)] + [('SUB_P', 0, v) for v in range(4)] + [('SUB_B', 0, v) for v in range(13)]
        el += [(n, i, v) for n in ('SKIP_P', 'SKIP_B', 'FIELD', 'T8') for i in range(3) for v in (0, 1)] + [('ICHROMA', i, v) for i in range(3) for v in range(4)] + [('IPRED', 0, v) for v in range(9)]
        el += [('REF', i, v) for i in range(4) for v in (0, 1, 31)] + [('QPD', i, v) for i in range(2) for v in (0, 1, -1, 44, -44)] + [('CBP', rnd.randrange(512) | 256, v) for v in range(48)] + [('CBP', a, v) for a in (0, 5, 10, 15) for v in (0, 15)]
        el += [(n, a, v) for n in ('MVDX', 'MVDY') for a in (0, 2, 3, 32, 33) for v in (rnd.randint(1, 9), -rnd.randint(1, 9))] + [(n, 0, v) for n in ('MVDX', 'MVDY') for v in (0, 8, -9, 10, MAXMVD, -MAXMVD)]
        el += [('RESID', cat, [(1, 15), (0, -14)]) for cat in (0, 13)] + [('RESID', 2, [(3, MAXLEV), (2, -MAXLEV), (1, 16), (0, 1)])]
        rnd.shuffle(el); coded(el, 28, idc)
    for m, tail in ((25, 0), (30, 5), (48, 23)):                # I_PCM from every macroblock type tree
        nm = ['MB_I', 'MB_P', 'MB_B'][(tail > 0) + (tail > 5)]
        coded([element('RESID'), (nm, 0, m), ('PCM', 0, [0, 255, 170]), element('RESID'), element('MVDX')], 30, 1)
    coded([('MB_SI', 0, 26), ('PCM', 0, [1]), element('CBP')], 30, 3)
    # illegal elements; decoding goes on after them
    more = lambda: [element() for _ in range(6)]
    def bad_ref(w, c, b): [w.e.reg(54 + (0 if i == 0 else 4 if i == 1 else 5), 1) for i in range(32)]; c.append((OP['REF'], 0)); b.append(beat(32, err=1)); fin(w, c, b)
    def bad_qpd(w, c, b): [w.e.reg(60 + (0 if i == 0 else 2 if i == 1 else 3), 1) for i in range(89)]; c.append((OP['QPD'], 0)); b.append(beat(89, err=1)); fin(w, c, b)
    def bad_mvd(w, c, b): [w.e.reg(40 + (0 if i == 0 else min(i + 2, 6)), 1) for i in range(9)]; [w.e.byp(1) for _ in range(19)]; c.append((OP['MVDX'], 0)); b.append(beat(9 + 2 ** 22 - 8, err=1)); fin(w, c, b)
    def bad_lev(w, c, b):
        w.e.reg(SIG[0], 1); w.e.reg(LAS[0], 0); w.e.reg(SIG[0] + 1, 1); w.e.reg(LAS[0] + 1, 1); w.e.reg(ABS[0] + 1, 0); w.e.byp(1)
        [w.e.reg(ABS[0] + (2 if i == 0 else 5), 1) for i in range(14)]; [w.e.byp(1) for _ in range(22)]
        c.append((OP['RESID'], 0)); b += [beat(-1, 0, 1), beat(15 + 2 ** 22 - 1, err=1)]; fin(w, c, b)
    def bad_ops(w, c, b):
        for o, a in ((22, 0), (31, 511), (OP['RESID'], 14), (OP['RESID'], 15 | 128)): c.append((o, a)); b.append(beat(0, err=1)); el = element(); w.put(*el); c.append((OP[el[0]], el[1])); b += resid_beats(el[2]) if el[0] == 'RESID' else [beat(el[2])]
        fin(w, c, b)
    def no_stop(w, c, b): w.put('EOS', 0, 1); w.e.bits[-1] = 0; c.append((OP['EOS'], 0)); b.append(beat(1, err=1))
    def no_stop_pcm(w, c, b): w.put('MB_I', 1, 25); w.e.bits[-1] = 0; c.append((OP['MB_I'], 1)); b.append(beat(25, err=1))
    def early(w, c, b): w.put('EOS', 0, 1); w.e.bits += [rnd.randrange(2) for _ in range(rnd.choice((8, 40, 400)))]
    def zeros(w, c, b): fin(w, c, b); w.e.bits += [0] * (-len(w.e.bits) % 8) + [0] * 8 * rnd.choice((1, 3, 30))
    def fin(w, c, b):
        for x in more(): w.put(*x); c.append((OP[x[0]], x[1])); b += resid_beats(x[2]) if x[0] == 'RESID' else [beat(x[2])]
        w.put('EOS', 0, 1); c.append((OP['EOS'], 0)); b.append(beat(1))
    for t in (bad_ref, bad_qpd, bad_mvd, bad_lev, bad_ops, no_stop, no_stop_pcm) + (early, zeros) * 4: coded(more(), rnd.randint(0, 51), rnd.randrange(4), 'bad', t)
    # cut ends, forbidden offsets, one byte slices, noise
    for i in range(8):
        d, c, b = coded(more() + more(), 30, i & 3)
        cut = d[:max(1, len(d) - rnd.randint(1, 1 + len(d) // 2))]; c += [(OP['PCM'], 0), (OP['ENGINE'], 0), (OP['EOS'], 0)]; nb, e = model(cut, c); assert e.over
        emit('bad', cut, c, nb)
    for d in (b'\xff\x00', b'\xff\x80', b'\xfe\xff', b'\xfe\x80\x00', b'\x00', b'\xff'):
        c = [(OP['START'], pack(26, 0)), (OP['EOS'], 0), (OP['ENGINE'], 0), (OP['MB_P'], 0)]; b = model(d, c)[0]; emit('bad', d, c, b)
    pads = [bytes([0x3c, 0xff, 0x80, 0x11, 0x22]), bytes([0x3c, 0x55, 0xff, 0x00, 0x99])]
    for d in pads: c = [(OP['START'], pack(26, 0)), (OP['PCM'], 0), (OP['ENGINE'], 0), (OP['PCM'], 0)]; b = model(d, c)[0]; emit('bad', d, c, b)
    for i in range(60):
        d = bytes(rnd.choice((rnd.randrange(256), rnd.randrange(256), 0, 255)) if i & 1 else rnd.randrange(256) for _ in range(rnd.randint(1, 60)))
        c = [(OP['START'], rnd.randrange(512))]
        for _ in range(rnd.randint(1, 25)):
            n, a, _v = element(); o = OP[n]
            if rnd.random() < .06: o, a = rnd.choice((OP['PCM'], OP['ENGINE'], rnd.randrange(22, 32))), rnd.randrange(512)
            c.append((o, a))
        nb, e = model(d, c); used.update(e.used); emit('noise', d, c, nb)
    out['slices'] += [len(out['bytes']), len(out['cmds']), len(out['beats']), 0]
    for k, w in (('bytes', 3), ('cmds', 4), ('beats', 1), ('slices', 1)):
        with open(os.path.join(here, k + '.hex'), 'w') as f:
            step = 4 if k == 'slices' else 24
            for i in range(0, len(out[k]), step): f.write(' '.join('%0*x' % (w, x) for x in out[k][i:i + step]) + '\n')
    print('slices', dict(stats), 'bytes', len(out['bytes']), 'commands', len(out['cmds']), 'beats', len(out['beats']))
    print('commands', dict(opsn))
    print('contexts with initialisation table: %d of 4092 from real streams, %d in all' % (nreal, len(used)))
    assert len(used) == 4 * 1023                               # everything but ctxIdx 276 with each table
    print('beats with m_err', sum(b >> 7 & 1 for b in out['beats']))
main()
