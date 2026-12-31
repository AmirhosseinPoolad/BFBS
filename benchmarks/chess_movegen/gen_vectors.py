#!/usr/bin/env python3
"""Writes vectors.txt: chess positions with their legal root moves and perft results.

The model is a plain 0x88 mailbox generator: it makes every pseudo-legal move on a copy of the board
and then looks from the king outwards for attackers, so it shares no method with the RTL (bitboards,
pin and check masks). It has to reproduce the published perft tables below before anything is written.

Published perft fixtures and continuations played from them are accompanied by constructed
geometry and range cases. The latter check moves from a supplied board without proving that
legal play reached it. Some en passant fixtures have no legal preceding double push, and FREE
has nine pawns per side to exercise pawn movement alongside the locked ranks.

vectors.txt, one record per position:
  P <board, 64 hex digits, h8 first> <black to move> <castling> <ep valid> <ep file> <depth> <in check>
    <root moves> <nodes> <captures> <en passant> <castlings> <promotions>
  M <from> <to> <promotion type> <count>      once per root move, any order
"""
import random

N, S, E, W = 16, -16, 1, -1
LEAP = {2: (33, 31, 18, 14, -33, -31, -18, -14), 6: (N, S, E, W, N + E, N + W, S + E, S + W)}
SLIDE = {3: (N + E, N + W, S + E, S + W), 4: (N, S, E, W), 5: (N, S, E, W, N + E, N + W, S + E, S + W)}
TYPE = {c: i + 1 for i, c in enumerate("pnbrqk")}
# castling right lost when a move touches the square: bits {black long, black short, white long, white short}
TOUCH = {0x04: 3, 0x07: 1, 0x00: 2, 0x74: 12, 0x77: 4, 0x70: 8}


class Pos:
    """b: 128 squares, 0 or +type (white) / -type (black); stm: +1 / -1; ep: target square or None"""
    __slots__ = ("b", "stm", "cr", "ep")

    def __init__(self, b, stm, cr, ep):
        self.b, self.stm, self.cr, self.ep = b, stm, cr, ep


def parse(fen):
    f = fen.split()
    b = [0] * 128
    for r, row in enumerate(f[0].split("/")):
        x = 0
        for ch in row:
            if ch.isdigit(): x += int(ch)
            else:
                b[16 * (7 - r) + x] = TYPE[ch.lower()] * (1 if ch.isupper() else -1); x += 1
        assert x == 8
    cr = sum({"K": 1, "Q": 2, "k": 4, "q": 8}.get(c, 0) for c in f[2])
    ep = None if f[3] == "-" else 16 * (int(f[3][1]) - 1) + ord(f[3][0]) - 97
    return Pos(b, 1 if f[1] == "w" else -1, cr, ep)


def attacked(b, s, by):
    """is square s attacked by side by"""
    for d in (E, W):
        t = s - 16 * by + d
        if not t & 0x88 and b[t] == by: return True
    for k in (2, 6):
        for d in LEAP[k]:
            t = s + d
            if not t & 0x88 and b[t] == by * k: return True
    for k in (3, 4):
        for d in SLIDE[k]:
            t = s + d
            while not t & 0x88:
                if b[t]:
                    if b[t] == by * k or b[t] == by * 5: return True
                    break
                t += d
    return False


def pseudo(p):
    """(from, to, promotion, kind) with kind 0 normal, 1 en passant, 2 castling, 3 double push"""
    b, me = p.b, p.stm
    for s in range(128):
        if s & 0x88 or b[s] * me <= 0: continue
        k = abs(b[s])
        if k == 1:
            f = 16 * me
            last = (s + f) >> 4 in (0, 7)
            if not b[s + f]:
                for q in ((2, 3, 4, 5) if last else (0,)): yield s, s + f, q, 0
                if s >> 4 == (1 if me > 0 else 6) and not b[s + 2 * f]: yield s, s + 2 * f, 0, 3
            for d in (E, W):
                t = s + f + d
                if t & 0x88: continue
                if b[t] * me < 0:
                    for q in ((2, 3, 4, 5) if last else (0,)): yield s, t, q, 0
                elif t == p.ep: yield s, t, 0, 1
        elif k in LEAP:
            for d in LEAP[k]:
                t = s + d
                if not t & 0x88 and b[t] * me <= 0: yield s, t, 0, 0
        else:
            for d in SLIDE[k]:
                t = s + d
                while not t & 0x88:
                    if b[t] * me <= 0: yield s, t, 0, 0
                    if b[t]: break
                    t += d
    h = 0 if me > 0 else 0x70
    r = p.cr if me > 0 else p.cr >> 2
    if r & 1 and not b[h + 5] and not b[h + 6] and not any(attacked(b, h + x, -me) for x in (4, 5, 6)): yield h + 4, h + 6, 0, 2
    if r & 2 and not b[h + 1] and not b[h + 2] and not b[h + 3] and not any(attacked(b, h + x, -me) for x in (4, 3, 2)): yield h + 4, h + 2, 0, 2


def make(p, m):
    s, t, q, kind = m
    b = p.b[:]
    b[t] = q * p.stm if q else b[s]
    b[s] = 0
    if kind == 1: b[t - 16 * p.stm] = 0
    if kind == 2:
        a, c = (t + 1, t - 1) if t > s else (t - 2, t + 1)
        b[c], b[a] = b[a], 0
    return Pos(b, -p.stm, p.cr & ~TOUCH.get(s, 0) & ~TOUCH.get(t, 0), (s + t) // 2 if kind == 3 else None)


def legal(p):
    """(move, position after it)"""
    for m in pseudo(p):
        n = make(p, m)
        if not attacked(n.b, n.b.index(6 * p.stm), -p.stm): yield m, n


def perft(p, d):
    """[nodes, captures, en passant, castlings, promotions] of the last ply"""
    r = [0] * 5
    for m, n in legal(p):
        if d == 1:
            c = (1, int(p.b[m[1]] != 0 or m[3] == 1), int(m[3] == 1), int(m[3] == 2), int(m[2] != 0))
        else: c = perft(n, d - 1)
        for i in range(5): r[i] += c[i]
    return r


START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq -"
KIWI = "r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq -"
POS3 = "8/2p5/3p4/KP5r/1R3p1k/8/4P1P1/8 w - -"
POS4 = "r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1 w kq -"
POS4M = "r2q1rk1/pP1p2pp/Q4n2/bbp1p3/Np6/1B3NBn/pPPP1PPP/R3K2R b KQ -"
POS5 = "rnbq1k1r/pp1Pbppp/2p5/8/2B5/8/PPP1NnPP/RNBQK2R w KQ -"
POS6 = "r4rk1/1pp1qppp/p1np1n2/2b1p1B1/2B1P1b1/P1NP1N2/1PP1QPPP/R4RK1 w - -"
# published results: (position, depth, nodes[, captures, en passant, castlings, promotions])
PUBLISHED = [
    (START, 1, 20, 0, 0, 0, 0), (START, 2, 400, 0, 0, 0, 0), (START, 3, 8902, 34, 0, 0, 0), (START, 4, 197281, 1576, 0, 0, 0),
    (KIWI, 1, 48, 8, 0, 2, 0), (KIWI, 2, 2039, 351, 1, 91, 0), (KIWI, 3, 97862, 17102, 45, 3162, 0),
    (POS3, 1, 14, 1, 0, 0, 0), (POS3, 2, 191, 14, 0, 0, 0), (POS3, 3, 2812, 209, 2, 0, 0), (POS3, 4, 43238, 3348, 123, 0, 0),
    (POS4, 1, 6, 0, 0, 0, 0), (POS4, 2, 264, 87, 0, 6, 48), (POS4, 3, 9467, 1021, 4, 0, 120), (POS4M, 3, 9467, 1021, 4, 0, 120),
    (POS5, 1, 44), (POS5, 2, 1486), (POS5, 3, 62379), (POS6, 1, 46), (POS6, 2, 2079), (POS6, 3, 89890),
    ("K1k5/8/P7/8/8/8/8/8 w - -", 6, 2217), ("8/P1k5/K7/8/8/8/8/8 w - -", 6, 92683), ("8/8/2k5/5q2/5n2/8/5K2/8 b - -", 4, 23527),
]
# positions built around one rule; results from the model
SPECIAL = [
    ("3k4/3p4/8/K1P4r/8/8/8/8 b - -", 4), ("8/8/4k3/8/2p5/8/B2P1K2/8 w - -", 4), ("8/8/1k6/2b5/2pP4/8/5K2/8 b - d3", 4),
    ("5k2/8/8/8/8/8/8/4K2R w K -", 4), ("3k4/8/8/8/8/8/8/R3K3 w Q -", 4), ("r3k2r/1b4bq/8/8/8/8/7B/R3K2R w KQkq -", 2),
    ("r3k2r/8/3Q4/8/8/5q2/8/R3K2R b KQkq -", 2), ("2K2r2/4P3/8/8/8/8/8/3k4 w - -", 4), ("8/8/1P2K3/8/2n5/1q6/8/5k2 b - -", 3),
    ("4k3/1P6/8/8/8/8/K7/8 w - -", 4), ("8/k1P5/8/1K6/8/8/8/8 w - -", 5),
    ("8/8/8/K2pP2r/8/8/8/4k3 w - d6", 2),               # both pawns leave the rank: en passant is illegal
    ("8/8/8/2k5/3Pp3/8/8/4K3 b - d3", 2),               # en passant takes the checking pawn
    ("4k3/8/8/3pP3/8/8/8/K3R3 w - d6", 2), ("7k/8/8/3pP3/2K5/8/8/8 w - d6", 2), ("b6k/8/8/3pP3/4K3/8/8/8 w - d6", 2),
    ("R6R/3Q4/1Q4Q1/4Q3/2Q4Q/Q4Q2/pp1Q4/kBNN1KB1 w - -", 1),    # 218 moves, the largest known number
    ("7k/5Q2/6K1/8/8/8/8/8 b - -", 1), ("R5k1/5ppp/8/8/8/8/8/K7 b - -", 1), ("R5k1/5ppp/8/8/8/8/8/K7 b - -", 3),  # stalemate, mate
    ("7k/5Q2/6K1/8/8/8/8/8 b - -", 2),
]

BIG = "R6R/3Q4/1Q4Q1/4Q3/2Q4Q/Q4Q2/pp1Q4/kBNN1KB1 w - -"
WALL = "k7/p1p1p1p1/P1P1P1P1/8/8/p1p1p1p1/P1P1P1P1/K7 w - -"      # kings shut in behind blocked pawns
FREE = "k7/p1p1p1pp/P1P1P1P1/8/8/p1p1p1p1/P1P1P1PP/K7 w - -"      # the same with free h-pawns
# (position, depth, exchange colours): move numbers up to 217 through the queue, the stack up to the depth limit, depth 0
RANGE = [(BIG, 2, 0), (BIG, 2, 1), (BIG, 3, 0), (BIG, 3, 1), (WALL, 15, 0), (WALL, 15, 1), (FREE, 7, 1), (START, 0, 0)]


def in_check(p):
    return attacked(p.b, p.b.index(6 * p.stm), -p.stm)


def random_sparse(r):
    """random placement with many open lines; only reachable-looking checks (one pawn, one knight at most)"""
    while True:
        b = [0] * 128
        sq = [s for s in range(128) if not s & 0x88]
        r.shuffle(sq)
        cr = 0
        if r.random() < .4:                             # keep some castling positions
            for h, me, sh in ((0, 1, 0), (0x70, -1, 2)):
                if r.random() < .7:
                    b[h + 4] = 6 * me
                    for x, bit in ((7, 1), (0, 2)):
                        if r.random() < .7: b[h + x] = 4 * me; cr |= bit << sh
        for me in (1, -1):
            if 6 * me not in b: b[next(s for s in sq if not b[s])] = 6 * me
            for _ in range(r.randrange(2, 9)):
                s = r.choice(sq); k = r.choice((1, 1, 1, 2, 3, 3, 4, 4, 5, 5))
                if not b[s] and not (k == 1 and s >> 4 in (0, 7)): b[s] = k * me
        p = Pos(b, r.choice((1, -1)), cr, None)
        me = p.stm
        if attacked(b, b.index(-6 * me), me): continue
        ks = b.index(6 * me)
        cand = [s for s in sq if b[s] == -me and s >> 4 == (4 if me > 0 else 3) and not b[s + 16 * me] and not b[s + 32 * me]]
        if cand and r.random() < .8: p.ep = r.choice(cand) + 16 * me
        if sum(b[t] == -me for t in (ks + 16 * me + 1, ks + 16 * me - 1) if not t & 0x88) > 1: continue
        if sum(b[ks + d] == -2 * me for d in LEAP[2] if not (ks + d) & 0x88) > 1: continue
        return p


def swap(p):
    """the same position with colours exchanged and ranks mirrored"""
    b = [0] * 128
    for s in range(128):
        if not s & 0x88: b[s ^ 0x70] = -p.b[s]
    return Pos(b, -p.stm, p.cr >> 2 | (p.cr & 3) << 2, None if p.ep is None else p.ep ^ 0x70)


def systematic():
    """small positions covering every direction, piece type, castling square and en passant file"""
    out = []

    def add(pieces, cr=0, ep=None, ek=(0x77, 0x70, 0x73, 0x05, 0x02, 0x50, 0x57)):
        b = [0] * 128
        for s, v in pieces: b[s] = v
        for k in ek:                                    # first place where the enemy king is not in check
            if b[k]: continue
            c = b[:]; c[k] = -6
            if not attacked(c, k, 1):
                p = Pos(c, 1, cr, ep)
                out.append(p); out.append(swap(p))
                return
        raise AssertionError(pieces)

    K = 0x33                                            # d4
    for i, d in enumerate(SLIDE[5]):
        line = -4 if i < 4 else -3
        for own in (1, 2, 3, 4, 5):                     # own piece pinned, near and far, by each slider
            add([(K, 6), (K + d, own), (K + 3 * d, line)])
            add([(K, 6), (K + 2 * d, own), (K + 3 * d, -5)])
        for far in (1, 2, 3): add([(K, 6), (K + far * d, line), (0x10, 4)])     # check; the king may not back off along the line
        add([(K, 6), (K + d, 2), (K + 2 * d, 1), (K + 3 * d, -5)])              # two blockers: no pin
        add([(K, 6), (K + d, 2), (K + 2 * d, -1), (K + 3 * d, -5)])
        add([(K, 6), (K + d, 2), (K + 2 * d, -4 if i >= 4 else -3)])            # slider of the other kind: no pin
    for d in LEAP[2]: add([(K, 6), (K + d, -2), (0x10, 4), (0x60, 3)])
    for d in (N + E, N + W): add([(K, 6), (K + d, -1), (0x10, 4), (0x26, 2)])
    home = [(4, 6), (0, 4), (7, 4)]
    for cr in range(4): add(home, cr, ek=(0x73,))
    for x in range(8):                                  # each square of the first rank attacked, then occupied
        add(home + [(0x40 + x, -4)], 3, ek=(0x73, 0x75))
        if x not in (0, 4, 7):
            add(home + [(x, 2)], 3, ek=(0x73, 0x75)); add(home + [(x, -3)], 3, ek=(0x73, 0x75))
    for x in range(8):                                  # en passant to every file from both sides
        for y in (x - 1, x + 1):
            if 0 <= y < 8: add([(0x04, 6), (0x40 + x, -1), (0x40 + y, 1)], 0, 0x50 + x, ek=(0x70, 0x77))
    return out


def random_played(r):
    p = parse(r.choice((START, START, KIWI, POS3, POS4, POS4M, POS5, POS6)))
    for _ in range(r.randrange(1, 60)):
        n = list(legal(p))
        if not n: break
        q = [x for x in n if x[0][3] in (1, 3) or x[0][2]]          # prefer pawn specials now and then
        p = r.choice(q if q and r.random() < .3 else n)[1]
    return p


def main():
    done = {}
    for fen, d, *want in PUBLISHED:
        got = perft(parse(fen), d)
        assert got[:len(want)] == want, (fen, d, got, want)
        done[fen, d] = got
    print(f"{len(PUBLISHED)} published results reproduced")
    r = random.Random(2024)
    jobs = [(parse(f), d) for f, d, *_ in PUBLISHED] + [(parse(f), d) for f, d in SPECIAL]
    jobs += [(p, 1 + (i % 5 == 0)) for i, p in enumerate(systematic())]
    jobs += [(random_sparse(r), 1 + (i % 4 == 0)) for i in range(400)] + [(random_played(r), 1 + (i % 3 == 0)) for i in range(150)]
    jobs += [(swap(parse(f)) if x else parse(f), d) for f, d, x in RANGE]
    stat = [0] * 6
    with open("vectors.txt", "w") as f:
        for p, depth in jobs:
            d = max(depth, 1)                           # depth 0 counts as depth 1
            root = [(m, perft(n, d - 1) if d > 1 else None) for m, n in legal(p)]
            tot = perft(p, d)
            sq = [16 * (i >> 3) + (i & 7) for i in range(64)]
            board = "".join(f"{abs(p.b[s]) | (8 if p.b[s] < 0 else 0):x}" for s in reversed(sq))
            chk = in_check(p)
            ep = 0 if p.ep is None else 1
            # a mated or stalemated root and subtrees that end early are part of the test
            f.write(f"P {board} {int(p.stm < 0)} {p.cr} {ep} {p.ep & 7 if ep else 0} {depth} {int(chk)} {len(root)} {' '.join(map(str, tot))}\n")
            for (s, t, q, _), c in root:
                f.write(f"M {(s >> 4) * 8 + (s & 7)} {(t >> 4) * 8 + (t & 7)} {q} {c[0] if c else 1}\n")
            stat[0] += 1; stat[1] += chk; stat[2] += not root; stat[3] += len(root); stat[4] += tot[0]; stat[5] += ep
    print("positions %d, in check %d, without moves %d, root moves %d, nodes %d, with ep square %d" % tuple(stat))


if __name__ == "__main__":
    main()
