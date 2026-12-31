#!/usr/bin/env python3
"""Writes vectors.hex for tb_kalman_nav: commands and the state, covariance and flags expected after each one that answers.

The expected values come from an integer model that works on whole matrices of scaled numbers; every shift follows from the table
of fraction bits. A textbook filter in double precision (numpy matrices, no symmetry or limits used) runs beside it wherever the
formats are not exceeded, and both are compared after every command. For the simulated flight the errors are also compared with
the standard deviations that the filter states.

vectors.hex, one 436-bit word per line: kind[4] op[4] axis[4] in_data[48] in_var[36], then the answer: p[48], v, b and the six words of
the covariance [36 each], flags[4].
kind: 0 command without an answer, 1 with an answer, 2 reset before the next segment, 15 end (in_data = number of lines before it)."""
import math
import random
from pathlib import Path
import numpy as np

FX = [27, 24, 34]                                       # fraction bits of p, v, b
FP = [[20, 22, 27], [22, 24, 29], [27, 29, 34]]         # of the covariance
FK = {0: [25, 18, 21], 1: [20, 25, 19]}                 # of the gain for a position and a velocity
FY = {0: 20, 1: 24}                                     # of the innovation
FA, FD, FH = 27, 28, 31                                 # acceleration, d, d^2 / 2
BITS = [48, 35, 35]
rng = random.Random(7)


def clip(x, bits):
    return max(-(1 << bits - 1), min((1 << bits - 1) - 1, x))


def scaled(x, f):                                       # x / 2^f, nearest, halves up
    assert f > 0
    return (2 * x + (1 << f)) >> (f + 1)


class Filter:
    """integers"""
    def __init__(self):
        self.x = [[0] * 3 for _ in range(3)]
        self.P = [[[0] * 3 for _ in range(3)] for _ in range(3)]
        self.d = self.h = self.gate = 0
        self.q = [0] * 3
        self.seen = {}

    def note(self, what):
        self.seen[what] = self.seen.get(what, 0) + 1

    def times_f(self, M):
        """M F^T with F = [1 d -h; 0 1 -d; 0 0 1], a matrix in the formats FP"""
        term = lambda c, fc, r, j, k: scaled(c * M[r][k], fc + FP[r][k] - FP[r][j])
        return [[M[r][0] + term(self.d, FD, r, 0, 1) - term(self.h, FH, r, 0, 2), M[r][1] - term(self.d, FD, r, 1, 2), M[r][2]]
                for r in range(3)]

    def predict(self, a, acc):
        x, P = self.x[a], self.P[a]
        net = clip(acc - (x[2] >> FX[2] - FA), 35)
        if abs(net) >= 2**34 - 1: self.note("a - b limited")
        T = lambda M: [list(r) for r in zip(*M)]
        M = T(self.times_f(T(P)))                       # F P = (P^T F^T)^T
        N = self.times_f(M)
        for i, j in ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2)):       # a word of F P beyond 35 bits that decides about the answer
            if clip(M[i][j], 35) != M[i][j]:
                W = [list(r) for r in M]
                W[i][j] = (M[i][j] + 2**34) % 2**35 - 2**34
                if self.upper(self.times_f(W)) != self.upper(N): self.note(f"F P {i}{j} beyond 35 bits")
        for i in range(3):
            N[i][i] += self.q[i]
            for j in range(i):
                N[i][j] = N[j][i]                       # the design keeps the upper triangle
        new = [x[0] + scaled(self.d * x[1], FD + FX[1] - FX[0]) + scaled(self.h * net, FH + FA - FX[0]),
               x[1] + scaled(self.d * net, FD + FA - FX[1]), x[2]]
        flags = 0
        if any(clip(w, 35) != w for r in N for w in r):
            flags = 4
            self.note("covariance kept")
        else:
            self.store(P, N)
            if min(self.q) == 2**24 - 1: self.note("largest qp, qv, qb")
        self.set_x(a, new)
        return flags

    def upper(self, N):
        """the six words that a prediction stores, or None if one does not fit"""
        w = [N[i][j] + (self.q[i] if i == j else 0) for i in range(3) for j in range(i, 3)]
        return None if any(clip(v, 35) != v for v in w) else [max(v, 0) if n in (0, 3, 5) else v for n, v in enumerate(w)]

    def store(self, P, N):
        for i in range(3):
            if N[i][i] < 0:
                self.note(f"variance {i} below 0")
                N[i][i] = 0
            for j in range(3):
                P[i][j] = N[i][j]

    def set_x(self, a, new):
        for i in range(3):
            self.x[a][i] = clip(new[i], BITS[i])
            if self.x[a][i] != new[i]: self.note(f"state {i} limited at the {'top' if new[i] > 0 else 'bottom'}")

    def fix(self, a, k, z, R):
        x, P = self.x[a], self.P[a]
        y = clip((z - x[k]) >> FX[k] - FY[k], 35)
        if abs(y) >= 2**34 - 1: self.note(f"innovation {k} limited")
        S = P[k][k] + max(R, 1)
        # y^2 > g S; the second factor y keeps its upper 27 bits
        if self.gate and y * (y >> 8 << 8) << 4 + FP[k][k] > self.gate * S << 2 * FY[k]:
            self.note(f"gate {k}")
            return 1
        K = []
        for i in range(3):
            q = (abs(P[k][i]) << FK[k][i] + FP[k][k] - FP[k][i]) // S
            if q >= 2**26:
                self.note(f"gain {k} {i}")
                return 2
            K.append(-q if P[k][i] < 0 else q)
        for i in range(3):
            if i != k and abs(P[k][i]) >= 2**33: self.note(f"fix {k} with P{min(i, k)}{max(i, k)} of 34 bits")
            if P[k][i] == -2**34: self.note(f"fix {k} with P{min(i, k)}{max(i, k)} = -2^34")
        N = [[P[i][j] - scaled(K[min(i, j)] * P[k][max(i, j)], FK[k][min(i, j)] + FP[k][max(i, j)] - FP[i][j]) for j in range(3)] for i in range(3)]
        assert all(clip(w, 35) == w for r in N for w in r)
        self.store(P, N)
        self.set_x(a, [x[i] + scaled(K[i] * y, FK[k][i] + FY[k] - FX[i]) for i in range(3)])
        return 0


class Textbook:
    """double precision"""
    def __init__(self):
        self.x, self.P = np.zeros((3, 3)), np.zeros((3, 3, 3))
        self.d, self.Q = 0.0, np.zeros((3, 3))

    def predict(self, a, acc):
        d = self.d
        F = np.array([[1, d, -d * d / 2], [0, 1, -d], [0, 0, 1]])
        self.x[a] = F @ self.x[a] + np.array([d * d / 2, d, 0]) * acc
        self.P[a] = F @ self.P[a] @ F.T + self.Q

    def fix(self, a, k, z, R):
        H = np.eye(3)[k:k + 1]
        S = H @ self.P[a] @ H.T + R
        K = self.P[a] @ H.T / S
        self.x[a] += K[:, 0] * (z - self.x[a, k])
        W = np.eye(3) - K @ H
        self.P[a] = W @ self.P[a] @ W.T + K @ K.T * R   # Joseph's form


lines, kf, tb = [], None, None


def line(kind, op=0, axis=0, data=0, var=0, out=None, flags=0):
    w = kind << 8 | op << 4 | axis
    w = w << 48 | data & 2**48 - 1
    w = w << 36 | var
    if out is None: out = [0] * 9
    for n, v in zip([48] + [36] * 8, out): w = w << n | v & (1 << n) - 1
    lines.append(f"{w << 4 | flags:0{(12 + 48 + 36 + 48 + 288 + 4) // 4}x}")


def reset():
    global kf, tb
    seen = kf.seen if kf else {}
    kf, tb = Filter(), Textbook()
    kf.seen = seen
    if lines: line(2)


FIELD = {0: 35, 1: 48, 2: 35, 3: 26, 4: 24, 5: 24, 6: 24, 7: 12, 8: 48, 9: 35, 10: 35}      # bits of in_data that an op reads


def cmd(op, axis=0, data=0, var=0, track=False, above=None):    # above: its bits beyond the field of the op go to in_data
    data, port = int(data), int(data)
    if op in FIELD and (axis < 3 or 3 <= op <= 7):
        n = FIELD[op]
        if 3 <= op <= 7: data &= (1 << n) - 1
        assert (3 <= op <= 7 or -1 << n - 1 <= data < 1 << n - 1) and 0 <= var < 2**34, (op, data, var)
        if above is not None: port = data & (1 << n) - 1 | above >> n << n
    answer, flags = op < 3 and axis < 3, 0
    if answer:
        flags = kf.predict(axis, data) if op == 0 else kf.fix(axis, op - 1, data, var)
    elif op == 3:
        kf.d = data
        kf.h = scaled(data * data, 2 * FD + 1 - FH)
        tb.d = data / 2**FD
    elif op in (4, 5, 6):
        kf.q[op - 4] = data
        tb.Q[op - 4, op - 4] = data / 2.0**FP[op - 4][op - 4]
    elif op == 7: kf.gate = data
    elif op in (8, 9, 10) and axis < 3:
        i = op - 8
        kf.x[axis][i], tb.x[axis, i] = data, data / 2.0**FX[i]
        for j in range(3): kf.P[axis][i][j] = kf.P[axis][j][i] = tb.P[axis, i, j] = tb.P[axis, j, i] = 0
        kf.P[axis][i][i], tb.P[axis, i, i] = var, var / 2.0**FP[i][i]
    P = kf.P[axis] if axis < 3 else None
    line(1 if answer else 0, op, axis, port, var, kf.x[axis] + [P[0][0], P[0][1], P[0][2], P[1][1], P[1][2], P[2][2]] if answer else None, flags)
    if answer and track and flags == 0:
        if op == 0: tb.predict(axis, data / 2**FA)
        else: tb.fix(axis, op - 1, data / 2.0**FX[op - 1], max(var, 1) / 2.0**FP[op - 1][op - 1])
    return flags


# ------------------------------------------------------------------ 1: everything zero after a reset; also used after each reset of the sweep
def segment_after_reset():
    for a in range(3):
        cmd(0, a, 5 << FA)
        cmd(1, a, 3 << 27, 0)
        cmd(2, a, -7 << 24, 5)
    cmd(3, data=0.1 * 2**FD)
    cmd(8, 1, 100 << 27, 9 << 20)
    cmd(9, 1, 3 << 24, 1 << 24)
    cmd(10, 1, 1 << 30, 1 << 30)
    cmd(0, 1, 1 << FA)
    cmd(1, 1, 101 << 27, 1 << 20)
    cmd(2, 1, 4 << 24, 1 << 22)


reset()
segment_after_reset()
FIRST = len(lines)

# ------------------------------------------------------------------ 2: simulated flight, 40 s, 20 samples per second
reset()
DT, SIG_A, SIG_P, SIG_V, SIG_B = 0.05, 0.05, 1.5, 0.1, 0.002
cmd(3, data=round(DT * 2**FD))
cmd(4, data=1)
cmd(5, data=round((SIG_A * DT)**2 * 2**FP[1][1]))
cmd(6, data=round((SIG_B)**2 * DT * 2**FP[2][2]))
cmd(7, data=16 * 16)                                    # 4 sigma
g = np.random.default_rng(3)
bias = np.array([0.08, -0.05, 0.03])
pos, spd = np.array([1200.0, -340.0, 95.0]), np.array([20.0, -4.0, 1.0])
for a in range(3):
    cmd(8, a, round((pos[a] + g.normal(0, 5)) * 2**27), 25 << 20)
    cmd(9, a, 0, round(400 * 2**24))
    cmd(10, a, 0, round(0.01 * 2**34))
inside = checks = wild = 0
worst = np.zeros(12)
for n in range(800):
    tm = n * DT
    acc = np.array([2 * math.sin(0.4 * tm), 1.5 * math.cos(0.7 * tm), 0.5 * math.sin(1.1 * tm)])
    pos, spd = pos + spd * DT + acc * DT * DT / 2, spd + acc * DT
    for a in range(3):
        cmd(0, a, round((acc[a] + bias[a] + g.normal(0, SIG_A)) * 2**FA), track=True)
    if n % 20 == 19:
        for a in range(3):
            out = n % 200 == 199 and a == n // 200 % 3      # an outlier now and then
            f = cmd(1, a, round((pos[a] + g.normal(0, SIG_P) + (60 if out else 0)) * 2**27), round(SIG_P**2 * 2**20), track=True)
            wild += out
            assert not out or f == 1
    if n % 8 == 5 and n > 300:
        for a in range(3): cmd(2, a, round((spd[a] + g.normal(0, SIG_V)) * 2**24), round(SIG_V**2 * 2**24), track=True)
    for a in range(3):
        got = np.array([kf.x[a][i] / 2.0**FX[i] for i in range(3)])
        cov = np.array([[kf.P[a][i][j] / 2.0**FP[i][j] for j in range(3)] for i in range(3)])
        worst[:3] = np.maximum(worst[:3], abs(got - tb.x[a]))
        worst[3:] = np.maximum(worst[3:], (abs(cov - tb.P[a]) / np.sqrt(np.outer(np.diag(tb.P[a]), np.diag(tb.P[a])))).ravel())
        if n > 100:
            err = abs(got - np.array([pos[a], spd[a], bias[a]])) / np.sqrt(np.diag(cov))
            inside, checks = inside + int((err < 3).sum()), checks + 3
        assert np.linalg.eigvalsh(cov / np.sqrt(np.outer(np.diag(cov), np.diag(cov)))).min() > 0
print("flight: largest difference from double precision p %.2g v %.2g b %.2g, covariance %.2g of the variances; %d of %d errors within"
      " 3 sigma; %d outliers rejected" % (*worst[:3], worst[3:].max(), inside, checks, wild))
assert worst[0] < 1e-3 and worst[1] < 1e-3 and worst[2] < 1e-4 and worst[3:].max() < 1e-2 and inside > 0.97 * checks and wild == 4
print("  bias found", [round(kf.x[a][2] / 2**34, 4) for a in range(3)], "of", list(bias))

# ------------------------------------------------------------------ 3: random settings over the whole range of every format
def magnitude(bits, signed=True):
    x = rng.getrandbits(rng.randint(1, bits))
    return -x if signed and rng.random() < 0.5 else x


reset()
for n in range(130):
    a = rng.randrange(3)
    if n % 3 == 0:
        cmd(3, data=rng.choice([magnitude(26, False), rng.randrange(2**20, 2**23), 2**26 - 1]))
        for i in range(3): cmd(4 + i, data=magnitude(24, False))
        cmd(7, data=rng.choice([0, 0, magnitude(12, False)]))
    top = rng.choice([34, 34, 28, 22])
    cmd(8, a, magnitude(47), magnitude(top, False))
    cmd(9, a, magnitude(34), magnitude(top, False))
    cmd(10, a, magnitude(34), magnitude(top, False))
    if n % 7 == 0: cmd(rng.choice([11, 12, 13, 14, 15, 0, 1, 2, 8, 9, 10]), 3, rng.getrandbits(48), rng.getrandbits(34))
    if n % 7 == 1: cmd(rng.randrange(11, 16), a, rng.getrandbits(48), rng.getrandbits(34))
    for _ in range(rng.randint(2, 9)):
        k = rng.choice([0, 0, 1, 2])
        if k == 0: cmd(0, a, magnitude(34))
        else:
            near = kf.x[a][k - 1] + (magnitude(33) if rng.random() < 0.6 else magnitude(38))
            cmd(k, a, clip(near, BITS[k - 1]) if rng.random() < 0.9 else magnitude(BITS[k - 1] - 1), magnitude(rng.choice([4, 20, 34]), False))

# ------------------------------------------------------------------ 4: single cases
reset()
for k, unit in ((1, 7), (2, 0)):                        # the gate at y^2 = g S and one step on either side, both signs
    cmd(7, data=9 << 4)
    for off in (-1, 0, 1):
        for sign in (1, -1):
            # S = 2^f * 4, g = 9: y = 6; steps of the upper 27 bits of y
            cmd(8, 0, 0, 1 << 21)
            cmd(9, 0, 0, 1 << 25)
            y = sign * (6 << FY[k - 1]) + sign * off * 256
            cmd(k, 0, y << unit, (1 << 21) if k == 1 else (1 << 25))
cmd(7, data=1)                                          # least and greatest gate
cmd(8, 0, 0, 1 << 20)
cmd(1, 0, 1 << 26, 0)
cmd(7, data=4095)
cmd(1, 0, 40 << 27, 0)
cmd(1, 0, 60 << 27, 0)
cmd(7, data=0)
for op, bits in ((1, 48), (2, 35)):                     # innovations and states at both ends
    for s in (1, -1):
        cmd(8, 1, -s * 2**46, 2**34 - 1)
        cmd(9, 1, -s * (2**34 - 1), 2**34 - 1)
        cmd(op, 1, s * (2**(bits - 1) - 1), 0)
        cmd(op, 1, s * (2**(bits - 1) - 1), 2**34 - 1)
cmd(3, data=2**26 - 1)
for s in (1, -1):                                       # p, v and a - b limited in a prediction
    cmd(8, 2, s * (2**47 - 1), 0)
    cmd(9, 2, s * (2**34 - 1), 0)
    cmd(10, 2, -s * (2**34 - 1), 0)
    cmd(0, 2, s * (2**34 - 1))
    cmd(0, 2, s * (2**34 - 1 - 2**27))
for s in (1, -1):                                       # b limited by a fix
    cmd(8, 2, 0, 1)
    cmd(9, 2, 0, 1 << 24)
    cmd(10, 2, s * (2**34 - 5), 2**33)
    for _ in range(3): cmd(0, 2, s * (1 << 27))
    cmd(2, 2, -s * (2**34 - 1), 1 << 26)
    cmd(1, 2, -s * 2**46, 1 << 30)
cmd(3, data=1 << 26 - 2)                                # variances over their limits, one alone and together, then a prediction that fits again
for var in ((2**34 - 1, 0, 0), (0, 2**34 - 1, 0), (0, 0, 2**34 - 1), (2**34 - 2, 2**20, 0), (2**34 - 1, 2**34 - 1, 2**34 - 1)):
    for i in range(3): cmd(4 + i, data=1 if var[i] >= 2**34 - 2 else 0)
    for i in range(3): cmd(8 + i, 0, 1000 * i, var[i])
    for _ in range(3): cmd(0, 0, 1 << 26)
    for i in range(3): cmd(4 + i, data=0)
    cmd(0, 0, 1 << 26)
for i in range(3): cmd(4 + i, data=0)                   # rounding takes a variance below 0: p, then v, then b (cases found by a random search)
for d, var, steps in ((2**26 - 1, (0, 7816, 302305), ((0, 0), (2, 1))), (27954274, (0, 15461, 1864), ((0, 0), (2, 3))),
                      (2**26 - 1, (0, 41048575, 0), ((0, 0), (2, 11), (1, 0))), (39636309, (0, 123, 1029807962), ((0, 0), (0, 0), (1, 0))),
                      (2**26 - 1, (1197, 0, 23862), ((0, 0), (2, 1), (2, 1))), (3872718, (4, 0, 624232), ((0, 0), (0, 0), (0, 0), (2, 0)))):
    cmd(3, data=d)
    for i in range(3): cmd(8 + i, 1, 0, var[i])
    for op, R in steps: cmd(op, 1, 1 << 20, R)
    cmd(0, 1, 0)
cmd(3, data=2**26 - 1)                                  # position gain of a velocity fix after a minute without one: just below 64 s, then above
for steps in (254, 262):
    cmd(8, 2, 0, 0)
    cmd(9, 2, 0, 3 << 24)
    cmd(10, 2, 0, 0)
    for _ in range(steps): cmd(0, 2, 0)
    cmd(2, 2, 1 << 20, 1)
for dt in (0.0005, 0.01):                               # gains over their limits
    cmd(3, data=dt * 2**FD)
    for vp, vv, vb, k, R in ((1, 2**33, 0, 1, 1), (1, 1, 2**34 - 1, 2, 1), (2**33, 1, 0, 2, 1), (1, 2**33, 2**34 - 1, 1, 1), (0, 1, 2**34 - 1, 1, 1)):
        cmd(8, 0, 0, vp)
        cmd(9, 0, 0, vv)
        cmd(10, 0, 0, vb)
        for _ in range(3): cmd(0, 0, 1 << 27)
        cmd(k, 0, 1 << 24, R)
        cmd(k, 0, 1 << 24, R)
        cmd(k, 0, 1 << 24, 2**30)

# ------------------------------------------------------------------ 5: settings one at a time, and the far ends of gate and division
reset()
cmd(3, data=2**25)
for i in range(3): cmd(4 + i, data=50 + i)
for axis in range(3):                                   # one of p, v, b set again clears its own two covariances and no other
    for op in (8, 9, 10):
        cmd(8, axis, 5 << 27, 3 << 20)
        cmd(9, axis, 1 << 24, 2 << 24)
        cmd(10, axis, 1 << 30, 1 << 31)
        for _ in range(3): cmd(0, axis, 1 << 27)
        assert all(kf.P[axis][i][j] for i in range(3) for j in range(3))
        cmd(op, axis, 12345678, 1 << 21)
        cmd(1, axis, 6 << 27, 1 << 20)
        cmd(2, axis, 2 << 24, 1 << 22)
for op in range(11): cmd(op, 3, 2**20 + op, 77)         # axis 3: only the settings count
for axis in range(3): cmd(0, axis, 1 << 27)
cmd(7, data=0)
cmd(7, data=1)                                          # y = 2001 * 2^8, g S just below y^2: all 27 bits of the second factor count
for S, want in ((2001**2 - 1, 1), (2001**2, 0)):
    cmd(8, 0, 0, S - 10)
    assert cmd(1, 0, 2001 << 15, 10) == want
cmd(7, data=4095)                                       # g = 255.9: 15 is inside, 17 is not
for y, want in ((15, 0), (17, 1), (-15, 0), (-17, 1)):
    cmd(8, 0, 0, 1 << 19)
    assert cmd(1, 0, y << 27, 1 << 19) == want
cmd(7, data=16)                                         # the largest S, with the gate on and quotients near one half and one
for k, f in ((1, 20), (2, 24)):
    for P, R in ((2**34 - 1, 2**34 - 1), (2**34 - 1, 2**34 - 99), (2**34 - 77777, 2**33 + 12345), (2**33 + 987654321, 2**34 - 5), (2**34 - 1, 1)):
        cmd(7 + k, 1, 0, P)
        assert cmd(k, 1, 1 << (27 if k == 1 else 24), R) == 0
cmd(7, data=0)
cmd(3, data=2**26 - 1)
for i in range(3): cmd(4 + i, data=0)
for steps in (2, 4, 5):                                 # corrections of b far beyond its range
    for sign in (1, -1):
        for i in range(3): cmd(8 + i, 2, 0, 0 if i < 2 else 2**34 - 1)
        for _ in range(steps): cmd(0, 2, 0)
        assert cmd(1, 2, sign * 2**46, 1) == 0
cmd(3, data=0.0005 * 2**FD)                             # beyond the gate and the gain at once: only the gate shows
cmd(8, 0, 0, 1)
cmd(9, 0, 0, 2**33)
cmd(10, 0, 0, 0)
for _ in range(3): cmd(0, 0, 0)
cmd(7, data=16)
assert cmd(1, 0, 1 << 40, 1) == 1
cmd(7, data=0)
assert cmd(1, 0, 1 << 40, 1) == 2

# ------------------------------------------------------------------ 6: covariances up to the ends of their formats
def predictions(axis, acc, n, every=0, fixes=()):       # n None: until the covariance has been kept three times; every: p set again
    i = kept = 0
    while kept < 3 if n is None else i < n:
        if every and i % every == 0: cmd(8, axis, 0, 0)
        kept += cmd(0, axis, acc) == 4
        i += 1
        if i in fixes:
            for k in (1, 2) if i % 2 else (2, 1):
                assert cmd(k, axis, kf.x[axis][k - 1] + ((3 << 27) if k == 1 else -1 << 24), 2**34 - 1) == 0
        assert i < 400


reset()
cmd(3, data=2**26 - 1)
for axis, var, n, every, fixes in ((0, (0, 2**34 - 2**18, 0), 15, 0, (9, 13, 15)),              # p01 grows with v alone
                                   (0, (0, 2**34 - 2**18, 0), 12, 0, (10,)),                    # the same, first divided by a velocity fix
                                   (2, (0, 0, 2**34 - 2**24), 63, 0, (51, 59, 63)),             # p02 with b alone
                                   (1, (0, 0, 2**34 - 2**24), 126, 8, (101, 119, 126))):        # p12 with b, p00 kept small
    for i in range(3): cmd(8 + i, axis, 0, var[i])
    predictions(axis, 1 << 20, n, every, fixes)
    predictions(axis, 1 << 20, None, every)
    cmd(2 if axis == 2 else 1, axis, kf.x[axis][1 if axis == 2 else 0] + (1 << 20), 1)
    predictions(axis, 1 << 20, 3)
# one word of F P beyond 35 bits, p00, p01, p02, p11, p12 (start values found by a search)
for vv, vb, d, every in ((15075850698, 0, 2**25, 0), (16997034424, 0, 2**26 - 1, 0), (0, 2**34 - 1, 42949807, 0),
                         (0, 16067002228, 2**26 - 1, 4), (0, 17138692191, 2**26 - 1, 16)):
    cmd(3, data=d)
    for i, var in enumerate((0, vv, vb)): cmd(8 + i, 0, 0, var)
    predictions(0, 0, None, every)
for i in range(3): cmd(4 + i, data=2**24 - 1)           # the largest qp, qv, qb
for i in range(3): cmd(8 + i, 0, 0, 5)
predictions(0, 1 << 20, 3)
for i in range(3): cmd(4 + i, data=0)
# p02, then p12, stored as -2^34 and divided: the last step before the fix is chosen so that the word lands there
for axis, k, d, n, every, last in ((0, 1, 65530713, 65, 0, 35470948), (1, 2, 39853242, 215, 8, 21487562)):
    for i in range(3): cmd(8 + i, axis, 0, 2**34 - 1 if i == 2 else 0)
    cmd(3, data=d)
    predictions(axis, 0, n, every)
    if every: cmd(8, axis, 0, 0)
    cmd(3, data=last)
    assert cmd(0, axis, 0) == 0 and kf.P[axis][k - 1][2] == -2**34
    assert cmd(k, axis, kf.x[axis][k - 1] + (3 << 24), 2**30) == 0
    assert cmd(3 - k, axis, kf.x[axis][2 - k] + (3 << 24), 2**30) == 0
    cmd(0, axis, 0)

# ------------------------------------------------------------------ 7: one covariance alone beyond its format; in_data and in_var beyond what an op reads
def six_words(axis):                                    # of the next prediction, before the check of their range
    N = kf.times_f([list(r) for r in zip(*kf.times_f(kf.P[axis]))])
    return {(i, j): N[i][j] + (kf.q[i] if i == j else 0) for i in range(3) for j in range(i, 3)}


reset()
# the variances fit, and rounding takes p01 to 2^34, p02 to -2^34 - 5, p12 to -2^34 - 2 (start values found by a search)
for axis, word, var, d, n, every, last in ((0, (0, 1), (0, 2**34 - 1, 0), 24283629, 44, 0, 5262148),
                                           (1, (0, 2), (0, 0, 2**34 - 1), 33894608, 126, 0, 24246685),
                                           (2, (1, 2), (0, 0, 2**34 - 1), 35262074, 243, 8, 21250611)):
    for i in range(3): cmd(8 + i, axis, 0, var[i])
    cmd(3, data=d)
    for i in range(n):
        if every and i % every == 0: cmd(8, axis, 0, 0)
        assert cmd(0, axis, 1 << 20) == 0
    if every: cmd(8, axis, 0, 0)
    cmd(3, data=last)
    assert [w for w, v in six_words(axis).items() if clip(v, 35) != v] == [word]
    assert cmd(0, axis, 1 << 20) == 4
    kf.note("P%d%d alone beyond its format" % word)
    assert cmd(1, axis, kf.x[axis][0] + (3 << 27), 2**30) == 0      # these show the covariance that was kept
    assert cmd(2, axis, kf.x[axis][1] - (1 << 24), 2**30) == 0
    cmd(0, axis, 1 << 20)
ONES, EVEN, ODD = 2**48 - 1, 0x555555555555, 0xaaaaaaaaaaaa
for axis, above, sign in ((0, ONES, 1), (1, EVEN, -1), (2, ODD, 1)):    # bit 35 is not the sign
    other = above & 2**34 - 1                           # in_var where it has no meaning
    cmd(3, axis, round(0.05 * 2**FD), other, above=above)
    for i in range(3): cmd(4 + i, axis, 1000 + i, other, above=above)
    cmd(7, axis, 0, other, above=above)                 # the gate stays off
    cmd(8, axis, 0, 1 << 24)
    cmd(9, axis, sign * (3 << 24), 1 << 24, above=above)
    cmd(10, axis, sign * (1 << 30), 1 << 24, above=above)
    cmd(0, axis, sign << 27, other, above=above)
    assert cmd(1, axis, kf.x[axis][0] + (1000 << 27), 1) == 0
    for a in (5 << 24, -(7 << 24), 2**34 - 1, -2**34):  # both signs and both ends of the field, bits 47:35 all wrong, then one wrong or mixed
        for hi in (0 if a < 0 else ONES, ONES ^ 1 << 35 if a < 0 else 1 << 35, ODD if a > 0 else EVEN):
            cmd(0, axis, a, other, above=hi)
            cmd(9, axis, 0, 1 << 24)
            assert cmd(2, axis, a, 1 << 22, above=hi) == 0
    cmd(7, axis, 1 << 4, other, above=above)            # g = 1: 3 sigma are too much
    cmd(9, axis, 0, 1 << 24)
    assert cmd(2, axis, 6 << 24, 3 << 24) == 1
cmd(7, data=4095)                                       # the gate with y at both ends of its range
for k in (1, 2):
    for sign in (1, -1):
        cmd(7 + k, 0, 0, 1 << 20)
        assert cmd(k, 0, sign * (2**47 - 1 if k == 1 else 2**34 - 1) - (sign < 0), 1 << 20) == 1
cmd(7)

# ------------------------------------------------------------------ 8: every input that an op ignores, on every axis number, each shown before the next one
def near(k, a, y, R, noise=0):                          # a fix at a distance y from the state
    z = kf.x[a][k - 1] + round(y * 2**FX[k - 1])
    return cmd(k, a, z, R, above=noise if k == 2 else None)


def show(noise=0):                                      # all settings and the whole state of the three axes; the gate is 16
    for a in range(3):
        assert cmd(0, a, (a + 1) << 26, noise & 2**34 - 1, above=noise) == 0
        assert near(1, a, 5, 2 << 20) == 0 and near(2, a, -4, 2 << 24, noise) == 0


reset()
NOISE = (ONES, EVEN, ODD, 0x9c3a5f0e7b1d)
for a in range(3): cmd(8, a, (-1)**a * (a + 2) << 27, 3 << 18)
for axis in range(4):                                   # in_axis, in_var and the bits above the field of a setting
    noise = NOISE[axis]
    other = noise & 2**34 - 1
    cmd(3, axis, round(0.04 * 2**FD) + (axis << 20), other, above=noise)
    for i in range(3): cmd(4 + i, axis, 3000 + 500 * axis + i, other, above=noise)
    cmd(7, axis, (axis + 2) << 4, other, above=noise)   # g = 2 to 5
    for a in range(3):
        cmd(9, a, (-1)**(a + axis) << 24, 1 << 24, above=noise)
        cmd(10, a, (-1)**axis << 32, 1 << 30, above=NOISE[axis - 1])
        assert cmd(0, a, (-1)**a << 27, other, above=noise) == 0
        cmd(9, a, 0, 1 << 24)                           # S = 4: y^2 / S just above g, then just below
        assert near(2, a, 2 * math.sqrt(axis + 2.2), 3 << 24) == 1
        assert near(2, a, 2 * math.sqrt(axis + 1.8), 3 << 24) == 0
    cmd(7, axis, 0, other, above=noise)                 # off
    for a in range(3): assert near(1, a, 1000, 1 << 20) == 0
cmd(7, 0, 16 << 4)
assert near(1, 0, 100, 1 << 20) == 1
show()
# axis 3 where an axis is needed, and the ops without a meaning on every axis number: in_data and in_var would change the state or a setting
for op, axis in [(op, 3) for op in (0, 1, 2, 8, 9, 10)] + [(op, axis) for op in range(11, 16) for axis in range(4)]:
    for a in range(3):                                  # near enough for the word to pass the gate as a fix
        cmd(8, a, 0, 1 << 20)
        cmd(9, a, (a + 2) << 24, 1 << 24)
    cmd(op, axis, (5 << 24) + 0x15011, 3 << 20)         # as a gate 1.06, as a time step 0.0628 s
    show(NOISE[(op + axis) % 4])

line(15, data=len(lines))
Path(__file__).with_name("vectors.hex").write_text("\n".join(lines) + "\n")
print(len(lines), "lines, first segment", FIRST)
for k in ["a - b limited", "covariance kept", "gain 0 1", "gain 0 2", "gain 1 0", "gain 1 2", "gate 0", "gate 1", "largest qp, qv, qb",
          "fix 0 with P01 of 34 bits", "fix 0 with P02 of 34 bits", "fix 1 with P01 of 34 bits", "fix 1 with P12 of 34 bits",
          "fix 0 with P02 = -2^34", "fix 1 with P12 = -2^34", "P01 alone beyond its format", "P02 alone beyond its format",
          "P12 alone beyond its format"] + [f"F P {w} beyond 35 bits" for w in ("00", "01", "02", "11", "12")] + [
        f"{w} {i} {e}" for w, e in (("variance", "below 0"), ("state", "limited at the top"), ("state", "limited at the bottom")) for i in range(3)]:
    assert k in kf.seen, k
for k in sorted(kf.seen): print(f"  {k}: {kf.seen[k]}")
