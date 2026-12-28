#!/usr/bin/env python3
"""Reference run for tb_reservoir_esn: esn_act.hex (tanh table) and esn_ref.hex.

An echo-state network of 128 neurons (P=16, K=4, 8 rows of 4 clocks) learns to predict the Mackey-Glass series one step ahead. Weights come
from a xorshift generator that the testbench repeats; the readout is trained here by ridge regression on states of the integer model.
The integer model follows the definition of reservoir_esn.sv; a floating-point model of the same network checks it.
esn_ref.hex: header words, readout weights, inputs, expected outputs, end word.
"""
import math

import numpy as np

P, K, ROWS, C, S = 16, 4, 8, 4, 4
N = P * ROWS
LEAK = 45875                        # 0.7
WASH, TRAIN, TEST, FREE = 200, 3000, 150, 100


class Xorshift:
    def __init__(self, seed):
        self.s = seed

    def __call__(self):
        s = self.s
        s ^= (s << 13) & 0xFFFFFFFF
        s ^= s >> 17
        s ^= (s << 5) & 0xFFFFFFFF
        self.s = s
        return s


def mackey_glass(n, tau=17, sub=10):
    """dx/dt = 0.2 x(t-tau) / (1 + x(t-tau)^10) - 0.1 x, one sample per time unit, shifted and scaled into -1..1"""
    h = [1.2] * (tau * sub + 1)
    out = []
    for i in range(n * sub):
        d = h[-tau * sub - 1]
        h.append(h[-1] + (0.2 * d / (1 + d ** 10) - 0.1 * h[-1]) / sub)
        if i % sub == 0:
            out.append(math.tanh(h[-1] - 1.0))
    return np.array(out)


def act_table():
    v = [math.floor(32767 * math.tanh(i / 64) + 0.5) for i in range(-512, 513)]
    return v[:-1], [v[i + 1] - v[i] for i in range(1024)]


def network(scale):
    """order of the generator: per address the rotation word, per column K weights and K source rows, input weight; then the biases"""
    r = Xorshift(0x2545F491)
    W = np.zeros((N, N))
    Wq = np.zeros((N, N), dtype=np.int64)
    vin, vfb, b = (np.zeros(N, dtype=np.int64) for _ in range(3))
    for a in range(ROWS * C):
        rot = r() & 0xFF
        w = [[0] * K for _ in range(P)]
        src = [[0] * K for _ in range(P)]
        for p in range(P):
            for k in range(K):
                w[p][k] = (((r() >> 16) - 32768) * scale) >> 16
                src[p][k] = (r() >> 8) % ROWS
            iw = ((r() >> 16) - 32768) >> 2                     # +-0.5
            if a % C == 0:
                vin[(a // C) * P + p] = iw                      # clock 0: u(0), clock 1: y(0) with weight 0, others 0
        for p in range(P):
            for k in range(K):
                q = (p + k + K * ((rot >> (2 * k)) & 3)) % P
                Wq[(a // C) * P + p, src[q][k] * P + q] += w[p][k]
    for i in range(N):
        b[i] = ((r() >> 16) - 32768) >> 4                       # +-0.125
    return Wq, vin, b


def rnd(v, s):
    return (v + (1 << (s - 1))) >> s


def step(net, act, x, u):
    Wq, vin, b = net
    z = np.clip(rnd(Wq @ x + vin * u + (b << 15), 15), -131072, 131071)
    i = (z >> 8) + 512
    f = np.clip(act[0][i] + rnd(act[1][i] * (z & 255), 8), -32768, 32767)
    return x + rnd(LEAK * (f - x), 16)


def main():
    v, d = act_table()
    act = np.array(v, dtype=np.int64), np.array(d, dtype=np.int64)
    s1 = network(65536)
    rho = max(abs(np.linalg.eigvals(s1[0] / 16384)))
    scale = int(65536 * 0.95 / rho)
    net = network(scale)
    series = mackey_glass(500 + WASH + TRAIN + TEST + FREE + 1)[500:]
    uq = np.floor(series * 32768 + 0.5).astype(np.int64)
    # training on integer states
    x = np.zeros(N, dtype=np.int64)
    X, T = [], []
    for n in range(WASH + TRAIN):
        x = step(net, act, x, uq[n])
        if n >= WASH:
            X.append(x / 32768)
            T.append(series[n + 1])
    X, T = np.array(X), np.array(T)
    wo = np.linalg.solve(X.T @ X + 1e-5 * np.eye(N), X.T @ T)
    woq = np.floor(wo * 4096 + 0.5).astype(np.int64)
    assert abs(woq).max() < 131072, abs(woq).max()
    # reference run from the cleared state: TEST inputs, then FREE steps in which the output replaces the input
    t0 = WASH + TRAIN
    x, xf = np.zeros(N, dtype=np.int64), np.zeros(N)
    y, worst, err = 0, 0, []
    out = []
    for n in range(TEST + FREE):
        u = int(uq[t0 + n]) if n < TEST else max(-32768, min(32767, y))
        x = step(net, act, x, u)
        y = rnd(int(woq @ x), 12)
        out.append(y)
        if n < TEST:
            xf = xf + LEAK / 65536 * (np.tanh(net[0] / 16384 @ xf + net[1] / 16384 * u / 32768 + net[2] / 16384) - xf)
            worst = max(worst, abs(x / 32768 - xf).max())
            if n >= 50:
                err.append(y / 32768 - series[t0 + n + 1])
    nrmse = math.sqrt(np.mean(np.square(err))) / np.std(series)
    freerr = [abs(out[TEST + i] / 32768 - series[t0 + TEST + i + 1]) for i in range(FREE)]
    print("scale %d, states: integer against float %.5f, one-step NRMSE %.4f, free run: error after 20 steps below %.3f, after 100 below %.3f"
          % (scale, worst, nrmse, max(freerr[:20]), max(freerr)))
    assert worst < 0.003 and nrmse < 0.03 and max(freerr[:20]) < 0.1
    with open("esn_act.hex", "w") as f:
        f.writelines("%04x%04x\n" % (b & 0xFFFF, a & 0xFFFF) for a, b in zip(v, d))
    w = [scale, LEAK, TEST, FREE] + [int(a) for a in woq] + [int(a) for a in uq[t0:t0 + TEST]] + out
    w += [0x600D0000 + len(w)]
    with open("esn_ref.hex", "w") as f:
        f.writelines("%08x\n" % (a & 0xFFFFFFFF) for a in w)


main()
