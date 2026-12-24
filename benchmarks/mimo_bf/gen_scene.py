#!/usr/bin/env python3
# Physical test scene for tb_mimo_bf at the default size (64 antennas, 16 + 112 beams).
# 8x8 half-wavelength planar array, 16 users with different directions, powers and delays, QPSK on every
# subcarrier, thermal noise. Samples are block-floating-point compressed per resource block and antenna
# (9-bit mantissas), traffic weights are zero-forcing combiners per resource block, the sweep group is a
# 14 x 8 grid of steering vectors. Expected beams and powers are computed with integers from the
# definition y = sum w*x. The script also checks the scene itself: all QPSK decisions right, and the strongest sweep
# beam is the grid point nearest to the strongest user.
# Files (hex): scene_w.hex {re,im}, order set, beam, antenna; scene_x.hex beats of 8 samples;
#   scene_y.hex beats {last, ovf1, re, im, ovf0, re, im}; scene_p.hex 128 powers, then {beam id, power}
import numpy as np
rng = np.random.default_rng(6004)
NA, NB, NPAN, PA = 64, 16, 8, 8
NPRB, NSYM, SHIFT, GROUP = 3, 2, 15, 31

def steer(u, v):                       # direction cosines, 8 x 8 elements
    m, n = np.meshgrid(np.arange(8), np.arange(8), indexing="ij")
    return np.exp(1j * np.pi * (m * u + n * v)).reshape(-1)

gu = -0.95 + 1.9 * np.arange(14) / 13  # sweep grid
gv = -0.875 + 0.25 * np.arange(8)
grid = [(u, v) for u in gu for v in gv]                       # 112 beams, index = (pass-1)*16 + beam

# users: at least 0.25 apart (Chebyshev distance), strongest one exceeds the others by 6 dB
users = [(0.40, -0.35)]
while len(users) < NB:
    c = tuple(rng.uniform(-0.9, 0.9, 2))
    if all(max(abs(c[0] - q[0]), abs(c[1] - q[1])) > 0.25 for q in users):
        users.append(c)
amp = np.array([1.0] + [0.5] * (NB - 1)) * 900
delay = rng.uniform(0, 40, NB)         # subcarrier-dependent phase: exp(-2 pi i k delay / 4096)

NSC = 12 * NPRB
def chan(k):
    return np.array([a * np.exp(-2j * np.pi * k * d / 4096) * steer(*u) for a, d, u in zip(amp, delay, users)]).T

def q15(w):
    r = np.rint(np.stack([w.real, w.imag], -1)).astype(int)
    assert abs(r).max() <= 32767
    return r
sets = []
for prb in range(NPRB):
    h = chan(12 * prb + 5.5)
    w = np.linalg.pinv(h)                                     # 16 x 64
    sets.append(q15(w * 4000 * 2**SHIFT))                     # beam output = 4000 * QPSK symbol
sw = np.array([np.conj(steer(*g)) for g in grid]) * 16000
for p in range(NPAN - 1):
    sets.append(q15(sw[p * NB:(p + 1) * NB]))
W = np.array(sets).astype(object)                             # [set][beam][ant][re/im]

xw, yw = [], []
power = [[0] * NB for _ in range(NPAN)]
bad = 0
for s in range(NSYM):
    qam = (rng.choice([-1, 1], (NSC, NB)) + 1j * rng.choice([-1, 1], (NSC, NB))) / np.sqrt(2)
    rx = np.array([chan(k) @ qam[k] for k in range(NSC)])
    rx += rng.normal(0, 20, (NSC, NA, 2)) @ np.array([1, 1j])
    full = np.clip(np.rint(np.stack([rx.real, rx.imag], -1)), -32768, 32767).astype(int)
    for k in range(NSC):
        prb = k // 12
        e = np.zeros(NA, int)
        for a in range(NA):                                   # common exponent of 12 subcarriers
            blk = full[12 * prb:12 * prb + 12, a]
            while blk.max() >> e[a] > 255 or blk.min() >> e[a] < -256:
                e[a] += 1
        m = full[k] >> e[:, None]
        x = [(int(m[a, 0]) * 2**int(e[a]), int(m[a, 1]) * 2**int(e[a])) for a in range(NA)]
        for bt in range(NPAN):
            v = 0
            for i in range(PA):
                a = bt * PA + i
                v |= ((int(e[a]) << 18) | ((int(m[a, 0]) & 511) << 9) | (int(m[a, 1]) & 511)) << (21 * i)
            xw.append(v)
        for p in range(NPAN):
            ws = W[prb if p == 0 else NPRB + p - 1]
            out = []
            for b in range(NB):
                yr = sum(ws[b][a][0] * x[a][0] - ws[b][a][1] * x[a][1] for a in range(NA))
                yi = sum(ws[b][a][0] * x[a][1] + ws[b][a][1] * x[a][0] for a in range(NA))
                r = [(2 * t + 2**SHIFT) // 2**(SHIFT + 1) for t in (yr, yi)]
                c = [min(32767, max(-32768, t)) for t in r]
                power[p][b] += c[0]**2 + c[1]**2
                out.append((int(c != r), c[0] & 0xffff, c[1] & 0xffff))
                if p == 0:
                    bad += (c[0] > 0) != (qam[k, b].real > 0) or (c[1] > 0) != (qam[k, b].imag > 0)
            if p == 0:
                for bt in range(NPAN):
                    lo, hi = out[2 * bt], out[2 * bt + 1]
                    v = int(k == NSC - 1 and bt == NPAN - 1)
                    for o in (hi, lo):
                        v = (v << 33) | (o[0] << 32) | (o[1] << 16) | o[2]
                    yw.append(v)
assert bad == 0, bad
best = max((power[p][b], -(p * NB + b)) for p in range(1, NPAN) for b in range(NB))
bi = -best[1] - NB
near = min(range(len(grid)), key=lambda i: (grid[i][0] - users[0][0])**2 + (grid[i][1] - users[0][1])**2)
assert bi == near, (bi, near)
print("strongest sweep beam", grid[bi], "user at", users[0])

def dump(name, words, digits):
    with open(name, "w") as f:
        f.writelines(f"{w:0{digits}x}\n" for w in words)
dump("scene_w.hex", [((int(r) & 0xffff) << 16) | (int(i) & 0xffff) for ws in W for bm in ws for r, i in bm], 8)
dump("scene_x.hex", xw, 42)
dump("scene_y.hex", yw, 17)
dump("scene_p.hex", [power[p][b] for p in range(NPAN) for b in range(NB)]
     + [((GROUP * NPAN * NB + NB + bi) << 48) | best[0]], 15)
