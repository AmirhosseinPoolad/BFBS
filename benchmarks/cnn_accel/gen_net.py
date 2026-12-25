#!/usr/bin/env python3
# Reference network for tb_cnn_accel at the default size: classification of noisy 16x16 colour pictures of eight
# shapes. The convolution weights are pseudo-random (same xorshift32 stream as in the testbench, so they need no file),
# requantization scales are calibrated on a training set, and the last layer is a least-squares classifier
# on the pooled features. All arithmetic of the inference is integer and follows the layer definitions in the header of
# cnn_accel.sv; the script asserts the accuracy on pictures not used in the training.
#   0 conv 3x3 pad 1       3 -> 128   16x16        4 conv 3x3 stride 2 pad 1  256 -> 256   4x4
#   1 max pool 2x2         128        8x8          5 average pool 4x4         256          1x1
#   2 depthwise 3x3 pad 1  128        8x8          6 fully connected          256 -> 8     1x1
#   3 pointwise            128 -> 256 8x8
# Files (hex): net_img.hex NIMG pictures, one pixel {b,g,r} per line; net_fc.hex classifier weights, one line per
#   input channel, output 0 in the low byte; net_q.hex {S, M, bias} per entry and channel of layers 0..6;
#   net_exp.hex per picture: 256 pooled features (layer 5) and 8 outputs of layer 6, one byte per line.
import numpy as np
rng = np.random.default_rng(71)
CH, NIMG = 128, 2

class Xs:
    def __init__(self): self.s = 0x2545F491
    def next(self):
        s = self.s
        s ^= (s << 13) & 0xffffffff; s ^= s >> 17; s ^= (s << 5) & 0xffffffff
        self.s = s
        return s
xs = Xs()
def weights(n): return np.array([xs.next() % 255 - 127 for _ in range(n)], dtype=np.int64)

def picture(k):
    yy, xx = np.mgrid[0:16, 0:16]
    cy, cx, r = rng.uniform(6, 9), rng.uniform(6, 9), rng.uniform(3.5, 6)
    dy, dx = yy - cy, xx - cx
    m = [np.abs(dy) < 1.3, np.abs(dx) < 1.3, np.minimum(np.abs(dy), np.abs(dx)) < 1.0,
         np.maximum(np.abs(dy), np.abs(dx)) < r * 0.8, np.hypot(dy, dx) < r * 0.9, np.abs(np.hypot(dy, dx) - r) < 1.0,
         np.abs(dy - dx) < 1.5, np.abs(dy + dx) < 1.5][k]
    m = m & (np.maximum(np.abs(dy), np.abs(dx)) < 7)
    bg, fg = rng.uniform(-90, -20, 3), rng.uniform(30, 110, 3)
    im = np.where(m[..., None], fg, bg) + rng.normal(0, 8, (16, 16, 3))
    return np.clip(np.rint(im), -128, 127).astype(np.int64)

def requant(acc, bias, m, s, zp, lo, hi):               # per channel in the last axis
    v = (acc + bias) * m
    q = np.where(s == 0, v, (v + (1 << np.maximum(s - 1, 0))) >> s)
    return np.clip(q + zp, lo, hi)

def windows(x, k, stride, pad, padv):                   # -> [n, oh, ow, k*k, c]
    n, h, w, c = x.shape
    p = np.full((n, h + 2*pad, w + 2*pad, c), padv, dtype=np.int64)
    p[:, pad:pad+h, pad:pad+w] = x
    oh = (h + 2*pad - k)//stride + 1
    return np.stack([np.stack([p[:, i*stride:i*stride+k, j*stride:j*stride+k].reshape(n, k*k, c)
                               for j in range(oh)], 1) for i in range(oh)], 1)

W0 = weights(9*CH*3).reshape(9, CH, 3)                   # [position][output][input]
W2 = weights(9*CH).reshape(9, CH)
W3 = weights(2*CH*CH).reshape(2*CH, CH)                  # [output][input]
W4 = weights(2*9*2*CH*CH).reshape(2, 9, 2, CH, CH)       # [og][position][ig][output][input]

ZP = -128                                                # zero point of all layers after a ReLU
def acc0(x): return np.einsum('nabpc,poc->nabo', windows(x, 3, 1, 1, 0), W0)
def acc2(x): return np.einsum('nabpc,pc->nabc', windows(x, 3, 1, 1, ZP), W2)
def acc3(x): return x @ W3.T
def acc4(x):
    w = windows(x, 3, 2, 1, ZP).reshape(len(x), 4, 4, 9, 2, CH)
    return np.concatenate([np.einsum('nabpgc,pgoc->nabo', w, W4[g]) for g in range(2)], -1)
def calib(acc, wsum, zp_in):                             # ReLU scale so that the mean + 3 sigma reaches 127
    a = (acc - zp_in*wsum).reshape(-1, acc.shape[-1])    # wsum: sum of the weights of each output
    top = np.maximum(a.mean(0) + 3*a.std(0), 1000)
    med = np.median(a, 0)                                # threshold between the median and zero
    e = np.floor(np.log2(255/top))
    s = (15 - e).astype(np.int64)
    m = np.rint(255/top * 2.0**s).astype(np.int64)
    m = np.minimum(m, 65535)
    return (-zp_in*wsum - (med*0.5).astype(np.int64)).astype(np.int64), m, s

NTR, NTE = 1200, 400
ytr, yte = np.arange(NTR) % 8, np.arange(NTE) % 8
xtr, xte = np.array([picture(k) for k in ytr]), np.array([picture(k) for k in yte])
Q = {}
def run(x, train=False):
    if train: Q[0] = calib(acc0(x), W0.sum((0, 2)), 0)
    y0 = requant(acc0(x), *Q[0], ZP, -128, 127)
    y1 = windows(y0, 2, 2, 0, -128).max(3)
    if train: Q[2] = calib(acc2(y1), W2.sum(0), ZP)
    y2 = requant(acc2(y1), *Q[2], ZP, -128, 127)
    if train: Q[3] = calib(acc3(y2), W3.sum(1), ZP)
    y3 = requant(acc3(y2), *Q[3], ZP, -128, 127)
    if train: Q[4] = calib(acc4(y3), np.concatenate([W4[g].sum((0, 1, 3)) for g in range(2)]), ZP)
    y4 = requant(acc4(y3), *Q[4], ZP, -128, 127)
    a5 = y4.reshape(len(x), 16, 256).sum(1)
    if train:                                            # stretch the averages to the int8 range
        mid, sd = a5.mean(0), a5.std(0) + 1
        g = 40/sd
        s = (15 - np.floor(np.log2(g))).astype(np.int64)
        Q[5] = (-np.rint(mid).astype(np.int64), np.minimum(np.rint(g*2.0**s).astype(np.int64), 65535), s)
    return requant(a5, *Q[5], 0, -128, 127)
ftr = run(xtr, True)
t = np.where(np.arange(8)[None] == ytr[:, None], 1.0, -0.15)
A = np.concatenate([ftr, np.ones((NTR, 1))], 1).astype(float)
c = np.linalg.solve(A.T @ A + 3e4*np.eye(257), A.T @ t)
sc = 127/abs(c[:256]).max()
WF = np.rint(c[:256]*sc).astype(np.int64)                # [input][output]
bf = np.rint(c[256]*sc).astype(np.int64)
top = abs(ftr @ WF + bf).max()
s6 = int(15 - np.floor(np.log2(110/top)))
Q[6] = (bf, np.full(8, int(110/top*2.0**s6)), np.full(8, s6))
fte = run(xte)
ote = requant(fte @ WF, *Q[6], 0, -128, 127)
hit = (ote.argmax(1) == yte).mean()
print("accuracy on", NTE, "new pictures:", hit)
assert hit > 0.95

pick = [3, 14][:NIMG]                                    # square, diagonal
assert all(ote[i].argmax() == yte[i] for i in pick)
with open("net_img.hex", "w") as f:
    for i in pick:
        for p in xte[i].reshape(-1, 3): f.write("".join(f"{int(v) & 255:02x}" for v in p[::-1]) + "\n")
with open("net_fc.hex", "w") as f:
    for r in WF: f.write("".join(f"{int(v) & 255:02x}" for v in r[::-1]) + "\n")
Q[1] = (np.zeros(128, int), np.ones(128, int), np.zeros(128, int))
with open("net_q.hex", "w") as f:
    for l in range(7):
        for b, m, s in zip(*Q[l]):
            assert 0 <= s < 64 and 0 <= m < 65536 and abs(b) < 2**31
            f.write(f"{(int(s) << 48) | (int(m) << 32) | (int(b) & 0xffffffff):014x}\n")
with open("net_exp.hex", "w") as f:
    for i in pick:
        for v in list(fte[i]) + list(ote[i]): f.write(f"{int(v) & 255:02x}\n")
print("outputs", [ote[i].tolist() for i in pick])
