#!/usr/bin/env python3
"""Reference model and test script generator for attention_npu.

  gen_vectors.py            writes exp2_rom.svh, vec_*.hex

The model works on whole matrices with exact integers, straight from the number formats in the RTL
header. A second, floating-point model of the same layer (real LayerNorm, softmax and unrounded
scales) is run beside it on the calibrated cases; the difference is printed and bounded, which ties
the integer formats to the mathematical function.

Script lines are 96 bits {op[4], a[28], d[64]}; see tb_attention_npu.sv for the ops. Random weights
and activations are not stored: both sides compute them from a hash of (seed, index).
"""
import math
import numpy as np

I = np.int64

# ---------------------------------------------------------------- operand generator (same in the TB)
def mix(seed, idx):
    M = np.uint64(0xffffffff)
    x = (np.uint64(seed) + idx.astype(np.uint64) * np.uint64(0x9E3779B1)) & M
    x ^= x >> np.uint64(16); x = (x * np.uint64(0x85EBCA6B)) & M
    x ^= x >> np.uint64(13); x = (x * np.uint64(0xC2B2AE35)) & M
    return x ^ (x >> np.uint64(16))

def values(seed, mode, idx):
    h = mix(seed, idx)
    if mode == 0: v = (h & np.uint64(255)).astype(I); return np.where(v > 127, v - 256, v)
    if mode == 1: return (h & np.uint64(31)).astype(I) - 16
    if mode == 2: return np.where(h & np.uint64(1), 127, -128).astype(I)
    if mode == 3: return np.full(idx.shape, -128, I)
    if mode == 4: return np.zeros(idx.shape, I)
    if mode == 6: return (h & np.uint64(1)).astype(I)
    raise ValueError(mode)

# ---------------------------------------------------------------- integer model
def clip(v, b): return np.clip(v, -(1 << (b - 1)), (1 << (b - 1)) - 1)

def rq(acc, sc, bits=8):
    m, s = sc
    return clip((acc * m + (1 << (7 + s))) >> (8 + s), bits)

EXP = [round(32768 * 2 ** (-f / 256)) for f in range(256)]

def layernorm(x, gamma, beta):
    D = x.shape[1]; out = np.zeros_like(x)
    for n, row in enumerate(x):
        s = int(row.sum()); root = math.isqrt(D * int((row * row).sum()) - s * s)
        r = (1 << 28) // root if root else 0
        z = ((D * row - s) * r) >> 16
        out[n] = clip((z * gamma + (beta << 12) + (1 << 19)) >> 20, 8)
    return out

def softmax(t, causal, length):
    C = t.shape[0]; a = np.zeros_like(t)
    for i in range(C):
        js = [j for j in range(min(C, length)) if not (causal and j > i)]
        top = max(int(t[i, j]) for j in js)
        p = {}
        for j in js:
            u = top - int(t[i, j]); p[j] = EXP[u & 255] >> (u >> 8)
        r = (1 << 31) // sum(p.values())
        for j in js: a[i, j] = min(127, (p[j] * r + (1 << 23)) >> 24)
    return a

def layer(x, cfg, stats=None):
    H, C = cfg["wq"].shape[0], x.shape[0]
    n = layernorm(x, cfg["gamma"], cfg["beta"])
    acc = np.zeros_like(x); amax = 0
    for h in range(H):
        q = rq(n @ cfg["wq"][h], cfg["sc"][0]); k = rq(n @ cfg["wk"][h], cfg["sc"][1])
        v = rq(n @ cfg["wv"][h], cfg["sc"][2])
        t = rq(q @ k.T, cfg["sc"][3], 16)
        a = softmax(t, cfg["causal"], cfg["len"])
        z = rq(a @ v, cfg["sc"][4])
        acc += z @ cfg["wo"][h * C:(h + 1) * C]; amax = max(amax, a.max())
    o = rq(acc, cfg["sc"][5], 24)
    y = clip((o + x * cfg["mx"] + 128) >> 8, 8)
    y[cfg["len"]:] = x[cfg["len"]:]
    if stats is not None: stats.append((n.std(), amax, y.std(), (np.abs(y) >= 127).mean()))
    return y

# ---------------------------------------------------------------- floating-point layer and calibration
def fscale(sc): return sc[0] / 2.0 ** (8 + sc[1])

def pick(scale):                     # best (m, s) for a real scale
    for s in range(31, -1, -1):
        m = round(scale * 2 ** (8 + s))
        if m < 65536: return (m, s)
    raise ValueError(scale)

def float_layer(x, cfg, calibrate=None):
    """calibrate = target sigma of the scores in log2 units: fill in cfg['sc'] on the way."""
    H, C, D = cfg["wq"].shape[0], x.shape[0], x.shape[1]; L = cfg["len"]
    x = x.astype(float)
    n = (x - x.mean(1, keepdims=True)) / x.std(1, keepdims=True) * cfg["gamma"] / 256 + cfg["beta"] / 256
    sc = cfg["sc"]
    def step(k, m, tgt):
        if calibrate is not None: sc[k] = pick(tgt / np.std(np.stack(m)[:, :]))
        return [e * fscale(sc[k]) for e in m]
    q = step(0, [n @ w for w in cfg["wq"]], 32); k = step(1, [n @ w for w in cfg["wk"]], 32)
    v = step(2, [n @ w for w in cfg["wv"]], 32)
    t = step(3, [a @ b.T for a, b in zip(q, k)], (calibrate or 0) * 256)
    z = []
    for h in range(H):
        e = t[h] / 256 * math.log(2)
        e[:, L:] = -np.inf
        if cfg["causal"]: e[np.triu_indices(C, 1)] = -np.inf
        e = np.exp(e - e.max(1, keepdims=True)); a = 128 * e / e.sum(1, keepdims=True)
        z.append(a @ v[h])
    z = step(4, z, 32)
    acc = np.concatenate(z, 1) @ cfg["wo"]
    o = step(5, [acc], 24 * 256)[0]
    y = (o + x * cfg["mx"]) / 256
    y[L:] = x[L:]
    return y

# ---------------------------------------------------------------- script writer
class Script:
    def __init__(s, C, H, full=False):
        s.C, s.H, s.D, s.full = C, H, C * H, full
        s.lines = []; s.x = None
        s.cfg = dict(sc=[(0, 0)] * 6, mx=256, causal=False, len=C)
    def op(s, o, a=0, d=0): s.lines.append(f"{o:x}{a:07x}{d & (2**64-1):016x}")
    def wr(s, sel, addr, d): s.op(1, sel << 24 | addr, d)
    def weights(s, seed, mode):
        C, H, D = s.C, s.H, s.D
        idx = np.arange(H * 4 * D * C).reshape(H, 4 * D, C)
        if mode == 5:                # head 0: query = features C.., key = 0.., value = 2C.. -> 3C..
            w = np.zeros(idx.shape, I)
            for m in range(C):
                w[0, C + m, m] = w[0, D + m, m] = w[0, 2 * D + 2 * C + m, m] = w[0, 3 * D + 3 * C + m, m] = 127
        else: w = values(seed, mode, idx)
        s.cfg.update(wq=w[:, 0:D], wk=w[:, D:2 * D], wv=w[:, 2 * D:3 * D])
        wo = np.zeros((D, D), I)
        for h in range(H):
            for t in range(H): wo[h * C:(h + 1) * C, t * C:(t + 1) * C] = w[h, 3 * D + t * C:3 * D + (t + 1) * C]
        s.cfg["wo"] = wo
        s.op(2, 0, mode << 32 | seed)
    def xfill(s, seed, mode):
        if mode in (5, 7): s.x = recall_x(s.C, s.D, seed, mode)[0]
        else: s.x = values(seed, mode, np.arange(s.C * s.D).reshape(s.C, s.D))
        s.op(3, 0, mode << 32 | seed)
    def pack(s, m): return [sum((int(m[n, 8 * g + b]) & 255) << (8 * b) for b in range(8))
                            for n in range(s.C) for g in range(s.D // 8)]
    def xset(s, x):
        s.x = x
        for a, d in enumerate(s.pack(x)): s.wr(1, a, d)
    def poke_weights(s, h, word, group, b):
        """host write of eight weights: lanes 8*group.. of one word of head h, in all four matrices' address space"""
        C, D = s.C, s.D; lanes = slice(8 * group, 8 * group + 8)
        s.wr(0, (h * 4 * D + word) * (C // 8) + group, sum((int(v) & 255) << (8 * k) for k, v in enumerate(b)))
        if word < 3 * D: s.cfg[("wq", "wk", "wv")[word // D]][h, word % D, lanes] = b
        else:
            t, k = divmod(word - 3 * D, C)
            s.cfg["wo"][h * C + k, t * C + 8 * group:t * C + 8 * group + 8] = b
    def poke_x(s, n, x):
        """host write of one whole token"""
        s.x = s.x.copy(); s.x[n] = x; p = s.pack(s.x)
        for a in range(n * s.D // 8, (n + 1) * s.D // 8): s.wr(1, a, p[a])
    def ln(s, gamma, beta):
        s.cfg["gamma"], s.cfg["beta"] = gamma, beta
        for d in range(s.D): s.wr(2, d, (int(beta[d]) & 0xffff) << 16 | (int(gamma[d]) & 0xffff))
    def scales(s, sc=None, mx=None):
        if sc: s.cfg["sc"] = list(sc)
        if mx is not None: s.cfg["mx"] = mx
        for k, (m, e) in enumerate(s.cfg["sc"]): s.wr(3, k, e << 16 | m)
        s.wr(3, 6, s.cfg["mx"])
    def run(s, causal=False, length=None, op=4, tag="", ref=None, brief=False):
        s.cfg.update(causal=causal, len=length or s.C)
        st = []; y = layer(s.x, s.cfg, st)
        s.op(op, 0, int(causal) << 8 | s.cfg["len"])
        s.verify(y, brief)
        msg = "n.std %.1f a.max %d y.std %.1f sat %.3f" % st[0]
        if ref is not None:
            e = np.abs(y - np.clip(ref, -128, 127))[:s.cfg["len"]]
            msg += "  | vs float: mean %.2f max %.1f LSB" % (e.mean(), e.max())
            assert e.mean() < 1.5, "integer model far from the real function"
        print(f"  {tag:28s} {msg}"); s.x = y
        return y
    def checksum(s, y, n):
        c = 0                            # rotate-xor over the words of token n
        for w in s.pack(y)[n * s.D // 8:(n + 1) * s.D // 8]: c = (((c << 1) | (c >> 63)) & (2**64 - 1)) ^ w
        return c
    def verify(s, y, brief):
        if s.full:
            # One expected word per accepted burst beat, in host address order.
            for addr, word in enumerate(s.pack(y)):
                s.op(10, addr, word)
            return
        if not brief:
            for a, d in enumerate(s.pack(y)): s.op(5, a, d)
        for n in range(s.C): s.op(7, n, s.checksum(y, n))
    def chain(s, first, second, tag):
        """Two layers, the second started in the done clock of the first; first, second = (causal, length)."""
        for causal, length in (first, second):
            s.cfg.update(causal=causal, len=length); s.x = layer(s.x, s.cfg)
        s.op(9, 0, (int(second[0]) << 8 | second[1]) << 16 | int(first[0]) << 8 | first[1])
        s.verify(s.x, False); print(f"  {tag}")
    def abort(s, cycles): s.op(6, 0, cycles)
    def write(s, f):
        s.op(0); open(f, "w").write("\n".join(s.lines) + "\n"); print(f, len(s.lines), "lines")

def calibrated(s, sigma, causal=False, length=None, tag=""):
    s.cfg.update(causal=causal, len=length or s.C, mx=200, sc=[(0, 0)] * 6)
    ref = float_layer(s.x, s.cfg, calibrate=sigma)
    s.scales(mx=200)
    s.run(causal, length, tag=tag, ref=ref)

def recall_x(C, D, seed, mode):
    """Token n carries key code K(n) in features 0.., the key code of the token it asks for, W(n), in
    C.., and a random +-60 payload in 2C... Codes are Walsh functions, hence orthogonal."""
    n, c = np.arange(C), np.arange(C)
    parity = np.array([[bin(a & b).count("1") & 1 for b in range(C)] for a in range(C)])
    key = (5 * n + 3) % C
    want = n >> 1 if mode == 7 else (3 * n + 1) % C
    pay = (mix(seed, np.arange(C * D).reshape(C, D)[:, 2 * C:3 * C]) & np.uint64(1)).astype(I)
    x = np.zeros((C, D), I)
    x[:, 0:C] = 60 - 120 * parity[key]; x[:, C:2 * C] = 60 - 120 * parity[key[want]]
    x[:, 2 * C:3 * C] = 60 - 120 * pay
    return x, want

def recall(s, seed, causal=False):
    """Associative recall: each token names another token by key and must receive its payload."""
    C, D = s.C, s.D; mode = 7 if causal else 5
    x, want = recall_x(C, D, seed, mode)
    s.weights(0, 5); s.xfill(seed, mode)
    s.ln(np.full(D, 40 * 256), np.zeros(D, I))
    # q, k, v ~ +-46; the score gap C * 46^2 is mapped to 12 octaves; output rescaled to ~ +-100
    s.scales([pick(1 / 127.)] * 3 + [pick(12 * 256 / (C * 46.0 ** 2)), pick(1 / 100.), pick(256 / 60.)], mx=256)
    # LN removes the token mean, up to 20 when a token holds the constant code, so some payloads arrive weaker
    y = s.run(causal, tag="recall" + ("/causal" if causal else ""))
    got = y[:, 3 * C:4 * C]
    assert (np.sign(got) == np.sign(x[want, 2 * C:3 * C])).all() and np.abs(got).min() > 30, "recall failed"

def small(C, H, f, rounds, runlen, step):
    """step: distance of the aborts, or a list of their clocks (norm pass 2 runs from about 78 to 110, output drains from 335)"""
    rng = np.random.default_rng(C * 100 + H); s = Script(C, H); D = s.D
    g = lambda lo, hi: rng.integers(lo, hi + 1, D)
    s.weights(11, 0); s.xfill(12, 0); s.ln(g(6000, 9000), g(-2000, 2000))
    calibrated(s, 1.5, tag="calibrated")
    s.xfill(13, 0); calibrated(s, 1.5, causal=True, tag="calibrated causal")
    calibrated(s, 1.0, length=C - 3, tag="in place, short sequence")
    s.run(True, 1, op=8, tag="one token, busy port abuse")
    s.xfill(14, 1); calibrated(s, 3.0, True, C - 1, tag="sharper softmax")
    sc = list(s.cfg["sc"])
    s.xfill(15, 0); s.run(False, tag="random X")
    for k, (a, b) in enumerate((((False, C), (True, C)), ((True, C - 3), (False, C)), ((False, C), (False, 1)))):
        s.chain(a, b, f"chained pair {k}")
    # Aborts spread over the whole run, each followed by a checked run. X is written only by the output
    # projection, the last 2D clocks: before that the next run starts in the clock after the reset and
    # works on the X that is there, later aborts need a reload. Every third time the last token is read in
    # the clock after the reset instead: its lane is the last one that the aborted control words reach.
    for k, cyc in enumerate(step if isinstance(step, list) else range(0, runlen - 1, step)):
        s.abort(cyc)
        if cyc > runlen - 2 * D - 6: s.xfill(100 + k, 0)
        elif k % 3 == 1: s.op(7, C - 1, s.checksum(s.x, C - 1))
        s.run(bool(k & 1), C - k % 3, tag=f"after abort at {cyc}", brief=True)
    s.xfill(15, 0); s.run(tag="random X again")
    # LN corners: constant tokens (zero variance), one-LSB variance, full-scale variance
    s.xfill(0, 3); s.run(tag="zero variance")
    x = np.zeros((C, D), I); x[np.arange(C), rng.integers(0, D, C)] = 1; x[1] = 127; x[2, 0] = 127
    s.xset(x); s.ln(g(-32768, 32767), g(-32768, 32767)); s.run(True, tag="near-zero variance")
    s.xfill(16, 2); s.ln(np.full(D, 32767), np.full(D, -32768)); s.run(tag="full-scale variance")
    # accumulator extremes: Q, K, V accumulate D products of (-128)^2 = +2^14 and are scaled to 100, 90, 80
    s.weights(0, 3); s.xfill(20, 1); s.ln(np.zeros(D, I), np.full(D, -32768))
    s.scales([pick(100 / (D * 16384)), pick(90 / (D * 16384)), pick(80 / (D * 16384)), pick(700 / (9000 * C)),
              pick(1 / 128.), pick(100 * 256 / (D * 80 * 128))], mx=128); s.run(tag="all -128 products")
    s.scales([(65535, 31), (65535, 31), (65535, 5), (65535, 31), (65535, 0), (65535, 0)], mx=65535)
    s.xfill(17, 2); s.run(True, tag="scale extremes")
    # projection beyond 24 bits against an opposite full-scale residual: the clipped value decides the result
    s.weights(24, 0); s.xfill(25, 2); s.ln(np.full(D, 8000), np.zeros(D, I)); s.run(tag="clipped projection")
    # softmax extremes
    s.weights(18, 0); s.xfill(19, 0); s.ln(np.full(D, 8000), np.zeros(D, I))
    s.scales([sc[0], sc[1], sc[2], (65535, 0), sc[4], sc[5]], mx=256); s.run(tag="saturated scores")
    s.scales([sc[0], sc[1], sc[2], (0, 0), sc[4], sc[5]]); s.run(tag="uniform attention")
    if H >= 4: recall(s, 31); recall(s, 32, True)
    # random soup
    for k in range(rounds):
        s.weights(int(rng.integers(1 << 31)), int(rng.choice([0, 0, 1, 2, 6])))
        s.xfill(int(rng.integers(1 << 31)), int(rng.choice([0, 0, 1, 2, 6])))
        s.ln(g(-9000, 9000), g(-12000, 12000))
        s.cfg.update(causal=False, len=C); float_layer(s.x, s.cfg, calibrate=float(rng.choice([0.3, 1, 2, 5])))
        s.scales([(min(65535, max(1, int(m * rng.uniform(0.7, 1.5)))), e) for m, e in s.cfg["sc"]],
                 mx=int(rng.integers(0, 600)))
        s.run(bool(rng.integers(2)), int(rng.integers(1, C + 1)), tag=f"random {k}")
    s.write(f)

def large(C, H, f, host=False):
    rng = np.random.default_rng(7); s = Script(C, H, full=True)
    s.weights(21, 0); s.xfill(22, 0); s.ln(rng.integers(6000, 9001, s.D), rng.integers(-2000, 2001, s.D))
    if host:                         # the ends of the host address ranges, over the direct fill
        for h, word, group in [(0, 0, 0), (H - 1, 4 * s.D - 1, C // 8 - 1)] + [
                (k % H, k % 4 * s.D + int(rng.integers(s.D)), int(rng.integers(C // 8))) for k in range(16)]:
            s.poke_weights(h, word, group, rng.integers(-128, 128, 8))
        for n in (0, C - 4, C - 1): s.poke_x(n, rng.integers(-128, 128, s.D))
    calibrated(s, 1.5, causal=True, length=C - 3, tag="calibrated causal")
    recall(s, 23)
    s.write(f)

if __name__ == "__main__":
    with open("exp2_rom.svh", "w") as o:
        o.write("// round(2^15 * 2^(-f/256)), f = 0..255 (written by gen_vectors.py)\n"
                "function automatic logic [15:0] exp2_neg(input logic [7:0] f);\n    case (f)\n")
        for k in range(0, 256, 4):
            o.write("        " + " ".join(f"8'd{k+i}: exp2_neg = 16'd{EXP[k+i]};" for i in range(4)) + "\n")
        o.write("    endcase\nendfunction\n")
    small(8, 4, "vec_c8h4.hex", 12, 395, 5)
    small(8, 4, "vec_c8h4s.hex", 1, 395, [0, 60, 84, 100, 170, 230, 340, 346, 352, 358, 392])
    small(16, 2, "vec_c16h2.hex", 4, 498, 31)
    large(32, 4, "vec_c32h4.hex", host=True)
    large(64, 4, "vec_c64h4.hex")
    large(16, 64, "vec_c16h64.hex")
