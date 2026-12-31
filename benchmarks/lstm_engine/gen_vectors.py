#!/usr/bin/env python3
"""Bit-exact model of the LSTM arithmetic and test scripts for tb_lstm_engine.sv.

The model works on whole matrices from the number formats in the header of lstm_engine.sv. Every layer step is also
compared with a floating-point LSTM step from the same inputs, state and weights, which must agree to STEP_LIM, so the
fixed-point result is known to be an LSTM and not just what the hardware happens to do. The difference from a
floating-point LSTM that runs freely on its own state is printed only: a recurrent network with random weights can
amplify rounding errors.

Writes the complete scripts vec_<cfg>_ops.hex and, for b and d, the short quick_<cfg>_ops.hex (one operation per line, hex
fields), each with a matching _exp.hex (expected output words):
  c sel addr data     configuration write
  w seed sc n mode    weights of beats 0..n-1: mode 0 hash >>> sc, mode 1 constant seed[15:0]; through the port
  l seed sc n mode    the same, loaded straight into the weight memories
  f stream first n    frame, followed by n words
  x                   wait until all expected words so far have come out
  b                   wait for busy
  p gap stall         input gap and output stall probability in 1/256
  r n w idx           reset for w clocks after n clocks; expected output continues at word idx
  t n                 the last frame must have kept busy high for n clocks
  e idx               number of expected words so far (used by x)
"""
import math
import numpy as np

M32 = np.uint64(0xFFFFFFFF)
STEP_LIM = 0.0015


def mix(a):
    a = np.asarray(a, dtype=np.uint64) & M32
    a = (a * np.uint64(0x9E3779B1)) & M32
    a ^= a >> np.uint64(15)
    a = (a * np.uint64(0x85EBCA77)) & M32
    a ^= a >> np.uint64(13)
    a = (a * np.uint64(0xC2B2AE3D)) & M32
    a ^= a >> np.uint64(16)
    return a


def s16(a):
    a = np.asarray(a).astype(np.int64) & 0xFFFF
    return np.where(a >= 32768, a - 65536, a)


def sat(a, n):
    return np.clip(a, -(1 << (n - 1)), (1 << (n - 1)) - 1)


TAB = [min(round(math.tanh(i / 64) * 2**18), 2**18 - 1) for i in range(513)]
TAB = np.array(TAB, dtype=np.int64)


def tanh_q18(u):
    """tanh of u >= 0 in Q3.13, result Q0.18."""
    u = np.minimum(u, 65535)
    i, f = u // 128, u % 128
    return TAB[i] + ((TAB[i + 1] - TAB[i]) * f + 64) // 128


def tanh_fx(z, frac):
    y = np.sign(z) * tanh_q18(np.abs(z) * (1 << (13 - frac)))
    return np.minimum((y + 4) // 8, 32767)


def sigmoid_fx(z):
    y = np.sign(z) * tanh_q18(np.abs(z))
    return np.minimum((2**18 + y + 8) // 16, 32767)


class Cfg:
    def __init__(s, name, ROWS, COLS, EL, WDEPTH, GROUPS, LAYERS, STREAMS, INBEATS, seed):
        s.name, s.ROWS, s.COLS, s.WDEPTH, s.GROUPS = name, ROWS, COLS, WDEPTH, GROUPS
        s.EL = EL
        s.LAYERS, s.STREAMS, s.INBEATS = LAYERS, STREAMS, INBEATS
        s.rng = np.random.default_rng(seed)
        s.ops, s.exp = [], []
        s.state, s.fstate = {}, {}
        s.bias = np.zeros((GROUPS * ROWS, 4), dtype=np.int64)
        s.err = s.free = 0.0
        s.ovf = 0

    def op(s, *a):
        s.ops.append(" ".join([a[0]] + ["%x" % int(v) for v in a[1:]]))

    # model -------------------------------------------------------------------------------------------------------
    def weights(s, seed, sc, mode, nbeats, port=True):
        """weight cube [beat][gate][row][col]"""
        assert nbeats <= s.WDEPTH
        nh = s.COLS // 4
        if mode:
            cube = np.full((nbeats, 4, s.ROWS, s.COLS), int(s16(seed)), dtype=np.int64)
        else:
            idx = np.arange(nbeats * 4 * s.ROWS * nh, dtype=np.uint64)
            lo, hi = mix(idx * np.uint64(2) + np.uint64(seed)), mix(idx * np.uint64(2) + np.uint64(seed + 1))
            el = np.stack([lo, lo >> np.uint64(16), hi, hi >> np.uint64(16)], axis=1)
            cube = (s16(el) >> sc).reshape(nbeats, 4, s.ROWS, s.COLS)
        s.cube = cube
        s.op("w" if port else "l", seed, sc, nbeats, mode)

    def model(s, inb, groups, shifts, wspec, bias_rng=4096, port=True):
        """load a model; wspec = (seed, sc, mode)"""
        assert sum(groups) <= s.GROUPS and len(groups) <= s.LAYERS and inb <= s.INBEATS
        s.inb, s.groups, s.shifts = inb, groups, shifts
        n, prev = 0, inb
        for g in groups:
            hb = g * s.ROWS // s.COLS
            n += g * (prev + hb)
            prev = hb
        s.nbeats = n
        s.weights(*wspec, n, port)
        for r in range(sum(groups) * s.ROWS):
            b = s.rng.integers(-bias_rng, bias_rng, 4)
            s.bias[r] = b
            s.op("c", 1, r, sum((int(v) & 0xFFFF) << (16 * i) for i, v in enumerate(b)))
        for l, (g, sh) in enumerate(zip(groups, shifts)):
            s.op("c", 2, l, sh << 16 | g)
        s.op("c", 3, 0, len(groups) << 16 | inb)
        s.split()

    def split(s):
        s.mats, beat, row, prev = [], 0, 0, s.inb
        for g in s.groups:
            hb = g * s.ROWS // s.COLS
            c = s.cube[beat:beat + g * (prev + hb)].reshape(g, prev + hb, 4, s.ROWS, s.COLS)
            # [gate][cell][input]
            w = c.transpose(2, 0, 3, 1, 4).reshape(4, g * s.ROWS, (prev + hb) * s.COLS)
            s.mats.append((w, s.bias[row:row + g * s.ROWS].T.copy()))
            beat += g * (prev + hb)
            row += g * s.ROWS
            prev = hb

    def fstep(s, l, x, c, h):
        """one floating-point step of layer l; z and c are clipped where the number formats end"""
        w, b = s.mats[l]
        z = np.clip(w @ np.concatenate([x, h]) / 2.0**(s.shifts[l] - 3) + b / 4096.0, -8, 8)
        i, f, o = 1 / (1 + np.exp(-z[:3]))
        c = np.clip(f * c + i * np.tanh(z[3]), -16, 16)
        return c, o * np.tanh(c)

    def step(s, stream, first, x):
        if first or stream not in s.state:
            s.state[stream] = [(np.zeros(m[0].shape[1], dtype=np.int64),) * 2 for m in s.mats]
            s.fstate[stream] = [(np.zeros(m[0].shape[1]),) * 2 for m in s.mats]
        ovf, fx = 0, x / 32768.0
        for l, (w, b) in enumerate(s.mats):
            c, h = s.state[stream][l]
            _, ref = s.fstep(l, x / 32768.0, c / 2048.0, h / 32768.0)
            acc = w @ np.concatenate([x, h])
            sh = s.shifts[l]
            z = sat(sat((acc + ((1 << sh) >> 1)) >> sh, 18) + b, 16)
            i, f, o, g = sigmoid_fx(z[0]), sigmoid_fx(z[1]), sigmoid_fx(z[2]), tanh_fx(z[3], 12)
            c2 = (f * c * 16 + i * g + (1 << 18)) >> 19
            c = sat(c2, 16)
            ovf |= int(np.any(c != c2))
            h = (o * tanh_fx(c, 11) + (1 << 14)) >> 15
            s.state[stream][l] = (c, h)
            x = h
            s.err = max(s.err, float(np.max(np.abs(h / 32768.0 - ref))))
            s.fstate[stream][l] = s.fstep(l, fx, *s.fstate[stream][l])
            fx = s.fstate[stream][l][1]
        s.free = max(s.free, float(np.max(np.abs(x / 32768.0 - fx))))
        s.ovf += ovf
        return x, ovf

    # stimulus ----------------------------------------------------------------------------------------------------
    @staticmethod
    def words(v):
        v = np.asarray(v).reshape(-1, 4) & 0xFFFF
        return [int(a) | int(b) << 16 | int(c) << 32 | int(d) << 48 for a, b, c, d in v]

    def send(s, stream, first, x):
        s.ops.append(" ".join(["f %x %x %x" % (stream, first, s.inb * s.COLS // 4)] + ["%x" % w for w in s.words(x)]))

    def expect(s, stream, first, x):
        h, ovf = s.step(stream, first, x)
        w = s.words(h)
        for k, v in enumerate(w):
            s.exp.append("%x %x %x %x" % (stream, k == len(w) - 1, ovf, v))

    def frame(s, stream, first, x):
        s.send(stream, first, x)
        s.expect(stream, first, x)

    def x(s, amp=32767):
        return s.rng.integers(-amp - 1, amp + 1, s.inb * s.COLS)

    def feat(s, t, stream):
        """slowly varying, speech-like feature vector"""
        n = np.arange(s.inb * s.COLS)
        v = 12000 * np.sin(0.13 * t + 0.37 * n + stream) + 9000 * np.sin(0.029 * t * (1 + stream % 3) + 0.05 * n)
        return np.round(v + s.rng.normal(0, 1500, len(n))).astype(np.int64).clip(-32768, 32767)

    def sync(s, timed=False):
        """wait for all output; timed: the last frame started and ended without waiting, check its duration"""
        s.op("e", len(s.exp))
        s.op("x")
        if timed:
            s.op("t", s.nbeats + len(s.groups) * (29 + int(math.log2(s.COLS)) + s.ROWS // s.EL) + 1)

    def patch(s, beat, gate, row, half, val):
        """write one weight word"""
        s.cube[beat, gate, row, 4 * half:4 * half + 4] = val
        a = ((beat * 4 + gate) * s.ROWS + row) * (s.COLS // 4) + half
        s.op("c", 0, a, sum((int(v) & 0xFFFF) << (16 * i) for i, v in enumerate(val)))
        s.split()

    def reset(s, n, width=2):
        s.op("r", n, width, len(s.exp))
        s.state.clear()
        s.fstate.clear()

    def report(s, what):
        print(f"{s.name} {what}: difference from floating point {s.err:.6f} per step, {s.free:.6f} free-running; "
              f"{s.ovf} frames with cell saturation")
        assert s.err < STEP_LIM, (what, s.err)
        s.err, s.free, s.ovf = 0.0, 0.0, 0

    def write(s, prefix="vec"):
        s.sync()
        open(f"{prefix}_{s.name}_ops.hex", "w").write("\n".join(s.ops) + "\n")
        open(f"{prefix}_{s.name}_exp.hex", "w").write("\n".join(s.exp) + "\n")
        print(f"{prefix} {s.name}: {len(s.ops)} operations, {len(s.exp)} output words")


def auto_shift(fan_in, sc, h_rms=0.35, z_rms=1.5):
    """shift that gives gate inputs of about z_rms"""
    w = 32768 / 2**sc / math.sqrt(3)
    acc = w * 32768 * h_rms * math.sqrt(fan_in)
    return max(0, round(math.log2(acc / (z_rms * 4096))))


def small(name, seed, sweep, **p):
    s = Cfg(name, seed=seed, **p)
    R, Cc, S = s.ROWS, s.COLS, s.STREAMS
    # 1. two layers, one utterance per stream, interleaved, smooth features
    g = [2, 1]
    s.model(3, g, [auto_shift(3 * Cc + 2 * R, 2), auto_shift(3 * R, 2)], (11, 2, 0))
    for t in range(40):
        for st in range(S):
            s.frame(st, int(t == 0 and st % 2 == 0), s.feat(t, st))
    s.sync()
    s.report("two layers")
    # 2. random stream order, restarts, full-scale inputs, gaps and stalls
    for gap, stall in [(0, 0), (120, 0), (0, 200), (128, 128), (0, 252)]:
        s.op("p", gap, stall)
        for _ in range(25):
            s.frame(int(s.rng.integers(S)), int(s.rng.integers(6) == 0), s.x())
    s.sync()
    s.op("p", 0, 0)
    s.report("random order")
    # 3. a model change waits for the frame in progress and applies to a frame that is already buffered
    a, b = s.x(), s.x()
    s.frame(0, 1, a)
    s.op("b")
    s.send(1 % S, 1, b)
    s.model(3, g, [s.shifts[0] + 1, s.shifts[1]], (77, 1, 0))
    s.expect(1 % S, 1, b)
    s.sync()
    s.report("model change")
    # one weight write between two frames, the second one already waiting: the first beat is read a few clocks later
    for row in (0, R - 1):
        a, b = s.x() | 1, s.x() | 1
        s.frame(0, 1, a)
        s.op("b")
        s.send(1 % S, 1, b)
        s.patch(0, 3, row, 0, [32767, -32768, 32767, -32768])
        s.expect(1 % S, 1, b)
    s.sync(True)
    s.report("single weight writes")
    # 4. as many layers as fit, one group each, smallest input
    n = min(s.LAYERS, s.GROUPS)
    s.model(1, [1] * n, [auto_shift(2 * R, 0)] * n, (5, 0, 0), port=False)
    for t in range(12):
        s.frame(t % 2, int(t < 2), s.x())
    s.sync(True)
    s.report("deep")
    # 5. one layer with all groups that fit in the weight memory, longest input
    gm = max(k for k in range(1, s.GROUPS + 1) if k * (s.INBEATS + k * R // Cc) <= s.WDEPTH)
    s.model(s.INBEATS, [gm], [auto_shift(s.INBEATS * Cc + gm * R, 3)], (99, 3, 0), port=False)
    for t in range(12):
        s.frame(S - 1 - t % 2, int(t < 2), s.x())
    s.sync(True)
    s.report(f"wide, {gm} groups")
    # 6. largest sums: constant full-scale weights and inputs, biases that hold the gates open and drive every h to the
    # sign of the inputs, so that all products of the longest sum add up. The shift leaves the sum at 1 to 2 in z.
    n = (s.INBEATS + gm * R // Cc) * Cc
    peak = 0
    for w, xv in [(0x7FFF, 32767), (0x8000, -32768), (0x8000, 32767), (0x7FFF, -32768)]:
        s.model(s.INBEATS, [gm], [30 + math.ceil(math.log2(n)) - 13], (w, 0, 1), port=False)
        for r in range(gm * R):
            v = [int(q) for q in s.rng.integers(18000, 22000, 4)]
            v[3] = v[3] if xv > 0 else -v[3]
            s.bias[r] = v
            s.op("c", 1, r, sum((q & 0xFFFF) << (16 * i) for i, q in enumerate(v)))
        s.split()
        for t in range(6):
            s.frame(2 % S, int(t == 0), np.full(s.inb * Cc, xv))
        s.sync()
        h = s.state[2 % S][0][1]
        peak = max(peak, int(np.max(np.abs(s.mats[0][0] @ np.concatenate([np.full(s.inb * Cc, xv), h])))))
    print(f"{name} largest sum {peak / 2**30:.1f} * 2^30 of {(s.INBEATS + s.GROUPS * R // Cc) * Cc} possible")
    assert peak > 0.95 * 2**30 * (s.INBEATS + s.GROUPS * R // Cc) * Cc
    s.model(2, [1], [0], (123, 0, 0), bias_rng=32768, port=False)
    for sh in range(32):
        s.op("c", 2, 0, sh << 16 | 1)
        s.shifts = [sh]
        for t in range(3):
            s.frame(3 % S, int(t == 0), s.x())
        s.sync()
    s.report("full-scale sums and all shifts")
    # 7. cell saturation: gates open, input always +1, so the cell grows by 1 per frame up to 16
    s.model(1, [2], [18], (0, 0, 1), port=False)
    for r in range(2 * R):
        v = [32767, 32767, 32767, 32767 if r % 3 else -32768] if r % 2 else [100, 200, 300, 400]
        s.bias[r] = v
        s.op("c", 1, r, sum((int(q) & 0xFFFF) << (16 * i) for i, q in enumerate(v)))
    s.split()
    for t in range(20):
        s.frame(1, int(t == 0), s.x())
        s.frame(0, int(t == 0), s.x())
    s.sync()
    assert s.ovf > 0
    s.report("cell saturation")
    # 8. resets at various points of a run; the model stays in the memories, only the layer count is written again
    s.model(3, g, [auto_shift(3 * Cc + 2 * R, 2), auto_shift(3 * R, 2)], (31, 2, 0))
    s.reset(5)
    s.op("c", 3, 0, len(g) << 16 | s.inb)
    # one clock of reset must be enough; "sweep" puts it at every clock of more than one frame time
    frame = s.nbeats + len(g) * (29 + int(math.log2(Cc)) + R // s.EL) + 1
    for n in range(1, frame + 40) if sweep else [1, 3, 9, 17, 33, 47, 61, 80, 101, 133, 170, 230, 301]:
        for st in range(3):
            s.frame(st % S, 0, s.x())
        s.reset(n, 1)
        s.op("c", 3, 0, len(g) << 16 | s.inb)
        for t in range(3):
            s.frame(t % 2, 0, s.x())            # in_first stays low: reset itself must restart the streams
        s.sync()
    s.report("after resets")
    # 9. writes offered at the start of a frame to what its last layer reads at the end: they must wait for the frame
    top, last = len(g) - 1, sum(g) * R - 1
    for what in ("weight", "bias", "shift"):
        for _ in range(2):
            s.frame(0, 1, s.x() | 1)
            s.op("b")
            if what == "weight":
                s.patch(s.nbeats - 1, 3, R - 1, Cc // 4 - 1, [int(v) for v in s.rng.integers(20000, 32768, 4)])
            elif what == "bias":
                b = s.rng.integers(-20000, 20000, 4)
                s.bias[last] = b
                s.op("c", 1, last, sum((int(v) & 0xFFFF) << (16 * i) for i, v in enumerate(b)))
                s.split()
            else:
                s.shifts[top] += 1
                s.op("c", 2, top, s.shifts[top] << 16 | g[top])
            s.frame(0, 1, s.x() | 1)
            s.sync()
    s.report("writes during a frame")
    s.write()


def quick(name, seed, **p):
    """short run of one configuration: two layers, stalls, restarts, cell saturation, a reset in a frame"""
    s = Cfg(name, seed=seed, **p)
    R, Cc, S = s.ROWS, s.COLS, s.STREAMS
    if name == "d":
        s.model(2, [1, 1], [17, 17], (2024, 2, 0), port=False)
        s.patch(0, 3, R - 1, 1, [32767, -32768, -100, 223])
    else:
        s.model(3, [2, 1], [auto_shift(3 * Cc + 2 * R, 2), auto_shift(3 * R, 2)], (11, 2, 0))
    s.op("p", 57, 112)
    for st in (S - 1, 0, S - 1):
        s.frame(st, 0, s.x())
    s.sync()
    s.op("p", 0, 0)
    s.frame(0, 1, s.x())
    s.sync(True)
    s.frame(0, 0, s.x())
    s.reset(15, 1)
    s.op("c", 3, 0, len(s.groups) << 16 | s.inb)
    for st in (0, S - 1, S - 1):
        s.frame(st, 0, s.x())
    s.sync(True)
    s.report("short run")
    if name != "d":
        # gates open and candidate at +-1: the cell grows by 1 per frame and saturates at 16
        s.model(1, [1], [18], (0, 0, 1), port=False)
        for r in range(R):
            v = [32767, 32767, 32767, 32767 if r % 3 else -32768]
            s.bias[r] = v
            s.op("c", 1, r, sum((int(q) & 0xFFFF) << (16 * i) for i, q in enumerate(v)))
        s.split()
        for t in range(18):
            s.frame(0, int(t == 0), s.x())
        s.sync()
        assert s.ovf > 0
        s.report("short cell saturation")
    s.write("quick")


def default():
    s = Cfg("d", 128, 8, 16, 4096, 32, 8, 64, 64, 4)
    # small model, everything through the ports
    s.model(2, [1, 1], [auto_shift(144, 2), auto_shift(256, 2)], (2024, 2, 0))
    for t in range(4):
        for st in (0, 63, 37):
            s.frame(st, int(t == 0 and st != 63), s.feat(t, st))
    s.sync(True)
    s.report("small model")
    # 8 layers of 512 cells with 512 inputs: all 4096 weight addresses, all groups
    s.model(64, [4] * 8, [auto_shift(1024, 2)] * 8, (4711, 2, 0), port=False)
    assert s.nbeats == 4096
    for t in range(3):
        for st in (63, 21):
            s.frame(st, int(t == 0), s.feat(t, st))
    s.sync(True)
    s.report("8x512 model")
    s.write()


if __name__ == "__main__":
    z = np.arange(-32768, 32768)
    for nm, y, ref in [("sigmoid", sigmoid_fx(z), 1 / (1 + np.exp(-z / 4096))),
                       ("tanh Q3.12", tanh_fx(z, 12), np.tanh(z / 4096)),
                       ("tanh Q4.11", tanh_fx(z, 11), np.tanh(z / 2048))]:
        print(f"{nm}: largest error {np.max(np.abs(y - 32768 * ref)):.3f} LSB")
    A = dict(ROWS=16, COLS=4, EL=4, WDEPTH=512, GROUPS=8, LAYERS=4, STREAMS=4, INBEATS=8)
    B = dict(ROWS=32, COLS=8, EL=16, WDEPTH=128, GROUPS=4, LAYERS=4, STREAMS=8, INBEATS=4)
    C = dict(ROWS=8, COLS=4, EL=8, WDEPTH=64, GROUPS=4, LAYERS=2, STREAMS=2, INBEATS=4)
    D = dict(ROWS=128, COLS=8, EL=16, WDEPTH=4096, GROUPS=32, LAYERS=8, STREAMS=64, INBEATS=64)
    quick("b", 2, **B)
    quick("d", 4, **D)
    small("a", 1, True, **A)
    small("b", 2, False, **B)
    small("c", 3, False, **C)
    default()
