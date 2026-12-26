"""Two models of the Layer III synthesis (alias reduction, inverse MDCT, overlap, frequency inversion, polyphase filter bank).

Exact  integers with the number formats and rounding places of mp3_synth.sv
Ref    double precision, the formulas and flow charts of ISO/IEC 11172-3 one by one, no limits
"""
import numpy as np
from math import cos, sin, pi, sqrt

# synthesis window D[0..256] times 65536; D[512-i] = -D[i], for multiples of 64 D[512-i] = D[i]
D_HALF = [
    0, -1, -1, -1, -1, -1, -1, -2, -2, -2, -2, -3, -3, -4, -4, -5,
    -5, -6, -7, -7, -8, -9, -10, -11, -13, -14, -16, -17, -19, -21, -24, -26,
    -29, -31, -35, -38, -41, -45, -49, -53, -58, -63, -68, -73, -79, -85, -91, -97,
    -104, -111, -117, -125, -132, -139, -147, -154, -161, -169, -176, -183, -190, -196, -202, -208,
    213, 218, 222, 225, 227, 228, 228, 227, 224, 221, 215, 208, 200, 189, 177, 163,
    146, 127, 106, 83, 57, 29, -2, -36, -72, -111, -153, -197, -244, -294, -347, -401,
    -459, -519, -581, -645, -711, -779, -848, -919, -991, -1064, -1137, -1210, -1283, -1356, -1428, -1498,
    -1567, -1634, -1698, -1759, -1817, -1870, -1919, -1962, -2001, -2032, -2057, -2075, -2085, -2087, -2080, -2063,
    2037, 2000, 1952, 1893, 1822, 1739, 1644, 1535, 1414, 1280, 1131, 970, 794, 605, 402, 185,
    -45, -288, -545, -814, -1095, -1388, -1692, -2006, -2330, -2663, -3004, -3351, -3705, -4063, -4425, -4788,
    -5153, -5517, -5879, -6237, -6589, -6935, -7271, -7597, -7910, -8209, -8491, -8755, -8998, -9219, -9416, -9585,
    -9727, -9838, -9916, -9959, -9966, -9935, -9863, -9750, -9592, -9389, -9139, -8840, -8492, -8092, -7640, -7134,
    6574, 5959, 5288, 4561, 3776, 2935, 2037, 1082, 70, -998, -2122, -3300, -4533, -5818, -7154, -8540,
    -9975, -11455, -12980, -14548, -16155, -17799, -19478, -21189, -22929, -24694, -26482, -28289, -30112, -31947, -33791, -35640,
    -37489, -39336, -41176, -43006, -44821, -46617, -48390, -50137, -51853, -53534, -55178, -56778, -58333, -59838, -61289, -62684,
    -64019, -65290, -66494, -67629, -68692, -69679, -70590, -71420, -72169, -72835, -73415, -73908, -74313, -74630, -74856, -74992,
    75038]
D = np.array(D_HALF + [D_HALF[512-i] * (1 if i % 64 == 0 else -1) for i in range(257, 512)], dtype=np.int64)
CI = [-0.6, -0.535, -0.33, -0.185, -0.095, -0.041, -0.0142, -0.0037]


def window(t, i):
    if t == 0: return sin(pi / 36 * (i + .5))
    if t == 1: return sin(pi / 36 * (i + .5)) if i < 18 else 1. if i < 24 else sin(pi / 12 * (i - 18 + .5)) if i < 30 else 0.
    if t == 3: return 0. if i < 6 else sin(pi / 12 * (i - 6 + .5)) if i < 12 else 1. if i < 18 else sin(pi / 36 * (i + .5))
    return sin(pi / 12 * (i + .5)) if i < 12 else 0.


def subband_type(t, mixed, sb):
    return 0 if mixed and sb < 2 else t


def boundaries(t, mixed):
    """number of subband boundaries with alias reduction"""
    return 31 if t != 2 else 1 if mixed else 0


class Ref:
    M36 = np.array([[cos(pi / 72 * (2*i + 1 + 18) * (2*k + 1)) for k in range(18)] for i in range(36)])
    M12 = np.array([[cos(pi / 24 * (2*i + 1 + 6) * (2*k + 1)) for k in range(6)] for i in range(12)])
    W = np.array([[window(t, i) for i in range(36)] for t in range(4)])
    N = np.array([[cos((16 + i) * (2*k + 1) * pi / 64) for k in range(32)] for i in range(64)])

    def __init__(self):
        self.restart()

    def restart(self):
        self.prev = np.zeros((32, 18)); self.V = np.zeros(1024)

    def granule(self, x, t, mixed, restart):
        if restart: self.restart()
        x = np.array(x, dtype=float) / 2**22
        for b in range(1, boundaries(t, mixed) + 1):
            for i, c in enumerate(CI):
                cs, ca = 1 / sqrt(1 + c*c), c / sqrt(1 + c*c)
                u, d = x[18*b - 1 - i], x[18*b + i]
                x[18*b - 1 - i] = u * cs - d * ca
                x[18*b + i] = d * cs + u * ca
        s = np.zeros((18, 32))
        for sb in range(32):
            bt = subband_type(t, mixed, sb); v = x[18*sb:18*sb + 18]; y = np.zeros(36)
            if bt == 2:
                for w in range(3): y[6 + 6*w:18 + 6*w] += self.M12 @ v[w::3] * self.W[2][:12]
            else:
                y = self.M36 @ v * self.W[bt]
            s[:, sb] = y[:18] + self.prev[sb]; self.prev[sb] = y[18:]
            if sb % 2: s[1::2, sb] *= -1
        out = []
        for q in range(18):
            self.V = np.concatenate([self.N @ s[q], self.V[:960]])
            U = np.zeros(512)
            for i in range(8):
                U[64*i:64*i + 32] = self.V[128*i:128*i + 32]
                U[64*i + 32:64*i + 64] = self.V[128*i + 96:128*i + 128]
            out.append((U * D / 65536).reshape(16, 32).sum(0))
        return np.concatenate(out)


def q17(m):
    return np.minimum(np.round(np.array(m) * 2**17).astype(np.int64), 2**17 - 1)


def rnd(v, n):
    return (v + (1 << (n - 1))) >> n


class Exact:
    C18 = q17([[cos(pi / 72 * (2*m + 1) * (2*k + 1)) for k in range(18)] for m in range(18)])
    C6 = q17([[cos(pi / 24 * (2*m + 1) * (2*k + 1)) for k in range(6)] for m in range(6)])
    N32 = q17([[cos(pi / 64 * n * (2*k + 1)) for k in range(32)] for n in range(32)])
    W = np.round(Ref.W * 2**17).astype(np.int64)
    CS = np.round([2**17 / sqrt(1 + c*c) for c in CI]).astype(np.int64)
    CA = np.round([2**17 * c / sqrt(1 + c*c) for c in CI]).astype(np.int64)

    def __init__(self):
        self.stat = dict(u=0, hyb_hi=0, hyb_lo=0, vec_hi=0, vec_lo=0, pcm_hi=0, pcm_lo=0)
        self.restart()

    def restart(self):
        self.prev = np.zeros((32, 18), np.int64); self.vec = [np.zeros(32, np.int64)] * 16

    def limit(self, v, lo, hi, name):
        self.stat[name + '_hi'] += int((v > hi).sum()); self.stat[name + '_lo'] += int((v < lo).sum())
        return np.clip(v, lo, hi)

    @staticmethod
    def unfold(u):
        """the 2N outputs of the inverse MDCT from its N different values"""
        n = len(u)
        return np.concatenate([u[n//2:], -u[::-1], -u[:n//2]])

    def granule(self, x, t, mixed, restart):
        if restart: self.restart()
        x = np.array(x, np.int64)
        a = x << 17
        for b in range(1, boundaries(t, mixed) + 1):
            for i in range(8):
                p, q = 18*b - 1 - i, 18*b + i
                a[p] = x[p] * self.CS[i] - x[q] * self.CA[i]
                a[q] = x[q] * self.CS[i] + x[p] * self.CA[i]
        x = rnd(a, 17)
        h = np.zeros((18, 32), np.int64)
        for sb in range(32):
            bt = subband_type(t, mixed, sb); v = x[18*sb:18*sb + 18]; y = np.zeros(36, np.int64)
            if bt == 2:
                for w in range(3):
                    u = rnd(self.C6 @ v[w::3], 18)
                    y[6 + 6*w:18 + 6*w] += self.unfold(u) * self.W[2][:12]
            else:
                u = rnd(self.C18 @ v, 18)
                y = self.unfold(u) * self.W[bt]
            self.stat['u'] = max(self.stat['u'], int(abs(u).max()))
            s = self.limit(rnd(y[:18] + (self.prev[sb] << 18), 17), -(2**25 - 1), 2**25 - 1, 'hyb')
            self.prev[sb] = rnd(y[18:], 18)
            if sb % 2: s[1::2] *= -1
            h[:, sb] = s
        assert self.stat['u'] < 2**26 and abs(self.prev).max() < 2**25
        out = []
        for q in range(18):
            d = self.limit(rnd(self.N32 @ h[q], 19), -(2**23 - 1), 2**23 - 1, 'vec')
            self.vec = [d] + self.vec[:15]
            acc = np.zeros(32, np.int64)
            for i in range(16):
                e = self.vec[i]
                if i % 2 == 0: v = np.concatenate([e[16:], [0], -e[31:16:-1]])
                else: v = np.concatenate([-e[16:0:-1], -e[:16]])
                acc += v * D[32*i:32*i + 32]
            out.append(self.limit(rnd(acc, 12), -2**23, 2**23 - 1, 'pcm'))
        return np.concatenate(out)
