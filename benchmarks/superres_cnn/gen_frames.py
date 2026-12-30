#!/usr/bin/env python3
"""Writes coefs_<c>.hex and frames_<c>.hex for tb_superres_cnn, c = f (default size) and s (D 3, S 2, M 2, MAXW 40),
coefs_w.hex and frames_w.hex: one image of 1920 x 8 for D 2, S 2, M 1 with row memories of the default width, and frames_b.hex: one image
of 32 x 16 for network 0 of coefs_f.hex, played with a blocked output.

The expected images come from a model that works on whole images with 64-bit integers: padded arrays, sums over shifted copies, and
the transposed convolution as an image with every pixel spread over 9 x 9 places. It has no window, stream or latency in it.
Two networks are checked for what they do: one that must equal a plain interpolation, and one with fixed feature filters and a
last layer fitted by least squares, which must come closer to the original of a test image than bicubic interpolation.

coefs: 32-bit words in the order of the coefficient port, one set after the other.
frames: 56-bit words. Frame head {8'h01, 8'set, 8'0, 16'width, 16'height}, then one {8'h00, 8'0, 8'pixel, 32'expected} per pixel, at the
end {8'hff, 48'number of words before}."""
from pathlib import Path
import numpy as np

HERE = Path(__file__).parent


def sat16(x): return np.clip(x, -32768, 32767)


class Net:
    def __init__(self, D, S, M):
        z = lambda *s: np.zeros(s, np.int64)
        self.D, self.S, self.M = D, S, M
        dims = [(D, 1, 5), (S, D, 1)] + [(S, S, 3)] * M + [(D, S, 1)]
        self.layers = [dict(w=z(o, i, k, k), b=z(o), s=z(o), sh=0) for o, i, k in dims]
        self.up = dict(w=z(D, 9, 9), b=0, sh=0)

    def words(self):
        out = []
        for l in self.layers: out += [*l["w"].ravel(), *l["b"], *l["s"], l["sh"]]
        return [int(x) & 0xffffffff for x in out + [*self.up["w"].ravel(), self.up["b"], self.up["sh"]]]

    @staticmethod
    def conv(x, w):
        o, i, k, _ = w.shape
        p, (H, W) = k // 2, x.shape[1:]
        pad = np.pad(x, ((0, 0), (p, p), (p, p)))
        y = np.zeros((o, H, W), np.int64)
        for r in range(k):
            for c in range(k):
                y += np.einsum("oi,ihw->ohw", w[:, :, r, c], pad[:, r:r + H, c:c + W])
        return y

    def features(self, img, stat=None):
        x = img[None].astype(np.int64)
        for n, l in enumerate(self.layers):
            t = self.conv(x, l["w"]) + l["b"][:, None, None]
            if stat is not None: stat.append((t.min(), t.max()))
            t = sat16((t + ((1 << l["sh"]) >> 1)) >> l["sh"])
            x = np.where(t < 0, sat16((t * l["s"][:, None, None] + 16384) >> 15), t)
        return x

    def spread(self, x):
        H, W = x.shape[1:]
        y = np.zeros((2 * H + 9, 2 * W + 9), np.int64)      # origin at (4, 4)
        for r in range(9):
            for c in range(9):
                y[r:r + 2 * H:2, c:c + 2 * W:2] += np.einsum("i,ihw->hw", self.up["w"][:, r, c], x)
        return y[4:4 + 2 * H, 4:4 + 2 * W]

    def run(self, img, stat=None):
        t = self.spread(self.features(img, stat)) + self.up["b"]
        if stat is not None: stat.append((t.min(), t.max()))
        return np.clip((t + ((1 << self.up["sh"]) >> 1)) >> self.up["sh"], 0, 255)


def random_net(rng, D, S, M, scale=1.0):                    # every coefficient different, results of ordinary size
    n = Net(D, S, M)
    for l in n.layers:
        fan = l["w"][0].size
        l["w"] = rng.integers(-32768, 32768, l["w"].shape)
        l["sh"] = int(round(15 + np.log2(fan) / 2 - (6 if l is n.layers[0] else 0) - scale))
        l["b"] = rng.integers(-2**27, 2**27, l["b"].shape) >> (6 if l is n.layers[0] else 0)
        l["s"] = rng.integers(-32768, 32768, l["s"].shape)
    n.up = dict(w=rng.integers(-32768, 32768, (D, 9, 9)), b=int(rng.integers(2**30, 2**31)), sh=0)
    n.up["sh"] = int(round(15 + np.log2(20 * D) / 2 + 14 - 8))
    return n


def extreme_net(rng, D, S, M, target, bias, sign=1):
    """The widest sums of one layer. The layers before it send +-32767 in every channel, its weights have the largest magnitude and the
    signs that make all terms alike (even outputs positive, odd ones negative), the layers behind it pass the result on. The last layer
    shows channels 0 to 3 in the four pixels of a block, or is the target itself."""
    n = Net(D, S, M)
    g = np.array([1])                                       # signs of the channels of the image and of each layer
    for t, l in enumerate(n.layers):
        o, i, k, _ = l["w"].shape
        l["s"][:] = 32767
        if t == target:
            s = np.where(np.arange(o) % 2 == 0, 1, -1)
            l["w"][:] = np.where(s[:, None] * g[None, :] > 0, 32767, -32768)[:, :, None, None]
            l["b"][:] = np.where(s > 0, 2**31 - 1, -2**31) if bias else 0
            top = i * k * k * 32768 * (255 if t == 0 else 32768) + (2**31 if bias else 0)
            l["sh"] = max(0, int(np.ceil(np.log2(top))) - 15)
        else:
            s = rng.choice([1, -1], o) if t < target else np.ones(o, int)
            c = np.arange(o) % i
            l["w"][np.arange(o), c, k // 2, k // 2] = s * (32767 if t < target else 16384)
            l["sh"] = 7 if t == 0 and t < target else 14
            s = s * g[c]
        g = s
    if target == len(n.layers):
        n.up["w"][:] = np.where(sign * g > 0, 32767, -32768)[:, None, None]
        n.up["b"], n.up["sh"] = (2**31 - 1 if sign > 0 else -2**31), 31
    else:
        for p, (r, c) in enumerate(((4, 4), (4, 5), (5, 4), (5, 5))): n.up["w"][p % min(D, S), r, c] = 16384
        n.up["b"], n.up["sh"] = 128 << 21, 21
    return n


def small_net(D, S, M):                                     # shift 0 everywhere, slope 1/2: odd negative numbers are halved with a tie
    n = Net(D, S, M)
    g = np.array([1])
    for l in n.layers:
        o, i, k, _ = l["w"].shape
        s, c = np.where(np.arange(o) % 2 == 0, 1, -1), np.arange(o) % i
        l["w"][np.arange(o), c, k // 2, k // 2] = s
        l["b"][:], l["s"][:] = np.arange(o), 1 << 14
    for p, (r, c) in enumerate(((4, 4), (4, 5), (5, 4), (5, 5))): n.up["w"][p % min(D, S), r, c] = 1
    n.up["b"] = 120
    return n


def shift31_net(D, S, M, target, sign):                     # as extreme_net, but shift 31, with results of -3 to 2 made visible behind it
    n = extreme_net(np.random.default_rng(target), D, S, M, target, 1)
    if sign < 0: n.layers[target]["w"] = -1 - n.layers[target]["w"]
    if sign < 0: n.layers[target]["b"] = -1 - n.layers[target]["b"]
    n.layers[target]["sh"] = 31
    if target + 1 < len(n.layers): n.layers[target + 1]["sh"] = 2
    else: n.up["b"], n.up["sh"] = 128 << 9, 9
    return n


def negative_slope_net(D, S, M):                            # every rectifier multiplies -2^15 by -2^15 or by -2^15 + 1
    n = Net(D, S, M)
    for l in n.layers:
        o, i, k, _ = l["w"].shape
        l["w"][np.arange(o), np.arange(o) % i, k // 2, k // 2] = -32768
        l["s"][:] = -32768 + np.arange(o) % 2
    for p, (r, c) in enumerate(((4, 4), (4, 5), (5, 4), (5, 5))): n.up["w"][p % min(D, S), r, c] = 1
    n.up["b"] = 100 - 32767
    return n


def interpolation_net(D, S, M):                             # the pixel passes in channel 0; the kernel is the tent of bilinear upsampling
    n = Net(D, S, M)
    for l in n.layers:
        k = l["w"].shape[2]
        l["w"][0, 0, k // 2, k // 2], l["sh"] = 1 << 14, 14
    n.layers[0]["sh"] = 14 - 6                              # pixels times 64
    tent = np.array([0, 0, 0, 1, 2, 1, 0, 0, 0])
    n.up["w"][0] = np.outer(tent, tent) * 256
    n.up["sh"] = 6 + 2 + 8
    return n


def test_image(H, W, rng):                                  # sharp and soft edges, gratings, noise; made at twice the size, then averaged
    y, x = np.mgrid[0:2 * H, 0:2 * W]
    im = 110 + 50 * np.sin(x / 7.0 + y / 11.0) + 25 * np.cos((x * x + y * y) / (9.0 * W))
    im += 60 * ((x - W)**2 + (y - H)**2 < (min(H, W) * 0.6)**2) - 45 * ((x + 2 * y) % 37 < 9)
    im = np.clip(im + rng.normal(0, 1, im.shape), 0, 255)
    lo = im.reshape(H, 2, W, 2).mean((1, 3))
    return np.rint(lo).astype(np.int64), im


def bicubic(lo):
    H, W = lo.shape
    def kernel(t, a=-0.5):
        t = abs(t)
        return np.where(t <= 1, (a + 2) * t**3 - (a + 3) * t**2 + 1, np.where(t < 2, a * (t**3 - 5 * t**2 + 8 * t - 4), 0))
    def axis(n):
        A = np.zeros((2 * n, n))
        for o in range(2 * n):
            p = (o + 0.5) / 2 - 0.5
            for i in range(int(np.floor(p)) - 1, int(np.floor(p)) + 3): A[o, min(max(i, 0), n - 1)] += kernel(p - i)
        return A
    return axis(H) @ lo @ axis(W).T


def fitted_net(rng, D, S, M):
    n = Net(D, S, M)
    g = lambda s: np.exp(-(np.arange(-2, 3)**2) / (2 * s * s))
    filters = [np.eye(1, 25, 12).reshape(5, 5)]
    for th in np.arange(5) * np.pi / 5:                     # edges in five directions, a blob, second derivatives
        yy, xx = np.mgrid[-2:3, -2:3]
        filters.append((xx * np.cos(th) + yy * np.sin(th)) * np.outer(g(1), g(1)))
    filters.append(np.outer(g(0.8), g(0.8)))
    for th in np.arange(5) * np.pi / 5:
        u = xx * np.cos(th) + yy * np.sin(th)
        filters.append((u * u - 1) * np.outer(g(1), g(1)))
    l = n.layers[0]
    for o in range(D): l["w"][o, 0] = np.rint(filters[o % 12] / abs(filters[o % 12]).sum() * 8192)
    l["sh"], l["s"][:] = 13 - 6, 8192
    for l in n.layers[1:]:
        o, i, k, _ = l["w"].shape
        q, _ = np.linalg.qr(rng.normal(size=(max(o, i), max(o, i))))
        l["w"][:, :, k // 2, k // 2] = np.rint(q[:o, :i] * 16384)
        if k == 3: l["w"] += rng.integers(-1500, 1500, l["w"].shape)
        l["w"][0, :], l["w"][0, 0, k // 2, k // 2] = 0, 16384       # channel 0 stays the pixel
        l["b"][1:] = rng.integers(-2**24, 2**24, o - 1)
        l["sh"], l["s"][:] = 14, rng.integers(4000, 12000, o)
    lo, hi = test_image(60, 80, rng)
    x = n.features(lo)
    H, W = lo.shape
    pad = np.pad(x, ((0, 0), (2, 2), (2, 2))).astype(float)
    F, scale = [], 2.0**-6
    off = 0
    for a in range(2):
        for b in range(2):
            cols, place = [], []
            for i in range(D):
                for r in range(-2 + a, 3):
                    for c in range(-2 + b, 3):
                        cols.append(pad[i, 2 + r:2 + r + H, 2 + c:2 + c + W].ravel() * scale)
                        place.append((i, 4 + a - 2 * r, 4 + b - 2 * c))
            A, t = np.array(cols).T, hi[a::2, b::2].ravel()
            sol = np.linalg.solve(A.T @ A + 400 * np.eye(A.shape[1]), A.T @ t)
            for (i, r, c), v in zip(place, sol): n.up["w"][i, r, c] = round(v * 2**14)
    assert abs(n.up["w"]).max() < 32768
    n.up["sh"] = 14 + 6
    lo, hi = test_image(48, 64, np.random.default_rng(99))          # another image
    psnr = lambda im: 10 * np.log10(255**2 / np.mean((np.clip(im, 0, 255) - hi)[8:-8, 8:-8]**2))
    return n, psnr(n.run(lo)), psnr(bicubic(lo))


def build(name, D, S, M, wide):
    rng = np.random.default_rng(11)
    nets, frames = [], []                                   # frames: (set, image)
    noise = lambda h, w: rng.integers(0, 256, (h, w))
    nets.append(random_net(rng, D, S, M))
    frames += [(0, noise(8, 8)), (0, noise(9, 13)), (0, noise(12, 8))]
    if not wide: frames.append((0, noise(20, 40)))          # full width, long enough to fill the output memory
    nets.append(interpolation_net(D, S, M))
    img = noise(11, 17)
    frames.append((1, img))
    big = np.pad(img, 1)
    want = np.zeros((22, 34), np.int64)
    for r in range(22):
        for c in range(34):
            i, j = r // 2 + 1, c // 2 + 1
            want[r, c] = (big[i, j] + big[i + r % 2, j] + big[i, j + c % 2] + big[i + r % 2, j + c % 2] + 2) // 4
    assert (nets[1].run(img) == want).all()
    if name == "f":
        net, ours, cubic = fitted_net(rng, D, S, M)
        print("fitted network %.2f dB, bicubic %.2f dB" % (ours, cubic))
        assert ours > cubic + 0.5
        nets.append(net)
        frames.append((2, test_image(24, 32, np.random.default_rng(5))[0]))
    nets.append(random_net(rng, D, S, M, 2.5))              # larger results: many limited
    frames += [(len(nets) - 1, noise(10, 10)), (len(nets) - 1, np.full((8, 9), 255))]
    seen = [[0, 0] for _ in range(M + 4)]
    last = M + 3
    for target, bias, sign in [(0, 0, 1)] + [(t, 1, 1) for t in range(last)] + [(last, 1, 1), (last, 1, -1)]:
        nets.append(extreme_net(rng, D, S, M, target, bias, sign))
        img = np.full((8, 8), 255)
        frames.append((len(nets) - 1, img))
    nets.append(small_net(D, S, M))
    frames.append((len(nets) - 1, noise(8, 11) // 2))
    for target in ([last - 1] if wide else range(last)):
        for sign in (1, -1):
            nets.append(shift31_net(D, S, M, target, sign))
            frames.append((len(nets) - 1, np.full((8, 8), 255)))
    nets.append(negative_slope_net(D, S, M))
    frames.append((len(nets) - 1, np.maximum(noise(8, 8), 1)))
    frames += [(0, noise(24, 32)), (0, noise(8, wide))] if wide else [(0, noise(2047, 8))]     # the greatest height
    frames.append((0, noise(8, 8)))                         # the last one is used in the reset sweep: set 0
    out = []
    for k, im in frames:
        H, W = im.shape
        stat = []
        y = nets[k].run(im, stat)
        for i, (lo, hi) in enumerate(stat): seen[i] = [min(seen[i][0], lo), max(seen[i][1], hi)]
        out.append(1 << 48 | k << 40 | W << 16 | H)
        for r in range(H):
            for c in range(W):
                b = y[2 * r:2 * r + 2, 2 * c:2 * c + 2].ravel()
                out.append(int(im[r, c]) << 32 | int(b[3]) << 24 | int(b[2]) << 16 | int(b[1]) << 8 | int(b[0]))
        print(name, "set", k, "%d x %d" % (W, H), "output mean %.1f, at 0 %d, at 255 %d" % (y.mean(), (y == 0).sum(), (y == 255).sum()))
    out.append(0xff << 48 | len(out))
    (HERE / f"frames_{name}.hex").write_text("".join(f"{x:014x}\n" for x in out))
    words = [w for n in nets for w in n.words()]
    (HERE / f"coefs_{name}.hex").write_text("".join(f"{x:08x}\n" for x in words))
    print(name, len(nets), "sets of", len(nets[0].words()), "words,", len(frames), "frames,", len(out) - 1, "words; largest sums, log2:",
          [tuple(round(float(np.log2(max(1, abs(int(v))))), 2) for v in s) for s in seen])

    return nets

def one_frame(name, net, im):                               # a file with one image, set 0
    H, W = im.shape
    y = net.run(im)
    out = [1 << 48 | W << 16 | H]
    for r in range(H):
        for c in range(W):
            b = y[2 * r:2 * r + 2, 2 * c:2 * c + 2].ravel()
            out.append(int(im[r, c]) << 32 | int(b[3]) << 24 | int(b[2]) << 16 | int(b[1]) << 8 | int(b[0]))
    print(name, "%d x %d" % (W, H), "output mean %.1f, at 0 %d, at 255 %d" % (y.mean(), (y == 0).sum(), (y == 255).sum()))
    (HERE / f"frames_{name}.hex").write_text("".join(f"{x:014x}\n" for x in out + [0xff << 48 | len(out)]))


nets = build("f", 12, 8, 1, 1920)
one_frame("b", nets[0], np.random.default_rng(13).integers(0, 256, (16, 32)))
build("s", 3, 2, 2, 0)
net = random_net(np.random.default_rng(28), 2, 2, 1)       # a seed without limited pixels in this image
(HERE / "coefs_w.hex").write_text("".join(f"{x:08x}\n" for x in net.words()))
rng = np.random.default_rng(12)
im = np.full((8, 1920), 100)                            # noise at both ends and around every power of two from 64 on; the rest is quick to simulate
for x in (0, 64, 128, 256, 512, 1024, 1536, 1792, 1912): im[:, max(x - 8, 0):x + 8] = rng.integers(0, 256, im[:, max(x - 8, 0):x + 8].shape)
one_frame("w", net, im)
