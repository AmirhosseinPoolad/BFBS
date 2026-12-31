#!/usr/bin/env python3
"""Writes images.hex for tb_jpegls_codec: images and the JPEG-LS files expected for them.

encode() follows the procedures of ITU-T T.87 with unlimited integers, one line at a time, runs counted ahead. decode() is written from the decoding
side and must give every image back. The 4 x 4 example of annex H.3 must come out as printed there.

images.hex, one 20-bit word per line: {4'd1, 16'width}, {4'd2, 16'height}, {4'd3, 8'0, 8'pixel} ..., {4'd4, 7'0, last, 8'byte} ..., at the end
{4'd15, 16'number of images}. {4'd5, 16'n} repeats the pixel before it n times."""
from pathlib import Path
import random

J = [0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 9, 10, 11, 12, 13, 14, 15]
seen = {}


def note(what, value=None):
    seen[what] = seen.get(what, 0) + 1 if value is None else max(seen.get(what, value), value)


def quant(d):
    a = abs(d)
    q = 0 if a == 0 else 1 if a < 3 else 2 if a < 7 else 3 if a < 21 else 4
    return q if d > 0 else -q


def median(a, b, c):
    return sorted((a, b, a + b - c))[1]


def reduce(e):                                          # to -128 .. 127
    return (e + 128) % 256 - 128


class Contexts:
    """statistics of the 365 regular contexts and the two for run interruptions, used by both directions"""
    LOWEST, HIGHEST = -128, 127                         # limits of the correction C

    def __init__(self):
        self.A, self.B, self.C, self.N = [4] * 367, [0] * 365, [0] * 365, [1] * 367
        self.neg = [0, 0]
        self.run = 0                                    # RUNindex

    def k(self, q):
        a = self.A[q] + (self.N[q] // 2 if q == 366 else 0)
        k = 0
        while self.N[q] << k < a: k += 1
        note("k", k)
        return k

    def regular(self, q, e):
        self.B[q] += e
        self.A[q] += abs(e)
        if self.N[q] == 64:
            self.A[q], self.B[q], self.N[q] = self.A[q] // 2, self.B[q] // 2, 32
            note("regular halved")
        self.N[q] += 1
        n = self.N[q]
        if self.B[q] <= -n:
            self.B[q] = max(self.B[q] + n, 1 - n)
            if self.C[q] == -128: note("C at -128")
            self.C[q] = max(self.C[q] - 1, self.LOWEST)
        elif self.B[q] > 0:
            self.B[q] = min(self.B[q] - n, 0)
            if self.C[q] == 127: note("C at 127")
            self.C[q] = min(self.C[q] + 1, self.HIGHEST)
        note("A", self.A[q])

    def interruption(self, t, e, m):
        self.neg[t] += e < 0
        self.A[365 + t] += (m + 1 - t) // 2
        if self.N[365 + t] == 64:
            self.A[365 + t], self.N[365 + t], self.neg[t] = self.A[365 + t] // 2, 32, self.neg[t] // 2
            note(f"interruption {t} halved")
        self.N[365 + t] += 1
        note("A of interruptions", self.A[365 + t])


def neighbours(rows, y, x, W):
    """a left, b above, c above left, d above right; rows holds the lines so far"""
    up = rows[y - 1] if y else [0] * W
    left = lambda r: (rows[r - 1][0] if r else 0) if r >= 0 else 0      # what stands left of the first pixel of line r
    a = rows[y][x - 1] if x else left(y)
    c = up[x - 1] if x else left(y - 1)
    return a, up[x], c, up[x + 1] if x + 1 < W else up[x]


def context(a, b, c, d):
    q = 81 * quant(d - b) + 9 * quant(b - c) + quant(c - a)
    return abs(q), -1 if q < 0 else 1


def encode(img):
    H, W = len(img), len(img[0])
    st, bits = Contexts(), []

    def put(v, n):
        bits.extend((v >> i) & 1 for i in reversed(range(n)))

    def golomb(m, k, limit):
        if m >> k < limit - 9:
            put(1, (m >> k) + 1)
            put(m & (1 << k) - 1, k)
            note("longest prefix", m >> k)
        else:
            put(1, limit - 8)
            put(m - 1, 8)
            note("escape" if limit == 32 else "escape in a run")

    for y in range(H):
        x = 0
        while x < W:
            a, b, c, d = neighbours(img, y, x, W)
            q, sign = context(a, b, c, d)
            if q:
                px = min(255, max(0, median(a, b, c) + sign * st.C[q]))
                e = reduce(sign * (img[y][x] - px))
                k = st.k(q)
                if k == 0 and 2 * st.B[q] <= -st.N[q]: m = 2 * e + 1 if e >= 0 else -2 * (e + 1)
                else: m = 2 * e if e >= 0 else -2 * e - 1
                golomb(m, k, 32)
                st.regular(q, e)
                x += 1
                continue
            n = 0
            while x < W and img[y][x] == a: n, x = n + 1, x + 1
            while n >= 1 << J[st.run]:
                put(1, 1)
                n -= 1 << J[st.run]
                note("RUNindex", st.run)
                st.run = min(31, st.run + 1)
            if x == W:
                if n: put(1, 1)
                note("run to the end, rest" if n else "run to the end, no rest")
                continue
            j = J[st.run]
            note("RUNindex at an interruption", st.run)
            put(n, j + 1)
            b = neighbours(img, y, x, W)[1]
            t = int(a == b)
            e = reduce((img[y][x] - b) * (-1 if a > b else 1))
            k, N = st.k(365 + t), st.N[365 + t]
            half = 2 * st.neg[t] >= N
            m = 2 * abs(e) - t - int((e > 0 and k == 0 and not half) or (e < 0 and (half or k != 0)))
            note("mapped value", m)
            if k == 0 and e: note(f"k 0, interruption {t}, {'+' if e > 0 else '-'}, {'half' if half else 'less'}")
            golomb(m, k, 31 - j)
            st.interruption(t, e, m)
            st.run = max(0, st.run - 1)
            x += 1
    # bytes; after ff a byte takes seven bits
    out, i = [], 0
    while i < len(bits) or (out and out[-1] == 255):
        n = 7 if out and out[-1] == 255 else 8
        if i >= len(bits): note("file data ends with ff")
        if n == 7: note("bit stuffed")
        part = (bits[i:i + n] + [0] * n)[:n]
        out.append(int("".join(map(str, part)), 2))
        i += n
    head = [0xff, 0xd8, 0xff, 0xf7, 0, 11, 8, H >> 8, H & 255, W >> 8, W & 255, 1, 1, 0x11, 0, 0xff, 0xda, 0, 8, 1, 1, 0, 0, 0, 0]
    return head + out + [0xff, 0xd9]


def decode(data):
    H, W = data[7] << 8 | data[8], data[9] << 8 | data[10]
    body, stream = data[25:-2], []
    for i, v in enumerate(body):
        n = 7 if i and body[i - 1] == 255 else 8
        assert v < 1 << n
        stream += [v >> s & 1 for s in reversed(range(n))]
    at, st, rows = 0, Contexts(), []

    def take(n):
        nonlocal at
        v = 0
        for _ in range(n): v, at = 2 * v + stream[at], at + 1
        return v

    def golomb(k, limit):
        z = 0
        while not take(1): z += 1
        return take(8) + 1 if z == limit - 9 else z << k | take(k)

    for y in range(H):
        rows.append(row := [])
        while len(row) < W:
            a, b, c, d = neighbours(rows, y, len(row), W)
            q, sign = context(a, b, c, d)
            if q:
                k = st.k(q)
                m = golomb(k, 32)
                e = -(m + 1) // 2 if m & 1 else m // 2
                if k == 0 and 2 * st.B[q] <= -st.N[q]: e = -e - 1
                px = min(255, max(0, median(a, b, c) + sign * st.C[q]))
                st.regular(q, e)
                row.append((px + sign * e) % 256)
                continue
            while len(row) < W and take(1):             # a whole segment, or less at the end of the line
                n = min(1 << J[st.run], W - len(row))
                row += [a] * n
                if n == 1 << J[st.run]: st.run = min(31, st.run + 1)
            if len(row) == W: continue
            j = J[st.run]
            row += [a] * take(j)
            b = neighbours(rows, y, len(row), W)[1]
            t = int(a == b)
            k = st.k(365 + t)
            m = golomb(k, 31 - j)
            mag = (m + t + 1) // 2
            half = 2 * st.neg[t] >= st.N[365 + t]
            odd = (m + t) & 1
            e = 0 if mag == 0 else -mag if (odd if (k or half) else not odd) else mag
            st.interruption(t, e, m)
            st.run = max(0, st.run - 1)
            row.append((b + (-e if a > b else e)) % 256)
    assert not any(stream[at:]) and len(stream) - at < 16
    return rows


H3 = [[0, 0, 90, 74], [68, 50, 43, 205], [64, 145, 145, 145], [100, 145, 145, 145]]
H3_DATA = bytes.fromhex("c000006c80208e01c0000057400000 6ee6000001bc18000005d800009160".replace(" ", ""))


# ------------------------------------------------------------------ images
rng = random.Random(4)


def natural(W, H, noise):
    im = [[0] * W for _ in range(H)]
    for y in range(H):
        for x in range(W):
            v = 90 + (x * 3 + y * 2) // 5 + (70 if (x - W * 0.6)**2 + (y - H * 0.4)**2 < (H * 0.3)**2 else 0) + rng.gauss(0, noise)
            im[y][x] = min(255, max(0, int(v))) if y < H * 0.8 else 40 + 160 * (x // 7 % 2)
    return im


def dots(W, H, ground, dot, p):
    return [[dot() if rng.random() < p else ground for _ in range(W)] for _ in range(H)]


def steered(W, H, error, rng=rng):
    """every regular pixel gets the prediction error error(context number); every pixel that could start a run breaks it at once"""
    im, st = [], Contexts()
    for y in range(H):
        im.append(row := [])
        for x in range(W):
            a, b, c, d = neighbours(im, y, x, W)
            q, sign = context(a, b, c, d)
            if q:
                e = error(q)
                px = min(255, max(0, median(a, b, c) + sign * st.C[q]))
                row.append((px + sign * e) % 256)
                st.regular(q, e)
            else: row.append(rng.choice([v for v in range(256) if v != a]))
    return im


def wide(W):                                            # long runs, then ends at chosen places, with ordinary and with largest errors
    im = [[77] * W for _ in range(3)]
    for at, v in ((W - 1, 78), (W - 2, 205), (0, 77), (W - 1, 205), (4000, 76), (3, 9), (2047, 200), (2048, 77)):
        row = [im[-1][0]] * W
        row[at] = v
        im.append(row)
    return im + [[im[-1][0]] * W] * 2


def page(W):                                            # blank lines, so a run segment fills a whole line of 4096; the run after it is broken off
    return wide(W) + [[77] * 1000 + [78] + [77] * (W - 1001)]


def stripes(W, H):                                      # runs that end without an error, then one with the largest
    im = [[20 if x % 8 == 7 else 10 for x in range(W)] for _ in range(H)]
    im[-1][W - 1] = 148
    return im


def broken(W, H):                                       # runs broken by errors of -1, 0, 1, so k stays 0; mostly positive and mostly negative in turn
    im = []
    for y in range(H):
        im.append(row := [])
        for x in range(W):
            a, b, c, d = neighbours(im, y, x, W)
            s = 1 if a <= b else -1                     # the sign the error is coded with
            more = 0.85 if (y // 12) % 2 == 0 else 0.15
            if y >= H // 2:                             # runs that end at an edge: a differs from b
                level = 110 if x // 6 % 2 else 130
                v = level if x % 6 or not x or y == H // 2 else b + s * rng.choice((0, 1, 1, 1)) * (1 if rng.random() < more else -1)
                row.append(min(level + 5, max(level - 5, v)))
                continue
            if context(a, b, c, d)[0]: v = rng.choice((a, a, b))
            elif rng.random() < 0.6: v = a
            else: v = b + s * rng.choice((0, 1 if rng.random() < more else -1))
            row.append(min(140, max(100, v)))
    return im


def ends_with_ff():                                     # the last code bit completes a byte ff, so a byte of padding follows
    what = "file data ends with ff"
    before = seen.get(what, 0)
    while seen.get(what, 0) == before:
        im = [[rng.randrange(256) for _ in range(3)] for _ in range(2)]
        encode(im)
    return im


def tall(H):                                            # one column
    return [[50 if y < 60000 else rng.randrange(256) if y % 97 == 0 else 51] for y in range(H)]


def depends_on_limits(images):                          # some file must change if C stops one short of either limit
    for name, value in (("LOWEST", -127), ("HIGHEST", 126)):
        true, files = getattr(Contexts, name), [encode(im) for im in images]
        setattr(Contexts, name, value)
        changed = [n for n, im in enumerate(images) if encode(im) != files[n]]
        setattr(Contexts, name, true)
        print(f"files that change with {name} = {value}: {changed}")
        assert changed, name


def main():
    f = encode(H3)
    assert bytes(f[25:-2]) == H3_DATA
    images = [H3, natural(64, 48, 2), [[9]], [[0]], [[255, 0]], [[3], [3], [200]], natural(1, 40, 5), natural(50, 1, 3), dots(2, 30, 7, lambda: 8, 0.4),
              [[rng.randrange(256) for _ in range(48)] for _ in range(30)], [[0] * 33] * 9, dots(128, 40, 200, lambda: rng.randrange(150, 200), 0.05),
              dots(128, 40, 30, lambda: rng.randrange(31, 90), 0.05), dots(90, 30, 100, lambda: 228, 0.1), steered(64, 40, lambda q: -128),
              steered(64, 40, lambda q: 127), stripes(48, 9),
              steered(70, 50, lambda q: 3 + q % 5 if q % 2 else -3 - q % 5), steered(40, 40, lambda q: rng.choice([-1, 0])), wide(4096), page(4096), tall(65535), broken(64, 144),
              steered(64, 40, lambda q: -33, random.Random(33)),
              [[0] * 40] * 12, ends_with_ff(), natural(9, 7, 6), natural(12, 6, 3)]      # the last four have special uses in the bench
    lines = []
    for n, im in enumerate(images):
        data = encode(im)
        assert decode(data) == im
        H, W = len(im), len(im[0])
        lines += [1 << 16 | W, 2 << 16 | H]
        flat, i = [v for r in im for v in r], 0
        while i < len(flat):
            j = i
            while j < len(flat) and flat[j] == flat[i] and j - i < 60000: j += 1
            lines += [3 << 16 | flat[i]] + ([5 << 16 | j - i - 1] if j - i > 1 else [])
            i = j
        lines += [4 << 16 | (k == len(data) - 1) << 8 | v for k, v in enumerate(data)]
        print(f"image {n}: {W} x {H}, {len(data)} bytes")
    lines.append(15 << 16 | len(images))
    counts = dict(seen)
    depends_on_limits([im for im in images if len(im) < 1000])
    seen.clear()
    seen.update(counts)
    Path(__file__).with_name("images.hex").write_text("".join(f"{v:05x}\n" for v in lines))
    for k in sorted(seen): print(f"  {k}: {seen[k]}")
    for k in ("C at -128", "C at 127", "regular halved", "interruption 0 halved", "interruption 1 halved", "escape", "escape in a run", "bit stuffed",
              "file data ends with ff", "run to the end, rest", "run to the end, no rest"): assert k in seen, k
    for t in "01":
        for sign in "+-":
            for half in ("half", "less"): assert seen.get(f"k 0, interruption {t}, {sign}, {half}", 0) >= 10, (t, sign, half)
    assert seen["k"] == 7 and seen["RUNindex"] == 28 and seen["RUNindex at an interruption"] == 29 and seen["mapped value"] == 256 and seen["A"] > 8000, seen


if __name__ == "__main__": main()
