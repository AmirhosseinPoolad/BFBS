#!/usr/bin/env python3
"""Reference pictures for tb_image_warp: warp_src.hex, warp_cfg.hex, warp_exp.hex.

Lens and geometry are given in physical units (focal length, rotation, distortion coefficients), converted to register values and
evaluated twice: in exact integer arithmetic as the header of image_warp.sv defines it, and in floating point without any
rounding. The source positions of the two must agree to a small part of a pixel, the colours to a few steps.
"""
import math
import random

SW, SH, OW, OH = 48, 36, 40, 30


def rnd(v, s):                      # v / 2**s, half up
    return (2 * v + (1 << s)) // (1 << (s + 1))


def sat(v, bits):
    return max(-(1 << (bits - 1)), min((1 << (bits - 1)) - 1, v))


def fix(v, frac, bits, signed=True):
    r = math.floor(v * (1 << frac) + 0.5)
    lo, hi = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if signed else (0, (1 << bits) - 1)
    assert lo <= r <= hi, (v, frac, bits)
    return r


def position(c, u, v):
    a = c["a"]
    x = sat(rnd(a[2] + u * a[0] + v * a[1], 6), 25)
    y = sat(rnd(a[5] + u * a[3] + v * a[4], 6), 25)
    xx, yy, xy = rnd(x * x, 25), rnd(y * y, 25), rnd(x * y, 25)
    r2 = xx + yy
    f = c["k"][2]
    for k in (c["k"][1], c["k"][0], 1 << 20):
        f = sat(rnd(r2 * f, 19) + k, 27)
    p1, p2 = c["p"]
    xd = sat(rnd(x * f + 8 * (2 * p1 * xy + p2 * (r2 + 2 * xx)), 21), 27)
    yd = sat(rnd(y * f + 8 * (p1 * (r2 + 2 * yy) + 2 * p2 * xy), 21), 27)
    return rnd(c["fx"] * xd + (c["cx"] << 21), 25), rnd(c["fy"] * yd + (c["cy"] << 21), 25)


def position_float(g, u, v):
    x = g["m"][0] * u + g["m"][1] * v + g["m"][2]
    y = g["m"][3] * u + g["m"][4] * v + g["m"][5]
    r2 = x * x + y * y
    k1, k2, k3 = g["k"]
    p1, p2 = g["p"]
    f = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    return (g["f"][0] * (x * f + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)) + g["c"][0],
            g["f"][1] * (y * f + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y) + g["c"][1])


def tap(src, x, y, clamp, border):
    if not clamp and not (0 <= x < SW and 0 <= y < SH):
        return border
    return src[min(max(y, 0), SH - 1)][min(max(x, 0), SW - 1)]


def blend(src, x0, y0, fx, fy, one, clamp, border):
    t = [[tap(src, x0 + i, y0 + j, clamp, border) for i in (0, 1)] for j in (0, 1)]
    w = [[(one - fx) * (one - fy), fx * (one - fy)], [(one - fx) * fy, fx * fy]]
    return [sum(w[j][i] * t[j][i][c] for i in (0, 1) for j in (0, 1)) for c in range(3)]


def camera(angle, zoom, f, c, k=(0, 0, 0), p=(0, 0), clamp=0, border=(0, 0, 0)):
    """Output pixel -> normalised ray: rotated by angle, scaled by 1/(f*zoom) about the centre of the output picture."""
    ca, sa = math.cos(angle) / (f[0] * zoom), math.sin(angle) / (f[1] * zoom)
    ou, ov = (OW - 1) / 2, (OH - 1) / 2
    return dict(m=(ca, -sa, -ca * ou + sa * ov, sa, ca, -sa * ou - ca * ov), f=f, c=c, k=k, p=p, clamp=clamp, border=border)


def main():
    rng = random.Random(94)
    # smooth picture with some noise: neighbours differ, and a wrong pixel shows
    src = [[tuple(int(127.5 + 90 * math.sin(x / (3 + c) + y / 5 + c) + rng.randint(-37, 37)) for c in range(3))
            for x in range(SW)] for y in range(SH)]
    mid = ((SW - 1) / 2, (SH - 1) / 2)
    cases = [
        camera(0, 1, (40, 40), (17.5 + 2, 14.5 + 3)),                                            # shifted copy
        camera(math.radians(30), 1.3, (40, 40), mid, border=(10, 200, 90)),                      # rotation and zoom
        camera(0, 0.8, (30, 31.5), (mid[0] + 1.3, mid[1] - 0.7), (-0.28, 0.07, -0.006), (0.004, -0.003), border=(255, 0, 128)),
        camera(math.radians(-100), 0.6, (28, 27), mid, (0.12, -0.02, 0.001), (-0.01, 0.006), clamp=1),
    ]
    cfg, exp = [], []
    worst = 0
    for g in cases:
        c = dict(a=[fix(m, 28, 32) for m in g["m"]], k=[fix(k, 20, 24) for k in g["k"]], p=[fix(p, 20, 24) for p in g["p"]],
                 fx=fix(g["f"][0], 12, 24, False), fy=fix(g["f"][1], 12, 24, False), cx=fix(g["c"][0], 12, 25), cy=fix(g["c"][1], 12, 25))
        b = g["border"]
        regs = [(OH - 1) << 16 | (OW - 1), g["clamp"] << 24 | b[2] << 16 | b[1] << 8 | b[0]]
        regs += c["a"] + c["k"] + c["p"] + [c["fx"], c["fy"], c["cx"], c["cy"]]
        cfg += [r & 0xFFFFFFFF for r in regs]
        for v in range(OH):
            for u in range(OW):
                px, py = position(c, u, v)
                qx, qy = position_float(g, u, v)
                worst = max(worst, abs(px / 256 - qx), abs(py / 256 - qy))
                pix = [(s + (1 << 15)) >> 16 for s in blend(src, px >> 8, py >> 8, px & 255, py & 255, 256, g["clamp"], b)]
                x0, y0 = math.floor(qx), math.floor(qy)
                ref = blend(src, x0, y0, qx - x0, qy - y0, 1.0, g["clamp"], b)
                assert max(abs(s - t) for s, t in zip(pix, ref)) < 2.6, (u, v, pix, ref)
                exp.append(pix)
    assert worst < 0.0024, worst        # half of 1/256 for the rounding of the position, the rest for the coefficients
    print("largest position error %.5f pixels" % worst)
    with open("warp_src.hex", "w") as f:
        f.writelines("%02x%02x%02x\n" % p[::-1] for row in src for p in row)
    with open("warp_cfg.hex", "w") as f:
        f.writelines("%08x\n" % r for r in cfg)
    with open("warp_exp.hex", "w") as f:
        f.writelines("%02x%02x%02x\n" % tuple(p[::-1]) for p in exp)


main()
