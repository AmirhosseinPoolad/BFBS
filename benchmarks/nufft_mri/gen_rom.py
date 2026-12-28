#!/usr/bin/env python3
"""Writes the tables of nufft_mri: window.vh (Kaiser-Bessel window), twiddle.vh and deapod.vh."""
import math

W, OS, G, PH = 4, 2.0, 256, 1024                 # window width, oversampling, largest grid, phases per grid cell
BETA = math.pi * math.sqrt((W / OS) ** 2 * (OS - 0.5) ** 2 - 0.8)   # Beatty, Nishimura, Pauly 2005


def i0(x):
    s = t = 1.0
    k = 1
    while t > 1e-18 * s:
        t *= (x / (2 * k)) ** 2
        s += t
        k += 1
    return s


def window(d):
    """window at distance d in grid cells, 1 at the centre, 0 from W/2 on"""
    d = abs(d)
    return 0.0 if d >= W / 2 else i0(BETA * math.sqrt(1 - (2 * d / W) ** 2)) / i0(BETA)


def transform(n):
    """continuous Fourier transform of the window at image position n of a grid of G"""
    a = math.sqrt(BETA ** 2 - (math.pi * W * n / G) ** 2)
    return W * math.sinh(a) / a / i0(BETA)


def u17(v):
    return min(int(math.floor(v * 2 ** 17 + 0.5)), 2 ** 17 - 1)


def tables():
    win = [[u17(window(t - 1 - f / PH)) for f in range(PH)] for t in range(W)]
    tw = [(int(math.floor(math.cos(2 * math.pi * k / G) * 65536 + 0.5)), int(math.floor(math.sin(2 * math.pi * k / G) * 65536 + 0.5)))
          for k in range(G)]
    dea = [u17(transform(G / 4) / transform(i - G // 4)) for i in range(G // 2)]
    return win, tw, dea


if __name__ == "__main__":
    win, tw, dea = tables()
    with open("window.vh", "w") as f:
        f.write("// Kaiser-Bessel window, tap 3 to tap 0, 17 fraction bits each; written by gen_rom.py\n")
        for p in range(PH):
            f.write("rom[%d] = 68'h%017x;\n" % (p, sum(win[t][p] << (17 * t) for t in range(W))))
    with open("twiddle.vh", "w") as f:
        f.write("// {sin, cos} of 2 pi k / 256, 16 fraction bits; written by gen_rom.py\n")
        for k, (c, s) in enumerate(tw):
            f.write("rom[%d] = 36'h%09x;\n" % (k, (s % 2 ** 18) << 18 | c % 2 ** 18))
    with open("deapod.vh", "w") as f:
        f.write("// inverse transform of the window for n = -64..63, 1 at the edge, 17 fraction bits; written by gen_rom.py\n")
        for k, v in enumerate(dea):
            f.write("rom[%d] = 17'h%05x;\n" % (k, v))
