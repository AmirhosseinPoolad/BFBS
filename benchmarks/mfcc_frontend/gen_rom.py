#!/usr/bin/env python3
"""Writes mfcc_rom.vh, the constant tables of mfcc_frontend. The formulas are those in the header of mfcc_frontend.sv."""
import math

FS, NFFT, FLEN, NMEL, NCEP, LIFT = 16000, 512, 400, 26, 13, 22


def window():       # first half of a symmetric Hamming window, u0.17
    return [round((0.54 - 0.46 * math.cos(2 * math.pi * n / (FLEN - 1))) * 2**17) for n in range(FLEN // 2)]


def twiddle():      # cos and sin of 2 pi t / 512, s1.16
    return [(round(math.cos(2 * math.pi * t / NFFT) * 2**16), round(math.sin(2 * math.pi * t / NFFT) * 2**16))
            for t in range(NFFT // 2)]


def mel():          # position of each bin on the mel axis in filter spacings: {segment, fraction u0.16}
    m = lambda f: 2595 * math.log10(1 + f / 700)
    step = m(FS / 2) / (NMEL + 1)
    pos = [round(m(k * FS / NFFT) / step * 2**16) for k in range(NFFT // 2 + 1)]
    return [(p >> 16, p & 0xffff) for p in pos]


def log2():         # log2(1 + i/256) u0.18 and the step to the next entry
    b = [round(math.log2(1 + i / 256) * 2**18) for i in range(257)]
    return [(b[i], b[i + 1] - b[i]) for i in range(256)]


def dct():          # s2.22, [cepstrum * 26 + filter]
    lift = lambda i: 1 + LIFT / 2 * math.sin(math.pi * i / LIFT)
    return [round(math.log(2) * math.sqrt(2 / NMEL) * lift(i) * math.cos(math.pi * i * (j + 0.5) / NMEL) * 2**22)
            for i in range(NCEP) for j in range(NMEL)]


if __name__ == "__main__":
    with open("mfcc_rom.vh", "w") as f:
        f.write("// Tables of mfcc_frontend, written by gen_rom.py.\n")
        for i, w in enumerate(window()):
            f.write(f"win_rom[{i}] = 17'd{w};\n")
        for i, (c, s) in enumerate(twiddle()):
            f.write(f"tw_rom[{i}] = {{18'h{c & 0x3ffff:05x}, 18'h{s & 0x3ffff:05x}}};\n")
        for i, (s, r) in enumerate(mel()):
            f.write(f"mel_rom[{i}] = {{5'd{s}, 16'd{r}}};\n")
        for i, (b, d) in enumerate(log2()):
            f.write(f"log_rom[{i}] = {{18'd{b}, 11'd{d}}};\n")
        for i, c in enumerate(dct()):
            f.write(f"dct_rom[{i}] = 25'h{c & 0x1ffffff:07x};\n")
