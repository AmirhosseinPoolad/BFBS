#!/usr/bin/env python3
"""Stimulus and expected results for tb_mfcc_frontend.

in.hex   {last, sample[15:0]} per sample of all utterances, then an end word: bit 17 set, bits 16:0 = number of samples
exp.hex  {end, idx[3:0], tolerance[11:0], exact[23:0], reference[23:0]} per output beat, then an end word: bit 65 set,
         number of beats. The tolerance is the largest allowed difference between the design and the reference.
"exact" comes from an integer model of the number formats in the header of mfcc_frontend.sv, "reference" from the defining
formulas in double precision (direct DFT, filters from the mel formula, no table shared with the design). Both have 12
fraction bits.
"""
import math
import numpy as np
import gen_rom

FLEN, HOP, NFFT, NMEL, NCEP = 400, 160, 512, 26, 13
rng = np.random.default_rng(20261224)
peak, scales = {}, set()


def seen(name, v):
    peak[name] = max(peak.get(name, 0), int(max(abs(int(np.max(v))), abs(int(np.min(v))))))


# ---------------------------------------------------------------- defining formulas
_n = np.arange(FLEN)
_dft = np.exp(-2j * np.pi * np.outer(np.arange(NFFT // 2 + 1), _n) / NFFT)
_mel = lambda f: 2595 * np.log10(1 + f / 700)
_c = _mel(8000.0) * np.arange(NMEL + 2) / (NMEL + 1)
_b = _mel(np.arange(NFFT // 2 + 1) * 16000 / NFFT)
_tri = np.array([np.maximum(0, np.minimum((_b - _c[j - 1]) / (_c[j] - _c[j - 1]), (_c[j + 1] - _b) / (_c[j + 1] - _c[j])))
                 for j in range(1, NMEL + 1)])


def reference(x):
    x = np.asarray(x, float)
    y = x - 0.97 * np.concatenate([[0.0], x[:-1]])
    out = []
    for s in range(0, len(x) - FLEN + 1, HOP):
        p = np.abs(_dft @ (y[s:s + FLEN] * (0.54 - 0.46 * np.cos(2 * np.pi * _n / (FLEN - 1))))) ** 2
        m = np.log(np.maximum(_tri @ p, 1.0))
        out.append([math.sqrt(2 / NMEL) * (1 + 11 * math.sin(math.pi * i / 22))
                    * sum(m[j - 1] * math.cos(math.pi * i * (j - 0.5) / NMEL) for j in range(1, NMEL + 1)) for i in range(NCEP)])
    return out


# ---------------------------------------------------------------- integer model
WIN, TW, MEL, LOG, DCT = gen_rom.window(), gen_rom.twiddle(), gen_rom.mel(), gen_rom.log2(), gen_rom.dct()
TWC = np.array([t[0] for t in TW], dtype=np.int64)
TWS = np.array([t[1] for t in TW], dtype=np.int64)


def rnd(v, s):
    return (v + (1 << (s - 1))) >> s


def fft(re, im):
    """Radix-2 decimation in time by recursion; only the products with the twiddles are rounded."""
    n = len(re)
    if n == 1:
        return re, im
    er, ei = fft(re[0::2], im[0::2])
    dr, di = fft(re[1::2], im[1::2])
    c, s = TWC[::NFFT // n][:n // 2], TWS[::NFFT // n][:n // 2]
    tr, ti = rnd(dr * c + di * s, 16), rnd(di * c - dr * s, 16)
    re, im = np.concatenate([er + tr, er - tr]), np.concatenate([ei + ti, ei - ti])
    seen("fft", re), seen("fft", im)
    return re, im


def exact(x):
    x = np.asarray(x, dtype=np.int64)
    y = rnd((x << 15) - 31785 * np.concatenate([[0], x[:-1]]), 6)
    seen("y", y)
    w = np.array(WIN + WIN[::-1], dtype=np.int64)
    out = []
    for s in range(0, len(x) - FLEN + 1, HOP):
        z = np.zeros(NFFT, dtype=np.int64)
        z[:FLEN] = rnd(y[s:s + FLEN] * w, 16)
        seen("windowed", z)
        rs = max(0, max(int(v) if v >= 0 else -1 - int(v) for v in z).bit_length() - 11)    # block exponent
        scales.add(rs)
        z = ((z << 7) + ((1 << rs) >> 1)) >> rs
        zr, zi = fft(z[0::2], z[1::2])
        p = [0] * (NFFT // 2 + 1)
        for k in range(NFFT // 4 + 1):
            ar, ai, br, bi, cr, ci = (int(v) for v in (zr[k], zi[k], zr[-k], zi[-k], TWC[k], TWS[k]))
            sr, si, qr, qi = (rnd(v, 1) for v in (ar + br, ai - bi, ai + bi, br - ar))
            tr, ti = rnd(qr * cr + qi * ci, 16), rnd(qi * cr - qr * ci, 16)
            for b, sg in ((k, 1), (NFFT // 2 - k, -1)):
                u, v = sr + sg * tr, si + sg * ti
                seen("X", [u, v] if 0 < b < 256 else [0])
                u, v = rnd(u, 1), rnd(v, 1)
                p[b] = u * u + v * v
        seen("P", p[1:-1])
        e = [0] * (NMEL + 2)
        for k, (seg, r) in enumerate(MEL):
            up = p[k] * r >> 16
            e[seg] += p[k] - up
            if seg <= NMEL:
                e[seg + 1] += up
        e = e[1:NMEL + 1]
        seen("E", e)
        lg = []
        for v in e:
            h = v.bit_length() - 1
            if h + 2 * rs < 32:
                lg.append(0)
                continue
            m = (v << (50 - h)) - (1 << 50)
            b, d = LOG[m >> 42]
            lg.append(((h + 2 * rs - 32) << 18) + b + rnd(d * ((m >> 26) & 0xffff), 16))
        seen("log", lg)
        c = [sum(lg[j] * DCT[i * NMEL + j] for j in range(NMEL)) for i in range(NCEP)]
        seen("acc", [v >> 20 for v in c])
        out.append([rnd(v, 28) for v in c])
        seen("c", out[-1])
    return out


# ---------------------------------------------------------------- utterances
def clip(v):
    return np.clip(np.rint(v), -32768, 32767).astype(np.int64)


def speech(n, f0, level):
    """Pulse train through three resonances, in syllables."""
    t = np.arange(n) / 16000
    src = np.zeros(n)
    ph = np.cumsum(f0 * (1 + 0.1 * np.sin(2 * np.pi * 3 * t)) / 16000)
    src[1:][np.diff(np.floor(ph)) > 0] = 1.0
    src += 0.02 * rng.standard_normal(n)
    for f, bw in ((600, 80), (1500, 120), (2700, 160)):
        r = math.exp(-math.pi * bw / 16000)
        a1, a2 = 2 * r * math.cos(2 * math.pi * f / 16000), -r * r
        o = np.zeros(n + 2)
        for i in range(n):
            o[i + 2] = src[i] + a1 * o[i + 1] + a2 * o[i]
        src = o[2:]
    src *= np.abs(np.sin(2 * np.pi * 7 * t))
    return clip(level * src / np.max(np.abs(src)))


def with_y(y):
    """Samples whose pre-emphasised sequence is y, up to rounding (|y| must be small enough for x to stay in 16 bits)."""
    x, last = [], 0
    for v in y:
        last = round(v + 0.97 * last)
        x.append(last)
    return x


def largest(k, part):
    """y = +-511 with the signs that make the real (0) or imaginary (1) part of word k of the 256-point FFT largest. The windowed peak
    is just below 2^9, so the block scaling leaves the least headroom."""
    a = 2 * np.pi * k * (np.arange(FLEN) // 2) / (NFFT // 2)
    odd = np.arange(FLEN) % 2 == 1
    c = np.where(odd, np.sin(a), np.cos(a)) if part == 0 else np.where(odd, np.cos(a), -np.sin(a))
    return np.where(c >= 0, 511, -511)


def flat(k, phase, end=False):
    """Windowed samples of nearly one magnitude, just below a power of 2, with the signs of cos(2 pi k n / 512 - phase): the largest words
    behind the window. end: phase in degrees for the magnitude; otherwise the signs that make the real or imaginary part of word k of the
    256-point FFT largest are given by phase = 0 or 1."""
    if end:
        s = np.cos(2 * np.pi * k * np.arange(FLEN) / NFFT - math.radians(phase)) >= 0
    else:
        s = largest(k, phase) > 0
    for m in (9, 8, 7, 6):                                      # the largest that keeps x within 16 bits
        x = with_y((2**m - 0.6) * np.where(s, 1, -1) / (0.54 - 0.46 * np.cos(2 * np.pi * np.arange(FLEN) / (FLEN - 1))))
        if max(map(abs, x)) < 32768:
            return x


def lines(i, sg):
    """One sinusoid in every filter in which row i of the DCT has the sign sg: the largest coefficients."""
    f = 700 * (10 ** (_c[1:-1] / 2595) - 1)
    x = np.zeros(560)
    for j in range(NMEL):
        if sg * math.cos(math.pi * i * (j + 0.5) / NMEL) > 0:
            g = abs(1 - 0.97 * np.exp(-2j * np.pi * f[j] / 16000))
            x += 6 / g * np.cos(2 * np.pi * f[j] * np.arange(560) / 16000 + j * j)
    return clip(x)


def utterances():
    n = np.arange(1040)
    alt = np.where(n % 2 == 0, 32767, -32768)
    u = [("speech", speech(4000, 120, 12000)), ("one sample", [1234]), ("short", clip(3000 * rng.standard_normal(399))),
         ("one frame", clip(3000 * rng.standard_normal(400))), ("one frame and 159", clip(3000 * rng.standard_normal(559))),
         ("two frames", clip(3000 * rng.standard_normal(560))), ("silence", np.zeros(720, dtype=np.int64)),
         ("full scale, sign +-", alt), ("full scale, sign -+", -1 - alt),
         ("lowest value", np.full(720, -32768)), ("highest value", np.full(720, 32767)),
         ("full-scale noise", rng.integers(-32768, 32768, 1040)), ("full-scale signs", np.where(rng.random(1040) < .5, 32767, -32768)),
         ("one LSB", rng.integers(-1, 2, 1040)), ("impulse", np.where(n == 500, 32767, 0)), ("small impulse", np.where(n == 500, 1, 0)),
         ("chirp", clip(20000 * np.sin(2 * np.pi * 7900 * (n / 16000) * n / 2080)))]
    for f in (7969, 7940, 7900, 6000, 4000, 1000, 60):          # full-scale square waves
        u.append((f"square {f} Hz", np.where(np.sin(2 * np.pi * f * n[:560] / 16000 + 0.3) >= 0, 32767, -32768)))
    for k, part, sg in ((32, 0, 1), (32, 0, -1), (33, 1, 1), (33, 1, -1), (97, 0, 1), (97, 1, -1), (224, 0, -1), (224, 1, 1)):
        u.append((f"largest FFT word {k}.{part}", with_y(sg * largest(k, part))))
    for sg in (1, -1):                                          # largest X at the low end
        u.append(("constant y", with_y(np.full(560, sg * 511))))
    for i, sg in ((11, 1), (11, -1), (8, 1), (8, -1), (12, 1), (12, -1)):
        u.append((f"line spectrum {i} {sg:+d}", lines(i, sg)))
    for a in (2, 5, 12, 40, 200):                               # tones from the floor of the logarithm upwards
        u.append((f"tone level {a}", clip(a * np.sin(2 * np.pi * 1000 * n[:560] / 16000))))
    u.append(("speech, low level", speech(1600, 210, 300)))
    for b in range(-1, 15):                                     # every block exponent
        u.append((f"noise level 2^{b}", clip(2.0 ** b * rng.uniform(-1, 1, 400))))
    for k, ph in ((1, 90), (2, 0), (254, 0), (1, 50), (255, 130), (128, 135), (8, 45), (229, 45)):   # largest X and power
        u.append((f"flat, X[{k}] phase {ph}", flat(k, ph, True)))
    for k, part in ((249, 0), (249, 1), (8, 0), (7, 1)):        # largest FFT words
        u.append((f"flat, FFT word {k}.{part}", flat(k, part)))
    return u


if __name__ == "__main__":
    fi, fe, worst = [], [], []
    # For samples of a few LSB the rounding of y acts like a slightly different pre-emphasis factor (0.97 * 512 = 496.64 becomes
    # 497), which moves the energy of the weakest filters by one or two percent.
    # In the flat signal with X[128] some filters lie 76 dB below the strongest one, where the rounding of the twiddles shows.
    tolerance = lambda x: 0.15 if max(map(abs, x)) < 64 else 0.1 if "X[128]" in name else 0.025
    for name, x in utterances():
        x = [int(v) for v in x]
        assert -32768 <= min(x) and max(x) <= 32767, name
        fi += [(i == len(x) - 1) << 16 | v & 0xffff for i, v in enumerate(x)]
        ex, re = exact(x), reference(x)
        d = 0.0
        for a, b in zip(ex, re):
            for i in range(NCEP):
                r = round(b[i] * 4096)
                d = max(d, abs(a[i] - b[i] * 4096) / 4096)
                fe.append(i << 60 | round(tolerance(x) * 4096) << 48 | (a[i] & 0xffffff) << 24 | r & 0xffffff)
        assert d <= tolerance(x), (name, d)
        fe.append(1 << 64 | len(ex) << 24 | len(ex))
        worst.append((d, name, len(ex)))
    for f, w, dig, end in (("in.hex", fi, 5, 1 << 17), ("exp.hex", fe, 17, 1 << 65)):
        with open(f, "w") as h:
            h.write("".join(f"{v:0{dig}x}\n" for v in w + [end | len(w)]))
    for d, name, k in worst:
        print(f"{name:24s} {k:3d} frames, largest difference exact - reference {d:.5f}")
    print("peaks in bits:", {k: round(math.log2(max(v, 1)), 2) for k, v in peak.items()}, "block exponents", sorted(scales), "samples", len(fi), "beats", len(fe))
