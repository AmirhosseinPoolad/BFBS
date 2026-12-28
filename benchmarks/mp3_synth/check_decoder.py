#!/usr/bin/env python3
"""Compares both models of mp3_model.py with an independent decoder: builds a small Layer III stream, lets the library libmpg123 (needed:
libmpg123.so.0, any version with float output) decode it, and gives the same spectra to the models. Not needed for the bench; it writes nothing.

The stream is MPEG-1, 48 kHz, mono, 320 kbit/s, two granules per frame. Every line is 0 or +-2^n, coded with Huffman table 1 only, so that the
requantised value is exact. All block types occur after one another in every order that the side information can express, mixed blocks included.
"""
import ctypes
from math import log2
import numpy as np
from mp3_model import Exact, Ref

# start of the scale factor bands of short blocks at 48 kHz
SFB_SHORT = [0, 4, 8, 12, 16, 22, 28, 38, 50, 64, 80, 100, 126, 192]
FRAME = 960                                     # bytes: 144 * 320000 / 48000
PAIR = {(0, 0): '1', (0, 1): '001', (1, 0): '01', (1, 1): '000'}       # Huffman table 1


def field(v, n):
    return format(v, '0%db' % n)


def coded_order(t, mixed):
    """place in the reordered spectrum (3 * frequency + window) of every coded line"""
    if t != 2:
        return range(576)
    return list(range(36 if mixed else 0)) + [3 * f + w for b in range(3 if mixed else 0, 13) for w in range(3)
                                              for f in range(SFB_SHORT[b], SFB_SHORT[b + 1])]


def granule(t, mixed, n, x):
    """side information and main data of lines x in -1, 0, 1 that stand for x * 2^n"""
    v = [x[k] for k in coded_order(t, mixed)]
    assert len(v) == 576
    main = ''.join(PAIR[abs(a), abs(b)] + ''.join('1' if c < 0 else '0' for c in (a, b) if c) for a, b in zip(v[::2], v[1::2]))
    side = field(len(main), 12) + field(288, 9) + field(210 + 4 * n, 8) + field(0, 4)
    if t:
        side += '1' + field(t, 2) + field(mixed, 1) + 2 * field(1, 5) + 3 * field(0, 3)
    else:
        side += '0' + 3 * field(1, 5) + field(7, 4) + field(7, 3)
    return side + '000', main


def stream(granules):
    out = b''
    for pair in zip(granules[::2], granules[1::2]):
        side, main = zip(*(granule(*g) for g in pair))
        bits = field(0xFFFBE4C0, 32) + field(0, 18) + ''.join(side) + ''.join(main)
        assert len(bits) <= 8 * FRAME
        out += int(bits.ljust(8 * FRAME, '0'), 2).to_bytes(FRAME, 'big')
    return out


def decode(data):
    lib = ctypes.CDLL('libmpg123.so.0')
    size, handle = ctypes.c_size_t, ctypes.c_void_p
    lib.mpg123_new.restype = handle
    lib.mpg123_new.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
    lib.mpg123_param.argtypes = [handle, ctypes.c_int, ctypes.c_long, ctypes.c_double]
    lib.mpg123_format_none.argtypes = lib.mpg123_open_feed.argtypes = [handle]
    lib.mpg123_format.argtypes = [handle, ctypes.c_long, ctypes.c_int, ctypes.c_int]
    lib.mpg123_decode.argtypes = [handle, ctypes.c_char_p, size, ctypes.c_char_p, size, ctypes.POINTER(size)]
    lib.mpg123_init()
    h = lib.mpg123_new(None, None)
    lib.mpg123_param(h, 2, 0x20, 0.)            # flags: no messages
    lib.mpg123_format_none(h)
    assert lib.mpg123_format(h, 48000, 1, 0x200) == 0 and lib.mpg123_open_feed(h) == 0       # mono, 32-bit float
    buf, got, pcm = ctypes.create_string_buffer(1 << 16), size(), b''
    r = lib.mpg123_decode(h, data, len(data), buf, len(buf), ctypes.byref(got))
    while r in (0, -11):                        # more to come, or the format has been found
        pcm += buf.raw[:got.value]
        r = lib.mpg123_decode(h, None, 0, buf, len(buf), ctypes.byref(got))
    assert r == -10, r                          # wants more input: everything is decoded
    return np.frombuffer(pcm + buf.raw[:got.value], '<f4').astype(float)


rng = np.random.default_rng(11172)


def noise(density):
    return rng.choice([-1, 0, 1], 576, p=[density / 2, 1 - density, density / 2]).tolist()


def line(k, s=1):
    return [s * (i == k) for i in range(576)]


silence = [0] * 576
g = []
# single lines around the first and the last boundary between subbands and in the middle of a subband, each followed by silence
for k, s in ((17, 1), (18, -1), (9, 1), (27, 1), (10, -1), (25, 1), (557, 1), (558, 1), (300, -1)):
    g += [(0, 0, -5, line(k, s)), (0, 0, -5, silence), (0, 0, -5, silence)]
g.append((0, 0, -5, silence))
# every type of granule after every other one: a closed walk over all 49 pairs
kinds = [(0, 0), (1, 0), (2, 0), (3, 0), (1, 1), (2, 1), (3, 1)]
left = {a: list(range(7)) for a in range(7)}
walk, path = [], [0]
while path:                                     # Euler tour
    if left[path[-1]]: path.append(left[path[-1]].pop())
    else: walk.append(path.pop())
walk.reverse()
assert len(set(zip(walk, walk[1:]))) == 49
g += [(*kinds[a], int(rng.integers(-9, -5)), noise(rng.choice([.05, .3, .6]))) for a in walk]
g += [(0, 0, -7, noise(1.)), (2, 0, -7, noise(1.)), (0, 0, -7, silence), (0, 0, -7, silence)]
g += [(0, 0, -7, silence)] * (len(g) % 2)

pcm = decode(stream(g))
ref, exact, a, b = Ref(), Exact(), [], []
for t, mixed, n, x in g:
    x = [v * 2 ** (22 + n) for v in x]
    a.append(ref.granule(x, t, mixed, 0))
    b.append(exact.granule(x, t, mixed, 0) / 2 ** 23)
assert len(pcm) == 576 * len(g), len(pcm)
print('%d granules, %d samples, peak %.3f, rms %.3f' % (len(g), len(pcm), abs(pcm).max(), np.sqrt((pcm ** 2).mean())))
for name, y, limit in (('double precision model', a, 2 ** -19), ('integer model', b, 2 ** -14)):
    d = abs(np.concatenate(y) - pcm)
    print('%-22s against libmpg123: rms 2^%.2f, largest 2^%.2f of full scale' % (name, log2(np.sqrt((d ** 2).mean())), log2(d.max())))
    assert d.max() < limit
assert abs(pcm).max() > .2
