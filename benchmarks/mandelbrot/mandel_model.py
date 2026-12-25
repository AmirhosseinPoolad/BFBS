"""Reference for mandelbrot: the iteration in big integers, straight from the definition, and the colour of a result."""
import math

IB = 10                                                 # integer bits of a coordinate
LOG = [round(math.log2(1 + i / 1024) * 4096) for i in range(1024)]
SEEN = {}                                               # what the vectors reached


def seen(key, value):
    SEEN.setdefault(key, set()).add(value)


def signed(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v >> (w - 1) else v


def orbit(z, c, limit, w):
    """z, c: pairs of integers with w - 10 fraction bits. Returns kind, n, |z_n|^2 as integer."""
    fr, (x, y), n, saved = w - IB, z, 0, None
    while True:
        m = x * x + y * y
        if m >= 256 << 2 * fr:
            return 0, n, m
        if n == limit:
            return 1, n, m
        if (x, y) == saved:
            return 2, n, m
        if n & (n - 1) == 0:                            # 0, 1, 2, 4, 8 ...
            saved = (x, y)
        x, y = signed(((x * x - y * y) >> fr) + c[0], w), signed((2 * x * y >> fr) + c[1], w)
        n += 1


def smooth(n, m, w):
    """Smooth count with 12 fraction bits by two table look-ups of log2."""
    m >>= 2 * (w - IB) - 2                              # 2 fraction bits
    e = m.bit_length() - 1
    seen("size of |z|^2", e - 2)
    l = (e - 2) * 4096 + LOG[(m << 10 >> e) & 1023]
    k = 1 if l >= 16 * 4096 else 0
    nu = n * 4096 + 4096 - k * 4096 - LOG[(l >> 5 + k) & 1023]
    exact = n + 1 - math.log2(math.log2(m / 4) / 8)
    assert abs(nu / 4096 - exact) < 0.0015, (nu / 4096, exact)
    seen("nu below 0", nu < 0)
    return max(nu, 0)


def colour(kind, n, m, w, palette, density, offset, inner):
    if kind:
        return inner
    pos = ((smooth(n, m, w) * density >> 16) + offset) % (1 << 18)
    i, f, rgb = pos >> 8, pos & 255, 0
    a, b = palette[i], palette[(i + 1) % 1024]
    seen("last palette entry", i == 1023)
    for k in (16, 8, 0):
        p, q = a >> k & 255, b >> k & 255
        rgb |= (p + ((q - p) * f + 128 >> 8)) << k
    return rgb
