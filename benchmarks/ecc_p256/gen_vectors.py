#!/usr/bin/env python3
"""Test vectors for tb_ecc_p256.sv: writes vectors.hex.

Expected points come from textbook affine arithmetic (chord and tangent, one inversion per step),
compared here with published vectors and, if the `cryptography` package is installed, with OpenSSL.

One 1288-bit line per request: kind, k, x, y, expected x, expected y.
kind: bit 0 s_gen, bit 1 result at infinity, bit 2 refused by the range check, bit 3 refused by the
curve check. The first line holds the number of requests in its lowest word.
"""
import os
import random

P = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF
N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
B = 0x5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B
G = (0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296,
     0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5)


def add(a, b):
    if a is None:
        return b
    if b is None:
        return a
    (x1, y1), (x2, y2) = a, b
    if x1 == x2:
        if (y1 + y2) % P == 0:
            return None
        m = (3 * x1 * x1 - 3) * pow(2 * y1, -1, P) % P
    else:
        m = (y2 - y1) * pow(x2 - x1, -1, P) % P
    x3 = (m * m - x1 - x2) % P
    return x3, (m * (x1 - x3) - y1) % P


def mul(k, a):
    """right to left, no reduction of k"""
    r = None
    while k:
        if k & 1:
            r = add(r, a)
        a = add(a, a)
        k >>= 1
    return r


def rhs(x):
    return (x * x * x - 3 * x + B) % P


def lift(x):
    """a y for this x, or None"""
    y = pow(rhs(x), (P + 1) // 4, P)
    return y if y * y % P == rhs(x) else None


def pmulmod(a, b, f):
    """product of two polynomials (low order first) modulo the monic cubic f"""
    r = [0] * 5
    for i, u in enumerate(a):
        for j, v in enumerate(b):
            r[i + j] = (r[i + j] + u * v) % P
    for d in (4, 3):
        for i in range(3):
            r[d - 3 + i] = (r[d - 3 + i] - r[d] * f[i]) % P
    return r[:3]


def root_for(y):
    """an x with x^3 - 3x + B = y^2, or None unless there is exactly one"""
    f = [(B - y * y) % P, P - 3, 0, 1]
    r, base, e = [1, 0, 0], [0, 1, 0], P
    while e:
        if e & 1:
            r = pmulmod(r, base, f)
        base = pmulmod(base, base, f)
        e >>= 1
    g, h = f, [r[0], (r[1] - 1) % P, r[2]]          # gcd(f, X^p - X)
    while any(h):
        while h[-1] == 0:
            h.pop()
        g = g[:]
        while len(g) >= len(h):
            q = g[-1] * pow(h[-1], -1, P) % P
            for i in range(len(h)):
                g[len(g) - len(h) + i] = (g[len(g) - len(h) + i] - q * h[i]) % P
            g.pop()
        g, h = h, g
    if len(g) != 2:
        return None
    return -g[0] * pow(g[1], -1, P) % P


def published():
    # SEC 2 / NIST point multiples of G
    assert mul(2, G) == (0x7CF27B188D034F7E8A52380304B51AC3C08969E277F21B35A60B48FC47669978,
                         0x07775510DB8ED040293D9AC69F7430DBBA7DADE63CE982299E04B79D227873D1)
    assert mul(N, G) is None
    # RFC 5903, section 8.1
    i = 0xC88F01F510D9AC3F70A292DAA2316DE544E9AAB8AFE84049C62A9C57862D1433
    r = 0xC6EF9C5D78AE012A011164ACB397CE2088685D8F06BF9BE0B283AB46476BEE53
    gi = (0xDAD0B65394221CF9B051E1FECA5787D098DFE637FC90B9EF945D0C3772581180,
          0x5271A0461CDB8252D61F1C456FA3E59AB1F45B33ACCF5F58389E0577B8990BB3)
    gr = (0xD12DFB5289C8D4F81208B70270398C342296970A0BCCB74C736FC7554494BF63,
          0x56FBF3CA366CC23E8157854C13C58D6AAC23F046ADA30F8353E74F33039872AB)
    assert mul(i, G) == gi and mul(r, G) == gr
    assert mul(i, gr) == mul(r, gi)
    assert mul(i, gr)[0] == 0xD6840F6B42F6EDAFD13116E0E12565202FEF8E9ECE7DCE03812464D04B9442DE
    # RFC 6979, A.2.5
    d = 0xC9AFA9D845BA75166B5C215767B1D6934E50C3DB36E89B127B8A622B120F6721
    u = (0x60FED4BA255A9D31C961EB74C6356D68C049B8923B61FA6CE669622E60F29FB6,
         0x7903FE1008B8BC99A41AE9E95628BC64F2F1B20C2D7E9F5177A3C294D4462299)
    assert mul(d, G) == u
    return [(2, None), (i, None), (r, None), (i, gr), (r, gi), (d, None), (1, u)]


def openssl(k, a, q):
    try:
        from cryptography.hazmat.primitives.asymmetric import ec
    except ImportError:
        return 0
    if not 0 < k < N:
        return 0
    key = ec.derive_private_key(k, ec.SECP256R1())
    if a is None:
        n = key.public_key().public_numbers()
        assert (n.x, n.y) == q
    else:
        peer = ec.EllipticCurvePublicNumbers(a[0], a[1], ec.SECP256R1()).public_key()
        assert key.exchange(ec.ECDH(), peer) == q[0].to_bytes(32, 'big')
    return 1


def main():
    rng = random.Random(20120)
    rnd = lambda: rng.getrandbits(256)
    good = published()

    # scalars at the ends and with long runs of equal bits, on G and on another point
    q = mul(rnd(), G)
    edge = [0, 1, 3, N - 1, N, N + 1, N - 2, 2**256 - 1, 2**255, 2 * N - 2**256 + 5, 2**255 - 1, 2**128,
            int('01' * 128, 2), int('10' * 128, 2), (2**64 - 1) << 96]
    good += [(k, None) for k in edge[:8]] + [(k, q) for k in edge]

    # points with extreme coordinates: x at both ends, y at both ends
    pts = []
    for start, step in ((0, 1), (P - 1, -1), (P - 2**32, 1), (0xFFFFFFFF << 224, 1),
                        ((0xFFFFFFFF << 224) + 2**192 - 1, -1), (0xFFFFFFFE << 224, 1), (2**96 - 1, -1)):
        x = start
        while lift(x) is None:
            x += step
        y = lift(x)
        pts += [(x, y), (x, P - y)]
    low_y = []
    y = 1
    while len(low_y) < 2:
        x = root_for(y)
        if x is not None:
            low_y.append((x, y))
        y += 1
    pts += low_y + [(x, P - y) for x, y in low_y]
    for a in pts:
        assert max(a) < P and (a[1] * a[1] - rhs(a[0])) % P == 0
        good.append((rnd(), a))
    good += [(rnd(), None) for _ in range(4)] + [(rnd(), mul(rnd(), G)) for _ in range(12)]

    lines, checked = [], 0

    def put(kind, k, x, y, q):
        qx, qy = q or (0, 0)
        v = kind
        for f in (k, x, y, qx, qy):
            v = v << 256 | f
        lines.append(v)

    bad = []
    # equal to a curve point modulo p, but not below p
    x0 = pts[0]
    x1 = 2**256 - 2
    for a in ((x0[0] + P, x0[1]), (x1, lift(x1)), (low_y[0][0], low_y[0][1] + P), (low_y[1][0], low_y[1][1] + P)):
        assert P <= max(a) < 2**256 and (a[1] * a[1] - rhs(a[0])) % P == 0
        bad.append((4, a))
    for v in (P, P + 1, 2**256 - 1, (0xFFFFFFFF << 224) | (2 << 192), (0xFFFFFFFF << 224) | (1 << 192) | (1 << 100),
              P + 2**96):
        bad += [(4, (v, G[1])), (4, (G[0], v))]
    bad += [(4, (P, P))]
    # below p but off the curve
    for a in ((0, 0), (G[0], G[1] ^ 1), (G[0] ^ 1 << 255, G[1]), (G[1], G[0]), (P - 1, P - 1), (G[0], 0),
              (G[0], (G[1] + (1 << 200)) % P), (rnd() >> 1, rnd() >> 1),
              (0xFFFFFFFF << 224, 5), (5, 0xFFFFFFFF << 224)):
        assert max(a) < P and (a[1] * a[1] - rhs(a[0])) % P
        bad.append((8, a))

    for i, (k, a) in enumerate(good):
        q = mul(k, a or G)
        assert (q is None) == (k % N == 0)
        checked += openssl(k, a, q)
        # with s_gen the x and y fields are unused
        put((a is None) | 2 * (q is None), k, *(a or (0, 0)), q)
        if i % 2 and bad:
            kind, b = bad.pop(0)
            put(kind, rnd(), *b, None)
    for kind, b in bad:
        put(kind, rnd(), *b, None)
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, 'vectors.hex'), 'w') as f:
        f.write(f"{len(lines):0322x}\n" + ''.join(f"{v:0322x}\n" for v in lines))
    print(f"{len(lines)} requests, {len(good)} with a valid point, {checked} compared with OpenSSL")


if __name__ == '__main__':
    main()
