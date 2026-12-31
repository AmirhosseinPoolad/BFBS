#!/usr/bin/env python3
"""Writes fields.hex and adjoint.hex for tb_lattice_qcd: spinor fields x and b, SU(3) links, and results in double precision.

The operator is built here from the full 4 x 4 gamma matrices and whole-lattice shifts, without the projection to two spins that
the design uses. Before anything is written it is checked against properties of the Wilson operator: the algebra of the gamma
matrices, the known eigenvalues for plane waves on a unit gauge field, G5 D G5 = D^H, and covariance under a gauge
transformation.

usage: gen_fields.py [seed]

fields.hex, binary32 words, real before imaginary, site = x + 2 (y + 8 (z + 4 t)):
  x[site][spin][colour], b[site][spin][colour], U[site][mu][row][column],
  D x, D^H x, and x after SWEEPS sweeps x = b + KAPPA D x that start from x.
adjoint.hex, for the standard run: D^H applied to x with every site outside z = LZ - 1, t = LT - 1 set to zero."""
import sys
from pathlib import Path
import numpy as np

LX, LY, LZ, LT = 2, 8, 4, 8
SWEEPS, KAPPA = 3, float(np.float32(0.11))
rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
SHAPE = (LT, LZ, LY, LX)                            # index [t, z, y, x], so C order gives the site number
AXIS = (3, 2, 1, 0)                                 # axis of mu = x, y, z, t

O, I2 = np.zeros((2, 2)), np.eye(2)
UPPER = [np.array([[0, 1j], [1j, 0]]), np.array([[0, -1], [1, 0]]), np.array([[1j, 0], [0, -1j]]), I2]
GAMMA = [np.block([[O, u], [u.conj().T, O]]) for u in UPPER]
for m in range(4):
    for n in range(4):
        assert np.allclose(GAMMA[m] @ GAMMA[n] + GAMMA[n] @ GAMMA[m], 2 * (m == n) * np.eye(4))
G5 = GAMMA[0] @ GAMMA[1] @ GAMMA[2] @ GAMMA[3]


def hop(x, u, sign=1):
    """D x for sign = 1, D^H x for sign = -1"""
    y = np.zeros_like(x)
    for mu in range(4):
        fwd = np.einsum("...ab,...sb->...sa", u[..., mu, :, :], np.roll(x, -1, AXIS[mu]))
        back = np.roll(np.einsum("...ba,...sb->...sa", u[..., mu, :, :].conj(), x), 1, AXIS[mu])
        y += np.einsum("rs,...sa->...ra", np.eye(4) - sign * GAMMA[mu], fwd)
        y += np.einsum("rs,...sa->...ra", np.eye(4) + sign * GAMMA[mu], back)
    return y


def spinor():
    return rng.normal(size=SHAPE + (4, 3)) + 1j * rng.normal(size=SHAPE + (4, 3))


def su3(shape):
    q, r = np.linalg.qr(rng.normal(size=shape + (3, 3)) + 1j * rng.normal(size=shape + (3, 3)))
    d = np.einsum("...ii->...i", r)
    q = q * (d / abs(d))[..., None, :]
    return q / np.linalg.det(q)[..., None, None] ** (1 / 3)


def single(a):
    return a.astype(np.complex64).astype(complex)


# ------------------------------------------------------------------ checks of the operator
u = su3(SHAPE + (4,))
x, y = spinor(), spinor()
assert np.allclose(np.einsum("...ab,...cb->...ac", u, u.conj()), np.eye(3)) and np.allclose(np.linalg.det(u), 1)
assert np.isclose(np.vdot(y, hop(x, u)), np.vdot(hop(y, u, -1), x))
g5 = lambda f: np.einsum("rs,...sa->...ra", G5, f)
assert np.allclose(g5(hop(g5(x), u)), hop(x, u, -1))
g = su3(SHAPE)
turned = np.stack([np.einsum("...ab,...bc,...dc->...ad", g, u[..., mu, :, :], np.roll(g, -1, AXIS[mu]).conj()) for mu in range(4)], -3)
assert np.allclose(hop(np.einsum("...ab,...sb->...sa", g, x), turned), np.einsum("...ab,...sb->...sa", g, hop(x, u)))
unit = np.broadcast_to(np.eye(3), u.shape)
k = [2 * np.pi * n / L for n, L in zip((1, 3, 1, 2), (LX, LY, LZ, LT))]
t = np.indices(SHAPE)
wave = np.exp(1j * sum(k[mu] * t[AXIS[mu]] for mu in range(4)))
s = rng.normal(size=(4, 3)) + 0j
symbol = sum(2 * np.cos(k[mu]) * np.eye(4) - 2j * np.sin(k[mu]) * GAMMA[mu] for mu in range(4))
assert np.allclose(hop(wave[..., None, None] * s, unit), wave[..., None, None] * (symbol @ s))

# ------------------------------------------------------------------ fields
x, b, u = single(x), single(y), single(u)
out = [x, b, u, hop(x, u), hop(x, u, -1)]
v = x
for _ in range(SWEEPS):
    v = b + KAPPA * hop(v, u)
out.append(v)
with open(Path(__file__).with_name("fields.hex"), "w") as f:
    for a in out:
        w = np.stack([a.real, a.imag], -1).astype(np.float32).ravel().view(np.uint32)
        f.write("".join(f"{i:08x}\n" for i in w))
local = np.zeros_like(x)
local[LT - 1, LZ - 1] = x[LT - 1, LZ - 1]
w = np.stack([(r := hop(local, u, -1)).real, r.imag], -1).astype(np.float32).ravel().view(np.uint32)
Path(__file__).with_name("adjoint.hex").write_text("".join(f"{i:08x}\n" for i in w))
print("fields written, largest result", max(abs(a).max() for a in out[3:]))
