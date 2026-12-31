"""toymodel_v21, way (f), F0: the trap of t21_trap.py on the ideal cone, for faces of n = 4, 5, 7, 8 sides (flat: 6).

No lattice and no fit.  Massless fermions of speed v on a cone of angle n pi / 3, one particle over the filled levels, held by kappa d^2.
With v and kappa taken out the energy is a pure number, so the share by which it is lower than on the plane is one too, a
function of x / w only (x: distance of the centre of the trap from the tip; w: width of the state on the plane).

1. The holonomy.  About a face of the honeycomb the four waves at zero energy are multiplied by exp(+-i pi/3), exp(+-2i pi/3)
   under a turn by pi/3 (test_the_turn).  A turn is therefore exp(i pi J / 3) times u, u = +i or -i.  On a tip of n
   sides, n such turns are the identity, so J takes the values j = (6 / n)(m - n / 4) for u = i and the negatives for u = -i,
   m whole.
2. The tip.  In momentum the positive levels with a trap at the tip obey, for w(p) with w(0) = 0,
        p w - w'' + (j^2 / p^2) w = E w,
   because the mean of ((j - 1/2)^2 - 1/4) / p^2 and ((j + 1/2)^2 - 1/4) / p^2 is j^2 / p^2.  E grows with j^2.  For j = 0, E is
   the first zero of the Airy function, 2.33811.
3. At the tip two waves are allowed when |j| < 1/2; the less singular one is taken.  For j = 0 the two are equally singular, and the
   symmetry (sublattice sign with time reversal) leaves only the two with equal weight on the two components, which have the same levels.
4. Off the tip.  d^2 = r^2 + x^2 - 2 r x cos(phi) for |phi| < pi and (r + x)^2 beyond, in a basis of waves in a disc.

Distances are those of the smooth cone, not those counted in faces; sizes are infinite.  What the lattice shows beyond this is
the lattice's own.

Run:  python3 t21_cone.py   (`--tests-only` for the checks)
"""
import json
import os
import sys

import numpy as np
from scipy.linalg import eigh, eigh_tridiagonal
from scipy.optimize import brentq
from scipy.special import ai_zeros, jv

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SIDES = (4, 5, 6, 7, 8)
OFFSETS = (0, 0.125, 0.25, 0.375, 0.5, 0.75, 1, 1.25, 1.5, 2, 2.5)


def momenta(n, top=12.0):
    """The j allowed on a tip of n sides, for u = i."""
    m = np.arange(-60, 61)
    j = 6.0 / n * (m - n / 4)
    return np.sort(j[np.abs(j) <= top])


def tip_level(j, P=16.0, N=6000):
    """The least E of p - d^2/dp^2 + j^2 / p^2, on a grid q with p = q^2 (even spacing near p = 0), Richardson from N and 2N."""
    def one(N):
        # w = p^s f, s = 1/2 + sqrt(1/4 + j^2): the form int p^(2s) (f'^2 + p f^2) dp over int p^(2s) f^2 dp
        s = 0.5 + np.sqrt(0.25 + j * j)
        h = P / N
        p = (np.arange(N) + 0.5) * h
        weight, edge = p ** (2 * s), (np.arange(1, N) * h) ** (2 * s)
        d = p + 0.0
        d[:-1] += edge / weight[:-1] / h ** 2
        d[1:] += edge / weight[1:] / h ** 2
        off = -edge / np.sqrt(weight[:-1] * weight[1:]) / h ** 2
        return eigh_tridiagonal(d, off, select="i", select_range=(0, 0))[0][0]
    a, b = one(N), one(2 * N)
    return float(b + (b - a) / 3)


def flat_profile(xs, P=14.0, N=4000):
    """Density of the kinetic energy of the ground state on the plane at the distances xs (units of w), as a share of that at the centre."""
    s, h = 0.5 + np.sqrt(0.5), P / N
    p = (np.arange(N) + 0.5) * h
    weight, edge = p ** (2 * s), (np.arange(1, N) * h) ** (2 * s)
    d = p + 0.0
    d[:-1] += edge / weight[:-1] / h ** 2
    d[1:] += edge / weight[1:] / h ** 2
    e, v = eigh_tridiagonal(d, -edge / np.sqrt(weight[:-1] * weight[1:]) / h ** 2, select="i", select_range=(0, 0))
    q = np.sqrt(p) * v[:, 0]
    z = np.outer(np.array(xs) * np.sqrt(e[0] / 3), p)
    en = (jv(0, z) @ q) * (jv(0, z) @ (q * p)) + (jv(1, z) @ q) * (jv(1, z) @ (q * p))
    return [float(x) for x in en / en[0]]


def waves(j, R, top, r):
    """Positive waves of angular momentum j in a disc of radius R: p and the two components, normalised on the grid r with weights."""
    a = abs(j)
    if a < 1e-12:
        A, B = lambda z: np.cos(z - np.pi / 4) * np.sqrt(2 / np.pi / z), lambda z: np.sin(z - np.pi / 4) * np.sqrt(2 / np.pi / z)
    else:
        A, B = lambda z: jv(a - 0.5, z), lambda z: jv(a + 0.5, z)
    f = lambda z: A(z) - B(z)
    z = np.arange(0.02, top * R, 0.05)
    v = f(z)
    roots = np.array([brentq(f, z[i], z[i + 1]) for i in np.flatnonzero(v[:-1] * v[1:] < 0)]) / R
    pr = np.outer(roots, r)
    return roots, (A(pr), B(pr)) if j >= 0 else (B(pr), -A(pr))


def levels(n, offsets=OFFSETS, R=11.0, top=13.0, jtop=12.0, nodes=500, count=2):
    """The least levels on a cone of n sides for each offset, and the width about the centre."""
    t, wt = np.polynomial.legendre.leggauss(nodes)
    t, wt = (t + 1) / 2, wt / 2
    r, wr = R * t ** 2, 2 * R * t * wt
    js = momenta(n, jtop)
    P, up, down, chan = [], [], [], []
    for i, j in enumerate(js):
        p, (f, g) = waves(j, R, top, r)
        norm = np.sqrt((f ** 2 + g ** 2) @ (wr * r))
        P.append(p)
        up.append(f / norm[:, None])
        down.append(g / norm[:, None])
        chan += [i] * len(p)
    P, up, down, chan = np.concatenate(P), np.concatenate(up), np.concatenate(down), np.array(chan)
    same = chan[:, None] == chan[None, :]
    r2 = np.where(same, (up * (wr * r ** 3)) @ up.T + (down * (wr * r ** 3)) @ down.T, 0.0)
    r1 = (up * (wr * r ** 2)) @ up.T + (down * (wr * r ** 2)) @ down.T
    phi, wphi = np.polynomial.legendre.leggauss(400)
    half = np.pi * n / 6                                   # the angle runs over (-half, half)
    cuts = [0, half] if half <= np.pi else [0, np.pi, half]
    q = js[:, None] - js[None, :]
    G = np.zeros_like(q)
    for lo, hi in zip(cuts, cuts[1:]):
        a = (hi - lo) / 2 * phi + (hi + lo) / 2
        c = -np.cos(a) if hi <= np.pi + 1e-12 else np.ones_like(a)
        G += np.einsum("a,ija->ij", wphi * (hi - lo) / 2 * c, np.cos(q[:, :, None] * a)) / half
    couple = 2 * G[np.ix_(chan, chan)] * r1
    out = []
    for x in offsets:
        D2 = r2 + x * couple + x * x * np.eye(len(P))
        e, V = eigh(np.diag(P) + D2, subset_by_index=[0, count - 1])
        out.append([[float(v) for v in e], float(np.sqrt(V[:, 0] @ D2 @ V[:, 0]))])
    return out


def without_edge(n, offsets, small=10.0, large=16.0):
    """levels() continued to an infinite disc.  The state falls off as a power, so the edge of the disc lowers E by a multiple of
    R^-b, b = 2 sqrt(1/4 + j^2) with the least j (1 for j = 0)."""
    b = 2 * np.sqrt(0.25 + np.min(np.abs(momenta(n))) ** 2)
    e = {R: np.array([row[0][0] for row in levels(n, offsets, R=R, nodes=int(45 * R))]) for R in (small, large)}
    return e[large] + (e[large] - e[small]) / ((large / small) ** b - 1), e[large]


def ring(name, w):
    """The mean of D over x = 4, 6, 8 for a trap of width w: what the cone predicts for the ring of PLAN.md."""
    r = rep()
    return float(np.mean(np.interp(np.array([4, 6, 8]) / w, r["x_over_w"], r[name])))


def report():
    out = {"least_j": {str(n): float(np.min(np.abs(momenta(n)))) for n in SIDES}}
    out["tip"] = {str(n): tip_level(out["least_j"][str(n)]) for n in SIDES}
    w = float(np.sqrt(out["tip"]["6"] / 3))                 # the level goes as kappa^(1/3), so kappa <d^2> is a third of it
    out["flat_width"], out["x_over_w"] = w, list(OFFSETS)
    out["levels"], out["levels_in_the_large_disc"] = {}, {}
    for n in SIDES:
        a, b = without_edge(n, [o * w for o in OFFSETS])
        out["levels"][str(n)], out["levels_in_the_large_disc"][str(n)] = [float(v) for v in a], [float(v) for v in b]
    flat = out["tip"]["6"]
    out["share"] = {k: [1 - v / flat for v in rows] for k, rows in out["levels"].items()}
    out["tip_share"] = {k: 1 - v / flat for k, v in out["tip"].items()}
    out["energy_on_the_plane"] = flat_profile(OFFSETS)
    s = {k: np.array(v) for k, v in out["share"].items()}
    out["D_five_seven"], out["D_four_eight"] = [float(v) for v in s["5"] - s["7"]], [float(v) for v in s["4"] - s["8"]]
    return out


_R = {}


def rep():
    if not _R:
        _R.update(json.load(open(os.path.join(HERE, "results_cone.json"))))
    return _R


def test_the_turn():
    """The turn by pi/3 about a face, on the zero-energy waves of a 6 by 6 honeycomb torus."""
    L = 6
    a1, a2 = np.array([1.0, 0.0]), np.array([0.5, np.sqrt(3) / 2])
    pos = np.array([x * a1 + y * a2 + s * (a1 + a2) / 3 for x in range(L) for y in range(L) for s in (1, 2)])
    M = np.linalg.inv(np.array([a1, a2]).T)

    def index(p):
        c = np.round(3 * (M @ p)).astype(int) % (3 * L)
        return key[tuple(c)]
    key = {tuple(np.round(3 * (M @ p)).astype(int) % (3 * L)): i for i, p in enumerate(pos)}
    N = len(pos)
    H = np.zeros((N, N))
    for i, p in enumerate(pos):
        s = 1 if i % 2 == 0 else -1                        # sites of the two kinds have opposite bonds
        for d in ((a1 + a2) / 3, (a2 - 2 * a1) / 3, (a1 - 2 * a2) / 3):
            H[i, index(p + s * d)] = -1.0
    assert np.allclose(H, H.T) and np.all(H.sum(1) == -3)
    c, s = np.cos(np.pi / 3), np.sin(np.pi / 3)
    T = np.zeros((N, N))
    for i, p in enumerate(pos):
        T[index(np.array([[c, -s], [s, c]]) @ p), i] = 1.0
    assert np.allclose(T @ H, H @ T)
    e, U = np.linalg.eigh(H)
    Z = U[:, np.abs(e) < 1e-9]
    assert Z.shape[1] == 4
    found = np.sort(np.angle(np.linalg.eigvals(Z.T @ T @ Z)))
    assert np.allclose(found, np.array([-2, -1, 1, 2]) * np.pi / 3)


def test_the_tip_equation():
    assert abs(tip_level(0.0) + ai_zeros(1)[0][0]) < 1e-6
    for n in SIDES:                                       # the equation against the basis of waves, two separate computations
        assert abs(rep()["levels"][str(n)][0] / rep()["tip"][str(n)] - 1) < 2e-3


def test_the_plane_is_flat():
    e = rep()["levels"]["6"]
    assert max(e) - min(e) < 2e-3 * e[0]


def test_what_the_cone_predicts():
    t = rep()["tip"]
    assert t["4"] == t["8"] < t["7"] < t["5"] < t["6"]
    r = rep()
    assert abs(r["tip_share"]["5"] - r["tip_share"]["7"] + 0.0169) < 1e-4 and abs(r["D_four_eight"][0]) < 1e-9
    assert min(r["D_four_eight"][1:]) > 0 and min(r["D_five_seven"][1:]) > 0      # off the tip, the sign of the target
    assert np.argmax(r["energy_on_the_plane"]) == 0                               # and the energy is densest at the centre


def run_tests():
    names = [k for k in sorted(globals()) if k.startswith("test_")]
    for k in names:
        globals()[k]()
        print("ok  ", k)
    print(len(names), "tests passed")


def main(argv):
    if "--tests-only" not in argv:
        _R.update(report())
        with open(os.path.join(HERE, "results_cone.json"), "w") as f:
            json.dump(_R, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
