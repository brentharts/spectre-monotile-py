#!/usr/bin/env python3
"""
toymodel_v18, stage S14: the fall of Lockwood's planar particle (LOCKWOOD_MONOTILE_MASS.md, C1 and C3).

J. Lockwood's note (26 Dec 2026, page 4) proposes one Majorana mode per vertex of the triangular lattice with signed hops
at lengths a and sqrt 3 a and no on-site term.  Its band is E = 2 |t f + s g|, with a gap sqrt 3 |t - 2 s| and an isotropic
p^2 term.  S1 needed matter with a rest energy and put one in by hand.  Here that model is built in real space from the
note's sign rule, checked against the note's formulas, and dropped in a clock gradient.

Real-space rule (Definition, from the note; a = hbar = 1).  Site (m, n) = m a_1 + n a_2.  Forward hops and their signs:
    range a        (+1, 0): +1      (0, +1): (-1)^m      (-1, +1): -(-1)^m
    range sqrt 3   (+1, +1): (-1)^m     (-1, +2): +1     (-2, +1): -(-1)^m       (products of two first-range hops)
and H = i sum [amplitude x sign x (|to><from| - |from><to|)].  The third first-range sign is the one for which every
counterclockwise triangle has sign product +1 and the spectrum equals the note's formula.

Results
  1. (Exact numerics) The note's band law.  On a 12 x 12 torus the spectrum of the real-space matrix equals
     2 |t f + s g| on the torus momenta to 1e-14 (s/t = 0.3; with the other sign of the third hop it does not: 1.7).
     The minimum is sqrt 3 |t - 2 s| (0.692820 and 0.045380 at s/t = 0.3 and 0.5131).
  2. (Numeric) The note's expansion.  Around the minimum, E^2 - 3 (t - 2s)^2 = 3 (F - 6 s^2) rho^2 - sqrt 3 F rho^3 cos 3 theta
     with F = t^2 + 4 t s: fitted coefficients 1.0000 and 1.000 of these at s/t = 0.3 and 0.5131, in six directions.
  3. (Exact algebra) For H = N(x) E(k):  x''_i = N d_j N (d_i E d_j E - E d_i d_j E).  At a band minimum this is
     -(1/2) Hess(E^2) N grad N = -v^2 N grad N with v^2 = 3 (t^2 + 4 t s - 6 s^2): towards the slow clocks, at a rate that
     does not contain the gap.  The isotropy the note proves at second order is exactly what makes the fall at rest
     independent of direction.
  4. (Numeric) On the lattice.  A packet at rest in a valley, on a strip with the clock N = 1 + beta m multiplying every
     hop, accelerates at 0.9996, 0.9992, 0.9971 and 1.0020 of -4 beta (t^2 + 4 t s - 6 s^2) (in the coordinate m) for
     s/t = 0.2, 0.3, 0.4 and 0.5131, whose gaps are 1.04, 0.69, 0.35 and 0.045.  A rest energy made of hops falls like a
     rest energy put in by hand (S1), and the clock needed no separate rule for it: it multiplies the hops and so the gap.
     The packet has to be wide against the Compton length: with a width of 20 sites the first three runs give 0.99, 0.98, 0.94,
     the factor 1 - 2 <u^2> of item 3 for the speeds inside the packet.
  5. (Numeric, from the exact band) Beyond rest the two valleys do not fall alike.  For the same velocity, a fraction
     of the limiting speed, the fall tensors of the two valleys differ by (largest entry, in units of v^2)
            speed / v                   0.05      0.1       0.2
            s/t = 0.3,    along a_1     0.071     0.144     0.294
            s/t = 0.3,    30 degrees    0.062     0.124     0.255
            s/t = 0.5131, along a_1     0.0078    0.0156    0.0316
            s/t = 0.5131, 30 degrees    0.0067    0.0135    0.0274
     and each valley is half of that away from the relativistic tensor 2 u_i u_j - delta_ij.  The difference is linear
     in the speed and equals 6.0 (along a_1) or 5.2 (at 30 degrees) times (speed / v) times
     lambda = sqrt 3 (t^2 + 4 t s) gap / v^3, which is 0.238 at s/t = 0.3 and 0.0258 at 0.5131.  lambda is the note's
     cubic term measured at the Compton momentum: a lattice spacing over a Compton length, up to a number.  It is not
     small in any one direction.
  6. (Reading) C1 and C3 of the notes hold.  The planar model can replace the two-band chain of S1 as the probe.  Its
     own test of relativity, the angular term at fixed lattice spacing, is also a test of the equivalence principle:
     the valleys are two kinds of matter that read one clock, fall alike at rest, and fall differently at first order
     in the speed, by an amount that goes to zero only as the gap does.  At the sphere's ratio it is 1.6% at a tenth
     of the limiting speed.

Not done: a packet moving in two dimensions on the lattice (item 5 is from the band, not from an evolution); the
noise of Rule D on this particle; the dependence of t and s on the clock (C2), which needs the corner model.

Run:  python3 t18_planar.py    (`--tests-only` for the checks only; about 2 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

# forward hops: (dm, dn, sign as a function of the parity of m, range) ; range 1 carries t, range 2 carries s
HOPS = ((1, 0, lambda m: 1.0, 1), (0, 1, lambda m: (-1.0) ** m, 1), (-1, 1, lambda m: -((-1.0) ** m), 1),
        (1, 1, lambda m: (-1.0) ** m, 2), (-1, 2, lambda m: 1.0, 2), (-2, 1, lambda m: -((-1.0) ** m), 2))


def band(u, v, t, s):
    """The note's formula: E = 2 |t f + s g|, u = k.a_1, v = k.a_2."""
    f = np.array([np.sin(u), np.cos(v - u), np.sin(v)])
    g = np.array([np.sin(2 * v - u), -np.cos(u + v), np.sin(2 * u - v)])
    return 2 * np.linalg.norm(t * f + s * g, axis=0)


def torus_hamiltonian(L, t, s, flip_third=False):
    idx = lambda m, n: (m % L) * L + (n % L)
    H = np.zeros((L * L, L * L), dtype=complex)
    for m in range(L):
        for n in range(L):
            for k, (dm, dn, sg, rng) in enumerate(HOPS):
                a = (t if rng == 1 else s) * sg(m)
                if flip_third and k in (2, 4, 5):          # the other sign of the third first-range hop, carried through its products
                    a = -a if k in (2, 5) else a
                H[idx(m + dm, n + dn), idx(m, n)] += 1j * a
                H[idx(m, n), idx(m + dm, n + dn)] += -1j * a
    return H


def torus_check(L=12, t=1.0, s=0.3):
    out = {}
    for name, flip in (("note", False), ("other_sign", True)):
        w = np.sort(np.abs(np.linalg.eigvalsh(torus_hamiltonian(L, t, s, flip))))
        E = []
        for j in range(L // 2):
            for l in range(L):
                e = float(band(2 * np.pi * j / L, 2 * np.pi * l / L, t, s))
                E += [e, e]
        out[name] = float(np.abs(w - np.sort(np.array(E))).max())
    out["gap_0.3"] = float(np.abs(np.linalg.eigvalsh(torus_hamiltonian(L, 1.0, 0.3))).min())
    out["gap_0.5131"] = float(np.abs(np.linalg.eigvalsh(torus_hamiltonian(L, 1.0, 0.5131))).min())
    return out


def expansion_check(t, s):
    """Fit E^2 - 3 (t - 2s)^2 = c2 rho^2 + c3(theta) rho^3 around the valley (pi/6, -pi/6)."""
    F = t * t + 4 * t * s
    r2, r3 = [], []
    for th in np.arange(6) * np.pi / 6 + 0.1:
        rho = np.array([0.004, 0.008, 0.012, 0.016])
        qx, qy = rho * math.cos(th), rho * math.sin(th)
        u = np.pi / 6 + qx
        v = -np.pi / 6 + qx / 2 + math.sqrt(3) / 2 * qy
        y = band(u, v, t, s) ** 2 - 3 * (t - 2 * s) ** 2
        c = np.linalg.lstsq(np.vstack([rho ** 2, rho ** 3, rho ** 4]).T, y, rcond=None)[0]
        r2.append(c[0] / (3 * (F - 6 * s * s)))
        r3.append(c[1] / (-math.sqrt(3) * F * math.cos(3 * th)))
    return {"quadratic": [float(min(r2)), float(max(r2))], "cubic": [float(min(r3)), float(max(r3))]}


# ---------------------------------------------------------------------------------------------
# a strip: Bloch phase v along a_2, open along m, the clock on every hop
# ---------------------------------------------------------------------------------------------
def strip_hamiltonian(Lm, v, t, s, beta=0.0, periodic=False):
    H = np.zeros((Lm, Lm), dtype=complex)
    m0 = Lm / 2
    for m in range(Lm):
        for dm, dn, sg, rng in HOPS:
            m2 = m + dm
            if periodic:
                m2 %= Lm
            elif not 0 <= m2 < Lm:
                continue
            a = (t if rng == 1 else s) * sg(m) * (1 + beta * ((m + m + dm) / 2 - m0)) * np.exp(-1j * v * dn)
            H[m2, m] += 1j * a
            H[m, m2] += np.conj(1j * a)
    return H


def strip_check(t=1.0, s=0.3, Lm=48, v=-np.pi / 6):
    w = np.sort(np.abs(np.linalg.eigvalsh(strip_hamiltonian(Lm, v, t, s, periodic=True))))
    E = np.sort(np.array([float(band(2 * np.pi * j / Lm, v, t, s)) for j in range(Lm // 2) for _ in (0, 1)]))
    return float(np.abs(w - E).max())


def fall(t, s, Lm=400, sigma=20.0, beta=2e-4, T=60.0, v=-np.pi / 6, u0=np.pi / 6, steps=25):
    Hf = strip_hamiltonian(Lm, v, t, s)
    Hg = strip_hamiltonian(Lm, v, t, s, beta)
    m = np.arange(Lm)
    w, V = np.linalg.eigh(Hf)
    Vp = V[:, w > 0]                              # the positive branch
    Vel = 1j * (Hf * (m[None, :] - m[:, None]))   # i [H, m]

    def packet(u):
        psi = Vp @ (Vp.conj().T @ np.exp(-(m - Lm / 2) ** 2 / (4 * sigma ** 2) + 1j * u * m))
        psi /= np.linalg.norm(psi)
        return psi, float(np.real(psi.conj() @ Vel @ psi))

    a, b = u0 - 0.02, u0 + 0.02                   # the packet is put at rest: its mean velocity is zero
    fa, fb = packet(a)[1], packet(b)[1]
    for _ in range(60):
        c = (a * fb - b * fa) / (fb - fa)
        psi0, fc = packet(c)
        a, fa, b, fb = b, fb, c, fc
        if abs(fc) < 1e-10 or fa == fb:
            break
    wg, Vg = np.linalg.eigh(Hg)
    cg = Vg.conj().T @ psi0
    ts = np.linspace(0, T, steps)
    xs = [float((np.abs(Vg @ (np.exp(-1j * wg * tt) * cg)) ** 2 * m).sum()) for tt in ts]
    acc = 2 * np.polyfit(ts, xs, 4)[-3]
    pred = -4 * beta * (t * t + 4 * t * s - 6 * s * s)
    return {"s": s, "gap": math.sqrt(3) * abs(t - 2 * s), "acceleration": float(acc), "predicted": pred, "ratio": float(acc / pred),
            "velocity_at_0": float(np.polyfit(ts, xs, 4)[-2]), "u_shift": float(c - u0)}


# ---------------------------------------------------------------------------------------------
# the fall tensor from the exact band, in the two valleys
# ---------------------------------------------------------------------------------------------
def energy_xy(kx, ky, t, s):
    return float(band(kx, kx / 2 + math.sqrt(3) / 2 * ky, t, s))


def grad_hess(k, t, s, h=1e-4):
    E = lambda a, b: energy_xy(k[0] + a, k[1] + b, t, s)
    g = np.array([(E(h, 0) - E(-h, 0)) / (2 * h), (E(0, h) - E(0, -h)) / (2 * h)])
    H = np.array([[(E(h, 0) - 2 * E(0, 0) + E(-h, 0)) / h ** 2, (E(h, h) - E(h, -h) - E(-h, h) + E(-h, -h)) / (4 * h * h)],
                  [0, (E(0, h) - 2 * E(0, 0) + E(0, -h)) / h ** 2]])
    H[1, 0] = H[0, 1]
    return E(0, 0), g, H


def fall_tensor(valley, speed_fraction, theta, t, s):
    """B_ij = d_i E d_j E - E d_i d_j E at the momentum where the group velocity is the given one."""
    v2 = 3 * (t * t + 4 * t * s - 6 * s * s)
    K = np.array([np.pi / 6, -np.pi / (2 * math.sqrt(3))]) * valley    # (u, v) = +-(pi/6, -pi/6) in Cartesian k
    target = speed_fraction * math.sqrt(v2) * np.array([math.cos(theta), math.sin(theta)])
    q = np.zeros(2)
    for _ in range(40):                                                # Newton on grad E = target
        _, g, H = grad_hess(K + q, t, s)
        q = q - np.linalg.solve(H, g - target)
    E, g, H = grad_hess(K + q, t, s)
    return (np.outer(g, g) - E * H) / v2, float(np.linalg.norm(g - target)), float(np.linalg.norm(q))


def valley_difference(t, s, speed_fraction, theta):
    Bp, e1, q1 = fall_tensor(+1, speed_fraction, theta, t, s)
    Bm, e2, q2 = fall_tensor(-1, speed_fraction, theta, t, s)
    u = speed_fraction * np.array([math.cos(theta), math.sin(theta)])
    rel = 2 * np.outer(u, u) - np.eye(2)                               # the relativistic tensor in units of v^2
    return {"s": s, "speed": speed_fraction, "theta": theta, "valley_difference": float(np.abs(Bp - Bm).max()),
            "from_relativistic": float(max(np.abs(Bp - rel).max(), np.abs(Bm - rel).max())), "newton_residual": max(e1, e2), "rho": max(q1, q2)}


def report():
    out = {"torus": torus_check(), "strip_check": strip_check(),
           "expansion": {str(s): expansion_check(1.0, s) for s in (0.3, 0.5131)},
           "fall": [fall(1.0, s, Lm=1200, sigma=100.0) for s in (0.2, 0.3, 0.4)] + [fall(1.0, 0.5131, Lm=4000, sigma=500.0, beta=5e-5, T=120.0)],
           "valleys": [valley_difference(1.0, s, f, th) for s in (0.3, 0.5131) for th in (0.0, np.pi / 6) for f in (0.05, 0.1, 0.2)]}
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_real_space_rule_gives_the_notes_band():
    r = rep()
    assert r["torus"]["note"] < 1e-12 and r["torus"]["other_sign"] > 0.5 and r["strip_check"] < 1e-12
    assert abs(r["torus"]["gap_0.3"] - math.sqrt(3) * 0.4) < 1e-12
    assert abs(r["torus"]["gap_0.5131"] - math.sqrt(3) * abs(1 - 2 * 0.5131)) < 1e-12


def test_the_notes_expansion():
    for e in rep()["expansion"].values():
        assert abs(e["quadratic"][0] - 1) < 1e-3 and abs(e["quadratic"][1] - 1) < 1e-3
        assert abs(e["cubic"][0] - 1) < 0.02 and abs(e["cubic"][1] - 1) < 0.02


def test_fall_at_rest_does_not_contain_the_gap():
    f = rep()["fall"]
    assert max(x["gap"] for x in f) > 20 * min(x["gap"] for x in f)
    for x in f:
        assert abs(x["ratio"] - 1) < 0.02 and x["acceleration"] < 0 and abs(x["velocity_at_0"]) < 1e-3


def test_valleys_fall_differently_when_moving():
    v = rep()["valleys"]
    for x in v:
        assert x["newton_residual"] < 1e-8
    lam = lambda s_: math.sqrt(3) * (1 + 4 * s_) * math.sqrt(3) * abs(1 - 2 * s_) / (3 * (1 + 4 * s_ - 6 * s_ * s_)) ** 1.5
    for x in v:
        c = x["valley_difference"] / (x["speed"] * lam(x["s"]))        # linear in the speed, set by sqrt3 F gap / v^3
        assert 5.0 < c < 6.6, c
        assert abs(x["from_relativistic"] / x["valley_difference"] - 0.5) < 0.05


def run_tests():
    tests = [test_real_space_rule_gives_the_notes_band, test_the_notes_expansion, test_fall_at_rest_does_not_contain_the_gap,
             test_valleys_fall_differently_when_moving]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print("torus", r["torus"], "strip", r["strip_check"])
    print("expansion", r["expansion"])
    for f in r["fall"]:
        print("fall", {k: round(v, 6) for k, v in f.items()})
    for v in r["valleys"]:
        print("valleys", {k: (round(x, 5) if isinstance(x, float) else x) for k, x in v.items()})
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_planar.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
