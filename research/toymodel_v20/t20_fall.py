#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (sixth test): does the lapse attract, and with the same constant?

t20_backreaction.py: a link variable that scales the whole local energy (a lapse, N_k = 1 + lam phi_k) follows the
relative entropy of the region at every distance, with dN at a cut = (g / c) x S_rel, g = lam^2 / K.  A constant
that appears in one relation is a definition.  Here: whether the same g appears where it could differ, in the
attraction of two excitations and in the fall of a wave packet.

Kill condition (set before the run): the route stops if excitations do not attract, if a packet does not fall
toward the lower lapse, or if the constant in either differs from g beyond the accuracy of the computation.

Definitions.  Ising chain of t20_heat.py.  Static part: N = 120, h = 2, K = 1, lam = 0.3 (g = 0.09), the matter's
answer R of t20_backreaction.py included, the link field held at zero on the two end bonds (so that the energy is
a minimum over phi; the retarded data of t20_backreaction.py are not a minimum problem).  Two excitations, each
the unitary of t20_relative.py, placed symmetrically about the middle at separation s; E_1 = E_2 = E their added
energies.  The interaction energy is the part of the minimum of the energy that depends on both.
Fall: a lapse N(x) = 1 + a (x - x_c) with a = 0.002, a one-particle Gaussian packet at rest at x_c (built from the
excitations of the chain with that lapse, with the phase of an excitation of zero momentum); X(t) the centre of
its probability; the acceleration is twice the coefficient of t^2 in a fit over 0 <= t <= 20.

Exact statements (first order in the fields)
  E1  The interaction energy of two excitations at separation s, far from the ends, is (g / 2) E_1 E_2 |s| + const:
      a constant attraction F = (g / 2) E_1 E_2, the Newtonian force of one space dimension.  With the field held at
      zero at the two ends of a stretch of n bonds it is F = (g / 2) E_1 E_2 (1 - s / n).
  E2  With H = N(x) e(k), a packet in a lapse of gradient a accelerates by - a <e e'' - e'^2>, the mean over its
      momenta, e(k) = 2 sqrt(1 + h^2 - 2 h cos k).  At rest this is - a D / m, with D = 2 (h - 1) the gap and
      1 / m = 2 h / (h - 1): D / m = 4 h, the square of the speed 2 sqrt(h) in the low-momentum form
      e^2 = D^2 + 4 h k^2.  So the weight of a slow packet is its rest energy and its inertia is D over that speed
      squared, at every h.

Results (see results_fall.json)
  1. (Numeric) Attraction.  E = 0.7431, n = 118; force from the interaction energy against (g / 2) E^2 (1 - s / 118):
            separation s          10          20          30          40          60
            force                 0.022740    0.020635    0.018529    0.016424    0.012213
            formula               0.022740    0.020635    0.018529    0.016423    0.012212
     Largest relative difference 2.3e-5; the interaction energy rises with separation at every s (attraction).
  2. (Numeric) Fall.  Acceleration over the gradient a:
            h (width of packet)   2 (40)      1.25 (40)   1.05 (120)  2 (10)      1.25 (10)   1.05 (10)
            measured              -7.909      -4.910      -4.064      -7.750      -4.199      -0.609
            from its momenta      -7.989      -4.938      -4.083      -7.826      -4.217      -0.607
            - 4 h                 -8          -5          -4.2        -8          -5          -4.2
     Measured and the value from the packet's own momenta agree to 1 per cent in all six.  The wide packets
     approach - 4 h; the narrow ones fall less, and near the critical point hardly at all.
  3. (Exact) The same constant three times.  With N - 1 = lam phi: the lapse at a cut is (g / c) S_rel
     (t20_backreaction.py); two excitations attract with (g / 2) E_1 E_2; a slow packet near an excitation of
     energy E falls with acceleration (g / 2) E D / m, so the force on it is (g / 2) E D: its rest energy D takes
     the place of E_2.

Reading.  The kill condition is not met.  The lapse that follows the relative entropy also makes energy attract
energy, with the Newtonian law of one dimension, and makes a packet fall toward energy; one constant g = lam^2 / K
appears in all three.  The weight of a slow packet is its rest energy, at every h: the equivalence of weight and
inertia holds for the lattice matter at low momentum, with the speed 2 sqrt(h) of its own dispersion.  It is the
lattice's equivalence, not a universal one: a packet with a spread of momenta falls less (the fast parts of it
do not fall in these coordinates, as light does not), and at momenta of order one the dispersion is not the
relativistic one.  The speed 2 sqrt(h) is also not exactly the one in the temperature of t20_heat.py:
2 pi / (2 sqrt(h)) is 2.221, 2.810, 3.066 for h = 2, 1.25, 1.05 against c = 2.157, 2.801, 3.065; they agree at the
critical point.  All of it is first order, static in the link, in one dimension, with the link's own energy and
coupling put in by hand.

Run:  python3 t20_fall.py    (`--tests-only` for the checks only; about fifteen seconds)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_heat as HT  # noqa: E402
import t20_backreaction as BR  # noqa: E402

LAM, K = 0.3, 1.0
SEPS = (10, 20, 30, 40, 60)


# ---------------------------------------------------------------------------------------------- attraction
def rotated(G0, x0):
    n = G0.shape[0]
    O = np.eye(n)
    a, b = 2 * x0, 2 * x0 + 2
    c, s = math.cos(BR.THETA), math.sin(BR.THETA)
    O[a, a], O[b, b], O[a, b], O[b, a] = c, c, -s, s
    return O @ G0 @ O.T


def attraction():
    N = BR.N
    n = N - 1
    G0 = HT.gaussian(BR.majorana(np.ones(N), np.ones(N - 1)))
    e0 = BR.source(G0, "lapse")
    R = BR.response("lapse")
    L = 2 * np.eye(n) - np.eye(n, k=1) - np.eye(n, k=-1)
    M = K * L + LAM ** 2 * R
    inner = np.arange(1, n - 1)                                    # phi = 0 on the two end bonds

    def field(de):
        phi = np.zeros(n)
        phi[inner] = np.linalg.solve(M[np.ix_(inner, inner)], -LAM * de[inner])
        return phi

    def cross(s):
        x1, x2 = N // 2 - s // 2 - 1, N // 2 + s // 2 - 1          # bond of each excitation's first site; separation s
        d1 = BR.source(rotated(G0, x1), "lapse") - e0
        d2 = BR.source(rotated(G0, x2), "lapse") - e0
        return LAM * float(field(d1) @ d2), float(d1.sum()), float(d2.sum())

    rows = []
    g = LAM ** 2 / K
    for s in SEPS:
        up, E1, E2 = cross(s + 2)
        dn, _, _ = cross(s - 2)
        mid, _, _ = cross(s)
        # the field vanishes on bonds 0 and n - 1: a stretch of n - 1 = 118 bonds
        rows.append({"s": s, "E": E1, "force": (up - dn) / 4, "formula": g / 2 * E1 * E2 * (1 - s / (n - 1)),
                     "interaction_energy": mid, "rises": bool(up > mid > dn)})
    return {"g": g, "clamped_bonds": n - 1, "rows": rows}


# ---------------------------------------------------------------------------------------------- fall
def fall(h, N=240, a=0.002, w=10.0, T=20.0, steps=41):
    xc = N // 2
    A = np.zeros((2 * N, 2 * N))
    for j in range(N):
        A[2 * j, 2 * j + 1] = 2 * h * (1 + a * (j - xc))
        if j < N - 1:
            A[2 * j + 1, 2 * j + 2] = 2.0 * (1 + a * (j + 0.5 - xc))
    A = A - A.T
    e, U = np.linalg.eigh(1j * A)
    Up, ep = U[:, e > 0], e[e > 0]
    pos = np.repeat(np.arange(N), 2).astype(float)
    env = np.exp(-(pos - xc) ** 2 / (2 * w * w))
    # at rest: the two Majorana components of a site carry the relative phase of the excitation of zero momentum,
    # which is +i or -i; the right sign is the one the excitations of the chain accept (the other is the hole)
    amps = [Up.conj().T @ (env * np.where(np.arange(2 * N) % 2 == 0, 1.0, sg * 1j)) for sg in (1, -1)]
    amp = max(amps, key=np.linalg.norm)
    amp = amp / np.linalg.norm(amp)
    ts = np.linspace(0, T, steps)
    X = []
    for t in ts:
        u = Up @ (amp * np.exp(-1j * ep * t))                      # g(t) = exp(A t) g: each mode turns at its energy
        p = np.abs(u) ** 2
        X.append(float(np.sum(pos * p) / np.sum(p)))
    coef = np.polyfit(ts, np.array(X), 2)
    # the packet's momenta, and the acceleration - a <e e'' - e'^2> that H = N(x) e(k), e(k) = 2 sqrt(1 + h^2 - 2 h cos k), gives them
    u0 = Up @ amp
    P = np.abs(np.fft.fft(u0[0::2])) ** 2 + np.abs(np.fft.fft(u0[1::2])) ** 2
    k = 2 * np.pi * np.fft.fftfreq(N)
    f = 1 + h * h - 2 * h * np.cos(k)
    e1 = 2 * h * np.sin(k) / np.sqrt(f)
    ee2 = 2 * np.sqrt(f) * (2 * h * np.cos(k) / np.sqrt(f) - 2 * h * h * np.sin(k) ** 2 / f ** 1.5) - e1 ** 2
    return {"h": h, "N": N, "width": w, "acceleration_over_a": float(2 * coef[0] / a),
            "from_dispersion": float(-np.sum(P * ee2) / np.sum(P)), "minus_4h": -4 * h,
            "initial_velocity": float(coef[1]), "moved": float(X[-1] - X[0])}


# ---------------------------------------------------------------------------------------------- report
def report():
    r = {"attraction": attraction(),
         "fall": [fall(2.0), fall(1.25), fall(1.05), fall(2.0, N=480, w=40.0), fall(1.25, N=480, w=40.0), fall(1.05, N=960, w=120.0)]}
    print(json.dumps(r, indent=1))
    return r


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_energy_attracts_energy_with_the_same_constant():
    rows = rep()["attraction"]["rows"]
    assert all(x["rises"] and x["force"] > 0 for x in rows)
    assert all(abs(x["force"] / x["formula"] - 1) < 1e-3 for x in rows)


def test_a_packet_falls_toward_the_lower_lapse():
    for x in rep()["fall"]:
        assert x["acceleration_over_a"] < 0 and x["moved"] < 0
        assert abs(x["acceleration_over_a"] / x["from_dispersion"] - 1) < 0.02
        assert abs(x["initial_velocity"]) < 2e-3
    wide = rep()["fall"][3:]
    assert all(abs(x["acceleration_over_a"] / x["minus_4h"] - 1) < 0.05 for x in wide)


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_fall.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
