#!/usr/bin/env python3
"""
toymodel_v18, stage S2: one probe, two fields.

A source in a superposition of two places gives a probe two clock fields, N_1 and N_2.  The probe is the massive particle
of S1 (`t18_equivalence.py` B2: H = N(x) h(k), h = sqrt(M^2 + 4 t^2 sin^2 k)), started in the same packet in both
branches.  With N_i = 1 + alpha_i (x - x_c):  gamma_i = 4 t^2 alpha_i is the free-fall acceleration in branch i,
m = M / 4 t^2 the inertial mass, and x_c the point where the two clocks agree.

Definition.  O(t) = <psi_1(t) | psi_2(t)> is the overlap of the probe's two branch states.  Its modulus is what the probe
does to the source's superposition if the probe is traced out (the quantity of the decoherence argument).  An
*identification* of the two branches is a choice of x_c (where the clocks are set equal) and of a common frame.

Continuum, low velocity (Exact algebra, from the transformation checked in S1 B4):

        O(t) = exp( i phi(t) ) I(dgamma, t),     I real,     dgamma = gamma_2 - gamma_1,
        phi(t) = M dalpha (x_c - x_0) t  +  m (gamma_2^2 - gamma_1^2) t^3 / 12,
        -ln I = dgamma^2 ( m^2 sigma^2 t^2 / 2 + t^4 / 32 sigma^2 )        (packet of width sigma, before it spreads).

Results on the chain (Numeric):
  1. The modulus depends on the difference of the fields only.  Four pairs with the same dalpha = 2e-4 and mean fields
     from 0 to 5e-4 give |O| equal to 1.4e-6 at every time up to t = 150 (|O| falls to 0.814 there).  Clock offsets
     x_c = 0 and 50 give the same |O| to 2.5e-6.  This is closer than the 1 to 3% of S1 B4, because here two solutions
     in fields are compared with each other and the low-velocity transformation is not used.
  2. -ln|O| is quadratic in the difference: at t = 100 the values for dalpha = 1, 2, 4 (x 1e-4) are 0.02132, 0.08529,
     0.34123, ratios 1 : 4.000 : 16.00; they are 1.003 of the formula above and 1.001 of the transformed flat solution.
  3. The phase depends on the identification.  For the symmetric pair (-1e-4, +1e-4) with x_c at the packet it is zero
     (below 1e-13 rad).  A mean field adds the cubic term, measured at 1.0000 of m (gamma_2^2 - gamma_1^2) / 12 for three
     pairs.  Moving x_c by 50 sites adds a term linear in t, measured at 1.001 of M dalpha x_c: a relative energy of
     the two branches that exists only because of where the clocks were set equal.

Reading.  What every identification agrees on is a function of (g_2 - g_1)^2, the quantity Penrose integrates over space
to get E_G.  What they disagree on is the relative energy of the two branches, by M dalpha times the distance between
the probe and the point where the clocks are set equal.  In Newtonian gravity that point is fixed at infinity; a toy with
only a local clock field has no such point, and then the relative energy of two branches is not defined.  The plan's
failing condition for S2 (the mismatch depends on the identification and not on the field difference) is met by the
phase and not by the modulus.

For S3 this fixes the definition: the invariant of two field configurations is sum over space of (g_1 - g_2)^2, and the
probe's own decoherence exponent has the same integrand with the weight m^2 sigma^2 t^2 / 2 in place of a constant.

Run:  python3 t18_two_fields.py    (`--tests-only` for the checks only)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_equivalence as E   # noqa: E402

L, M, SIGMA, TH = 900, 1.0, 20.0, 1.0
MASS = M / (4 * TH * TH)
_EV = {}


def evolver(alpha, xc=0.0):
    key = (alpha, xc)
    if key not in _EV:
        H, x = E.dirac_chain(lambda y: 1 + alpha * (y - xc), L, M)
        _EV[key] = (E.Evolver(H), x)
    return _EV[key]


def packet():
    ev, x = evolver(0.0)
    return ev.positive(E.dirac_packet(x, 0.0, 0.0, SIGMA, M))


def overlap(a1, a2, times, xc=0.0):
    psi0 = packet()
    e1, _ = evolver(a1, xc)
    e2, _ = evolver(a2, xc)
    return np.array([np.vdot(e1.at(psi0, t), e2.at(psi0, t)) for t in times])


def transformed_flat(alpha, t):
    """The flat solution carried to the field alpha by the low-velocity free-fall transformation (S1 B4)."""
    ev, x = evolver(0.0)
    pf = ev.at(packet(), t)
    gam = 4 * TH * TH * alpha
    out = np.empty_like(pf)
    for s in (0, 1):
        out[s::2] = E.shift(pf[s::2], gam * t * t / 2) * np.exp(-1j * MASS * gam * x * t - 1j * MASS * gam ** 2 * t ** 3 / 6)
    return out


def formula(dalpha, t):
    dg = 4 * TH * TH * dalpha
    return dg ** 2 * (MASS ** 2 * SIGMA ** 2 * t ** 2 / 2 + t ** 4 / (32 * SIGMA ** 2))


def report():
    ts = np.linspace(10, 150, 15)
    d = 2e-4
    pairs = [(-1e-4, 1e-4), (0.0, 2e-4), (2e-4, 4e-4), (4e-4, 6e-4)]
    O = {p: overlap(p[0], p[1], ts) for p in pairs}
    ref = np.abs(O[pairs[0]])
    mod_spread = max(float(np.abs(np.abs(O[p]) - ref).max()) for p in pairs)
    # phases: cubic coefficient against m (g2^2 - g1^2) / 12
    cubic = []
    for p in pairs[1:]:
        ph = np.unwrap(np.angle(O[p]))
        c1, c3 = np.linalg.lstsq(np.vstack([ts, ts ** 3]).T, ph, rcond=None)[0]
        g1, g2 = 4 * p[0], 4 * p[1]
        cubic.append({"pair": p, "c3_ratio": float(c3 / (MASS * (g2 ** 2 - g1 ** 2) / 12)), "c1": float(c1)})
    sym_phase = float(np.abs(np.angle(O[pairs[0]])).max())
    # the clock offset
    xc = 50.0
    Oc = overlap(-1e-4, 1e-4, ts, xc=xc)
    ph = np.unwrap(np.angle(Oc))
    c1, c3 = np.linalg.lstsq(np.vstack([ts, ts ** 3]).T, ph, rcond=None)[0]
    offset = {"xc": xc, "c1_ratio": float(c1 / (M * d * xc)), "modulus_diff": float(np.abs(np.abs(Oc) - ref).max())}
    # quadratic law at t = 100
    t0 = 100.0
    quad = []
    for da in (1e-4, 2e-4, 4e-4):
        o = overlap(-da / 2, da / 2, [t0])[0]
        tf = np.vdot(transformed_flat(-da / 2, t0), transformed_flat(da / 2, t0))
        quad.append({"dalpha": da, "minus_ln": float(-math.log(abs(o))), "formula": float(formula(da, t0)),
                     "transformed_flat": float(-math.log(abs(tf)))})
    return {"times": ts.tolist(), "modulus": ref.tolist(), "modulus_spread_over_mean_fields": mod_spread,
            "symmetric_pair_max_phase": sym_phase, "cubic": cubic, "offset": offset, "quadratic": quad}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_modulus_depends_on_the_difference_only():
    r = rep()
    assert r["modulus_spread_over_mean_fields"] < 2e-3 and r["offset"]["modulus_diff"] < 1e-4
    assert r["modulus"][-1] < 0.9


def test_exponent_is_quadratic_in_the_difference():
    q = rep()["quadratic"]
    assert abs(q[1]["minus_ln"] / q[0]["minus_ln"] - 4) < 0.05 and abs(q[2]["minus_ln"] / q[0]["minus_ln"] - 16) < 0.3
    for row in q:
        assert abs(row["minus_ln"] / row["formula"] - 1) < 0.06
        assert abs(row["minus_ln"] / row["transformed_flat"] - 1) < 0.02


def test_phase_depends_on_the_identification():
    r = rep()
    assert r["symmetric_pair_max_phase"] < 1e-3
    for c in r["cubic"]:
        assert abs(c["c3_ratio"] - 1) < 0.05
    assert abs(r["offset"]["c1_ratio"] - 1) < 0.01


def run_tests():
    tests = [test_modulus_depends_on_the_difference_only, test_exponent_is_quadratic_in_the_difference,
             test_phase_depends_on_the_identification]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print("modulus |O| at t = %s" % [round(t) for t in r["times"][::2]])
    print("            %s" % [round(v, 4) for v in r["modulus"][::2]])
    print("spread of |O| over four mean fields: %.2e;  over the clock offset: %.2e" % (
        r["modulus_spread_over_mean_fields"], r["offset"]["modulus_diff"]))
    print("symmetric pair, largest phase: %.2e rad" % r["symmetric_pair_max_phase"])
    for c in r["cubic"]:
        print("pair %s: cubic coefficient / (m (g2^2 - g1^2) / 12) = %.4f, linear rate %.2e" % (c["pair"], c["c3_ratio"], c["c1"]))
    print("clock offset %.0f: linear rate / (M dalpha x_c) = %.4f" % (r["offset"]["xc"], r["offset"]["c1_ratio"]))
    for q in r["quadratic"]:
        print("dalpha %.0e: -ln|O| = %.5f, formula %.5f, transformed flat %.5f" % (q["dalpha"], q["minus_ln"], q["formula"],
                                                                              q["transformed_flat"]))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_two_fields.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
