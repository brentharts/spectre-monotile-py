#!/usr/bin/env python3
"""
toymodel_v19, stage S3: a body that moves, and a field that could carry momentum.  The trade-off of v18 again.

v18's Result 24 (S20): among rules built on the mass density alone, none gives reduction, the same law in every frame
and bounded energy together; its open test (Q7) was a field with its own state that carries the momentum.  S1 and S2
gave the field a state.  Here the body moves.

Definitions.  A free body of mass m on a ring of length Lr, momenta p = 2 pi j / Lr, E = p^2 / 2m, v = p / m.  A field
with speed c on the same ring; mode q has the static weight C_q = (G / Lr) exp(-q^2 ell^2) / q^2 (a choice).  The
density of the body in mode q is monitored with strength lam C_q / 2 and its record is the source of the field, as
in S1.  A kick of momentum +-q changes the body's energy by  w = +- q v + q^2 / 2m,  and the field answers at that
frequency with  f(w) = 1 / (1 - (w / c q)^2),  real for |w| < c q.  The rate of a kick (S1's formula, slow rule) is
      Gamma_q(w) = (C_q / 2) ( lam + f(w)^2 / lam - 2 Im f(w) ) .

Argument.
  (a) A body in uniform motion does not radiate: Im f = 0 for |w| < c q, that is for v + q / 2m < c.  So there is
      no friction at all below the speed of the field.  The term that cooled in v18 is absent, not small.
  (b) What is left is Rule D with a noise that depends on the speed.  The record's noise, carried by the field, is
      felt by the body stronger by f^2 = 1 / (1 - v^2/c^2)^2.  The body's momentum diffuses at
            D(v) = sum_q q^2 C_q ( lam + gamma^4 / lam ) ,     gamma^2 = 1 / (1 - v^2 / c^2)   (q << m c) ,
      which differs between frames at second order in v / c.
  (c) The rates are equal for a kick and its reverse, so the momentum obeys  dP/dt = (1/2) d/dp ( D dP/dp ):  no
      force, a flat stationary measure, and a mean momentum that drifts at  A = (1/2) dD/dp
            A = ( 2 v gamma^6 / (m c^2 lam) ) sum_q q^2 C_q ,
      first order in v, forwards, and proportional to 1 / m (an acceleration proportional to 1 / m^2).
  (d) Momentum is not kept.  The force of the field on the body and the body's signal in the field's source obey the
      third law.  The noise of the record does not: it is in the source of the field and comes from no body.  For a
      cutoff in wavenumber it puts energy into every mode at a rate that does not depend on v (white noise times a
      phase is white) and no net momentum, so nothing balances the drift of (c).

Results (Lr = 20 pi, ell = 1, G = 1, lam = 1, c = 1 unless said; 20 modes, q up to 2; sums over q exactly)
  1. (Exact numerics) No radiation below c: the largest |w| / c q over the modes is 0.8 for the speeds used, so
     Im f = 0 and Gamma is Rule D's rate times (1 + f^2) / 2.
  2. (Numeric) The diffusion against the speed:
            v                  0        0.1      0.2      0.4      0.6
            D(v) / D(0), m=5   1        1.011    1.045    1.222    1.811
            m = 100            1        1.010    1.043    1.209    1.721
            (1 + gamma^4) / 2  1        1.010    1.043    1.209    1.721
     For the light body the excess over the formula is the recoil q / 2m.
  3. (Numeric; Negative) The drift.  A(v) m c^2 lam / (2 v sum q^2 C_q):
            v                  0.1      0.2      0.4      0.6
            m = 5              1.05     1.15     1.74     4.08
            m = 100            1.03     1.13     1.69     3.82
            gamma^6            1.03     1.13     1.69     3.82
     and A(m = 5) / A(m = 100) is 20.3 at v = 0.1, against 20 from the formula: the drift goes as 1 / m.  A master
     equation for the momentum of the light body, started as a narrow packet at v = 0.2, moves its mean at 1.02 of
     A averaged over the packet.
  4. (Exact numerics) The limit c -> infinity is Rule D: at c = 1000, D changes by 4e-7 between v = 0 and 0.6, and A
     is 2e-7 of its value at c = 1.
  5. (Reading; Negative for Q7) The field with a state does not lift the trade-off of Result 24.  It removes the
     friction below the field's speed, so the body heats without bound as under Rule D.  It adds a rest frame, the
     field's, at second order in the diffusion and at first order in the drift of the mean momentum, with an
     acceleration that depends on the mass.  And it does not keep momentum, because the field is sourced by the
     record and the record's noise has no body behind it.  The gate of PLAN.md Section 8 (no first-order frame
     defect) is not passed by this model.
  6. (What it points to) The defect and the missing third law have one origin: the source of the field is a record
     in the field's own time, not the matter.  A field sourced by the matter itself keeps momentum, and is then
     either quantum (D1's other choice) or sourced by a mean, which v18 showed signals (Result 6(iii)).  This is the
     fork that decision D1 chose one side of.

Not done: trajectories of a moving body with the field (rates only); the same body on the lattice of S1; a body
faster than the field; a field in more than one dimension; the Fock field, where (d) would not hold.

Run:  python3 t19_moving.py    (`--tests-only` for the checks only; seconds)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LR, ELL, NQ = 20 * math.pi, 1.0, 20


def modes(G=1.0):
    q = 2 * math.pi * np.arange(1, NQ + 1) / LR
    return q, (G / LR) * np.exp(-(q * ELL) ** 2) / q ** 2


def f(w, q, c):
    u = w / (c * q)
    assert np.all(np.abs(u) < 1), "a kick faster than the field: this module is for bodies below the field's speed"
    return 1 / (1 - u * u)


def rates(p, m, c, lam=1.0, G=1.0):
    """Rates of the kicks +q and -q from momentum p (arrays over the modes)."""
    q, C = modes(G)
    wp, wm = q * p / m + q * q / (2 * m), -q * p / m + q * q / (2 * m)
    return q, (C / 2) * (lam + f(wp, q, c) ** 2 / lam), (C / 2) * (lam + f(wm, q, c) ** 2 / lam), max(np.abs(wp / (c * q)).max(), np.abs(wm / (c * q)).max())


def diffusion(v, m, c, lam=1.0):
    q, gp, gm, _ = rates(m * v, m, c, lam)
    return float(np.sum(q * q * (gp + gm)))


def drift(v, m, c, lam=1.0):
    q, gp, gm, _ = rates(m * v, m, c, lam)
    return float(np.sum(q * (gp - gm)))


def drift_scaled(v, m, c, lam=1.0):
    q, C = modes()
    return drift(v, m, c, lam) * m * c * c * lam / (2 * v * float(np.sum(q * q * C)))


def master(v0, m, c, T=0.2, J=400, lam=1.0):
    """Populations on the momenta 2 pi j / Lr; the early rate of change of the mean momentum, over A."""
    dp = 2 * math.pi / LR
    j = np.arange(-J, J + 1)
    p = dp * j
    j0 = int(round(m * v0 / dp))
    P = np.exp(-0.5 * ((j - j0) / 2.0) ** 2)
    P /= P.sum()
    K = np.zeros((len(p), len(p)))
    for a in range(len(p)):
        if abs(p[a] / m) + NQ * dp / (2 * m) >= 0.98 * c:
            continue
        q, gp, gm, _ = rates(p[a], m, c, lam)
        for n in range(NQ):
            for s, g in ((n + 1, gp[n]), (-(n + 1), gm[n])):
                b = a + s
                if 0 <= b < len(p):
                    K[b, a] += g
                    K[a, a] -= g
    mean0 = float(P @ p)
    expect = sum(P[a] * drift(p[a] / m, m, c, lam) for a in range(len(p)) if P[a] > 1e-12)       # A averaged over the packet
    dt, steps = 0.0005, int(round(T / 0.0005))
    for _ in range(steps):
        k1 = K @ P
        k2 = K @ (P + 0.5 * dt * k1)
        P = P + dt * k2
    return (float(P @ p) - mean0) / T / expect


def report():
    out = {"vs": [0.1, 0.2, 0.4, 0.6]}
    out["largest_u"] = max(rates(5.0 * v, 5.0, 1.0)[3] for v in out["vs"])
    for m in (5.0, 100.0):
        out["D_ratio_m%g" % m] = [diffusion(v, m, 1.0) / diffusion(0.0, m, 1.0) for v in out["vs"]]
        out["A_scaled_m%g" % m] = [drift_scaled(v, m, 1.0) for v in out["vs"]]
    out["formula_D"] = [(1 + 1 / (1 - v * v) ** 2) / 2 for v in out["vs"]]
    out["gamma6"] = [1 / (1 - v * v) ** 3 for v in out["vs"]]
    out["A_ratio_m5_over_m100"] = drift(0.1, 5.0, 1.0) / drift(0.1, 100.0, 1.0)
    out["master_over_A"] = master(0.2, 5.0, 1.0)
    out["rule_d_limit"] = {"D_spread": abs(diffusion(0.6, 5.0, 1000.0) / diffusion(0.0, 5.0, 1000.0) - 1), "A": drift(0.6, 5.0, 1000.0) / drift(0.6, 5.0, 1.0)}
    for k, v in out.items():
        print(k, v if not isinstance(v, list) else [float("%.4g" % x) for x in v], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_no_radiation_below_the_fields_speed():
    assert rep()["largest_u"] < 1
    q, gp, gm, _ = rates(0.0, 5.0, 1.0)
    assert np.abs(gp - gm).max() < 1e-15                           # at rest a kick and its reverse are equally likely


def test_diffusion_depends_on_the_speed_at_second_order():
    d = np.array(rep()["D_ratio_m100"])
    assert np.abs(d - np.array(rep()["formula_D"])).max() < 2e-3
    v = 0.01
    assert abs((diffusion(v, 100.0, 1.0) / diffusion(0.0, 100.0, 1.0) - 1) / v ** 2 - 1.0) < 0.01      # (gamma^4 - 1) / 2 = v^2
    assert all(a > b for a, b in zip(rep()["D_ratio_m5"], rep()["formula_D"]))


def test_drift_is_first_order_forward_and_goes_as_one_over_m():
    assert np.abs(np.array(rep()["A_scaled_m100"]) / np.array(rep()["gamma6"]) - 1).max() < 0.01
    assert drift(0.1, 5.0, 1.0) > 0 and drift(-0.1, 5.0, 1.0) < 0
    assert abs(drift(0.02, 100.0, 1.0) / drift(0.01, 100.0, 1.0) - 2) < 0.01
    assert 18 < rep()["A_ratio_m5_over_m100"] < 26
    assert abs(rep()["master_over_A"] - 1) < 0.05


def test_infinite_speed_is_rule_d():
    assert rep()["rule_d_limit"]["D_spread"] < 1e-5 and abs(rep()["rule_d_limit"]["A"]) < 1e-5


def run_tests():
    tests = [test_no_radiation_below_the_fields_speed, test_diffusion_depends_on_the_speed_at_second_order,
             test_drift_is_first_order_forward_and_goes_as_one_over_m, test_infinite_speed_is_rule_d]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_moving.json"), "w") as f_:
            json.dump(r, f_, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
