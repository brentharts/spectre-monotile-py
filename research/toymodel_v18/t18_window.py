#!/usr/bin/env python3
"""
toymodel_v18, stage S26: the window of delays, derived.  A generator for the strip with a late field.

S23 and S24 measured, on trajectories with the delay written in, a window of delays in which a late field cools the
strip.  S25 gave the generator for one pair and a slow rule, and found that the strip does not follow the pair.  Here
the same argument is made for the strip, and the window is read off it.

Definitions.  Ring of 6 diamonds, H0 = kappa Q - g sum X (S15, no sourced field in H0).  Each mode m of the kernel
C = (G/4) M = sum c_m v_m v_m^T is monitored through O_m = sum_j v_mj Z_j with strength c_m / 2, and its record acts
back a time d later through g_m I_m(t - d) O_m, g_m = -sqrt(c_m / 2)  (S23).

Argument (a slow rule).  Between the record and its feedback the strip moves by H0, so the operator fed back, referred
to the time of the record, is  B_m = exp(i H0 d) O_m exp(-i H0 d).  The rule for feedback (Wiseman and Milburn) gives
      d rho/dt = -i [ H0 + sum_m (g_m sqrt(k_m) / 2) (O_m B_m + B_m O_m) , rho ] + sum_m D[ sqrt(k_m) O_m - i g_m B_m ] rho ,
with k_m = c_m / 2.  At d = 0 this is Rule D with the sourced field of S8.  For one pair it is S25's formula.  No
constant is fitted.

Results (the energy above the ground state per diamond, averaged over the second half of the burn-in, started from the
ground state: the protocol of S23 and S24)
  1. (Numeric) The generator reproduces the trajectories.  G = kappa/10, burn-in 120:
            delay d        0       0.4     0.785   1.6     2.356   3.2     3.927   6.4
            trajectories   0.928   0.091   0.571   1.006   0.944   0.932   0.844   0.950
            generator      0.939   0.084   0.571   1.025   0.937   0.942   0.861   0.991
     G = kappa/2, burn-in 40:
            delay d        0       0.2     0.3     0.4     0.5     0.6     0.8     1.6
            trajectories   1.109   0.455   0.233   0.144   0.202   0.348   0.658   1.144
            generator      1.124   0.466   0.226   0.118   0.167   0.317   0.641   1.164
     The largest difference is 0.041 (G = kappa/10, d = 6.4) and 0.034 (G = kappa/2, d = 0.5); the trajectories are
     single runs.  The echo at d = 3.927 (S25) is in the generator too: 0.861 against 0.939 with no delay (S27: it is a
     slower heating; none of these energies is steady).
  2. (Argument, and what it gives) Where the window comes from.  A transition of frequency w is cooled as sin(w d):
     cooled for w d below pi, not at all at pi, heated beyond (S25, one pair, w = 2 Gamma).  A body with one
     frequency is cooled again a period later.  A body with a band is not, because a delay that suits one transition
     again heats another: this is why the strip has one window and an echo (item 1), and it needs no number.
  3. (Negative) The simplest number from item 2 does not hold.  If the flips had the free band
     e(k) = 2 sqrt(g^2 + kappa^2 - 2 g kappa cos k) and the fastest one decided, the best delay would be
     pi / (4 (g + kappa)).  Generator, G = kappa/10 (burn-in 60, delays in steps of 0.05):
            g, kappa       pi / (4 (g + kappa))    best delay    energy there
            1, 1           0.393                   0.40          0.049
            1, 0.5         0.524                   0.60          0.034
            1, 2           0.262                   0.20          0.009
     It is right at the massless point and off by 0.08 and 0.06 on either side, more than the step.  The best delay
     does move the right way, shorter for a stiffer strip, and faster than the formula.  (The second and third rows
     were not run on trajectories; the energies are after a burn-in of 60 and are still rising.)
  4. (Reading) The window of S24 is now a property of a generator with nothing fitted: a late field cools a body when
     it is late by less than about half a period of the body's fast internal motion, and for a body with a band of
     frequencies there is no second window.  What sets the best delay off the massless point is answered in S27 (t18_rates.py).  If the delay
     is a length over a speed, d = ell / c, bodies whose internal motion is slow against the crossing time of their
     field are cooled.

Not done: a formula for the best delay; the generator for a rule that is not slow (at G = kappa/2 it is still within 0.034); the response chi(t) and
the mode's width from the generator; rings longer than 6; trajectories off the massless point.

Run:  python3 t18_window.py    (`--tests-only` for the checks only; about 6 minutes; needs results_stripd.json and
results_stripw.json)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.linalg import expm

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_friction as FR   # noqa: E402
import t18_strip as ST      # noqa: E402

N = 6
M = FR.M_STRIP


def generator(G, d, g=1.0, kappa=1.0):
    """H_eff, the list of L_m, and the Hamiltonian with the sourced field (for the energy)."""
    z = ST.zvals(N)
    H0 = ST.hamiltonian(N, g, kappa, 0.0, M)
    Hfull = ST.hamiltonian(N, g, kappa, G, M)
    c, v = np.linalg.eigh((G / 4) * ST.ring_gram(N, M))
    keep = c > 1e-12
    c, v = c[keep], v[:, keep]
    U = expm(1j * H0 * d)
    Heff, Ls = H0.astype(complex), []
    for m in range(len(c)):
        O = np.diag(v[:, m] @ z).astype(complex)
        B = U @ O @ U.conj().T
        k, gm = c[m] / 2, -math.sqrt(c[m] / 2)
        Heff = Heff + 0.5 * gm * math.sqrt(k) * (O @ B + B @ O)
        Ls.append(math.sqrt(k) * O - 1j * gm * B)
    return Heff, Ls, Hfull


def _rhs(rho, Heff, Ls, LdL):
    out = -1j * (Heff @ rho - rho @ Heff)
    for L in Ls:
        out = out + L @ rho @ L.conj().T
    return out - 0.5 * (LdL @ rho + rho @ LdL)


def energy(G, d, burn, g=1.0, kappa=1.0, dt=0.02):
    """Energy above the ground state per diamond, averaged over the second half of the burn-in (S23's protocol)."""
    Heff, Ls, Hfull = generator(G, d, g, kappa)
    LdL = sum(L.conj().T @ L for L in Ls)
    w, V = np.linalg.eigh(Hfull)
    rho = np.outer(V[:, 0], V[:, 0].conj()).astype(complex)
    n, es = int(burn / dt), []
    for k in range(n):
        if k >= n // 2 and k % 10 == 0:
            es.append(float(np.real(np.trace(Hfull @ rho))))
        k1 = _rhs(rho, Heff, Ls, LdL)
        k2 = _rhs(rho + 0.5 * dt * k1, Heff, Ls, LdL)
        k3 = _rhs(rho + 0.5 * dt * k2, Heff, Ls, LdL)
        k4 = _rhs(rho + dt * k3, Heff, Ls, LdL)
        rho = rho + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return float((np.mean(es) - w[0]) / N), float(abs(np.trace(rho) - 1))


def band_top(g, kappa):
    return 2 * (g + kappa)


def scan(g, kappa, delays, G=0.1, burn=60.0):
    rows = [{"delay": d, "energy": energy(G, d, burn, g, kappa)[0]} for d in delays]
    best = min(rows, key=lambda r: r["energy"])
    return {"g": g, "kappa": kappa, "G": G, "burn": burn, "rows": rows, "best_delay": best["delay"], "best_energy": best["energy"],
            "predicted_best": math.pi / (2 * band_top(g, kappa)), "predicted_edge": math.pi / band_top(g, kappa)}


def report():
    with open(os.path.join(HERE, "results_stripw.json")) as f:
        sw = json.load(f)
    with open(os.path.join(HERE, "results_stripd.json")) as f:
        sd = json.load(f)
    out = {"weak": [], "strong": []}
    for x in sorted(sw["weak"] + sw["weak_quarters"], key=lambda x: x["delay"]):
        e, tr = energy(0.1, x["delay"], 120.0)
        out["weak"].append({"delay": x["delay"], "trajectories": x["energy_above_ground_per_site"], "generator": e, "trace_defect": tr})
        print("weak", {k: float("%.4g" % v) for k, v in out["weak"][-1].items()}, flush=True)
    for x in sorted(sw["strong"] + sd["late_field"], key=lambda x: x["delay"]):
        e, tr = energy(0.5, x["delay"], 40.0)
        out["strong"].append({"delay": x["delay"], "trajectories": x["energy_above_ground_per_site"], "generator": e, "trace_defect": tr})
        print("strong", {k: float("%.4g" % v) for k, v in out["strong"][-1].items()}, flush=True)
    out["scans"] = [scan(1.0, 1.0, [0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55]),
                    scan(1.0, 0.5, [0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7]),
                    scan(1.0, 2.0, [0.15, 0.2, 0.25, 0.3, 0.35, 0.4])]
    for s in out["scans"]:
        print("scan", s["g"], s["kappa"], "best", s["best_delay"], "%.3f" % s["best_energy"], "predicted %.3f" % s["predicted_best"],
              [float("%.3f" % r["energy"]) for r in s["rows"]], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_no_delay_is_rule_d_with_the_sourced_field():
    Heff, Ls, Hfull = generator(0.5, 0.0)
    dH = Heff - Hfull                                               # equal up to a constant, the j = k terms of the kernel
    assert np.abs(dH - dH[0, 0] * np.eye(2 ** N)).max() < 1e-12
    for L in Ls:
        A = L / (1 + 1j)                                            # L = sqrt(k) (1 + i) O
        assert np.abs(A - A.conj().T).max() < 1e-12


def test_one_pair_is_s25():
    """The same construction for one pair: L = (sqrt(kappa) - i g cos th) Z + i g sin th Y."""
    Gam, kap, d = 1.0, 0.05, 0.6
    X = np.array([[0, 1], [1, 0]], dtype=complex)
    Y = np.array([[0, -1j], [1j, 0]], dtype=complex)
    Z = np.diag([1.0, -1.0]).astype(complex)
    g = -math.sqrt(kap)
    U = expm(1j * (-Gam * X) * d)
    L = math.sqrt(kap) * Z - 1j * g * (U @ Z @ U.conj().T)
    th = 2 * Gam * d
    assert np.abs(L - ((math.sqrt(kap) - 1j * g * math.cos(th)) * Z + 1j * g * math.sin(th) * Y)).max() < 1e-12


def test_generator_reproduces_the_trajectories():
    for key, tol in (("weak", 0.05), ("strong", 0.05)):
        for x in rep()[key]:
            assert abs(x["generator"] - x["trajectories"]) < tol, x
            assert x["trace_defect"] < 1e-10


def test_best_delay():
    """Right at the massless point; shorter for a stiffer strip; the free-band formula misses off the massless point."""
    sc = {s["kappa"]: s for s in rep()["scans"]}
    assert abs(sc[1.0]["best_delay"] - sc[1.0]["predicted_best"]) < 0.03
    assert sc[2.0]["best_delay"] < sc[1.0]["best_delay"] < sc[0.5]["best_delay"]
    assert abs(sc[0.5]["best_delay"] - sc[0.5]["predicted_best"]) > 0.05 and abs(sc[2.0]["best_delay"] - sc[2.0]["predicted_best"]) > 0.05
    for s in rep()["scans"]:
        ds = [r["delay"] for r in s["rows"]]
        assert ds[0] < s["best_delay"] < ds[-1]                     # the minimum is inside the scan


def test_echo_but_no_second_window():
    w = {round(x["delay"], 3): x["generator"] for x in rep()["weak"]}
    assert w[3.927] < w[0.0] - 0.05 and w[3.927] > 5 * w[0.4] and w[2.356] > 0.9


def run_tests():
    tests = [test_no_delay_is_rule_d_with_the_sourced_field, test_one_pair_is_s25, test_generator_reproduces_the_trajectories,
             test_best_delay, test_echo_but_no_second_window]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_window.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
