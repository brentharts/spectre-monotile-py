#!/usr/bin/env python3
"""
toymodel_v18, stage S23: the strip with a field that arrives late, in place of Rule F.

S22 (one pair): the field of S10 arriving late by a time d gives the friction of Rule F, tau = d / (2 eta).  S17: Rule F
restores the strip's mode at its massless point.  The test, with its kill condition, was written in S22: put the late
field on the strip and see whether the mode comes back.

Definitions (hbar = 1).  Ring of 6 diamonds, H = -kappa sum Z Z - g sum X, g = kappa = 1 (the massless point).  The
kernel C = (G/4) M of S15 is split into its modes, C = sum_m c_m v_m v_m^T.  Each mode's mass density O_m = sum_j v_mj Z_j
is monitored with strength c_m / 2; its record dI_m = sqrt(2 c_m) <O_m> dt + dW_m acts back a time d later through
H_fb = -sqrt(c_m / 2) I_m(t - d) O_m (S10 at least decoherence, eta = 1; the mean of the feedback is the sourced
field of S8, which is therefore not put into H).  With d = 0 the average is Rule D of S15.

Measured, on trajectories of the state vector: the steady polarisation and energy; and the response of the mode,
chi(t) = d <sum_j Z_j / N>(t) / d eps after a small rotation exp(-i eps Z_0), from twin trajectories with the same
noise.  chi is i <[Z_tot(t), Z_0]>: it vanishes in the fully mixed state and rings at the gap in a cold one.
Compared with: the same quantities from the generator of Rule F (S17) at tau = d / 2.

Results (G = kappa / 2; 400 pairs of twin trajectories, a time 40 after a burn-in of 40)
  1. (Numeric) The late field cools the strip, and there is a best delay:
            delay d                       0        0.2      0.4      0.8      1.6
            polarisation <X>              0.080    0.427    0.575    0.333    0.067
            energy above ground / site    1.109    0.455    0.144    0.658    1.144
     With no delay the strip is hot (the fully mixed state has 1.266; the run has not quite reached it).  At d = 0.4
     it is 0.144 above its ground energy.  At d = 1.6 it is hot again, though the rule's own time is 7.1 (S24: the edge is set by the strip).
  2. (Numeric) The mode comes back.  The response chi(t) to a small rotation of one diamond:
            delay d                       0        0.2      0.4      0.8      1.6
            largest |chi|                 0.012    0.128    0.560    0.090    0.020
            frequency                     -        0.292    0.279    0.221    -
            width                         -        0.033    0.0127   0.103    -
            frequency / width             -        8.9      22.1     2.1      -
            residual of the fit           0.83     0.041    0.0024   0.11     0.42
     At d = 0.4 the strip rings at 0.279 (closed gap 0.297) with a width 0.0127: frequency over width 22, against 1.4
     under Rule D (S15) and 15.9 under Rule F at tau = 0.2 (S17, from a correlation, not a response).  At d = 0 and
     d = 1.6 there is no response beyond the noise.
  3. (Numeric) Against Rule F at tau = d / 2:
            d = 0.2 / tau = 0.1      <X> 0.427 / 0.359      energy 0.455 / 0.564
            d = 0.4 / tau = 0.2      <X> 0.575 / 0.537      energy 0.144 / 0.155
            d = 0.8 / tau = 0.4      <X> 0.333 / 0.556      energy 0.658 / 0.205
     The first-order rule tau = d / (2 eta) holds near the best delay and fails beyond it, where the late field stops
     cooling and Rule F does not.
  4. (Reading) The kill condition of S22 is not met: a field late by 0.4 / g restores
     the mode at the massless point, and no second rule is needed for it.  The friction of S17 was a stand-in for a
     delay.  What is new against Rule F: the cooling has a window in the delay, closed on both sides.

Not done: other strengths G; rings longer than 6; the falling probe and the frames of S19 and S20 with a late field
(a delay is a distance over a speed, and so has a frame); a derivation of the window.

Run:  python3 t18_stripd.py    (`--tests-only` for the checks only; about 5 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.linalg import expm
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_friction as FR   # noqa: E402
import t18_strip as ST      # noqa: E402

N, GS, KS = 6, 1.0, 1.0
M = FR.M_STRIP


def fit_ring(ts, c):
    """c = A exp(-gam t) sin(w t + phi), with w kept below 0.8: the slow mode at the gap, not the fast one near 2 g."""
    def res(p):
        return p[0] * np.exp(-p[2] * ts) * np.sin(p[1] * ts + p[3]) - c
    best = None
    for w in (0.2, 0.3, 0.45):
        for gam in (0.02, 0.1):
            r = least_squares(res, [max(np.abs(c).max(), 1e-6), w, gam, 0.0],
                              bounds=([0.0, 0.05, 0.0, -2 * np.pi], [np.inf, 0.8, 3.0, 2 * np.pi]))
            if best is None or r.cost < best.cost:
                best = r
    A, w, gam, phi = best.x
    return {"amplitude": float(abs(A)), "omega": float(abs(w)), "gamma": float(gam), "sharpness": float(abs(w) / gam) if gam > 0 else math.inf,
            "fit_residual": float(2 * best.cost / max(np.sum(c ** 2), 1e-30))}


def late_field(G, d, ntraj=400, burn=40.0, T=40.0, dt=0.005, eps=0.05, seed=7):
    rng = np.random.default_rng(seed)
    D = 2 ** N
    z = ST.zvals(N)                                             # N x D
    H = ST.hamiltonian(N, GS, KS, 0.0, M)                        # the sourced field comes from the feedback
    Hfull = ST.hamiltonian(N, GS, KS, G, M)
    e0 = np.linalg.eigvalsh(Hfull)[0]
    U = expm(-1j * H * dt).T
    c, v = np.linalg.eigh((G / 4) * ST.ring_gram(N, M))
    keep = c > 1e-12
    c, v = c[keep], v[:, keep]
    O = v.T @ z                                                 # modes x D
    km = c / 2
    gfb = -np.sqrt(c / 2)
    nd = int(round(d / dt))
    nm = len(c)
    psi0 = np.linalg.eigh(Hfull)[1][:, 0]
    psi = np.tile(psi0, (2 * ntraj, 1)).astype(complex)         # twins: first half reference, second half kicked
    buf = np.zeros((max(nd, 1), 2 * ntraj, nm))
    zt = z.sum(axis=0) / N
    s_ = np.arange(D)
    nb, nt = int(burn / dt), int(T / dt)
    xs, es, ts, chi = [], [], [], []
    for k in range(nb + nt):
        if k == nb:
            psi[ntraj:] = psi[:ntraj] * np.exp(-1j * eps * z[0])[None, :]
            if nd:
                buf[:, ntraj:, :] = buf[:, :ntraj, :]
        p = np.abs(psi) ** 2
        om = p @ O.T                                            # (2 ntraj) x modes
        dW = rng.normal(0.0, math.sqrt(dt), (ntraj, nm))
        dW = np.concatenate([dW, dW], axis=0)
        dI = 2 * np.sqrt(km)[None, :] * om * dt + dW
        fac = np.ones_like(psi)
        for m in range(nm):
            dev = O[m][None, :] - om[:, m][:, None]
            fac = fac + (-0.5 * km[m] * dev ** 2 * dt + math.sqrt(km[m]) * dev * dW[:, m][:, None])
        psi = (psi * fac) @ U
        if nd == 0:
            rec = dI
        else:
            rec = buf[k % nd].copy()
            buf[k % nd] = dI
        psi = psi * np.exp(-1j * (rec * gfb[None, :]) @ O)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k >= nb // 2 and k < nb and k % 40 == 0:
            r = psi[:ntraj]
            xs.append(float(np.real(np.sum(r.conj() * r[:, s_ ^ 1], axis=1)).mean()))
            es.append(float(np.real(np.sum(r.conj() * (r @ Hfull.T), axis=1)).mean()))
        if k >= nb and (k - nb) % 20 == 0:
            p = np.abs(psi) ** 2
            zz = p @ zt
            ts.append((k - nb) * dt)
            chi.append(float((zz[ntraj:] - zz[:ntraj]).mean() / eps))
    ts, chi = np.array(ts), np.array(chi)
    out = {"G": G, "delay": d, "x": float(np.mean(xs)), "energy_above_ground_per_site": float((np.mean(es) - e0) / N),
           "chi_max": float(np.abs(chi).max())}
    out.update(fit_ring(ts, chi))
    return out, ts, chi


def rule_f(G, tau):
    """The steady state of Rule F (S17) on the same ring."""
    Lv, H = FR.liouvillian(N, GS, KS, G, tau)
    rho = FR.steady_state(Lv, 2 ** N)
    Z, Y, X = FR.site_ops(N)
    w = np.linalg.eigvalsh(H)
    return {"G": G, "tau": tau, "x": float(np.real((X[0] @ rho).trace())),
            "energy_above_ground_per_site": float((np.real(np.trace(H @ rho)) - w[0]) / N), "closed_gap": ST.gap(N, GS, KS, G, M)}


def report():
    out = {"late_field": [], "rule_f": []}
    for G in (0.5,):
        for d in (0.0, 0.2, 0.4, 0.8, 1.6):
            out["late_field"].append(late_field(G, d)[0])
            print("late", out["late_field"][-1], flush=True)
        for tau in (0.0, 0.1, 0.2, 0.4):
            out["rule_f"].append(rule_f(G, tau))
            print("ruleF", out["rule_f"][-1], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def late(d):
    return [x for x in rep()["late_field"] if x["delay"] == d][0]


def test_no_delay_is_hot_and_does_not_ring():
    x = late(0.0)
    assert x["energy_above_ground_per_site"] > 1.0 and x["chi_max"] < 0.03


def test_late_field_restores_the_mode():
    x = late(0.4)
    gap = rep()["rule_f"][0]["closed_gap"]
    assert x["energy_above_ground_per_site"] < 0.2 and x["sharpness"] > 15 and x["fit_residual"] < 0.01
    assert abs(x["omega"] / gap - 1) < 0.08 and x["chi_max"] > 20 * late(0.0)["chi_max"]


def test_there_is_a_window_in_the_delay():
    e = [late(d)["energy_above_ground_per_site"] for d in (0.0, 0.2, 0.4, 0.8, 1.6)]
    assert e[0] > e[1] > e[2] < e[3] < e[4] and e[4] > 1.0


def test_first_order_rule_near_the_best_delay():
    f = {x["tau"]: x for x in rep()["rule_f"]}
    assert abs(late(0.4)["x"] - f[0.2]["x"]) < 0.06 and abs(late(0.4)["energy_above_ground_per_site"] - f[0.2]["energy_above_ground_per_site"]) < 0.03
    assert abs(late(0.8)["x"] - f[0.4]["x"]) > 0.15


def run_tests():
    tests = [test_no_delay_is_hot_and_does_not_ring, test_late_field_restores_the_mode, test_there_is_a_window_in_the_delay,
             test_first_order_rule_near_the_best_delay]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_stripd.json"), "w") as f:
            json.dump(rep(), f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
