#!/usr/bin/env python3
"""
toymodel_v18, stage S22: where the friction comes from.  A field that arrives late.

S10: the sourced field is a record of the masses, fed back through their rest energy; that gives Rule D with
eta = (lam + 1/lam)/2.  The record of a body is also fed back to the body itself, and with no delay that term is a
constant.  S17 to S21: Rule F, with a friction time tau and a sign, both put in.  Here the field of S10 is made to
arrive late by a time d, and the friction comes out.

Definitions (hbar = 1).  One pair, H = -Gamma X.  Its tiling Z is monitored with strength kappa; the record is
dI = 2 sqrt(kappa) <Z> dt + dW.  The record acts back on the pair through its own rest energy, H_fb = g I(t - d) Z:
g < 0 is an attractive self-field (the energy is lower when the pair is where the record says it was), and d >= 0 is
the delay.  In S10's terms kappa = lam C / 2 and g^2 = C / (2 lam), so mu = |g| / sqrt(kappa) = 1 / lam.

Argument (first order in d).  A potential g I(t - d) Z applied at time t is the operator Z(t) = Z + d dZ/dt applied when
the record was made.  With Wiseman and Milburn's rule for feedback, the average obeys
      d rho/dt = -i [H, rho] + D[ (sqrt(kappa) - i g) Z - i g d dZ/dt ] rho ,
which is Rule F,  L = Z + i tau dZ/dt  up to a factor, with
      tau = - d g sqrt(kappa) / (kappa + g^2)  ( 1 + i g / sqrt(kappa) ) .
The real part is the friction time:  tau = d / (mu + 1/mu) = d / (2 eta)  for an attractive field, and minus that for
a repulsive one.  The imaginary part only turns the axis that is monitored.

Results (Gamma = kappa = 1 unless said; 2000 trajectories each, a time 30 after a burn-in of 10; the standard error
of a mean polarisation is about 0.003)
  1. (Numeric) No delay, no friction.  With d = 0 the mean polarisation <X> is 0.001: Rule D, as in S10.
  2. (Numeric) A late attractive field cools; a late repulsive one inverts.  With g = -1 and d = 0.05, 0.1, 0.2 the
     trajectories give <X> = 0.092, 0.161, 0.247.  With g = +1 and d = 0.1 they give -0.161, the mirror image.  So
     the sign of tau (input (vii) of S18) is the sign of the force together with the fact that the field arrives
     late and not early.
  3. (Numeric) The first-order formula is approached as d goes to 0 and overshoots beyond: simulated over predicted
     is 0.92, 0.82, 0.67 at d = 0.05, 0.1, 0.2.  Over that range the shortfall is the factor exp(-(kappa + g^2) d):
     with a_cut = (2 Gamma d / 2 eta) exp(-(kappa + g^2) d), the Rule F value 2 a / (1 + a^2) is 0.090, 0.163, 0.263
     against 0.092, 0.161, 0.247.  The same holds for other strengths at d = 0.1 (g = -0.5: 0.141 against 0.141;
     g = -2: 0.097 against 0.093) and for Gamma = 0.5, d = 0.2 (0.134 against 0.127).  kappa + g^2 is the total rate
     at which the rule removes the coherence that the delay acts on.
  4. (Numeric) The friction is bounded.  For longer delays <X> is 0.277, 0.251, 0.189, 0.153, 0.118 at d = 0.35, 0.5,
     0.75, 1, 1.5: it peaks near d = 0.35 and falls.  The largest polarisation, 0.28, is that of Rule F with
     a = 0.14.  Here 1 / (kappa + g^2) = 0.5 and a quarter of the pair's own period is pi / (4 Gamma) = 0.79; S24 separates the two.
  5. (Reading; Hypothesis) Rule F need not be a second rule.  It is S10's field arriving late: tau is the delay over
     2 eta, its sign is the sign of gravity, and the friction a = 2 Gamma tau did not exceed 0.14 with this fast rule (item 6: a slow rule reaches 1).
     In words: the friction grows with the delay and is lost when the delay exceeds the rule's own time or about a
     quarter of the pair's own period, whichever is shorter (the second limit is shown in S24).  A body that the rule
     reduces fast has almost no friction and is not cooled; a body that it reduces slowly is cooled by its own late
     field.  If the delay is the time the field takes to cross the body, tau = ell / (2 eta c) with ell the smearing
     length of S13, and the three constants G, ell, tau are two.
  6. (Argument; Numeric; S25) Beyond first order, for a slow rule.  If the rule is slow against the pair
     (kappa + g^2 << Gamma), the pair turns by theta = 2 Gamma d about X between the record and its feedback, and
     the operator fed back is Z cos(theta) - Y sin(theta).  Then
           L = (sqrt(kappa) - i g cos(theta)) Z + i g sin(theta) Y ,      <X> = sin(theta)
     for |g| = sqrt(kappa), attractive; at small theta this is Rule F with a = theta / 2 = Gamma d, item 5's tau = d / 2.
     The lean sin(theta) (corrected in S27; a Rule F with a = tan(theta/2) gives the same) is 1 at a quarter period, 0 at half a period, -1 at three quarters, 0 at a whole one.
     Trajectories at kappa = g^2 = 0.05, Gamma = 1 (1000, a time 100 after a burn-in of 150):
           2 Gamma d                       0.4      0.8      pi/2     2.4      pi       3pi/2    2pi
           <X> simulated                   0.384    0.692    0.922    0.594    -0.003   -0.773   0.004
           formula times exp(-(kappa+g^2)d) 0.382   0.689    0.924    0.599    0        -0.790   0
     So the friction is periodic in the delay, with the pair's own period; a field late by three quarters of a
     period heats (anti-friction), and the upper limit a = 0.14 of item 4 belonged to the fast rule, not to the
     late field: a slow rule reaches a = 1, the ground state of the pair.  The damping factor is still fitted.

Not done: the generator beyond first order in d for a rule that is not slow (the factor in items 3 and 6 is fitted, not derived); two bodies with a
delay between them (a retarded pair potential); the strip with a delayed field in place of Rule F; a delay on a
lattice, where it is a distance over a speed.

Run:  python3 t18_retard.py    (`--tests-only` for the checks only; about 3 min)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
X = np.array([[0, 1], [1, 0]], dtype=complex)
Y = np.array([[0, -1j], [1j, 0]], dtype=complex)
Z = np.array([[1, 0], [0, -1]], dtype=complex)
I2 = np.eye(2, dtype=complex)


def steady_bloch(Gam, L):
    """Steady Bloch vector of d rho/dt = -i [H, rho] + D[L] rho,  H = -Gam X."""
    H = -Gam * X
    LdL = L.conj().T @ L
    Lv = -1j * (np.kron(H, I2) - np.kron(I2, H.T)) + np.kron(L, L.conj()) - 0.5 * np.kron(LdL, I2) - 0.5 * np.kron(I2, LdL.T)
    A = Lv.copy()
    A[0, :] = 0
    A[0, [0, 3]] = 1
    b = np.zeros(4, dtype=complex)
    b[0] = 1
    rho = np.linalg.solve(A, b).reshape(2, 2)
    return [float(np.real(np.trace(P @ rho))) for P in (X, Y, Z)]


def predicted(Gam, kappa, g, d):
    """First order in the delay: L = (sqrt(kappa) - i g) Z - i g d dZ/dt,  dZ/dt = -2 Gam Y."""
    L = (math.sqrt(kappa) - 1j * g) * Z + 2j * Gam * g * d * Y
    tau = -d * g * math.sqrt(kappa) / (kappa + g * g)
    return {"bloch": steady_bloch(Gam, L), "tau": tau, "a": 2 * Gam * tau}


def predicted_weak(Gam, kappa, g, d):
    """A slow rule, any delay: between the record and its feedback the pair turns by theta = 2 Gam d about X, so the
    operator applied is Z cos(theta) - Y sin(theta):  L = (sqrt(kappa) - i g cos(theta)) Z + i g sin(theta) Y."""
    th = 2 * Gam * d
    L = (math.sqrt(kappa) - 1j * g * math.cos(th)) * Z + 1j * g * math.sin(th) * Y
    a = -g * math.sqrt(kappa) * math.sin(th) / (kappa + (g * math.cos(th)) ** 2)          # kept for the result file; not Rule F's a (S27: the lean is sin(th))
    return {"bloch": steady_bloch(Gam, L), "a": a, "theta": th}


def weak_case(Gam, kappa, d, **kw):
    g = -math.sqrt(kappa)
    p = predicted_weak(Gam, kappa, g, d)
    s = simulate(Gam, kappa, g, d, **kw)
    return {"Gamma": Gam, "kappa": kappa, "g": g, "delay": d, "theta": p["theta"], "a": p["a"],
            "x_simulated": s[0], "x_predicted": p["bloch"][0], "y_simulated": s[1], "y_predicted": p["bloch"][1], "z_simulated": s[2]}


def rule_f_x(a):
    return 2 * a / (1 + a * a)


def simulate(Gam, kappa, g, d, ntraj=2000, T=40.0, burn=10.0, dt=1e-3, seed=2):
    """Trajectories of the state vector with its record and the record fed back after a delay d."""
    rng = np.random.default_rng(seed)
    nd = int(round(d / dt))
    psi = np.zeros((ntraj, 2), dtype=complex)
    psi[:, 0] = 1.0
    buf = np.zeros((max(nd, 1), ntraj))
    sk = math.sqrt(kappa)
    acc = np.zeros(3)
    count = 0
    n = int(T / dt)
    for k in range(n):
        z = np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2
        dW = rng.normal(0.0, math.sqrt(dt), ntraj)
        dI = 2 * sk * z * dt + dW
        # H = -Gam X and the measurement of Z
        hx = 1j * Gam * dt * psi[:, ::-1]
        dz = np.stack([1 - z, -1 - z], axis=1)                    # (Z - z) on the two components
        psi = psi + hx + (-0.5 * kappa * dz ** 2 * dt + sk * dz * dW[:, None]) * psi
        # the feedback: exp(-i g Z dI) with the record of a time d ago (of this step when d = 0)
        if nd == 0:
            ph = g * dI
        else:
            ph = g * buf[k % nd].copy()
            buf[k % nd] = dI
        psi[:, 0] *= np.exp(-1j * ph)
        psi[:, 1] *= np.exp(1j * ph)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k * dt >= burn and k % 20 == 0:
            c = psi[:, 0].conj() * psi[:, 1]
            acc += [2 * c.real.mean(), 2 * c.imag.mean(), (np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2).mean()]
            count += 1
    return (acc / count).tolist()


def case(Gam, kappa, g, d, **kw):
    p = predicted(Gam, kappa, g, d)
    s = simulate(Gam, kappa, g, d, **kw)
    mu = abs(g) / math.sqrt(kappa)
    return {"Gamma": Gam, "kappa": kappa, "g": g, "delay": d, "mu": mu, "eta": (mu + 1 / mu) / 2, "tau": p["tau"], "a": p["a"],
            "x_simulated": s[0], "x_predicted": p["bloch"][0], "x_rule_F_real_part": rule_f_x(p["a"]),
            "y_simulated": s[1], "y_predicted": p["bloch"][1], "z_simulated": s[2],
            "total_dephasing": kappa + g * g, "a_cut": p["a"] * math.exp(-(kappa + g * g) * d),
            "x_cut": rule_f_x(p["a"] * math.exp(-(kappa + g * g) * d))}


def report():
    out = {"cases": [case(1.0, 1.0, g, d) for g, d in ((-1.0, 0.0), (-1.0, 0.05), (-1.0, 0.1), (-1.0, 0.2), (1.0, 0.1), (-0.5, 0.1), (-2.0, 0.1))]}
    out["cases"].append(case(0.5, 1.0, -1.0, 0.2))
    out["long_delays"] = [case(1.0, 1.0, -1.0, d) for d in (0.35, 0.5, 0.75, 1.0, 1.5)]
    out["weak_rule"] = []
    for d in (0.2, 0.4, math.pi / 4, 1.2, math.pi / 2, 0.75 * math.pi, math.pi):
        out["weak_rule"].append(weak_case(1.0, 0.05, d, ntraj=1000, T=250.0, burn=150.0, dt=2e-3))
        w = out["weak_rule"][-1]
        w["x_cut"] = w["x_predicted"] * math.exp(-(w["kappa"] + w["g"] ** 2) * w["delay"])
        print("weak", {k: float("%.4g" % v) for k, v in w.items()}, flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def get(g, d, Gam=1.0):
    return [x for x in rep()["cases"] + rep()["long_delays"] if x["g"] == g and x["delay"] == d and x["Gamma"] == Gam][0]


def test_no_delay_is_rule_d():
    x = get(-1.0, 0.0)
    assert abs(x["x_simulated"]) < 0.01 and abs(x["y_simulated"]) < 0.01 and abs(x["z_simulated"]) < 0.02


def test_late_attraction_cools_and_late_repulsion_inverts():
    xs = [get(-1.0, d)["x_simulated"] for d in (0.05, 0.1, 0.2)]
    assert 0.05 < xs[0] < xs[1] < xs[2]
    assert abs(get(1.0, 0.1)["x_simulated"] + get(-1.0, 0.1)["x_simulated"]) < 0.01 and get(1.0, 0.1)["x_simulated"] < -0.1


def test_first_order_formula_is_approached():
    r = [get(-1.0, d)["x_simulated"] / get(-1.0, d)["x_predicted"] for d in (0.05, 0.1, 0.2)]
    assert 0.88 < r[0] < 1.0 and r[0] > r[1] > r[2]
    for x in rep()["cases"]:
        if x["delay"] > 0:
            assert abs(x["x_simulated"] / x["x_cut"] - 1) < 0.08, x


def test_friction_is_bounded():
    xs = [x["x_simulated"] for x in rep()["long_delays"]]
    assert max(xs) < 0.3 and xs[0] == max(xs) and xs[-1] < 0.5 * xs[0]


def test_slow_rule_follows_the_turned_operator():
    """x = sin(theta), theta = 2 Gamma d, times exp(-(kappa+g^2) d): zero at half a
    period and at a whole one, reversed between."""
    for w in rep()["weak_rule"]:
        cut = w["x_predicted"] * math.exp(-(w["kappa"] + w["g"] ** 2) * w["delay"])
        assert abs(w["x_simulated"] - cut) < 0.03, w
        assert abs(w["y_simulated"]) < 0.01
    ws = {round(w["theta"] / math.pi, 2): w["x_simulated"] for w in rep()["weak_rule"]}
    assert ws[0.5] > 0.9 and abs(ws[1.0]) < 0.02 and ws[1.5] < -0.7 and abs(ws[2.0]) < 0.02


def run_tests():
    tests = [test_no_delay_is_rule_d, test_late_attraction_cools_and_late_repulsion_inverts, test_first_order_formula_is_approached,
             test_friction_is_bounded, test_slow_rule_follows_the_turned_operator]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.4g" % b) if isinstance(b, float) else b) for a, b in d.items()}
    for x in r["cases"] + r["long_delays"]:
        print("case", {k: v for k, v in fmt(x).items() if k in ("Gamma", "g", "delay", "eta", "a", "x_simulated", "x_predicted", "a_cut", "x_cut")})
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_retard.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
