#!/usr/bin/env python3
"""
toymodel_v18, stage S27: what the late field is, for a slow rule.  A bath whose temperature depends on the frequency.

S26 gave a generator for the strip with a late field and found no formula for the best delay.  Here the generator is
reduced, for a slow rule, to rates between the eigenstates of the strip, and the best delay, the steady state and
the response of Lockwood's mode are read off them.

Argument (a slow rule; the secular limit of S26's generator).  Let |a> be the eigenstates of H0, w = E_b - E_a.  The
operator of S26 is  L_m = sqrt(k_m) (O_m + i B_m),  and <b|B_m|a> = exp(i w d) <b|O_m|a>.  So the rate from a to b is
      W(a -> b) = S_ba (1 - sin(w d)) ,        S_ba = sum_jk C_jk <b|Z_j|a> <a|Z_k|b> ,
with C = (G/4) M the kernel.  For a pair of levels, down over up is (1 + sin wd) / (1 - sin wd): each transition
sees a bath of its own temperature,
      tanh( w / 2 kT(w) ) = sin(w d) .
  - w d small:  kT = 1 / (2 d).  This is Rule F's kT = 1 / (4 tau) (S17) with tau = d / 2 (S22).  (Exact, algebra.)
  - w d = pi/2: kT = 0.  The transition is frozen out.
  - w d = pi:   kT infinite, as with no delay.   Beyond pi: negative, the transition is inverted.
G enters the rates as one overall factor, so the steady state does not depend on G.
For one pair (w = 2 Gamma) the lean is  <X> = sin(2 Gamma d).  This corrects the closed form written in S25, which
gave a = sin(th) / (1 + cos(th)^2) and a lean 2a / (1 + a^2); the numbers of S25 were computed from the operator and
are sin(th): 0.389, 0.717, 1, 0.675 at th = 0.4, 0.8, pi/2, 2.4.  The friction of Rule F that gives the same lean is
a = tan(th / 2).

Results (ring of 6; energy above the ground state per diamond; "steady" is the null vector of S26's generator)
  1. (Numeric) The rates give the generator's steady state.
            G, kappa, d            0.1, 1, 0.4   0.5, 1, 0.4   0.02, 1, 0.4   0.5, 1, 0.2   0.5, 1, 0.8   0.1, 0.5, 0.6   0.1, 2, 0.2
            generator, steady      0.1536        0.1527        0.1539         0.5390        0.6602        0.0843          0.1659
            rates                  0.1535        0.1527        0.1537         0.5279        0.6621        0.0840          0.1650
  2. (Numeric; corrects S24 item 3 and S25, S26 on the echo) The energies of S23 to S26 were taken after a burn-in
     and are not steady.  At d = 0.4 the steady energy is 0.154, 0.153, 0.154 for G = kappa/50, kappa/10, kappa/2: a
     weaker rule does not give a colder strip, it takes longer to warm (0.091 after a time 120 at G = kappa/10).
     With no delay the steady energy is 1.284; at d = 3.927 it is 1.272.  The echo of S25 (0.844 against 0.928) is a
     slower heating, and 0.012 in the steady state.
  3. (Numeric) What sets the best delay.  From the rates (delays in steps of 0.01):
            g, kappa    least steady energy at    least heating of the ground state at    pi / (2 w_mean)    S26 (steps of 0.05)
            1, 1        0.39                      0.39                                    0.418              0.40
            1, 0.5      0.63                      0.59                                    0.611              0.60
            1, 2        0.20                      0.20                                    0.200              0.20
     w_mean is the mean frequency of the transitions that the rule drives out of the ground state, weighted by the
     energy they carry (weights S_b0 w_b0): 3.76, 2.57, 7.86.  The best delay is a quarter period of that frequency.
     It is not the top of the free band (4, 3, 6): Z is not one flip of the free band, and in the ordered strip
     (kappa = 2) it makes pairs of walls, near 4 kappa = 8.
  4. (Numeric) The response from the generator, with the protocol of S23 (kick after the burn-in):
            G, d                   0.5, 0.2      0.5, 0.4      0.5, 0.8      0.1, 0.4
            largest |chi|          0.129         0.598         0.096         0.810        (trajectories 0.128, 0.560, 0.090, 0.802)
            frequency              0.283         0.281         0.215         0.266        (0.292, 0.280, 0.221, 0.266)
            width                  0.047         0.0133        0.108         0.0025       (0.033, 0.0127, 0.103, 0.0029)
  5. (Numeric; qualifies S23 item 2) In the steady state the mode is as sharp and much weaker.  The eigenvalue of
     the generator at the mode gives frequency 0.281 and width 0.0135 at G = kappa/2, d = 0.4 (ratio 21), and 0.267
     and 0.0026 at G = kappa/10 (ratio 101).  But the largest |chi| from the steady state is 0.170 and 0.192, against
     1.176 from the ground state: the mode keeps about a sixth of its weight (S28: more than a quarter at d = 0.52).  Reason, from the argument: the mode is the
     slowest transition (w = 0.28 to 0.30), w d = 0.12, so the two levels are filled almost equally
     (0.42 and 0.33 at d = 0.4), while the fast flips are frozen out.
  6. (Reading) A field late by d is, for a slow rule, a bath at kT = 1/(2d) for motion slow against d, at zero for
     motion of period 4d, and hot or inverting for faster motion.  One sharp delay cannot cool the slow and the fast
     motion of a body together: a short delay freezes the fast flips and leaves the slow mode warm (weight 1/6 here);
     a long one would cool the mode (w d = pi/2 at d = 5.4) and heat the flips.  Lockwood's particle at the massless
     point is the slow mode.  So S23's "the mode comes back" stands for its sharpness, and not for its weight.

Not done (the first is S28, t18_kernel.py): a field with a spread of delays (a kernel in time), which is what a
retarded field of a body of some size would give, and whether such a kernel can be cold over a band; rings longer than 6; trajectories run to the steady
state; the rule that is not slow.

Run:  python3 t18_rates.py    (`--tests-only` for the checks only; about 3 minutes; about 2 GB of memory)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.linalg import lu_factor, lu_solve

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_strip as ST      # noqa: E402
import t18_stripd as SD     # noqa: E402
import t18_window as W      # noqa: E402

N, M = W.N, W.M


def eigen(g, kappa):
    """Eigenstates of H0 that are also momentum states (degenerate levels are split by a tiny translation term)."""
    H0 = ST.hamiltonian(N, g, kappa, 0.0, M)
    s = np.arange(2 ** N)
    t = ((s << 1) & (2 ** N - 1)) | (s >> (N - 1))
    T = np.zeros((2 ** N, 2 ** N))
    T[t, s] = 1.0
    _, V = np.linalg.eigh(H0 + 1e-7 * (T + T.T) + 1.3e-7 * 1j * (T - T.T))
    E = np.real(np.einsum("ia,ij,ja->a", V.conj(), H0, V))
    return E, V


def weights(g, kappa, G=1.0):
    """E, V and S[b, a] = sum_jk C_jk <b|Z_j|a><a|Z_k|b>."""
    E, V = eigen(g, kappa)
    z = ST.zvals(N)
    c, v = np.linalg.eigh((G / 4) * ST.ring_gram(N, M))
    S = np.zeros((2 ** N, 2 ** N))
    for m in range(N):
        if c[m] > 1e-12:
            S += c[m] * np.abs(V.conj().T @ ((v[:, m] @ z)[:, None] * V)) ** 2
    return E, V, S


def populations(E, S, d):
    w = E[:, None] - E[None, :]                                    # w[b, a] = E_b - E_a
    R = S * (1 - np.sin(w * d))                                    # rate a -> b
    np.fill_diagonal(R, 0.0)
    A = R - np.diag(R.sum(axis=0))
    A[-1, :] = 1.0
    b = np.zeros(len(E))
    b[-1] = 1.0
    return np.linalg.solve(A, b)


def rate_energy(g, kappa, d, G=0.1, cache={}):
    if (g, kappa) not in cache:
        cache[(g, kappa)] = weights(g, kappa)
    E, V, S = cache[(g, kappa)]
    Hf = ST.hamiltonian(N, g, kappa, G, M)
    ef = np.real(np.einsum("ia,ij,ja->a", V.conj(), Hf, V))
    p = populations(E, S, d)
    return float((p @ ef - np.linalg.eigvalsh(Hf)[0]) / N), p, E, S


def heating(E, S, d):
    w = E - E[0]
    return float(np.sum(S[:, 0] * w * (1 - np.sin(w * d))))


def kT(w, d):
    return w / math.log((1 + math.sin(w * d)) / (1 - math.sin(w * d)))


def best_delays(g, kappa):
    ds = np.arange(0.05, 1.0001, 0.01)
    en = [rate_energy(g, kappa, d)[0] for d in ds]
    _, _, E, S = rate_energy(g, kappa, 0.1)
    ht = [heating(E, S, d) for d in ds]
    wt = S[:, 0] * (E - E[0])
    wm = float(np.sum(wt * (E - E[0])) / np.sum(wt))
    return {"g": g, "kappa": kappa, "best_steady": float(ds[int(np.argmin(en))]), "least_energy": float(min(en)),
            "best_heating": float(ds[int(np.argmin(ht))]), "w_mean": wm, "quarter_period": math.pi / (2 * wm), "band_top": 2 * (g + kappa)}


def liouvillian(G, d, g=1.0, kappa=1.0):
    Heff, Ls, Hfull = W.generator(G, d, g, kappa)
    n = 2 ** N
    I = np.eye(n)
    Lv = -1j * (np.kron(Heff, I) - np.kron(I, Heff.T))
    for L in Ls:
        LdL = L.conj().T @ L
        Lv += np.kron(L, L.conj()) - 0.5 * np.kron(LdL, I) - 0.5 * np.kron(I, LdL.T)
    return Lv, Heff, Ls, Hfull


def steady(G, d, g=1.0, kappa=1.0, mode_guess=None):
    """The null vector of the generator; with mode_guess = (frequency, width), also its eigenvalue nearest to that."""
    Lv, Heff, Ls, Hfull = liouvillian(G, d, g, kappa)
    n = 2 ** N
    ev = None
    if mode_guess is not None:
        sig = -mode_guess[1] + 1j * mode_guess[0] + 1e-4
        lu = lu_factor(Lv - sig * np.eye(n * n), overwrite_a=False)
        x = np.random.default_rng(3).normal(size=n * n) + 0j
        for _ in range(40):
            x = lu_solve(lu, x)
            x /= np.linalg.norm(x)
        ev = complex(x.conj() @ (Lv @ x))
        del lu
    Lv[0, :] = np.eye(n).reshape(-1)
    b = np.zeros(n * n, dtype=complex)
    b[0] = 1.0
    rho = np.linalg.solve(Lv, b).reshape(n, n)
    e = float((np.real(np.trace(Hfull @ rho)) - np.linalg.eigvalsh(Hfull)[0]) / N)
    return rho, Heff, Ls, e, ev


def burned(G, d, burn, dt=0.02):
    Heff, Ls, Hfull = W.generator(G, d)
    LdL = sum(L.conj().T @ L for L in Ls)
    V = np.linalg.eigh(Hfull)[1]
    rho = np.outer(V[:, 0], V[:, 0].conj()).astype(complex)
    for _ in range(int(burn / dt)):
        k1 = W._rhs(rho, Heff, Ls, LdL)
        k2 = W._rhs(rho + 0.5 * dt * k1, Heff, Ls, LdL)
        k3 = W._rhs(rho + 0.5 * dt * k2, Heff, Ls, LdL)
        k4 = W._rhs(rho + dt * k3, Heff, Ls, LdL)
        rho = rho + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return rho, Heff, Ls


def response(rho, Heff, Ls, T=40.0, dt=0.02):
    """chi(t): the change of sum_j Z_j / N per unit angle after rho -> exp(-i eps Z_0) rho exp(i eps Z_0)."""
    z = ST.zvals(N)
    LdL = sum(L.conj().T @ L for L in Ls)
    dr = -1j * (z[0][:, None] * rho - rho * z[0][None, :])
    zb = z.sum(axis=0) / N
    ts, chi = [], []
    for k in range(int(T / dt)):
        if k % 5 == 0:
            ts.append(k * dt)
            chi.append(float(np.real(np.sum(zb * np.diag(dr)))))
        k1 = W._rhs(dr, Heff, Ls, LdL)
        k2 = W._rhs(dr + 0.5 * dt * k1, Heff, Ls, LdL)
        k3 = W._rhs(dr + 0.5 * dt * k2, Heff, Ls, LdL)
        k4 = W._rhs(dr + dt * k3, Heff, Ls, LdL)
        dr = dr + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    ts, chi = np.array(ts), np.array(chi)
    out = {"chi_max": float(np.abs(chi).max())}
    out.update(SD.fit_ring(ts, chi))
    return out


def report():
    with open(os.path.join(HERE, "results_stripw.json")) as f:
        sw = json.load(f)
    with open(os.path.join(HERE, "results_stripd.json")) as f:
        sd = json.load(f)
    traj = {(x["G"], round(x["delay"], 3)): x for x in sw["weak"] + sw["strong"] + sd["late_field"]}
    out = {"steady": [], "protocol": [], "steady_response": []}
    for G, kap, d in ((0.1, 1.0, 0.4), (0.5, 1.0, 0.4), (0.02, 1.0, 0.4), (0.5, 1.0, 0.2), (0.5, 1.0, 0.8), (0.1, 0.5, 0.6), (0.1, 2.0, 0.2),
                      (0.1, 1.0, 0.0), (0.1, 1.0, 1.25 * math.pi)):
        guess = (0.28, 0.0127 * G / 0.5) if (kap == 1.0 and d == 0.4 and G >= 0.1) else None
        rho, Heff, Ls, e, ev = steady(G, d, 1.0, kap, guess)
        row = {"G": G, "kappa": kap, "delay": d, "generator": e, "rates": rate_energy(1.0, kap, d, G)[0]}
        if guess is not None:
            r = response(rho, Heff, Ls)
            p = rate_energy(1.0, kap, d, G)[1]
            out["steady_response"].append({"G": G, "delay": d, "mode_frequency": abs(ev.imag), "mode_width": -ev.real, "chi_max": r["chi_max"],
                                           "fit_residual": r["fit_residual"], "p0": float(p[0]), "p1": float(p[1])})
            print("steady response", out["steady_response"][-1], flush=True)
        out["steady"].append(row)
        print("steady", {k: float("%.4g" % v) for k, v in row.items()}, flush=True)
    rho, Heff, Ls = burned(0.5, 0.4, 0.0)
    out["ground_chi_max"] = response(rho, Heff, Ls)["chi_max"]
    for G, d, burn in ((0.5, 0.2, 40.0), (0.5, 0.4, 40.0), (0.5, 0.8, 40.0), (0.1, 0.4, 120.0)):
        rho, Heff, Ls = burned(G, d, burn)
        r = response(rho, Heff, Ls)
        x = traj[(G, d)]
        out["protocol"].append({"G": G, "delay": d, "burn": burn, "generator": {k: r[k] for k in ("chi_max", "omega", "gamma")},
                                "trajectories": {k: x[k] for k in ("chi_max", "omega", "gamma")}})
        print("protocol", out["protocol"][-1], flush=True)
    out["best"] = [best_delays(1.0, k) for k in (1.0, 0.5, 2.0)]
    for b in out["best"]:
        print("best", {k: float("%.4g" % v) for k, v in b.items()}, flush=True)
    E = rate_energy(1.0, 1.0, 0.4)[2]
    out["gap"] = float(E[1] - E[0])
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_one_pair_lean_is_sin():
    """Two levels, w = 2 Gamma: the rates give sin(2 Gamma d), which is the exact steady state of S25's operator."""
    import t18_retard as RT
    for th in (0.4, 0.8, math.pi / 2, 2.4, 4.0):
        x = RT.predicted_weak(1.0, 0.05, -math.sqrt(0.05), th / 2)["bloch"][0]
        assert abs(x - math.sin(th)) < 1e-10, (th, x)


def test_slow_motion_sees_rule_f_temperature():
    for d in (0.1, 0.4, 1.0):
        assert abs(kT(1e-4, d) * 2 * d - 1) < 1e-6                  # kT = 1/(2d) = 1/(4 tau), tau = d/2
    assert kT(1.0, math.pi / 2 - 1e-6) < 0.07 and kT(1.0, math.pi - 1e-3) > 100 and kT(1.0, math.pi + 0.5) < 0


def test_rates_give_the_steady_state():
    for x in rep()["steady"]:
        assert abs(x["generator"] - x["rates"]) < 0.02, x
    e = {x["G"]: x["generator"] for x in rep()["steady"] if x["kappa"] == 1.0 and x["delay"] == 0.4}
    assert max(e.values()) - min(e.values()) < 0.003               # no dependence on G
    hot = {round(x["delay"], 2): x["generator"] for x in rep()["steady"] if x["G"] == 0.1 and x["kappa"] == 1.0}
    assert 0 < hot[0.0] - hot[3.93] < 0.03                         # the echo is small in the steady state


def test_best_delay_is_a_quarter_period_of_the_driven_transitions():
    for b in rep()["best"]:
        assert abs(b["best_steady"] - b["quarter_period"]) < 0.035 and abs(b["best_heating"] - b["quarter_period"]) < 0.035, b
    b = {x["kappa"]: x for x in rep()["best"]}
    assert abs(b[0.5]["best_steady"] - math.pi / (2 * b[0.5]["band_top"])) > 0.08 and abs(b[2.0]["best_steady"] - math.pi / (2 * b[2.0]["band_top"])) > 0.05


def test_response_with_the_protocol_matches_the_trajectories():
    for x in rep()["protocol"]:
        g, t = x["generator"], x["trajectories"]
        assert abs(g["chi_max"] - t["chi_max"]) < 0.05 and abs(g["omega"] - t["omega"]) < 0.012, x
        assert 0.6 < g["gamma"] / t["gamma"] < 1.5, x


def test_steady_mode_is_sharp_and_weak():
    for x in rep()["steady_response"]:
        assert x["mode_frequency"] / x["mode_width"] > 20 and x["chi_max"] < 0.2 * rep()["ground_chi_max"], x
        assert 0 < x["p0"] - x["p1"] < 0.1


def run_tests():
    tests = [test_one_pair_lean_is_sin, test_slow_motion_sees_rule_f_temperature, test_rates_give_the_steady_state,
             test_best_delay_is_a_quarter_period_of_the_driven_transitions, test_response_with_the_protocol_matches_the_trajectories,
             test_steady_mode_is_sharp_and_weak]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_rates.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
