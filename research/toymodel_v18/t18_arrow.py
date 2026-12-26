#!/usr/bin/env python3
"""
toymodel_v18, stage S5: the arrow of the reduction rules, and who owns the noise.

Every dynamics the repo has tried is unitary and reverses exactly (v2 Stage 3, v7 Stage 7, v14, v15).  The rules of S4 are
not unitary.  The question of PLAN.md C8: with the rate fixed by E_Delta, is the direction of time still an input?

One pair, H = -Gamma tau^x, Bloch vector (x, y, z) of the state vector psi.  Time reversal is complex conjugation: it keeps
x and z and turns y to -y.  A stationary process is reversible if the reversed film, with y turned, has the same
statistics.  Two statistics that are zero for a reversible process (Definitions):
    the lean   E[z y]   (at one time: the state stands off the tiling it is near, on the side it is rotating to),
    A(s) = E[z(t) y(t+s)] + E[y(t) z(t+s)].

PART A.  The arrow.
  A1 (Exact) In the average, the rule has the wrong parity to be undone.  Under conjugation the Hamiltonian part of the
      generator changes sign and the reduction part does not.  Running the average backwards (the generator -L) takes
      states out of the set of states: lowest eigenvalue -1.88 after a time 1 at kappa = Gamma = 1.
  A2 (Exact, checked) Rule D's average never lowers the entropy (the map is unital; 20 random states of two pairs).  Rule
      J's can: from the fully mixed state of one pair the entropy falls from ln 2 = 0.693 to 0.562 (Gamma = 1, kappa = 2).
      Both statements are about the average, and an average grows or loses entropy away from whatever end it is given;
      for Rule D this is the arrow of v7 Stage 7 again.
  A3 (Numeric) The film of psi itself has a direction, in the stationary state, with no initial condition involved.
          Rule D, kappa / Gamma     0           0.5        1          2          4          8
          lean E[z y]               0.0000(1)   0.1494(4)  0.2075(4)  0.2126(3)  0.1620(2)  0.0999(1)
          A(0.25)                   -0.0001(1)  0.2903(9)  0.4194(9)  0.4404(7)  0.3365(4)  0.2051(2)
      Rule J:  lean 0.1716(1) at kappa = 2 and 0.0576 at kappa = 8.
      Exact identities for Rule D, both met to the time step (2% at kappa = 8):  E[z y] = (kappa / Gamma) E[y^4], and
      A(s) = (P_yy + P_zz) E[zy] + P_yz E[z^2] + P_zy E[y^2] with P the propagator of the average.
      The lean is zero without reduction and falls again when reduction is strong (the state hardly leaves a tiling).
      It is largest for kappa between Gamma and 2 Gamma, that is E_Delta between 4 Gamma and 8 Gamma: between S3's
      threshold and S4's critical damping.  The density matrix in the same stationary state is 1/2 and does not change.
  A4 (Numeric) Born's rule holds in one direction only.  With Gamma = 0 the weight p of a tiling is a martingale forwards:
      the mean step from a given p is 0.000(2) x (p - 1/2).  In the reversed film it is -0.260(3) x (p - 1/2).
  A5 (Reading) The direction is an input, but of a new kind.  It is one bit: the noise (Rule D) or the event (Rule J) is
      independent of the state before it and not of the state after it.  It is not a boundary condition, a pinned end, a
      damping, a flow or a handedness (the five inputs of v2 C5); it holds at every time in the stationary state.  Three
      things point the same way because of it: the noise is not anticipated, Born's weights hold, and the state stands
      off a tiling on the side it rotates to.  Input (vi).

PART B.  Who owns the noise of Rule D.
  B1 (Exact, by the definitions) Rule D's coupling sum q tau^z (phi_i - phi_j) is the rest energy of the bits in a clock
      field N = 1 + phi (S1: the clock multiplies the rest energy).  The noise is a fluctuating clock.
  B2 (Numeric) Its uniform part is not defined in the plane.  The variance of phi at one tile, G L+_ii, grows with the
      patch: 0.171, 0.205, 0.258 at levels 2, 3, 4 (interior tiles), 0.021 per unit of ln(tiles).  The variance of a
      difference across a pair, G R, does not (0.151).  A uniform fluctuation of N is a fluctuation of the common clock:
      removable by S1 and without a meaning by S2.  Only differences act, and Rule D uses only differences.
  B3 (Numeric) The same clock acts on a massive probe.  Two positions of a mass m at distance r lose their coherence at
      G m^2 R(r) / 2, with R(r) = 0.021 + 0.099 ln r on the level-4 patch (r from 2 to 40, rms residual 0.010).  In the
      plane the rate grows with the logarithm of the separation; on a three-dimensional substrate it would level off.
      This is a prediction of the rule for the probe of S1 and S2, not a simulation of it.

Run:  python3 t18_arrow.py    (`--tests-only` for the checks only; about 40 s)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.linalg as sl

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_reduction as RD      # noqa: E402

PE = RD.PE
SX, SY, SZ = RD.SX, RD.SY, RD.SZ


def bloch(psi):
    a, b = psi[:, 0], psi[:, 1]
    c = np.conj(a) * b
    return 2 * c.real, 2 * c.imag, np.abs(a) ** 2 - np.abs(b) ** 2


# ---------------------------------------------------------------------------------------------
# stationary films of one pair
# ---------------------------------------------------------------------------------------------
def film(rule, Gam, kappa, ntraj=3000, T=40.0, burn=20.0, dt=2e-3, every=25, seed=5):
    """Bloch coordinates (samples, ntraj) of the state vector in the stationary regime."""
    rng = np.random.default_rng(seed)
    ph = rng.uniform(0, 2 * np.pi, ntraj)
    psi = np.stack([np.cos(ph / 2), 1j * np.sin(ph / 2)], axis=1).astype(complex)      # on the circle x = 0
    U = sl.expm(1j * Gam * SX * dt).T
    zd = np.array([1.0, -1.0])
    if rule == "J":
        r = RD.rate_J(Gam, kappa)
        _, sp, sm = RD.sn_states(Gam, kappa)
    ys, zs, xs = [], [], []
    nsteps = int(round((burn + T) / dt))
    for step in range(nsteps):
        psi = psi @ U
        if rule == "D" and kappa > 0:
            p = np.abs(psi) ** 2
            z = p[:, 0] - p[:, 1]
            dev = zd[None, :] - z[:, None]
            dw = rng.standard_normal(ntraj) * math.sqrt(kappa * dt)
            psi = psi * np.exp(dw[:, None] * dev - kappa * dt * dev * dev)
            psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        elif rule == "J":
            ev = rng.random(ntraj) < r * dt
            if ev.any():
                up = rng.random(ntraj) < np.abs(psi[:, 0]) ** 2
                psi[ev & up] = sp
                psi[ev & ~up] = sm
        if step * dt >= burn and step % every == 0:
            x, y, z = bloch(psi)
            xs.append(x); ys.append(y); zs.append(z)
    return np.array(xs), np.array(ys), np.array(zs), every * dt


def asymmetry(y, z, lag):
    """A(s) and its standard error over trajectories."""
    a = (z[:-lag] * y[lag:] + y[:-lag] * z[lag:]).mean(axis=0)
    return float(a.mean()), float(a.std() / math.sqrt(len(a)))


def propagator_yz(Gam, kappa, s):
    M = np.array([[-2 * kappa, 2 * Gam], [-2 * Gam, 0.0]])        # d/dt (y, z) in the average of Rule D
    return sl.expm(M * s)


def films_report(s=0.25):
    out = []
    for rule, kappa in (("D", 0.0), ("D", 0.5), ("D", 2.0), ("D", 8.0), ("J", 2.0), ("D", 1.0), ("D", 4.0), ("J", 8.0)):
        x, y, z, step = film(rule, 1.0, kappa)
        lag = int(round(s / step))
        A, se = asymmetry(y, z, lag)
        zy = (z * y).mean(axis=0)
        row = {"rule": rule, "kappa": kappa, "A": A, "se": se, "Ez2": float((z ** 2).mean()), "Ey2": float((y ** 2).mean()),
               "Ex2": float((x ** 2).mean()), "lean": float(zy.mean()), "lean_se": float(zy.std() / math.sqrt(len(zy))),
               "Ey4": float((y ** 4).mean())}
        if rule == "D":
            P = propagator_yz(1.0, kappa, s)
            row["identity"] = float((P[0, 0] + P[1, 1]) * row["lean"] + P[0, 1] * row["Ez2"] + P[1, 0] * row["Ey2"])
            row["lean_identity"] = kappa / 1.0 * row["Ey4"]            # E[zy] = (kappa / Gamma) E[y^4], from d E[z^2] = 0
        out.append(row)
    return out


# ---------------------------------------------------------------------------------------------
# the average
# ---------------------------------------------------------------------------------------------
def parity_and_backward(Gam=1.0, kappa=1.0):
    H = RD.h_eff(1, Gam)
    I = np.eye(2)
    Lh = -1j * (RD.sup(H, I) - RD.sup(I, H))
    Ld = RD.liouvillian_D(H, [[kappa]]) - Lh
    conj = lambda L: L.conj()          # conjugation of rho: Theta L Theta = L* in the vec basis (real H, real Z)
    rho = np.array([[0.8, 0.3 - 0.1j], [0.3 + 0.1j, 0.2]])
    back = RD.evolve(-(Lh + Ld), rho, 1.0)
    return {"hamiltonian_part_odd": float(np.abs(conj(Lh) + Lh).max()), "reduction_part_even": float(np.abs(conj(Ld) - Ld).max()),
            "backward_min_eigenvalue": float(np.linalg.eigvalsh((back + back.conj().T) / 2).min())}


def entropy(rho):
    w = np.linalg.eigvalsh((rho + rho.conj().T) / 2)
    return float(-sum(v * math.log(v) for v in w if v > 1e-14))


def entropies():
    rng = np.random.default_rng(2)
    H = RD.h_eff(2, 0.5, [[0, 0.6], [0.6, 0]])
    L = RD.liouvillian_D(H, [[0.4, 0.15], [0.15, 0.4]])
    worst = 0.0
    for _ in range(20):
        v = rng.standard_normal(4) + 1j * rng.standard_normal(4)
        w = rng.standard_normal(4) + 1j * rng.standard_normal(4)
        rho = 0.6 * np.outer(v, v.conj()) / np.vdot(v, v) + 0.4 * np.outer(w, w.conj()) / np.vdot(w, w)
        S = [entropy(RD.evolve(L, rho, t)) for t in np.linspace(0, 6, 61)]
        worst = min(worst, float(np.diff(S).min()))
    LJ = RD.liouvillian_J(RD.h_eff(1, 1.0), 1.0, 2.0)
    SJ = [entropy(RD.evolve(LJ, np.eye(2, dtype=complex) / 2, t)) for t in (0.0, 0.5, 2.0, 50.0)]
    return {"D_largest_decrease": worst, "J_from_mixed": SJ}


def martingale(kappa=1.0, ntraj=20000, dt=2e-3, seed=9):
    """Weights at three times (0.3, 0.6, 0.9 in units 1/kappa) from p = 1/2: steps forward and in the reversed film."""
    rng = np.random.default_rng(seed)
    psi = np.tile(np.array([math.sqrt(0.5), math.sqrt(0.5)], dtype=complex), (ntraj, 1))
    zd = np.array([1.0, -1.0])
    snaps = []
    for step in range(1, int(round(0.9 / kappa / dt)) + 1):
        p = np.abs(psi) ** 2
        dev = zd[None, :] - (p[:, 0] - p[:, 1])[:, None]
        dw = rng.standard_normal(ntraj) * math.sqrt(kappa * dt)
        psi = psi * np.exp(dw[:, None] * dev - kappa * dt * dev * dev)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if step % int(round(0.3 / kappa / dt)) == 0:
            snaps.append(np.abs(psi[:, 0]) ** 2)
    p1, p2, p3 = snaps

    def slope(dp, p):
        X = p - 0.5
        b = float((X * dp).sum() / (X * X).sum())
        res = dp - b * X
        return b, float(math.sqrt((res ** 2).sum() / (len(X) - 1) / (X * X).sum()))
    return {"forward": slope(p3 - p2, p2), "reversed": slope(p1 - p2, p2)}


# ---------------------------------------------------------------------------------------------
# the noise as a clock
# ---------------------------------------------------------------------------------------------
def clock_noise():
    out = {"levels": []}
    for level in (2, 3, 4):
        s = PE.substrate(level)
        n = s["n"]
        W = s["W"].toarray()
        Lap = np.diag(W.sum(axis=1)) - W
        Lp = np.linalg.inv(Lap + np.ones((n, n)) / n) - np.ones((n, n)) / n
        deg = W.sum(axis=1)
        rim = s["C"][deg < 14]
        depth = np.array([np.linalg.norm(rim - c, axis=1).min() for c in s["C"]])
        deep = depth >= {2: 2.0, 3: 6.0, 4: 15.0}[level]
        out["levels"].append({"level": level, "tiles": n, "var_phi": float(np.diag(Lp)[deep].mean()), "deep_tiles": int(deep.sum())})
        if level == 4:
            idx = np.where(deep)[0]
            rng = np.random.default_rng(0)
            a = rng.choice(idx, 4000); b = rng.choice(idx, 4000)
            keep = a != b
            a, b = a[keep], b[keep]
            R = Lp[a, a] + Lp[b, b] - 2 * Lp[a, b]
            d = np.linalg.norm(s["C"][a] - s["C"][b], axis=1)
            m = (d > 2) & (d < 40)
            c1, c0 = np.polyfit(np.log(d[m]), R[m], 1)
            out["R_of_r"] = {"intercept": float(c0), "per_ln_r": float(c1), "pairs_of_tiles": int(m.sum()),
                             "rms_residual": float(np.sqrt(((R[m] - c0 - c1 * np.log(d[m])) ** 2).mean()))}
    lv = out["levels"]
    out["var_per_ln_tiles"] = float(np.polyfit([math.log(x["tiles"]) for x in lv], [x["var_phi"] for x in lv], 1)[0])
    return out


def report():
    return {"parity": parity_and_backward(), "entropy": entropies(), "films": films_report(), "martingale": martingale(),
            "clock": clock_noise()}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_reduction_part_has_the_wrong_parity_and_cannot_be_run_backwards():
    p = rep()["parity"]
    assert p["hamiltonian_part_odd"] < 1e-12 and p["reduction_part_even"] < 1e-12 and p["backward_min_eigenvalue"] < -0.05


def test_entropy_of_the_average():
    e = rep()["entropy"]
    assert e["D_largest_decrease"] > -1e-9
    assert e["J_from_mixed"][0] > 0.69 and e["J_from_mixed"][-1] < 0.6


def test_the_film_is_reversible_without_reduction_and_not_with_it():
    f = rep()["films"]
    assert abs(f[0]["A"]) < 4 * f[0]["se"] + 1e-3                      # kappa = 0
    for row in f[1:]:
        assert row["A"] > 10 * row["se"] and row["A"] > 0.03
    for row in f[1:4]:
        assert abs(row["A"] - row["identity"]) < 5 * row["se"] + 5e-3
        assert abs(row["lean"] - row["lean_identity"]) < 5 * row["lean_se"] + 5e-3 and row["lean"] > 10 * row["lean_se"]
    assert abs(f[0]["lean"]) < 4 * f[0]["lean_se"] + 1e-3 and f[4]["lean"] > 10 * f[4]["lean_se"]


def test_born_weights_forwards_only():
    m = rep()["martingale"]
    assert abs(m["forward"][0]) < 4 * m["forward"][1] + 5e-3
    assert m["reversed"][0] < -0.2


def test_uniform_clock_noise_grows_and_differences_do_not():
    c = rep()["clock"]
    v = [x["var_phi"] for x in c["levels"]]
    assert v[0] < v[1] < v[2] and c["var_per_ln_tiles"] > 0.015
    assert c["R_of_r"]["per_ln_r"] > 0.05


def run_tests():
    tests = [test_reduction_part_has_the_wrong_parity_and_cannot_be_run_backwards, test_entropy_of_the_average,
             test_the_film_is_reversible_without_reduction_and_not_with_it, test_born_weights_forwards_only,
             test_uniform_clock_noise_grows_and_differences_do_not]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print("parity", r["parity"])
    print("entropy", r["entropy"])
    for f in r["films"]:
        print("film", {k: (round(v, 4) if isinstance(v, float) else v) for k, v in f.items()})
    print("martingale", r["martingale"])
    print("clock", r["clock"])
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_arrow.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
