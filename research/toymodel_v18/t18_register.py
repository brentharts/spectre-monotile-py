#!/usr/bin/env python3
"""
toymodel_v18, stage S12: a real-valued field for the gauged register, and the rate of S0's superposition.

S0 found that the ground state of the gauged K4 register (toymodel_v13) is a superposition of tilings that an observer
with a pair move can see (0.98) and that costs energy Gamma per pair move.  S3 could not give it a reduction rate: a pair
move changes two bits by the same sign, which is not neutral on a closed surface, and the fluxes are Z2-valued.

Definition.  The mass of the register is at its vertices: mu (1 - sigma_p), a cone point present or absent.  The field is
the real potential of that mass on the graph of the register, with kernel K = L^+ (the pseudo-inverse of the graph
Laplacian).  L^+ drops the uniform part of any source.  That is not an extra choice: a uniform change of the clock is the
common clock, removable by S1 and without a meaning by S2 and S5.  So E_Delta = G mu^2 d K d is defined for every pair of
tilings, neutral or not (d the difference of their bits).  Rule D of S4 with this kernel:

        d rho/dt = -i [H_gauge, rho] - (1/2) sum_pq C_pq [Z_p, [Z_q, rho]],      C = (G mu^2 / 4) K.

Results (K4, default couplings of v13, mu = 1)
  1. (Exact) The rule is gauge invariant: every Z_p commutes with every Gauss law, so the state stays physical
     (leak below 1e-12 over the whole run).
  2. (Exact) On K4, K = (1/4)(1 - J/4).  A pair move that opens or closes two cones together has E_Delta = G / 4; one
     that moves a cone from one vertex to the next has E_Delta = G / 2.  Moving mass costs twice what making it in a
     neutral-on-average way costs, because L^+ has dropped the uniform part.
  3. (Numeric) The rate of S0's superposition.  From the ground state the pair-move expectation (0.9805 at t = 0) decays
     at 0.187 G at first, between the two rates G / 8 and G / 4 of result 2.  Its half-life:
          G             0.03     0.1      0.3      1        3        10
          half-life     160      48.2     15.9     4.84     1.40     0.383
          times G       4.81     4.82     4.77     4.84     4.20     3.83
     So 4.8 / G while G is at most Gamma (tunnelling refills the coherence), falling towards ln 2 / 0.187 = 3.71 / G
     when G is large.
  4. (Numeric) The end state is the fully mixed state of the 64 physical states (purity 1/64 at G = 1 and 0.3), with
     energy +1.000, the mean of all physical states, against -6.774 in the ground state.  As for one pair (S4), the
     heating is bounded only because the register is finite.
  5. (Reading) The comparison S0 asked for.  The superposition of geometries is held by Gamma per pair move and removed at
     0.19 G.  Unlike the pair of S3 there is no stretch where the rule leaves it alone: the half-life is of order 5 / G for
     every G, and the only way to keep the superposition is G -> 0.

Not done.  Other registers (octahedron, icosahedron).  The record form of S10 on the register (the field as a record of
the cone positions).  Whether the classical chain of S7 describes the tilings at large G.

Run:  python3 t18_register.py    (`--tests-only` for the checks only; about 40 s)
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
import t18_ontology as ON      # noqa: E402

G13, GH = ON.G, ON.GH
_S = {}


def model():
    if not _S:
        s = ON.setup()
        M, n, B = s["M"], s["n"], s["B"]
        V = list(M.vertices)
        Zp = [B.conj().T @ GH.pauli_matrix(G13.Z(p), n) @ B for p in V]
        Hp = B.conj().T @ s["H"] @ B
        Hp = (Hp + Hp.conj().T) / 2
        A = sum((2 ** i) * z for i, z in enumerate(Zp))
        w, U = np.linalg.eigh((A + A.conj().T) / 2)              # a basis in which every Z_p is diagonal
        zs = np.array([np.real(np.diag(U.conj().T @ z @ U)) for z in Zp])      # (4, 64), entries +-1
        Ym = [U.conj().T @ (B.conj().T @ GH.pauli_matrix(G13.X(a) * G13.X(b) * G13.Z(M.tau((a, b))), n) @ B) @ U for (a, b) in M.edges]
        nv = len(V)
        Lap = np.zeros((nv, nv))
        for (a, b) in M.edges:
            i, j = V.index(a), V.index(b)
            Lap[i, i] += 1; Lap[j, j] += 1; Lap[i, j] -= 1; Lap[j, i] -= 1
        K = np.linalg.pinv(Lap)
        # leak out of the physical space: Z_p commutes with the Gauss laws
        leak = max(float(np.abs(GH.pauli_matrix(G13.Z(p), n) @ GH.pauli_matrix(M.G(q), n)
                                - GH.pauli_matrix(M.G(q), n) @ GH.pauli_matrix(G13.Z(p), n)).max()) for p in V for q in V)
        _S.update({"H": U.conj().T @ Hp @ U, "zs": zs, "Y": Ym, "K": K, "psi": U.conj().T @ (B.conj().T @ s["psi"]),
                   "z_defect": float(np.abs(np.abs(zs) - 1).max()), "gauge_commutator": leak, "edges": list(M.edges), "V": V})
    return _S


def rates(G, mu=1.0):
    m = model()
    dz = m["zs"][:, :, None] - m["zs"][:, None, :]                     # (4, 64, 64), entries 0, +-2
    return 0.5 * (G * mu * mu / 4) * np.einsum("pij,pq,qij->ij", dz, m["K"], dz)


def evolve(G, T, dt=0.01, sample=1):
    m = model()
    U = sl.expm(-1j * m["H"] * dt)
    D = np.exp(-rates(G) * dt)
    rho = np.outer(m["psi"], m["psi"].conj())
    ts, ys = [0.0], [mean_y(rho)]
    for k in range(1, int(round(T / dt)) + 1):
        rho = U @ rho @ U.conj().T
        rho = rho * D
        if k % sample == 0:
            ts.append(k * dt); ys.append(mean_y(rho))
    return rho, np.array(ts), np.array(ys)


def mean_y(rho):
    return float(np.mean([np.real(np.trace(rho @ y)) for y in model()["Y"]]))


def half_time(G):
    T = 8.0 / G
    dt = min(0.02, 0.01 / G)
    rho, ts, ys = evolve(G, T, dt=dt)
    k = int(np.argmax(ys < ys[0] / 2))
    t = ts[k - 1] + (ts[k] - ts[k - 1]) * (ys[k - 1] - ys[0] / 2) / (ys[k - 1] - ys[k])
    return {"G": G, "half_time": float(t), "times_G": float(t * G), "initial_rate_over_G": float(-(ys[1] - ys[0]) / (ts[1] - ts[0]) / ys[0] / G)}


def end_state(G=1.0, T=300.0):
    m = model()
    rho, _, _ = evolve(G, T, dt=0.02, sample=10 ** 9)
    return {"G": G, "purity": float(np.real(np.trace(rho @ rho))), "energy": float(np.real(np.trace(rho @ m["H"]))),
            "trace": float(np.real(np.trace(rho))), "mean_energy_of_all_states": float(np.real(np.trace(m["H"])) / 64),
            "pair_move": mean_y(rho)}


def report():
    m = model()
    K = m["K"]
    same = float(np.array([1, 1, 0, 0]) @ K @ np.array([1, 1, 0, 0]))
    dip = float(np.array([1, -1, 0, 0]) @ K @ np.array([1, -1, 0, 0]))
    return {"gauge_commutator": m["gauge_commutator"], "z_defect": m["z_defect"], "K_diagonal": float(K[0, 0]), "K_off": float(K[0, 1]),
            "E_delta_over_G": {"two_cones_together": same, "one_cone_moved": dip},
            "ground": {"pair_move": mean_y(np.outer(m["psi"], m["psi"].conj())), "energy": float(np.real(m["psi"].conj() @ m["H"] @ m["psi"]))},
            "half": [half_time(G) for G in (0.03, 0.1, 0.3, 1.0, 3.0, 10.0)], "end": [end_state(1.0), end_state(0.3, T=600.0)]}


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_rule_is_gauge_invariant_and_the_field_is_defined():
    r = rep()
    assert r["gauge_commutator"] < 1e-12 and r["z_defect"] < 1e-9
    assert abs(r["K_diagonal"] - 3 / 16) < 1e-12 and abs(r["K_off"] + 1 / 16) < 1e-12
    e = r["E_delta_over_G"]
    assert abs(e["two_cones_together"] - 0.25) < 1e-12 and abs(e["one_cone_moved"] - 0.5) < 1e-12
    assert min(np.linalg.eigvalsh(model()["K"])) > -1e-12


def test_ground_state_is_s0s():
    g = rep()["ground"]
    assert abs(g["pair_move"] - 0.9805) < 1e-3 and abs(g["energy"] + 6.7736) < 1e-3


def test_the_superposition_has_a_rate():
    h = rep()["half"]
    for x in h:
        assert 0.125 - 1e-3 <= x["initial_rate_over_G"] <= 0.25 + 1e-3
    assert all(a["half_time"] > b["half_time"] for a, b in zip(h, h[1:]))
    small = [x["times_G"] for x in h if x["G"] <= 1.0]
    assert max(small) - min(small) < 0.15 and 4.6 < min(small)
    assert math.log(2) / 0.1870 < h[-1]["times_G"] < min(small)            # towards ln 2 / rate when G is large


def test_end_state_is_fully_mixed():
    for e in rep()["end"]:
        assert abs(e["trace"] - 1) < 1e-9 and abs(e["purity"] - 1 / 64) < 2e-3
        assert abs(e["energy"] - e["mean_energy_of_all_states"]) < 0.05 and abs(e["pair_move"]) < 0.02


def run_tests():
    tests = [test_rule_is_gauge_invariant_and_the_field_is_defined, test_ground_state_is_s0s, test_the_superposition_has_a_rate,
             test_end_state_is_fully_mixed]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    for k, v in r.items():
        print(k, v)
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_register.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
