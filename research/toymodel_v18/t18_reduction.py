#!/usr/bin/env python3
"""
toymodel_v18, stage S4: a reduction rule with one ontology, on planar pairs.

The object is one state vector psi of n pair qubits.  Between events it follows v6's H = -Gamma sum tau^x - sum K tau^z tau^z.
Two rules are compared.  kappa = E_Delta / 4 = G q^2 R (S3), hbar = 1.

  Rule J (the rule of PLAN.md after S3; Definition).  Above the threshold E_Delta > 4 Gamma each pair has Poisson events at
      rate r = E_Delta - 16 Gamma^2 / E_Delta.  At an event the pair is found in |+-> or |-+> with the weights of psi and
      is then set to the Schroedinger-Newton state s+ or s- of S3.  Below the threshold there are no events.
  Rule D (Definition).  psi diffuses in a noise potential on the tile graph whose covariance is G times the graph's Green
      function, coupled to the charges:  d psi = [-iH - (1/2) sum C_AB (Z_A - z_A)(Z_B - z_B)] psi dt + sum (Z_A - z_A) psi dxi_A,
      Cov(dxi_A, dxi_B) = C_AB dt,  C_AA = kappa,  C_AB = G q^2 M_AB (S3).  Its average is
      d rho/dt = -i[H, rho] - (1/2) sum C_AB [Z_A, [Z_B, rho]]:  the coherence between two configurations s, s' decays at
      E_Delta(s, s') / 2.  This is Diosi's form with the tile graph's Green function in place of 1/r.

Results
  1. (Exact) Jumps to two non-orthogonal states cannot be repeatable: a two-outcome rule on a qubit that leaves s+ and s-
     fixed and has a linear average needs <s+|s-> = 0.  Rule J therefore reads tau^z and then sets s+-; applied to s+ it
     gives s- with probability (1 - z0) / 2.
  2. (Exact numerics) No signalling.  Two pairs with no coupling, in an entangled state; B applies a pulse, or changes its
     own Gamma, or does nothing.  The reduced state of A differs by less than 1e-12 under Rule D (also with correlated
     noise, C_AB != 0) and under Rule J.
  3. (Negative, Exact numerics) The Schroedinger-Newton equation itself signals.  If A's pair evolves by H[z] of S3, the two
     ensembles B can prepare at a distance by reading its bump or its tunnelling state (the same density matrix for A)
     separate: <tau^x_A> differs by up to 0.89 (Gamma = 0.223, kappa = 0.5).  S3's localised states can be where a rule
     sends a pair; they cannot be how it gets there.
  4. (Exact; simulated as a check) Born weights under Rule D.  With Gamma = 0, <P_s> is a martingale for every configuration
     s, so the chance of ending in s is |<s|psi>|^2.  4000 trajectories from weights (0.3, 0.7): 0.2925 end on the first
     (standard error 0.007), none undecided.  Under Rule J the weights are put in at each event.
  5. (Numeric) The average of 4000 trajectories of Rule D on two coupled pairs with correlated noise equals the master
     equation to 0.006 in every matrix element; every trajectory is a unit vector throughout.
  6. (Exact) The threshold becomes a crossover.  For one pair under Rule D, z = <tau^z> obeys z'' + 2 kappa z' + 4 Gamma^2 z = 0:
     it oscillates for E_Delta < 8 Gamma and is overdamped above.  Deep in the overdamped side a reduced pair flips at the
     rate Gamma^2 / kappa = 4 Gamma^2 / E_Delta.  S3's sharp threshold E_Delta = 4 Gamma belongs to the nonlinear equation;
     Rule J keeps it only because it is written into the rule.  Along the flow the overdamped stretch ends at
     tau = 0.001, 0.112, 0.479 for G = 1, 3, 30 (S3's tau*: 0.066, 0.205, 0.598).
  7. (Exact) Heating.  From the ground state a pair gains energy at 2 kappa Gamma = E_Delta Gamma / 2 under Rule D, and at
     most Gamma in all: its stationary state is the fully mixed one, <H> = 0 against -Gamma.  Under Rule J the stationary
     energy is -Gamma^2 / kappa (the energy of s+-).  There is no unbounded heating because a pair has two states.
  8. (Numeric) v7's Bell value.  The two-pair ground state at the Spectre end (2.454 with the read-out visibility, v7: 2.455)
     held for a time T before the read-out, Rule D with independent noise:
          G        0.01     0.1      0.493 (S3's G_min)    1
          T_2      29.6     2.96     0.621                 0.307       (the hold time at which the value reaches 2)
     T_2 = 0.30 / G, or 0.54 / E_Delta (0.535 to 0.556).  Under Rule J nothing happens below G_min (no events); at G = 1,
     T_2 = 0.154.
  9. (Exact, then Numeric) A patch.  On three pairs of the level-2 patch with the graph's own M_AB the decay of every
     coherence equals E_Delta(s, s') / 2 (to 1e-15, Gamma = 0).  The cat state of the frozen end (v6 E6.9), (|s> + |-s>)/sqrt 2
     for the classical ground state s of the central 6, 10, 14 pairs of level 3, has E_Delta(s, -s) = 5.27, 9.13, 12.45 times
     that of one interior pair.  It dies about 0.9 n times faster than one pair; the cross terms M_AB lower the sum by
     11 to 13%, because the ground state of the dipoles is the arrangement whose fields partly cancel.

Not done: the v1 form (a shock in `AxisNetwork.py` triggered by the field difference of two branches, with v2 Stage 1's
solver).  Rule J's events are v1's shocks with a rate and a place; nothing was computed on the timelines.

Run:  python3 t18_reduction.py    (`--tests-only` for the checks only; about 5 s)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys

import numpy as np
import scipy.linalg as sl

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v7"))
import t18_pair_energy as PE      # noqa: E402
import t7_bell as t7              # noqa: E402

t0, t6 = PE.t0, PE.t6
SX, SY, SZ, I2 = t0.SX, t0.SY, t0.SZ, t0.I2
R_PAIR = 0.1508                   # S3


def op(single, site, n):
    return t0.op(single, site, n)


def h_eff(n, Gam, K=None):
    H = np.zeros((2 ** n, 2 ** n), dtype=complex)
    for a in range(n):
        H -= (Gam[a] if np.ndim(Gam) else Gam) * op(SX, a, n)
    if K is not None:
        for a, b in itertools.combinations(range(n), 2):
            H -= K[a][b] * op(SZ, a, n) @ op(SZ, b, n)
    return H


# ---------------------------------------------------------------------------------------------
# master equations as superoperators (row-major vec: vec(A rho B) = kron(A, B^T) vec(rho))
# ---------------------------------------------------------------------------------------------
def sup(A, B):
    return np.kron(A, B.T)


def liouvillian_D(H, C):
    n = int(round(math.log2(H.shape[0])))
    I = np.eye(H.shape[0])
    L = -1j * (sup(H, I) - sup(I, H))
    Z = [op(SZ, a, n) for a in range(n)]
    for a in range(n):
        for b in range(n):
            if C[a][b] != 0:
                # -(1/2) C_ab [Z_a, [Z_b, rho]]
                L += -0.5 * C[a][b] * (sup(Z[a] @ Z[b], I) - sup(Z[a], Z[b]) - sup(Z[b], Z[a]) + sup(I, Z[b] @ Z[a]))
    return L


def sn_states(Gam, kappa):
    """Bloch angle of the localised stationary states of S3 (z0 = sqrt(1 - (Gam/kappa)^2)); None below the threshold."""
    if kappa <= Gam:
        return None
    z0 = math.sqrt(1 - (Gam / kappa) ** 2)
    th = math.acos(z0)
    sp = np.array([math.cos(th / 2), math.sin(th / 2)], dtype=complex)
    sm = np.array([math.sin(th / 2), math.cos(th / 2)], dtype=complex)
    return z0, sp, sm


def rate_J(Gam, kappa):
    ED = 4 * kappa
    return ED - 16 * Gam ** 2 / ED if ED > 4 * Gam else 0.0


def kraus_J(Gam, kappa):
    z0, sp, sm = sn_states(Gam, kappa)
    up, dn = np.array([1, 0], dtype=complex), np.array([0, 1], dtype=complex)
    return [np.outer(sp, up.conj()), np.outer(sm, dn.conj())]


def liouvillian_J(H, Gam, kappa):
    n = int(round(math.log2(H.shape[0])))
    I = np.eye(H.shape[0])
    L = -1j * (sup(H, I) - sup(I, H))
    for a in range(n):
        g = Gam[a] if np.ndim(Gam) else Gam
        r = rate_J(g, kappa)
        if r == 0:
            continue
        for K in kraus_J(g, kappa):
            Ka = op(K, a, n)
            L += r * sup(Ka, Ka.conj().T)
        L -= r * np.eye(L.shape[0])
    return L


def evolve(L, rho, t):
    d = rho.shape[0]
    return (sl.expm(L * t) @ rho.reshape(-1)).reshape(d, d)


def ptrace_keep_first(rho, n):
    T = rho.reshape(2, 2 ** (n - 1), 2, 2 ** (n - 1))
    return np.einsum("aibi->ab", T)


# ---------------------------------------------------------------------------------------------
# 1. repeatable jumps need orthogonal states
# ---------------------------------------------------------------------------------------------
def repeat_probability(Gam, kappa):
    z0, sp, sm = sn_states(Gam, kappa)
    Ks = kraus_J(Gam, kappa)
    comp = sum(K.conj().T @ K for K in Ks)
    p_flip = float(np.linalg.norm(Ks[1] @ sp) ** 2)
    return {"z0": z0, "overlap": float(abs(np.vdot(sp, sm))), "completeness_defect": float(np.abs(comp - np.eye(2)).max()),
            "flip_probability": p_flip, "predicted": (1 - z0) / 2}


# ---------------------------------------------------------------------------------------------
# 2, 3. signalling
# ---------------------------------------------------------------------------------------------
def no_signalling(Gam=0.223, kappa=0.5, cross=0.2, t=3.0):
    n = 2
    bell = np.zeros(4, dtype=complex)
    bell[0] = math.sqrt(0.7); bell[3] = math.sqrt(0.3)
    worst = {"D": 0.0, "J": 0.0}
    for rule in ("D", "J"):
        ref = None
        for choice in ("nothing", "pulse", "other_gamma"):
            psi = bell.copy()
            GamB = Gam
            if choice == "pulse":
                psi = np.kron(I2, sl.expm(1j * 0.7 * SX)) @ psi
            if choice == "other_gamma":
                GamB = 3 * Gam
            H = h_eff(n, [Gam, GamB])
            if rule == "D":
                L = liouvillian_D(H, [[kappa, cross * kappa], [cross * kappa, kappa]])
            else:
                L = liouvillian_J(H, [Gam, GamB], kappa)
            rA = ptrace_keep_first(evolve(L, np.outer(psi, psi.conj()), t), n)
            if ref is None:
                ref = rA
            worst[rule] = max(worst[rule], float(np.abs(rA - ref).max()))
    return worst


def sn_evolve(psi, Gam, kappa, T, dt=1e-3):
    for _ in range(int(round(T / dt))):
        z = float(np.real(np.vdot(psi, SZ @ psi)))
        H = -Gam * SX - kappa * z * SZ
        psi = sl.expm(-1j * H * dt) @ psi
    return psi


def sn_signalling(Gam=0.223, kappa=0.5, T=12.0, steps=24):
    """A's ensemble after B reads its bump ({|+z>, |-z>}) or its tunnelling state ({|+x>, |-x>}); both are rho = 1/2."""
    ez = [np.array([1, 0], dtype=complex), np.array([0, 1], dtype=complex)]
    ex = [np.array([1, 1], dtype=complex) / math.sqrt(2), np.array([1, -1], dtype=complex) / math.sqrt(2)]
    best = 0.0
    for k in range(1, steps + 1):
        t = T * k / steps
        xs = []
        for ens in (ez, ex):
            rho = sum(0.5 * np.outer(p, p.conj()) for p in (sn_evolve(v, Gam, kappa, t, dt=5e-3) for v in ens))
            xs.append(float(np.real(np.trace(rho @ SX))))
        best = max(best, abs(xs[0] - xs[1]))
    return best


# ---------------------------------------------------------------------------------------------
# 4, 5. trajectories of Rule D
# ---------------------------------------------------------------------------------------------
def diffuse(psi0, H, C, T, dt, ntraj, seed=1):
    """Euler-Maruyama for Rule D, vectorised over trajectories.  Returns the final states (ntraj, dim) and the worst norm error."""
    n = int(round(math.log2(len(psi0))))
    rng = np.random.default_rng(seed)
    zdiag = np.array([np.real(np.diag(op(SZ, a, n))) for a in range(n)])          # (n, dim)
    C = np.asarray(C, float)
    Lc = np.linalg.cholesky(C + 1e-15 * np.eye(n))
    psi = np.tile(psi0.astype(complex), (ntraj, 1))
    U = sl.expm(-1j * H * dt).T
    for _ in range(int(round(T / dt))):
        psi = psi @ U
        p = np.abs(psi) ** 2
        z = p @ zdiag.T                                                         # (ntraj, n)
        dxi = rng.standard_normal((ntraj, n)) @ Lc.T * math.sqrt(dt)
        dev = zdiag[None, :, :] - z[:, :, None]                                 # (ntraj, n, dim)
        Q = np.einsum("ab,tad,tbd->td", C, dev, dev)
        noise = np.einsum("ta,tad->td", dxi, dev)
        # Ito: d psi = psi (-Q dt / 2 + noise) with <noise^2> = Q dt, so d ln psi = noise - Q dt
        psi = psi * np.exp(noise - Q * dt)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
    return psi


def born_test(a2=0.3, kappa=1.0, T=6.0, ntraj=4000):
    psi0 = np.array([math.sqrt(a2), math.sqrt(1 - a2)], dtype=complex)
    psi = diffuse(psi0, np.zeros((2, 2), dtype=complex), [[kappa]], T, 2e-3, ntraj)
    p = np.abs(psi[:, 0]) ** 2
    return {"weight": a2, "fraction_first": float((p > 0.5).mean()), "undecided": float(((p > 0.01) & (p < 0.99)).mean()),
            "mean_p": float(p.mean())}


def average_test(ntraj=4000, T=2.0):
    Gam, K, kappa, cross = 0.5, 0.6, 0.4, 0.15
    H = h_eff(2, Gam, [[0, K], [K, 0]])
    C = [[kappa, cross], [cross, kappa]]
    psi0 = np.array([0.6, 0.3, -0.5, 0.55], dtype=complex)
    psi0 /= np.linalg.norm(psi0)
    psi = diffuse(psi0, H, C, T, 1e-3, ntraj)
    rho_traj = np.einsum("ti,tj->ij", psi, psi.conj()) / ntraj
    rho_me = evolve(liouvillian_D(H, C), np.outer(psi0, psi0.conj()), T)
    return {"max_difference": float(np.abs(rho_traj - rho_me).max()), "norm_error": float(np.abs(np.linalg.norm(psi, axis=1) - 1).max()),
            "purity_of_average": float(np.real(np.trace(rho_me @ rho_me)))}


# ---------------------------------------------------------------------------------------------
# 6, 7. one pair
# ---------------------------------------------------------------------------------------------
def one_pair(Gam, kappa):
    H = h_eff(1, Gam)
    out = {}
    for rule, L in (("D", liouvillian_D(H, [[kappa]])), ("J", liouvillian_J(H, Gam, kappa))):
        if rule == "J" and rate_J(Gam, kappa) == 0:
            out[rule] = None                                    # no events below the threshold: unitary
            continue
        ev = np.linalg.eigvals(L)
        ev = ev[np.argsort(-ev.real)]
        w, V = np.linalg.eig(L)
        st = V[:, np.argmin(np.abs(w))].reshape(2, 2)
        st = st / np.trace(st)
        out[rule] = {"eigenvalues": [complex(x) for x in ev], "oscillates": bool(np.abs(ev.imag).max() > 1e-9),
                     "slowest": float(-ev[1].real), "steady_energy": float(np.real(np.trace(st @ H))),
                     "steady_z2": float(np.real(np.trace(st @ st)))}
    rho0 = np.array([[0.5, 0.5], [0.5, 0.5]], dtype=complex)         # ground state of -Gam tau^x
    eps = 1e-5
    out["heating_rate_D"] = float(np.real(np.trace((evolve(liouvillian_D(H, [[kappa]]), rho0, eps) - rho0) @ H)) / eps)
    return out


# ---------------------------------------------------------------------------------------------
# 8. the Bell value of v7
# ---------------------------------------------------------------------------------------------
def bell_value(rho, tau=0.0):
    c = math.exp(-t0.h(tau) ** 2 / 2)
    return t7.chsh_plane(t7.corr(rho)) * (1 - c * c)


def bell_hold(G, rule="D", tau=0.0):
    psi, Gam, K = t7.two_pair_state(tau)
    H = t0.effective_hamiltonian(Gam, K)
    kappa = G * R_PAIR * t0.h(tau) ** 2
    L = liouvillian_D(H, [[kappa, 0], [0, kappa]]) if rule == "D" else liouvillian_J(H, Gam, kappa)
    rho0 = np.outer(psi, psi.conj())
    v0 = bell_value(rho0, tau)
    f = lambda T: bell_value(evolve(L, rho0, T), tau) - 2
    if rule == "J" and rate_J(Gam, kappa) == 0:
        return {"G": G, "rule": rule, "value_at_0": v0, "T2": None}
    lo, hi = 0.0, 1e-3
    while f(hi) > 0 and hi < 1e4:
        hi *= 2
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) > 0 else (lo, mid)
    return {"G": G, "rule": rule, "value_at_0": v0, "T2": (lo + hi) / 2, "T2_times_E_Delta": (lo + hi) / 2 * 4 * kappa}


# ---------------------------------------------------------------------------------------------
# 9. patches
# ---------------------------------------------------------------------------------------------
def gram(level, idx):
    """Mt_AB = (e_i - e_j) L^+ (e_k - e_l) for the pairs idx of a patch (diagonal: R_A)."""
    s = PE.substrate(level)
    phis = []
    for a in idx:
        i, j = s["pairs"][a]
        rho = np.zeros(s["n"])
        rho[i], rho[j] = 1.0, -1.0
        phis.append(PE.potential(level, rho))
    M = np.zeros((len(idx), len(idx)))
    for x, a in enumerate(idx):
        for y, b in enumerate(idx):
            k, l = s["pairs"][b]
            M[x, y] = phis[x][k] - phis[x][l]
    return M


def patch_decay(G=1.0, q=1.0, t=0.7):
    idx = t6.cluster(2, 3)
    M = gram(2, idx)
    C = G * q * q * M
    n = 3
    H = np.zeros((8, 8), dtype=complex)
    L = liouvillian_D(H, C)
    psi = np.ones(8, dtype=complex) / math.sqrt(8)
    rho = evolve(L, np.outer(psi, psi.conj()), t)
    worst = 0.0
    spins = [np.array([1 - 2 * ((s >> (n - 1 - a)) & 1) for a in range(n)]) for s in range(8)]
    for s in range(8):
        for u in range(8):
            d = spins[s] - spins[u]
            ED = G * q * q * float(d @ M @ d)
            worst = max(worst, abs(abs(rho[s, u]) * 8 - math.exp(-ED * t / 2)))
    return {"worst": worst, "M": M.tolist(), "min_eig": float(np.linalg.eigvalsh(M).min())}


def cat_lifetimes():
    out = []
    for n in (6, 10, 14):
        idx = t6.cluster(3, n)
        K, _ = t6.couplings_at(0.0, 3, idx)
        s = np.array(t6.classical_ground(K)[1], float)
        M = gram(3, idx)
        full = float(s @ M @ s)
        diag = float(np.trace(M))
        out.append({"n": n, "E_cat_over_E_pair": full / R_PAIR, "independent": diag / R_PAIR, "cross_share": (full - diag) / diag})
    return out


def flow_markers():
    rows = []
    for G in (1.0, 3.0, 30.0):
        f = lambda tau, target: G * R_PAIR * t0.h(tau) ** 2 * math.exp(t0.h(tau) ** 2 / 2) - target
        row = {"G": G}
        for name, target in (("tau_star_SN", 1.0), ("tau_overdamped", 2.0)):
            if f(0.0, target) <= 0:
                row[name] = None
                continue
            lo, hi = 0.0, 1.0
            for _ in range(60):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if f(mid, target) > 0 else (lo, mid)
            row[name] = (lo + hi) / 2
        rows.append(row)
    return rows


def report():
    out = {"repeat": repeat_probability(0.223, 0.5), "no_signalling": no_signalling(), "sn_signalling": sn_signalling(),
           "born": born_test(), "average": average_test(),
           "one_pair": {"%.2f" % k: one_pair(1.0, k) for k in (0.5, 1.9, 2.1, 8.0)},
           "bell": [bell_hold(G, "D") for G in (0.01, 0.1, 1 / (R_PAIR * 3 * math.exp(1.5)), 1.0)] + [bell_hold(G, "J") for G in (0.3, 1.0)],
           "patch": patch_decay(), "cats": cat_lifetimes(), "flow": flow_markers()}
    return out


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_jumps_to_sn_states_are_not_repeatable():
    r = rep()["repeat"]
    assert r["overlap"] > 0.1 and r["completeness_defect"] < 1e-12
    assert abs(r["flip_probability"] - r["predicted"]) < 1e-12 and r["flip_probability"] > 0.01


def test_no_signalling_for_both_rules():
    r = rep()["no_signalling"]
    assert r["D"] < 1e-10 and r["J"] < 1e-10


def test_schroedinger_newton_signals():
    assert rep()["sn_signalling"] > 0.05


def test_born_weights_from_the_diffusion():
    r = rep()["born"]
    assert abs(r["fraction_first"] - r["weight"]) < 0.03 and r["undecided"] < 0.01 and abs(r["mean_p"] - r["weight"]) < 0.03


def test_trajectories_average_to_the_master_equation():
    r = rep()["average"]
    assert r["max_difference"] < 0.05 and r["norm_error"] < 1e-9 and r["purity_of_average"] < 0.9


def test_crossover_at_e_delta_equal_eight_gamma():
    o = rep()["one_pair"]
    assert o["0.50"]["D"]["oscillates"] and o["1.90"]["D"]["oscillates"]
    assert not o["2.10"]["D"]["oscillates"] and not o["8.00"]["D"]["oscillates"]
    k = 8.0
    assert abs(o["8.00"]["D"]["slowest"] - (k - math.sqrt(k * k - 4))) < 1e-9          # ~ 2 Gamma^2 / kappa
    assert abs(o["0.50"]["heating_rate_D"] - 2 * 0.5 * 1.0) < 1e-3
    assert abs(o["8.00"]["D"]["steady_energy"]) < 1e-9 and o["0.50"]["J"] is None
    for k in ("1.90", "2.10", "8.00"):
        assert abs(o[k]["J"]["steady_energy"] + 1 / float(k)) < 1e-6           # -Gamma^2 / kappa


def test_bell_value_hold_time_scales_as_one_over_g():
    b = [x for x in rep()["bell"] if x["rule"] == "D"]
    assert abs(b[0]["value_at_0"] - 2.455) < 2e-3
    prods = [x["T2"] * x["G"] for x in b]
    assert max(prods) / min(prods) < 1.06
    j = [x for x in rep()["bell"] if x["rule"] == "J"]
    assert j[0]["T2"] is None and j[1]["T2"] is not None


def test_patch_decay_is_e_delta_over_two():
    p = rep()["patch"]
    assert p["worst"] < 1e-9 and p["min_eig"] > 0
    for c in rep()["cats"]:
        assert abs(c["E_cat_over_E_pair"] / c["n"] - 1) < 0.2 and c["cross_share"] < 0


def run_tests():
    tests = [test_jumps_to_sn_states_are_not_repeatable, test_no_signalling_for_both_rules, test_schroedinger_newton_signals,
             test_born_weights_from_the_diffusion, test_trajectories_average_to_the_master_equation,
             test_crossover_at_e_delta_equal_eight_gamma, test_bell_value_hold_time_scales_as_one_over_g,
             test_patch_decay_is_e_delta_over_two]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    for k in ("repeat", "no_signalling", "sn_signalling", "born", "average"):
        print(k, r[k])
    for k, v in r["one_pair"].items():
        print("kappa/Gamma", k, {x: (v[x]["oscillates"], round(v[x]["slowest"], 4), round(v[x]["steady_energy"], 4)) for x in ("D", "J") if v[x]},
              "heating", round(v["heating_rate_D"], 4))
    for b in r["bell"]:
        print("bell", b)
    print("patch", r["patch"]["worst"], r["patch"]["min_eig"])
    for c in r["cats"]:
        print("cat", c)
    print("flow", r["flow"])
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_reduction.json"), "w") as f:
            json.dump(r, f, indent=1, default=lambda o: [o.real, o.imag] if isinstance(o, complex) else float(o))


if __name__ == "__main__":
    main(sys.argv[1:])
