#!/usr/bin/env python3
"""
toymodel_v18, stage S29: a retarded field between bodies.  Delays that differ from pair to pair.

S22 to S28 used one delay (or one kernel of delays) for every record: on the strip the field of a diamond came back
to it, and reached every other diamond, after the same time.  A field of finite speed does not do that: it reaches a
farther body later.  Here the record of body j acts on body k after a delay d_jk of its own.

Definitions.  Kernel C (S10; C = (G/4) M on the strip).  The modes of C are monitored, c_m = sum_j A_mj Z_j with
A = sqrt(lam c_m / 2) v_m, and dI_m = 2 <c_m> dt + dW_m.  The record of site j is dY_j = sum_m (A^-1)_jm dI_m
= 2 <Z_j> dt + noise, with the noises of different sites correlated as (A^T A)^-1.  It acts on site k through
      H_fb = sum_jk V_jk Y'_j(t - d_jk) Z_k ,     V = -C / 2 .
lam = 1 is the least-noise choice of S10 (eta = 1), used in S23 to S28.  With every d_jk equal this is S23.
The local scheme, for comparison: every site monitored on its own with strength k and independent noise, same V.

Argument (a slow rule).  With F_m = sum_jk V_jk (A^-1)_jm Z_k(d_jk), L_m = c_m - i F_m, and between eigenstates
      W(a -> b) = sum_m | <b|c_m|a> - i sum_jk V_jk (A^-1)_jm exp(i w d_jk) <b|Z_k|a> |^2 .
Two bodies that do not interact otherwise, C = [[a, b], [b, a]], self delay ds, cross delay dx, lam = 1 (Exact):
      <X> = sin(w ds) / ( 1 + 2 b^2 sin^2( w (dx - ds) / 2 ) / (a^2 - b^2) ) .
  - The cooling term is 2 V_AA sin(w ds): only a body's own record, coming back to it, cools it.  The field of the
    other body cools nothing, at any delay.
  - If the cross field arrives at another time than the self field, it heats.  The least-noise rule works by a
    cancellation between the noise that the self field and the cross field carry; a difference of delays undoes it,
    by 4 b^2 sin^2(w (dx - ds) / 2) / (a^2 - b^2), which has no bound as b approaches a.

Results
  1. (Numeric) Two bodies on trajectories (w = 2, a = 0.1; 1000 trajectories):
            b, ds, dx          0.05, pi/4, pi/4   0.08, pi/4, pi/4   0.05, pi/4, 3pi/4   0.08, pi/4, 3pi/4   0.08, pi/4, pi/2   0.05, 0, pi/4
            <X_A> simulated    0.920              0.918              0.554               0.200               0.307              0.006
            formula            1                  1                  0.600               0.220               0.360              0
     (the shortfall of 8% at equal delays is that of S25 for a rule of this strength).
  2. (Negative) The strip with a delay that grows with distance, d_jk = d0 + tc |j - k|, d0 = 0.4, lam = 1.  Steady
     energy above the ground state per site, from the rates:
            tc                 0       0.05    0.1     0.2     0.4     0.8
            energy             0.153   0.336   0.582   0.909   1.126   1.201        (no delay at all: 1.284)
     A step of delay of one eighth of the self delay doubles the energy; a step equal to it leaves the strip hot.
     The kernel of the strip has eigenvalues from 0.0103 to 0.997, a ratio of 97, which is the b near a of the
     two-body formula.  With only the self delay (cross fields at once) the energy is 1.086; with only the cross
     fields delayed it is 1.288.
     On trajectories with a delay for each pair of sites (G = kappa/2, S23's burn-in): 0.144, 0.559, 1.126 at
     tc = 0, 0.1, 0.4, against 0.113, 0.494, 1.110 from the rates run for the same time.  tc = 0 is S23's number.
  3. (Negative) Measuring more strongly does not rescue it.  The best lam and its energy:
            tc                 0       0.05    0.1     0.2     0.4     0.8
            best lam           1.0     1.2     1.4     2.2     3.4     4.7
            energy             0.153   0.332   0.546   0.809   0.996   1.068
  4. (Numeric; rates only) The local scheme is robust and warmer.  Best k (1.2 |V_jj|) and d0:
            tc                 0       0.1     0.4     1.6
            energy             0.371   0.417   0.504   0.364
     Its noises are independent from site to site, so there is no cancellation to undo.  The mode is not filled
     in this scheme (p0 - p1 = 0.02, 0.01, -0.02, -0.26).
  5. (Reading; corrects the reading of S22 to S24) The friction of a late field is each body's own record coming
     back to it.  "The delay is a length over a speed" holds for that self term, with the length the size of the
     body.  It does not extend to the field between bodies: in the least-noise rule the fields of different bodies
     must arrive together, and a field of finite speed does not.  S23's cooling of the strip took one delay for all
     pairs of diamonds, which is a rigid delay and not a retarded field.  With delays that grow with distance the
     strip is cold only if the step is far below the self delay, or if the rule gives up the least noise for local
     noise, at 0.37 to 0.50 instead of 0.15.  So the trade of S10 (least noise) meets retardation: the rule with the
     least noise is the one that a finite speed breaks.

Not done: the local scheme on trajectories; schemes between least noise and local; a kernel of delays for each
pair; two bodies that also tunnel between each other; rings longer than 6.

Run:  python3 t18_retpair.py    (`--tests-only` for the checks only; about 4 minutes)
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
import t18_rates as R       # noqa: E402
import t18_strip as ST      # noqa: E402

N, M = R.N, R.M
DIST = np.array([[min((j - k) % N, (k - j) % N) for k in range(N)] for j in range(N)])


# ---------------------------------------------------------------- two bodies
def p_two(a, b, ds, dx, w=2.0):
    return math.sin(w * ds) / (1 + 2 * b * b * math.sin(w * (dx - ds) / 2) ** 2 / (a * a - b * b))


def two_body_rates(a, b, ds, dx, Gam=1.0):
    """<X_A> from the general rate formula, for two pairs with H0 = -Gam (X_A + X_B)."""
    C = np.array([[a, b], [b, a]])
    c, v = np.linalg.eigh(C)
    A, Ap, V = np.sqrt(c / 2)[:, None] * v.T, v / np.sqrt(c / 2)[None, :], -C / 2
    w = 2 * Gam
    d = np.array([[ds, dx], [dx, ds]])
    up = dn = 0.0                                                  # A flips; <b|Z_A|a> = 1, <b|Z_B|a> = 0
    for m in range(2):
        f = sum(V[j, 0] * Ap[j, m] * np.exp(1j * w * d[j, 0]) for j in range(2))
        up += abs(A[m, 0] - 1j * f) ** 2
        dn += abs(A[m, 0] - 1j * np.conj(f)) ** 2
    return float((dn - up) / (dn + up))


def two_body_trajectories(a, b, ds, dx, Gam=1.0, ntraj=1000, T=250.0, burn=150.0, dt=2e-3, seed=2):
    rng = np.random.default_rng(seed)
    C = np.array([[a, b], [b, a]])
    c, v = np.linalg.eigh(C)
    km = c / 2
    z = np.array([[1, 1, -1, -1], [1, -1, 1, -1]], dtype=float)    # Z_A, Z_B on |z_A z_B>
    O, Ap, V = v.T @ z, v / np.sqrt(km)[None, :], -C / 2
    s = np.arange(4)
    H0 = np.zeros((4, 4))
    H0[s ^ 2, s] += -Gam
    H0[s ^ 1, s] += -Gam
    U = expm(-1j * H0 * dt).T
    ns, nx = int(round(ds / dt)), int(round(dx / dt))
    nmax = max(ns, nx) + 1
    buf = np.zeros((nmax, ntraj, 2))
    psi = np.zeros((ntraj, 4), dtype=complex)
    psi[:, 0] = 1.0
    acc, cnt = 0.0, 0
    for k in range(int(T / dt)):
        om = (np.abs(psi) ** 2) @ O.T
        dW = rng.normal(0.0, math.sqrt(dt), (ntraj, 2))
        dI = 2 * np.sqrt(km)[None, :] * om * dt + dW
        fac = np.ones_like(psi)
        for m in range(2):
            dev = O[m][None, :] - om[:, m][:, None]
            fac = fac + (-0.5 * km[m] * dev ** 2 * dt + math.sqrt(km[m]) * dev * dW[:, m][:, None])
        psi = (psi * fac) @ U
        buf[k % nmax] = dI @ Ap.T                                  # the records of the two bodies
        Ys, Yx = buf[(k - ns) % nmax], buf[(k - nx) % nmax]
        thA = V[0, 0] * Ys[:, 0] + V[1, 0] * Yx[:, 1]
        thB = V[1, 1] * Ys[:, 1] + V[0, 1] * Yx[:, 0]
        psi = psi * np.exp(-1j * (thA[:, None] * z[0][None, :] + thB[:, None] * z[1][None, :]))
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k * dt >= burn and k % 20 == 0:
            acc += np.real(np.sum(psi.conj() * psi[:, s ^ 2], axis=1)).mean()
            cnt += 1
    return float(acc / cnt)


# ---------------------------------------------------------------- the strip
def _zel(g, kappa):
    E, V = R.eigen(g, kappa)
    z = ST.zvals(N)
    return E, V, np.array([V.conj().T @ (z[j][:, None] * V) for j in range(N)])


def site_rates(G, delays, lam=1.0, g=1.0, kappa=1.0, cache={}):
    """rate[b, a] for the scheme of the Definitions; delays[dist], dist = 0 .. N/2."""
    if (g, kappa) not in cache:
        cache[(g, kappa)] = _zel(g, kappa)
    E, V, Zel = cache[(g, kappa)]
    C = (G / 4) * ST.ring_gram(N, M)
    c, v = np.linalg.eigh(C)
    A, Ap, Vk = np.sqrt(lam * c / 2)[:, None] * v.T, v / np.sqrt(lam * c / 2)[None, :], -C / 2
    w = E[:, None] - E[None, :]
    rate = np.zeros((2 ** N, 2 ** N))
    for m in range(N):
        T1 = np.tensordot(A[m], Zel, axes=1)
        T2 = np.zeros_like(T1)
        for dl in range(N // 2 + 1):
            q = ((Vk * (DIST == dl)) * Ap[:, m][:, None]).sum(axis=0)
            T2 = T2 + np.exp(1j * w * delays[dl]) * np.tensordot(q, Zel, axes=1)
        rate += np.abs(T1 - 1j * T2) ** 2
    np.fill_diagonal(rate, 0.0)
    return E, V, rate


def local_rates(G, delays, k, g=1.0, kappa=1.0):
    E, V, Zel = _zel(g, kappa)
    Vk = -(G / 4) * ST.ring_gram(N, M) / 2
    w = E[:, None] - E[None, :]
    rate = np.zeros((2 ** N, 2 ** N))
    for j in range(N):
        T2 = np.zeros((2 ** N, 2 ** N), dtype=complex)
        for q in range(N):
            T2 = T2 + (Vk[j, q] / math.sqrt(k)) * np.exp(1j * w * delays[DIST[j, q]]) * Zel[q]
        rate += np.abs(math.sqrt(k) * Zel[j] - 1j * T2) ** 2
    np.fill_diagonal(rate, 0.0)
    return E, V, rate


def steady(rate):
    A = rate - np.diag(rate.sum(axis=0))
    A[-1, :] = 1.0
    b = np.zeros(len(A))
    b[-1] = 1.0
    return np.linalg.solve(A, b)


def _energy_levels(V, G):
    Hf = ST.hamiltonian(N, 1.0, 1.0, G, M)
    return np.real(np.einsum("ia,ij,ja->a", V.conj(), Hf, V)), np.linalg.eigh(Hf)


def steady_energy(rate, V, G=0.1):
    ef, (wf, _) = _energy_levels(V, G)
    p = steady(rate)
    return float((p @ ef - wf[0]) / N), float(p[0] - p[1])


def protocol_energy(G, delays, burn):
    E, V, rate = site_rates(G, delays)
    ef, (wf, Vf) = _energy_levels(V, G)
    p = np.abs(V.conj().T @ Vf[:, 0]) ** 2
    A = rate - np.diag(rate.sum(axis=0))
    p = expm(A * burn / 2) @ p
    step, es = expm(A * burn / 80), []
    for _ in range(41):
        es.append(p @ ef)
        p = step @ p
    return float((np.mean(es) - wf[0]) / N)


def strip_trajectories(G, delays, ntraj=400, burn=40.0, dt=0.005, seed=7):
    """S23's trajectories with the record of each site fed back to each site after its own delay; the energy only."""
    rng = np.random.default_rng(seed)
    z = ST.zvals(N)
    H = ST.hamiltonian(N, 1.0, 1.0, 0.0, M)
    Hfull = ST.hamiltonian(N, 1.0, 1.0, G, M)
    wf, Vf = np.linalg.eigh(Hfull)
    U = expm(-1j * H * dt).T
    C = (G / 4) * ST.ring_gram(N, M)
    c, v = np.linalg.eigh(C)
    km = c / 2
    O, Ap = v.T @ z, v / np.sqrt(km)[None, :]
    Wd = [(-C / 2) * (DIST == dl) for dl in range(len(delays))]
    nl = [int(round(d / dt)) for d in delays]
    nmax = max(nl) + 1
    buf = np.zeros((nmax, ntraj, N))
    psi = np.tile(Vf[:, 0], (ntraj, 1)).astype(complex)
    nb, es = int(burn / dt), []
    for k in range(nb):
        om = (np.abs(psi) ** 2) @ O.T
        dW = rng.normal(0.0, math.sqrt(dt), (ntraj, N))
        dI = 2 * np.sqrt(km)[None, :] * om * dt + dW
        fac = np.ones_like(psi)
        for m in range(N):
            dev = O[m][None, :] - om[:, m][:, None]
            fac = fac + (-0.5 * km[m] * dev ** 2 * dt + math.sqrt(km[m]) * dev * dW[:, m][:, None])
        psi = (psi * fac) @ U
        buf[k % nmax] = dI @ Ap.T
        th = np.zeros((ntraj, N))
        for dl, n in enumerate(nl):
            th += buf[(k - n) % nmax] @ Wd[dl]
        psi = psi * np.exp(-1j * th @ z)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k >= nb // 2 and k % 40 == 0:
            es.append(float(np.real(np.sum(psi.conj() * (psi @ Hfull.T), axis=1)).mean()))
    return float((np.mean(es) - wf[0]) / N)


def ramp(d0, tc):
    return [d0 + tc * k for k in range(N // 2 + 1)]


def report():
    out = {"two_bodies": [], "strip": [], "strip_lam": [], "strip_trajectories": [], "local": []}
    q = math.pi / 4
    for b, ds, dx in ((0.05, q, q), (0.08, q, q), (0.05, q, 3 * q), (0.08, q, 3 * q), (0.08, q, 2 * q), (0.05, 0.0, q)):
        out["two_bodies"].append({"a": 0.1, "b": b, "ds": ds, "dx": dx, "x_simulated": two_body_trajectories(0.1, b, ds, dx),
                                  "formula": p_two(0.1, b, ds, dx), "from_rates": two_body_rates(0.1, b, ds, dx)})
        print("two bodies", {k: float("%.4g" % v) for k, v in out["two_bodies"][-1].items()}, flush=True)
    for tc in (0.0, 0.05, 0.1, 0.2, 0.4, 0.8):
        E, V, rate = site_rates(0.1, ramp(0.4, tc))
        e, f = steady_energy(rate, V)
        out["strip"].append({"tc": tc, "energy": e, "filling": f})
        rows = []
        for lam in np.geomspace(1, 40, 25):
            E, V, rate = site_rates(0.1, ramp(0.4, tc), lam)
            rows.append((steady_energy(rate, V)[0], float(lam)))
        out["strip_lam"].append({"tc": tc, "best_lam": min(rows)[1], "energy": min(rows)[0]})
        print("strip", out["strip"][-1], out["strip_lam"][-1], flush=True)
    for name, dl in (("self_only", [0.4, 0, 0, 0]), ("cross_only", [0.0, 0.4, 0.4, 0.4]), ("no_delay", [0.0] * 4)):
        E, V, rate = site_rates(0.1, dl)
        out[name] = steady_energy(rate, V)[0]
    out["kernel_eigenvalues"] = [float(x) for x in np.linalg.eigvalsh(ST.ring_gram(N, M))]
    for tc in (0.0, 0.1, 0.4):
        out["strip_trajectories"].append({"tc": tc, "trajectories": strip_trajectories(0.5, ramp(0.4, tc)), "rates": protocol_energy(0.5, ramp(0.4, tc), 40.0)})
        print("strip trajectories", out["strip_trajectories"][-1], flush=True)
    a = (0.1 / 4) * M[0] / 2
    for tc in (0.0, 0.1, 0.4, 1.6):
        rows = []
        for kk in np.geomspace(0.3, 6, 14):
            for d0 in np.arange(0.2, 0.9, 0.05):
                E, V, rate = local_rates(0.1, ramp(d0, tc), kk * a)
                e, f = steady_energy(rate, V)
                rows.append((e, float(kk), float(d0), f))
        e, kk, d0, f = min(rows)
        out["local"].append({"tc": tc, "energy": e, "k_over_V": kk, "d0": d0, "filling": f})
        print("local", out["local"][-1], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_two_body_formula_is_the_rate_formula():
    rng = np.random.default_rng(1)
    for _ in range(200):
        a = rng.uniform(0.05, 0.3)
        b = rng.uniform(-0.95, 0.95) * a
        ds, dx = rng.uniform(0, 3, 2)
        assert abs(p_two(a, b, ds, dx) - two_body_rates(a, b, ds, dx)) < 1e-10
    assert abs(p_two(0.1, 0.09, 0.3, 0.3) - math.sin(0.6)) < 1e-12 and abs(p_two(0.1, 0.05, 0.0, 1.0)) < 1e-12


def test_equal_delays_are_s27():
    E, V, rate = site_rates(0.1, [0.4] * 4)
    E2, V2, S = R.weights(1.0, 1.0, 0.1)
    ref = S * (1 - np.sin(0.4 * (E2[:, None] - E2[None, :])))
    np.fill_diagonal(ref, 0.0)
    assert np.abs(rate - ref).max() < 1e-12


def test_two_bodies_on_trajectories():
    for x in rep()["two_bodies"]:
        assert abs(x["x_simulated"] - x["formula"]) < 0.09, x
    t = {(x["b"], round(x["dx"] / (math.pi / 4))): x["x_simulated"] for x in rep()["two_bodies"] if x["ds"] > 0}
    assert t[(0.05, 1)] > 0.9 and t[(0.08, 1)] > 0.9 and t[(0.05, 3)] < 0.6 and t[(0.08, 3)] < 0.25


def test_a_step_of_delay_heats_the_strip():
    e = {x["tc"]: x["energy"] for x in rep()["strip"]}
    assert e[0.0] < 0.16 and e[0.05] > 2 * e[0.0] and e[0.4] > 1.1 and rep()["self_only"] > 1.0 and rep()["cross_only"] > 1.25
    for x in rep()["strip_trajectories"]:
        assert abs(x["trajectories"] - x["rates"]) < 0.08, x
    t = {x["tc"]: x["trajectories"] for x in rep()["strip_trajectories"]}
    assert abs(t[0.0] - 0.144) < 0.002 and t[0.4] > 1.1                 # tc = 0 is S23's run, by another code


def test_more_measurement_does_not_rescue_it_and_local_noise_is_robust():
    for x in rep()["strip_lam"]:
        if x["tc"] >= 0.2:
            assert x["energy"] > 0.8, x
    e = [x["energy"] for x in rep()["local"]]
    assert max(e) < 0.52 and min(e) > 0.35


def run_tests():
    tests = [test_two_body_formula_is_the_rate_formula, test_equal_delays_are_s27, test_two_bodies_on_trajectories,
             test_a_step_of_delay_heats_the_strip, test_more_measurement_does_not_rescue_it_and_local_noise_is_robust]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_retpair.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
