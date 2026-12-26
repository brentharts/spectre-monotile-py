#!/usr/bin/env python3
"""
toymodel_v18, stage S11: Rule D on the falling probe.

S5 predicted that the fluctuating clock of Rule D reduces a massive probe in position at G M^2 R(r) / 2, and asked whether
free fall still removes the mean field when the clock fluctuates.  The probe is the massive particle of S1 (two-band chain,
H = N(x) h(k), N = 1 + alpha x).  The noise couples to its rest energy (Definition; its effect on the hopping is left out):

        d rho/dt = -i [H, rho] - Lam rho,      (Lam rho)(x, x') = (G M^2 / 2) R(|x - x'|) rho(x, x'),

with R the effective resistance of the triangular lattice along a line (S7), which makes the map completely positive.

Results (alpha = 5e-4, a fall of 10 sites in a time 100, packet width 12, G M^2 = 0, 0.005, 0.02)
  1. (Exact) The reduction term commutes with the free-fall transformation.  That transformation is a shift and a phase
     linear in x; the term multiplies rho(x, x') by a function of x - x'.  Checked on a random matrix with a whole-site
     shift: 1e-16.  So in the regime where free fall removes the field at all (S1 B4), it removes it from the noisy
     dynamics as well.
  2. (Numeric) On the chain the solution in the field and the transformed flat solution differ by a trace distance
     0.053 without noise, 0.063 and 0.082 with it.  The excess is the weight that has left the positive-energy band
     (result 4), which does not fall the same way.
  3. (Numeric) The probe is reduced.  Its purity falls from 1 to 0.68 and 0.22.  At short times the coherence between
     sites r apart decays at (G M^2 / 2) R(r): 0.998, 0.999, 1.000 of that for r = 4, 10, 20, the rate predicted in S5.
  4. (Negative, Numeric) It is heated as much as it is reduced.  Its width grows from 20.4 to 27.5 and 39.0, so the ratio
     of coherence length to width falls (1.41, 1.01, 0.62) mostly because the packet spreads.  Weight in the
     negative-energy band: 0, 2.2%, 8.5%.  The mean fall drops from 9.78 sites to 8.91 and 6.74.  The reason is in the
     kernel: R is 0.33 at one site and 0.88 at twenty, so the rule cannot reduce at long range without acting almost as
     strongly at short range, which is momentum diffusion.  A heated lattice probe leaves the regime of S1 (small momentum,
     positive band), and there it falls less.

Reading.  The equivalence principle of S1 is compatible with the reduction rule, exactly, because the noise depends on
differences of position only (S5 B2 seen from the probe).  What limits the probe is the short-range part of the kernel
on a lattice.  This is the toy's form of the known heating of the Diosi-Penrose model, whose cure there is a smearing
length; here the smearing length is one site.

Run:  python3 t18_probe.py    (`--tests-only` for the checks only; about 20 s)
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
import t18_equivalence as EQ     # noqa: E402
import t18_timelines as TL       # noqa: E402

L, M, SIGMA = 200, 1.0, 12.0
MASS = M / 4.0


def rates(g2):
    """(G M^2 / 2) R(|x - x'|) on the 2 L orbitals (both orbitals of a site are at the same place)."""
    r = np.array([TL.R((d, 0)) for d in range(L)])
    idx = np.arange(L)
    G = 0.5 * g2 * r[np.abs(idx[:, None] - idx[None, :])]
    return np.kron(G, np.ones((2, 2)))


def run(alpha, g2, T, dt=1.0, record=None):
    H, x = EQ.dirac_chain(lambda y: 1 + alpha * y, L, M)
    Hf, _ = EQ.dirac_chain(lambda y: 1 + 0 * y, L, M)
    psi0 = EQ.Evolver(Hf).positive(EQ.dirac_packet(x, 0.0, 0.0, SIGMA, M))
    rho = np.outer(psi0, psi0.conj())
    U = sl.expm(-1j * H * dt)
    D = np.exp(-rates(g2) * dt) if g2 > 0 else None
    out = []
    n = int(round(T / dt))
    for k in range(1, n + 1):
        rho = U @ rho @ U.conj().T
        if D is not None:
            rho = rho * D
        if record and k in record:
            out.append(rho.copy())
    return (rho, x, H, Hf) if not record else (out, x, H, Hf)


def site_matrix(rho):
    """Trace over the two orbitals: the density matrix in position."""
    return rho[0::2, 0::2] + rho[1::2, 1::2]


def free_fall_map(alpha, T, x):
    gam = 4 * alpha
    k = 2 * np.pi * np.fft.fftfreq(L)
    S = np.fft.ifft(np.exp(1j * k * (gam * T * T / 2))[:, None] * np.fft.fft(np.eye(L), axis=0), axis=0)
    W = np.diag(np.exp(-1j * MASS * gam * x * T)) @ S
    return np.kron(W, np.eye(2))


def trace_distance(a, b):
    return float(0.5 * np.abs(np.linalg.eigvalsh((a - b + (a - b).conj().T) / 2)).sum())


def overlap(a, b):
    return float(np.real(np.trace(a @ b)) / math.sqrt(np.real(np.trace(a @ a)) * np.real(np.trace(b @ b))))


def coherence_length(rs):
    idx = np.arange(L)
    d2 = (idx[:, None] - idx[None, :]) ** 2
    w = np.abs(rs) ** 2
    return float(math.sqrt((w * d2).sum() / w.sum()))


def width(rs, x):
    p = np.real(np.diag(rs))
    m = (p * x).sum()
    return float(math.sqrt((p * (x - m) ** 2).sum())), float(m)


def commutation_defect(alpha=5e-4, g2=0.02, T=100.0):
    rng = np.random.default_rng(0)
    A = rng.standard_normal((2 * L, 2 * L)) + 1j * rng.standard_normal((2 * L, 2 * L))
    A = A @ A.conj().T
    x = np.arange(L) - L / 2
    W = free_fall_map(alpha, T, x)
    # a periodic kernel is needed for the shift to commute exactly; use the same kernel made periodic
    r = np.array([TL.R((min(d, L - d), 0)) for d in range(L)])
    idx = np.arange(L)
    Dp = np.kron(np.exp(-0.5 * g2 * r[(idx[:, None] - idx[None, :]) % L]), np.ones((2, 2)))
    lhs = W @ (A * Dp) @ W.conj().T
    rhs = (W @ A @ W.conj().T) * Dp
    return float(np.abs(lhs - rhs).max() / np.abs(lhs).max())


def report(alpha=5e-4, fall=10.0):
    T = math.sqrt(2 * fall / (4 * alpha))
    T = float(round(T))
    out = {"T": T, "commutation_defect": commutation_defect()}
    flat, grad = {}, {}
    for g2 in (0.0, 0.005, 0.02):
        rf, x, H, Hf = run(0.0, g2, T)
        rg, _, _, _ = run(alpha, g2, T)
        flat[g2], grad[g2] = rf, rg
        W = free_fall_map(alpha, T, x)
        sf, sg = site_matrix(rf), site_matrix(rg)
        wf, mf = width(sf, x)
        wg, mg = width(sg, x)
        w, V = np.linalg.eigh(Hf)
        neg = float(np.real(np.einsum("ij,ji->", V[:, w < 0].conj().T @ rf, V[:, w < 0])))
        out["g2=%g" % g2] = {"overlap_with_transformed_flat": overlap(rg, W @ rf @ W.conj().T),
                             "trace_distance_to_transformed_flat": trace_distance(rg, W @ rf @ W.conj().T),
                             "purity": float(np.real(np.trace(rf @ rf))), "mean_position_in_field": mg, "width_in_field": wg,
                             "width_flat": wf, "coherence_length_flat": coherence_length(sf), "negative_band_weight": neg,
                             "energy_flat": float(np.real(np.trace(rf @ Hf)))}
    out["mean_position_difference"] = abs(out["g2=0.005"]["mean_position_in_field"] - out["g2=0"]["mean_position_in_field"])
    # short-time decay of coherences against (G M^2 / 2) R(r)
    g2, t1 = 0.02, 4.0
    r0, x, _, _ = run(0.0, 0.0, t1)
    r1, _, _, _ = run(0.0, g2, t1)
    s0, s1 = site_matrix(r0), site_matrix(r1)
    c = L // 2
    out["short_time"] = []
    for r in (4, 10, 20):
        a, b = c - r // 2, c + r // 2
        rate = -math.log(abs(s1[a, b]) / abs(s0[a, b])) / t1
        out["short_time"].append({"r": r, "rate": rate, "predicted": 0.5 * g2 * TL.R((r, 0)), "ratio": rate / (0.5 * g2 * TL.R((r, 0)))})
    out["initial"] = {"width": SIGMA, "coherence_length": coherence_length(site_matrix(run(0.0, 0.0, 1.0)[0]))}
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_reduction_commutes_with_free_fall():
    assert rep()["commutation_defect"] < 1e-12


def test_free_fall_removes_the_field_with_the_noise_on():
    r = rep()
    d0, d1, d2 = (r["g2=%g" % g]["trace_distance_to_transformed_flat"] for g in (0.0, 0.005, 0.02))
    w1, w2 = (r["g2=%g" % g]["negative_band_weight"] for g in (0.005, 0.02))
    assert d0 < 0.06 and d1 - d0 < 2 * w1 and d2 - d0 < 2 * w2


def test_the_probe_is_reduced_at_the_predicted_rate():
    r = rep()
    p = [r["g2=%g" % g]["purity"] for g in (0.0, 0.005, 0.02)]
    assert abs(p[0] - 1) < 1e-9 and p[0] > p[1] > p[2] and p[2] < 0.4
    for s in r["short_time"]:
        assert abs(s["ratio"] - 1) < 0.01


def test_the_probe_is_heated():
    r = rep()
    w = [r["g2=%g" % g]["width_flat"] for g in (0.0, 0.005, 0.02)]
    n = [r["g2=%g" % g]["negative_band_weight"] for g in (0.0, 0.005, 0.02)]
    f = [-r["g2=%g" % g]["mean_position_in_field"] for g in (0.0, 0.005, 0.02)]
    assert w[0] < w[1] < w[2] and abs(n[0]) < 1e-10 < n[1] < n[2] < 0.2 and f[0] > f[1] > f[2] > 5


def run_tests():
    tests = [test_reduction_commutes_with_free_fall, test_free_fall_removes_the_field_with_the_noise_on,
             test_the_probe_is_reduced_at_the_predicted_rate, test_the_probe_is_heated]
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
        with open(os.path.join(HERE, "results_probe.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
