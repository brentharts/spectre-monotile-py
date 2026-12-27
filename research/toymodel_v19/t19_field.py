#!/usr/bin/env python3
"""
toymodel_v19, stage S1: the kernel, derived.  The record of v18 as the source of a wave equation.

v18 (S22 to S29) fed the record of the masses back to them through a kernel of delays that was chosen: one delay
(S23), a spread (S28), a delay for each pair (S29).  Here the kernel is not chosen.  The record is the source of a
field with its own equation, and the matter feels that field.

Definitions.  Triangular lattice with Laplacian L (the lattice of Lockwood's strip, v18 S15).  A classical field,
      phi'' = -c^2 L phi + (c^2 G / 4) sum_j q_j Y'_j(t) ,
where q_j is the charge pattern of flip j (+1, +1, -1, -1 on four sites) and Y_j the record of site j (v18 S29:
dY_j = 2 <Z_j> dt + noise).  The matter feels  H_fb = -(1/2) sum_j (q_j . phi) Z_j.  In frequency the record of j
acts on k through
      V_jk(w) = -(G / 8) F_|j-k|(w / c) ,     F_k(x) = q_0 ( L - (x + i0)^2 )^-1 q_k ,
which replaces v18's V_jk exp(i w d_jk).  F is computed on a torus of side Lt with x + i eta in place of x + i0.
The rule: the modes of the static kernel are monitored with strength lam c_m / 2 (lam = 1 is v18's least noise);
or each site on its own with strength k (the local rule of S29).  Rates and steady state as in v18 S27 to S29, for a
slow rule.  Energies are steady, above the ground state of H0 = kappa Q - g sum X, per diamond, at g = kappa = 1.

Results
  1. (Exact numerics) The static limit is v18's kernel: F_k(0) = 0.56401, -0.24396, -0.03023, -0.00531 = M_k of
     S15.  So with c -> infinity this is Rule D with v18's sourced field, and nothing but c is new.  A rigid delay
     put through this module's rate code gives 0.154 (S27: 0.1535, with the sourced field in the energy).
  2. (Correction to PLAN revision 0, Section 3) A mass for the field does not give v18's smearing length.  A massive
     field has the static kernel 1 / (L + m^2/c^2), a cut at long range.  v18's smeared kernel is
     1 / (L (1 + ell^2 L)^2), a cut at short range.  They are different operators.  The field here is massless and
     the smearing length stays what it was in S13, a size of the body, put in.
  3. (Numeric) One diamond.  p(w) = 2 Im(phi) / (1 + |phi|^2), phi = F_0(w/c) / F_0(0):
            w / c      0.2      0.4      0.7      1.0      1.5      2.0      2.5      2.9      3.3
            p          0.001    0.002    0.007    0.023    0.088    0.195    0.264    0.187    0.017
     The largest p is 0.264 at w = 2.5 c, just below the top of the lattice's band (3 c), and p never goes negative.
     For w well below c the field answers at once and in phase: the body is small against the wavelength, its own
     field is a static field that follows it, and the radiation that could carry energy off is weak (the source is
     a quadrupole).  The friction of S22 needed a quarter period of delay; a wave field gives a body that delay
     only when the wavelength is the size of the body.
  4. (Negative; the kill condition of the plan) The strip is hot for every speed.  Least-noise rule:
            c          0.3      0.5      0.8      1        1.3      2        3        5        20
            energy     1.222    1.061    1.094    1.096    1.099    1.168    1.233    1.278    1.287
     against 1.288 with no delay at all and 0.153 for v18's rigid delay.  Measuring more strongly (lam up to 30)
     brings it to 0.904 at best (c = 1.3, lam = 3.9); the local rule to 0.979 at best (c = 1.3).  Nothing is below 0.90.
  5. (Numeric) A larger body helps one diamond and not the strip.  With v18's smearing length ell:
            ell                   0        0.5      1        2        4
            largest p             0.273    0.424    0.573    0.707    0.790
            at w / c              2.49     2.38     2.31     2.32     2.42
            strip, least energy   1.050    0.999    0.973    0.940    0.839     (over c; eta = 0.02, torus of 512)
     The best frequency stays at the lattice's band edge and does not move to c / ell.
  6. (Numeric) Dependence on the cut.  Item 4 with eta = 0.05 and 0.02 on a torus of 512 against eta = 0.01 on
     1024: the energies differ by up to 0.09 (eta = 0.05) and 0.025 (eta = 0.02), least where the field is fast.  The conclusion does not depend on it.
  7. (Reading) W2 and W3 of the plan are not escaped by giving the record a wave equation.  The kernel that the
     field equation gives is signed and causal, as the notes asked, and it is the wrong kernel for friction: nearly
     instantaneous and reactive.  v18's cooling (S23) used a delay with nothing to carry it.  What a field with a
     state does provide is a place for energy to go, and item 3 says how little goes there from a small body.  The
     plan's next stages (S2, S3) are about momentum and causality, not cooling, and are not affected; S4 and S5 now
     have a definite expectation: reduction with heating, and a radiated power that is small against the heating.

Not done: a field in three dimensions (radiation from a small source is weaker there, not stronger); a field with
a mass; a rule that is not slow; trajectories with the field (S2); sources that are monopoles (v18's pair qubit).

Run:  python3 t19_field.py    (`--tests-only` for the checks only; about 2 minutes; needs research/toymodel_v18)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v18"))
import t18_rates as R       # noqa: E402
import t18_retpair as RP    # noqa: E402
import t18_strip as ST      # noqa: E402

N, M = R.N, R.M
XS = np.linspace(0, 12, 1201)


def lattice_response(xs, eta, Lt, ell=0.0, kmax=3):
    """F_k(x) = q_0 S (L - (x + i eta)^2)^-1 S q_k on a torus of side Lt; S = (1 + ell^2 L)^-1."""
    k = 2 * np.pi * np.fft.fftfreq(Lt)
    k1, k2 = np.meshgrid(k, k, indexing="ij")
    lam = (6 - 2 * np.cos(k1) - 2 * np.cos(k2) - 2 * np.cos(k2 - k1)).ravel()
    q = (1 + np.exp(-1j * k2) - np.exp(-1j * k1) - np.exp(-1j * (k2 - k1))).ravel()      # +(0,0) +(0,1) -(1,0) -(-1,1)
    keep = lam > 1e-12
    w2 = (np.abs(q) ** 2 / (1 + ell * ell * lam) ** 2)[keep]
    ph = [np.exp(-1j * k1.ravel() * kk)[keep] for kk in range(kmax + 1)]
    lam = lam[keep]
    out = np.zeros((kmax + 1, len(xs)), dtype=complex)
    for i, x in enumerate(xs):
        g = w2 / (lam - (x + 1j * eta) ** 2)
        for kk in range(kmax + 1):
            out[kk, i] = np.sum(g * ph[kk]) / Lt ** 2
    return out


def one_diamond(F, lam=1.0):
    phi = F[0] / F[0, 0].real
    return 2 * phi.imag / (lam + np.abs(phi) ** 2 / lam)


_Z = {}


def _strip():
    if not _Z:
        E, V, Zel = RP._zel(1.0, 1.0)
        _Z.update(E=E, V=V, Zel=Zel, W=E[:, None] - E[None, :])
    return _Z["E"], _Z["V"], _Z["Zel"], _Z["W"]


def _table(F, c):
    E, V, Zel, W = _strip()
    x = np.abs(W) / c
    return [np.interp(x, XS, F[kk].real, right=0.0) + 1j * np.sign(W) * np.interp(x, XS, F[kk].imag, right=0.0) for kk in range(4)]


def strip_energy(F, c, lam=1.0, local_k=None, G=0.1):
    """Steady energy above the ground state of H0 per diamond, and p0 - p1.  F may be any response table on XS."""
    E, V, Zel, W = _strip()
    Mk = [float(F[k, 0].real) for k in range(4)]
    Fk = _table(F, c)
    rate = np.zeros((2 ** N, 2 ** N))
    if local_k is None:
        C = (G / 4) * ST.ring_gram(N, Mk)
        cc, v = np.linalg.eigh(C)
        A, Ap = np.sqrt(lam * cc / 2)[:, None] * v.T, v / np.sqrt(lam * cc / 2)[None, :]
        for m in range(N):
            T1 = np.tensordot(A[m], Zel, axes=1)
            T2 = np.zeros_like(T1)
            for dl in range(4):
                q = ((RP.DIST == dl) * Ap[:, m][:, None]).sum(axis=0)
                T2 = T2 - (G / 8) * Fk[dl] * np.tensordot(q, Zel, axes=1)
            rate += np.abs(T1 - 1j * T2) ** 2
    else:
        k = local_k * (G / 8) * Mk[0]
        for j in range(N):
            T2 = np.zeros((2 ** N, 2 ** N), dtype=complex)
            for q in range(N):
                T2 = T2 - ((G / 8) / math.sqrt(k)) * Fk[RP.DIST[j, q]] * Zel[q]
            rate += np.abs(math.sqrt(k) * Zel[j] - 1j * T2) ** 2
    np.fill_diagonal(rate, 0.0)
    p = RP.steady(rate)
    return float((p @ E - E[0]) / N), float(p[0] - p[1])


def report():
    out = {}
    out["static"] = [float(x) for x in lattice_response(np.array([0.0]), 0.0, 512)[:, 0].real]
    rigid = np.array([M[k] * np.exp(1j * XS * 0.4) for k in range(4)])
    out["rigid_delay"] = strip_energy(rigid, 1.0)[0]
    flat = np.array([M[k] * np.ones(len(XS)) for k in range(4)], dtype=complex)
    out["no_delay"] = strip_energy(flat, 1.0)[0]
    F = {"fine": lattice_response(XS, 0.01, 1024), "mid": lattice_response(XS, 0.02, 512), "coarse": lattice_response(XS, 0.05, 512)}
    p = one_diamond(F["fine"])
    out["one_diamond"] = [{"x": float(XS[i]), "p": float(p[i])} for i in (20, 40, 70, 100, 150, 200, 250, 290, 330)]
    out["one_diamond_max"] = {"p": float(p.max()), "x": float(XS[int(p.argmax())]), "least": float(p.min())}
    cs = (0.3, 0.5, 0.8, 1.0, 1.3, 2.0, 3.0, 5.0, 20.0)
    out["strip"] = {name: [{"c": c, "energy": strip_energy(Fx, c)[0]} for c in cs] for name, Fx in F.items()}
    lam_rows = [(strip_energy(F["fine"], c, lam)[0], c, float(lam)) for c in cs for lam in np.geomspace(1, 30, 16)]
    loc_rows = [(strip_energy(F["fine"], c, local_k=kk)[0], c, float(kk)) for c in cs for kk in np.geomspace(0.2, 30, 16)]
    out["best_lam"] = dict(zip(("energy", "c", "lam"), min(lam_rows)))
    out["best_local"] = dict(zip(("energy", "c", "k"), min(loc_rows)))
    print("static", out["static"], "rigid", out["rigid_delay"], "no delay", out["no_delay"], flush=True)
    print("one diamond", out["one_diamond"], out["one_diamond_max"], flush=True)
    for name in F:
        print("strip", name, [(r["c"], round(r["energy"], 3)) for r in out["strip"][name]], flush=True)
    print("best lam", out["best_lam"], "best local", out["best_local"], flush=True)
    out["size"] = []
    for ell in (0.0, 0.5, 1.0, 2.0, 4.0):
        Fe = lattice_response(XS, 0.02, 512, ell)
        pe = one_diamond(Fe)
        rows = [(strip_energy(Fe, c)[0], c) for c in (0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 20.0)]
        out["size"].append({"ell": ell, "largest_p": float(pe.max()), "at": float(XS[int(pe.argmax())]), "least_energy": min(rows)[0], "at_c": min(rows)[1]})
        print("size", out["size"][-1], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_static_limit_is_v18s_kernel():
    assert np.abs(np.array(rep()["static"]) - np.array(M)).max() < 1e-6
    assert abs(rep()["rigid_delay"] - 0.1535) < 5e-4 and rep()["no_delay"] > 1.28


def test_massive_field_is_not_the_smearing_filter():
    lam = np.linspace(0.1, 9, 50)
    a, b = 1 / (lam + 0.5), 1 / (lam * (1 + 0.5 * lam) ** 2)
    assert np.abs(a / a[0] - b / b[0]).max() > 0.3                 # not proportional: different operators
    assert (1 / (lam + 0.5))[0] / (1 / lam)[0] < 0.2 and b[-1] / (1 / lam)[-1] < 0.05      # one cuts long range, the other short


def test_one_diamond_is_weakly_cooled_and_never_inverted():
    m = rep()["one_diamond_max"]
    assert 0.2 < m["p"] < 0.3 and 2.2 < m["x"] < 2.8 and m["least"] > -1e-3
    small = [r["p"] for r in rep()["one_diamond"] if r["x"] <= 1.0]
    assert max(small) < 0.03


def test_strip_is_hot_for_every_speed():
    for name, rows in rep()["strip"].items():
        assert min(r["energy"] for r in rows) > 0.95, name
    assert rep()["best_lam"]["energy"] > 0.8 and rep()["best_local"]["energy"] > 0.9
    fine = {r["c"]: r["energy"] for r in rep()["strip"]["fine"]}
    assert abs(fine[20.0] - rep()["no_delay"]) < 0.01


def test_a_larger_body_cools_one_diamond_more_but_not_the_strip():
    s = rep()["size"]
    assert all(s[i]["largest_p"] < s[i + 1]["largest_p"] for i in range(len(s) - 1))
    assert all(2.0 < r["at"] < 2.8 for r in s) and min(r["least_energy"] for r in s) > 0.8


def run_tests():
    tests = [test_static_limit_is_v18s_kernel, test_massive_field_is_not_the_smearing_filter, test_one_diamond_is_weakly_cooled_and_never_inverted,
             test_strip_is_hot_for_every_speed, test_a_larger_body_cools_one_diamond_more_but_not_the_strip]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_field.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
