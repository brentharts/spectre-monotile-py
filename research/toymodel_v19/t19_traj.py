#!/usr/bin/env python3
"""
toymodel_v19, stage S2: the field on trajectories.  One diamond and its own field, each with a state.

S1 used rate equations for a slow rule.  Here the field is carried along: one state vector for the diamond and one
field configuration for each history (requirement R1 as PLAN.md Section 1 states it).

Definitions.  Torus of the triangular lattice, side Lt.  Field phi, pi with
      d phi = pi dt ,     d pi = ( -c^2 L phi - gam pi ) dt + (c^2 G / 4) q dY ,     gam = 2 eta c ,
q the four charges of the diamond's flip, dY = dI / sqrt(k) its record, dI = 2 sqrt(k) <Z> dt + dW, k = lam G M_0 / 8
(lam = 1 is the least noise).  The diamond: H = -g X - (1/2) (q . phi) Z, and the measurement of Z with strength k.
The damping gam stands for the field leaving: it is S1's i eta, so S1's formula on the same torus is the prediction,
      p = 2 Im(f) / (lam + |f|^2 / lam) ,   f = F_0(w / c) / F_0(0) ,   w = 2 g .

Results (g = 1, G = 0.4, eta = 0.08, torus of 32, 150 histories, a time 160 after a burn-in of 80)
  1. (Numeric) S1's formula holds with the field carried along, to the accuracy of a rule that is not quite slow:
            c            0.69      0.8       2.0
            w / c        2.9       2.5       1.0
            <X>          0.220     0.261     0.068
            formula      0.261     0.327     0.049
     (On this small, damped torus the formula gives more than S1's 0.264 on a large one.  The first two fall short
     by 16% and 20%, as a rule of this strength did in v18's S25 and S29; the third is 0.02 above.)
  2. (Numeric; R3) The field's influence has a front, and a soft one.  Two histories with the same noise, the
     diamond flipped in one at t = 20, c = 0.8.  Long waves on this lattice go at c sqrt(3/2) = 0.98 sites per unit
     time.  The difference of the field at a distance r:
            r                                        6          10         14
            reaches a tenth of its later size at     6.1        12.0       16.3
            r / (c sqrt(3/2))                        6.1        10.2       14.3
            reaches a millionth of it at             1.7        4.5        7.8
            size at a quarter of r / c, over later   3e-6       1e-9       4e-13
     The bulk of the change arrives at the wave speed.  Ahead of it there are tails, small and falling fast with
     distance, because a lattice field in continuous time has no sharp cone.  So R3 holds as a front and not as an
     exact zero; PLAN.md's "zero to rounding" was too strong for a lattice and is corrected there.
  3. (Exact, and Numeric; R4) The energy ledger.  The record drives the field with white noise, which puts in a
     power  P = c^4 G / (lam M_0)  for each diamond, whatever the diamond does:
            c                  0.69      0.8       2.0
            P, formula         0.160     0.290     11.35
            taken out          0.155     0.290     11.37
            energy held        1.40      2.27      35.6
     So the energy in a fixed region is stationary (D5), and what leaves is not small: it is the noise of the
     record, radiated.  At fixed G it grows as c^4: an instantaneous field is the limit of infinite power.  For
     comparison the diamond's own energy scale is g = 1.
  4. (Reading) The classical field with a state behaves as S1 said, has a front, and meets R4 in the sense of D5.
     The price is item 3: a field sourced by a noisy record carries that noise away as radiation, at a power fixed
     by G, c and the strength of the measurement and independent of the state of the matter.  This is the diffusion
     of the field that goes with the decoherence of the matter.  S5's radiated power is this number, and not the
     small one that S1's item 3 suggested.  A weaker measurement radiates more (1 / lam) and a stronger one
     decoheres more: the trade of v18's S10, now with a power attached.

Not done: the strip with the field (S1's rates only); a second body that feels the field (the front is read off the
field itself); absorbing edges in place of a uniform damping; the Fock comparison of PLAN.md Section 1.

Run:  python3 t19_traj.py    (`--tests-only` for the checks only; about 6 minutes; needs research/toymodel_v18)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t19_field as FD      # noqa: E402

M0 = FD.M[0]
QS = (((0, 0), 1.0), ((0, 1), 1.0), ((1, 0), -1.0), ((-1, 1), -1.0))     # the flip's charges, as in t19_field


def laplacian(f):
    """Triangular lattice: neighbours (+-1, 0), (0, +-1), +-(1, -1); matches 6 - 2 cos k1 - 2 cos k2 - 2 cos(k2 - k1)."""
    return (6 * f - np.roll(f, 1, 1) - np.roll(f, -1, 1) - np.roll(f, 1, 2) - np.roll(f, -1, 2)
            - np.roll(np.roll(f, 1, 1), -1, 2) - np.roll(np.roll(f, -1, 1), 1, 2))


def run(c, G=0.4, lam=1.0, eta=0.08, Lt=32, ntraj=150, T=240.0, burn=80.0, dt=0.01, seed=3, flip_at=None, probes=()):
    """Returns the averages after the burn-in; with flip_at, also the field at the probe distances for every step."""
    rng = np.random.default_rng(seed)
    k = lam * G * M0 / 8
    sk, gam, amp = math.sqrt(k), 2 * eta * c, (c * c * G / 4) / math.sqrt(k)
    psi = np.zeros((ntraj, 2), dtype=complex)
    psi[:, 0] = 1.0
    phi = np.zeros((ntraj, Lt, Lt))
    pi = np.zeros((ntraj, Lt, Lt))
    o = Lt // 2
    sites = [((o + a) % Lt, (o + b) % Lt, q) for (a, b), q in QS]
    n = int(T / dt)
    acc = {"x": 0.0, "field": 0.0, "out": 0.0, "n": 0}
    trace = np.zeros((n, len(probes)))
    for step in range(n):
        if flip_at is not None and abs(step * dt - flip_at) < dt / 2:
            psi = psi[:, ::-1].copy()
        z = np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2
        dW = rng.normal(0.0, math.sqrt(dt), ntraj)
        dI = 2 * sk * z * dt + dW
        dz = np.stack([1 - z, -1 - z], axis=1)
        psi = psi + 1j * dt * psi[:, ::-1] + (-0.5 * k * dz ** 2 * dt + sk * dz * dW[:, None]) * psi      # g = 1
        pi += (-c * c * laplacian(phi) - gam * pi) * dt
        for a, b, q in sites:
            pi[:, a, b] += amp * q * dI
        phi += pi * dt
        qphi = sum(q * phi[:, a, b] for a, b, q in sites)
        psi[:, 0] *= np.exp(0.5j * qphi * dt)
        psi[:, 1] *= np.exp(-0.5j * qphi * dt)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        for i, r in enumerate(probes):
            trace[step, i] = phi[0, (o + r) % Lt, o]
        if step * dt >= burn and step % 20 == 0:
            acc["x"] += 2 * (psi[:, 0].conj() * psi[:, 1]).real.mean()
            acc["field"] += (0.5 * np.sum(pi ** 2, axis=(1, 2)) + 0.5 * c * c * np.sum(phi * laplacian(phi), axis=(1, 2))).mean()
            acc["out"] += gam * np.sum(pi ** 2, axis=(1, 2)).mean()
            acc["n"] += 1
    m = max(acc["n"], 1)
    return {"c": c, "x": acc["x"] / m, "field_energy": acc["field"] / m, "power_out": acc["out"] / m,
            "power_in": 2 * amp * amp, "k": k}, trace


def formula(c, lam=1.0, eta=0.08, Lt=32):
    F = FD.lattice_response(np.array([0.0, 2.0 / c]), eta, Lt)
    f = F[0, 1] / F[0, 0].real
    return float(2 * f.imag / (lam + abs(f) ** 2 / lam))


def front(c=0.8, probes=(6, 10, 14), flip_at=20.0, T=50.0, dt=0.01):
    a, ta = run(c, ntraj=2, T=T, burn=T, flip_at=None, probes=probes, dt=dt)
    b, tb = run(c, ntraj=2, T=T, burn=T, flip_at=flip_at, probes=probes, dt=dt)
    d = np.abs(tb - ta)
    out = []
    for i, r in enumerate(probes):
        big = d[:, i].max()
        first = int(np.argmax(d[:, i] > 1e-6 * big))
        early = d[: int((flip_at + 0.25 * r / c) / dt), i].max()
        tenth = int(np.argmax(d[:, i] > 0.1 * big))
        out.append({"r": r, "arrival_millionth": first * dt - flip_at, "arrival_tenth": tenth * dt - flip_at,
                    "r_over_speed": r / (c * math.sqrt(1.5)), "early_over_later": float(early / big)})
    return out


def report():
    out = {"one_diamond": []}
    for c in (2.0 / 2.9, 0.8, 2.0):
        r, _ = run(c)
        r["formula"] = formula(c)
        out["one_diamond"].append(r)
        print("one diamond", {a: float("%.4g" % b) for a, b in r.items()}, flush=True)
    out["front"] = front()
    for x in out["front"]:
        print("front", x, flush=True)
    out["power_formula_0.8"] = 0.8 ** 4 * 0.4 / M0
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_laplacian_is_s1s():
    Lt = 16
    k = 2 * np.pi * np.fft.fftfreq(Lt)
    f = np.cos(k[3] * np.arange(Lt))[:, None] * np.cos(k[5] * np.arange(Lt))[None, :] + 0 * np.zeros((Lt, Lt))
    g = np.exp(1j * (k[3] * np.arange(Lt)[:, None] + k[5] * np.arange(Lt)[None, :]))
    lam = 6 - 2 * np.cos(k[3]) - 2 * np.cos(k[5]) - 2 * np.cos(k[5] - k[3])
    out = laplacian(g.real[None]) + 1j * laplacian(g.imag[None])
    assert np.abs(out[0] - lam * g).max() < 1e-12 and f.shape == (Lt, Lt)


def test_formula_with_the_field_carried_along():
    for r in rep()["one_diamond"]:
        assert abs(r["x"] - r["formula"]) < 0.08, r
    x = {round(r["c"], 2): r["x"] for r in rep()["one_diamond"]}
    assert x[0.8] > 0.2 and x[2.0] < 0.07


def test_front():
    f = rep()["front"]
    for x in f:
        assert x["arrival_millionth"] < x["arrival_tenth"] and x["early_over_later"] < 1e-5, x
        assert abs(x["arrival_tenth"] / x["r_over_speed"] - 1) < 0.25, x          # the bulk arrives at c sqrt(3/2)
    assert f[0]["early_over_later"] > 1e3 * f[1]["early_over_later"] > 1e6 * f[2]["early_over_later"]     # tails fall fast with distance


def test_energy_ledger():
    r = [x for x in rep()["one_diamond"] if abs(x["c"] - 0.8) < 1e-9][0]
    assert abs(r["power_in"] - rep()["power_formula_0.8"]) < 1e-9
    assert abs(r["power_out"] / r["power_in"] - 1) < 0.05 and r["field_energy"] > 0


def run_tests():
    tests = [test_laplacian_is_s1s, test_formula_with_the_field_carried_along, test_front, test_energy_ledger]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_traj.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
