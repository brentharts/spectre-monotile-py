#!/usr/bin/env python3
"""
toymodel_v18, stage S20: reduction, equivalence, bounded energy.  Which two.

S11: Rule D is the same in every frame and heats without bound.  S17 to S19: Rule F bounds the heating and has a rest
frame.  S19 asked for a friction against the source of the field in place of the lattice.  Here the question is put
where boosts are exact: bodies on a ring, in the basis of plane waves, k = n kappa.  A boost by u shifts n by m u /
kappa and nothing else, so "the same in every frame" can be tested to rounding.

Definitions (hbar = 1).  Bodies a with inertial and gravitational mass m_a, H = sum k_a^2 / 2 m_a.  The mass density at
wave number q = j kappa is n_q = sum_a m_a exp(i q x_a).  A rule of the kernel type is
      D rho = sum_q c_q ( L_q rho L_q^dag - (1/2) { L_q^dag L_q, rho } ),     c_q > 0 the kernel in Fourier form,
  Rule D   L_q = n_q
  Rule F   L_q = n_q + i tau dn_q/dt,  dn_q/dt = i [H, n_q]                         (friction against the ring)
  Rule G   L_q = n_q + i tau i [H_int, n_q],  H_int = H - P^2 / 2 M_tot             (friction against the centre of mass)
  Rule L   L_q = n_q + (d/2)(1 + i) dn_q/dt                                          (S22's late field to first order in
           the delay d, at least decoherence; d/2 = tau in the tables.  Its Hermitian part is the density half a
           delay later, its anti-Hermitian part the friction of Rule F)
  Rule LG  Rule L with H_int in place of H                                           (a field that is late in the frame
           of the centre of mass)
Here c_j = c0 / j^2 for j = +-1, +-2, c0 = 0.01, kappa = 0.25.

Results (tau = 0.2 unless said)
  1. (Exact numerics) One body, Rule D.  The same in every frame (boost defect below 1e-9, set by the cut-off).  The
     kinetic energy rises at sum_q c_q m^2 q^2 / 2m whatever the state: 0.00125 (m = 1) and 0.0025 (m = 2) at
     velocities 0, 1.5, 3.  No force.
  2. (Exact numerics) One body, Rule F.  Not the same in every frame (defect 0.07).  The heating falls with the speed
     and changes sign (0.00097, -0.00123, -0.00782 at v = 0, 1.5, 3 for m = 1), and there is a drag -gamma p with
     gamma = 0.00098 for m = 1 and 0.00198 for m = 2: the drag rate grows with the mass, as in S19.  Plane waves go
     to plane waves, so the populations obey a classical rate equation; its steady state has k T = <k^2>/m = 2.490,
     1.240, 0.616 for tau = 0.1, 0.2, 0.4 (m = 1), against 1/(4 tau) = 2.5, 1.25, 0.625, and the same for m = 2.
  3. (Exact) One body, Rule G.  H_int = 0, so Rule G is Rule D: the difference of the two generators is 0.0.  For a
     rule of this type, L_q = exp(i q x) a_q(k), to be the same in every frame, a_q cannot depend on k; then it is
     Rule D with another kernel.  An isolated body has no friction that is the same in every frame.
  4. (Exact numerics) Two bodies, masses 4 and 1 (and 4 and 2).  Rule D and Rule G are the same in every frame
     (defects below 2e-15; every rate below is unchanged by a boost to 2e-16); Rule F is not (0.014).
        (a) Under Rule D the variance of the total momentum grows at sum_q c_q q^2 <n_q^dag n_q> (checked: 0.042547,
            0.043280, 0.041469 against the same), a structure factor of positions that no velocity enters.
        (b) Under Rule G it grows at 0.0428, 0.0435, 0.0419 for the same three states: the centre of mass is heated
            as under Rule D.
        (c) Rule G damps the relative motion: the relative velocity changes at -0.00161 for a relative velocity 1
            (masses 4, 1) and the heating of the internal energy falls from 0.0020 to 0.0005 and 0.00004 as the
            relative speed grows.
        (d) The drag is not universal: for a probe of mass 2 the relative velocity 0.5 changes at -0.00133, a rate
            0.0027 against 0.0016 for mass 1.
        (e) (Negative) Rule G does not keep the mean total momentum: the pair is pushed at 0.0024 and 0.0032 in the
            two moving states (masses 4, 1).  Each body is kicked in proportion to its mass, so the drags on the
            two bodies are as their masses squared and do not cancel.
  5. (Reading) Three things were wanted of a rule: that it reduce a superposition of positions, that it be the same
     in every frame (R2), and that it leave the energy of a body bounded.  Rule D has the first two.  Rule F has the
     first and the third.  Rule G has the first two, bounds only the energy of relative motion, heats the centre of
     mass as Rule D does, and has a drag between a probe and its source that depends on the probe's mass.  Within
     this family no rule has all three.  The heating of the centre of mass of an isolated body is the price of
     equivalence, not an accident of Rule D.
  6. (Exact numerics; Negative for S22's hope) The late field does not escape.  Rule L, the late field of S22 to first
     order with the delay taken in the ring's frame, behaves as Rule F: boost defect 0.07 to 0.09 for one body, a
     drag rate 0.00097 for m = 1 and 0.00197 for m = 2, defect 0.014 for two bodies.  Rule LG, late in the frame of
     the centre of mass, behaves as Rule G: it is Rule D for one body (difference 0.0), the same in every frame for
     two (below 1e-15), heats the centre of mass as Rule D does, and drags a probe of mass 2 at 0.0027 against 0.0016
     for mass 1.  The friction of S22 and S23 acts on the flips of a pair or a diamond, which are internal motion
     and have no frame; for the motion of a body through space the choice of two stands.

Not done: a proof beyond this family (rules whose operators are not built from the mass density); a rule G with the
velocity of each body taken against a mean weighted by mass squared, which would keep the total momentum to first
order in tau; the long-time state of two bodies under Rule G.

Run:  python3 t18_frames.py    (`--tests-only` for the checks only; about 2 minutes)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp

HERE = os.path.dirname(os.path.abspath(__file__))
KAPPA, C0, JS = 0.25, 0.01, (1, 2)


class Bodies:
    """Plane-wave basis for one or two bodies; index = sum of (n_a + N_a) with strides."""

    def __init__(self, masses, cut):
        self.m = list(masses)
        self.cut = list(cut)
        self.dims = [2 * c + 1 for c in cut]
        self.D = int(np.prod(self.dims))
        grids = np.meshgrid(*[np.arange(-c, c + 1) for c in cut], indexing="ij")
        self.n = [g.reshape(-1) for g in grids]
        self.k = [KAPPA * n for n in self.n]
        self.kin = sum(k ** 2 / (2 * m) for k, m in zip(self.k, self.m))
        self.P = sum(self.k)
        self.Mtot = sum(self.m)
        self.kin_cm = self.P ** 2 / (2 * self.Mtot)
        self.kin_int = self.kin - self.kin_cm

    def shift(self, a, j):
        """exp(i j kappa x_a): n_a -> n_a + j (dropped at the edge)."""
        idx = np.arange(self.D)
        na = self.n[a] + j
        ok = np.abs(na) <= self.cut[a]
        stride = int(np.prod(self.dims[a + 1:]))
        return sp.csr_matrix((np.ones(ok.sum()), (idx[ok] + j * stride, idx[ok])), shape=(self.D, self.D), dtype=complex)

    def jump(self, j, rule, tau):
        N = sum(m * self.shift(a, j) for a, m in enumerate(self.m))
        if rule == "D" or tau == 0:
            return N.tocsr()
        E = self.kin if rule in ("F", "L") else self.kin_int
        Hd = sp.diags(E.astype(complex))
        coef = -tau if rule in ("F", "G") else tau * (1j - 1)       # L, LG: n + (d/2)(1 + i) dn/dt, tau = d/2
        return (N + coef * (Hd @ N - N @ Hd)).tocsr()

    def dissipator(self, rule, tau):
        Ls = [(C0 / j ** 2, self.jump(s * j, rule, tau)) for j in JS for s in (1, -1)]
        Ks = sum(c * (L.conj().T @ L) for c, L in Ls).tocsr()

        def D(rho):
            out = -0.5 * (Ks @ rho + (Ks @ rho.conj().T).conj().T)
            for c, L in Ls:
                out = out + c * (L @ (L @ rho.conj().T).conj().T)
            return out
        return D

    def boost(self, rho, j0):
        """Every body boosted by the same velocity: n_a -> n_a + m_a j0."""
        W = sp.identity(self.D, dtype=complex, format="csr")
        for a, m in enumerate(self.m):
            W = self.shift(a, int(round(m * j0))) @ W
        return W @ (W @ rho.conj().T).conj().T

    def state(self, centres, width, seed=0, coherent=True):
        """A pure state: a Gaussian in each n_a about the given centres (with random phases, so it has coherences)."""
        rng = np.random.default_rng(seed)
        psi = np.ones(self.D, dtype=complex)
        for a, c in enumerate(centres):
            psi = psi * np.exp(-(self.n[a] - c) ** 2 / (4 * width ** 2))
        if coherent:
            psi = psi * np.exp(1j * rng.uniform(0, 2 * np.pi, self.D))
        psi /= np.linalg.norm(psi)
        return np.outer(psi, psi.conj())

    def rate(self, D, rho, obs):
        return float(np.real(np.sum(obs * np.diag(D(rho)))))


def one_body(m=1.0, cut=40, tau=0.2):
    B = Bodies([m], [cut])
    out = {"m": m, "tau": tau}
    heat_D = sum(2 * C0 / j ** 2 * m * m * (j * KAPPA) ** 2 / (2 * m) for j in JS)
    out["heating_formula_D"] = heat_D
    rows = []
    for rule in ("D", "F", "L"):
        D = B.dissipator(rule, tau)
        for centre in (0, 6, 12):
            rho = B.state([centre], 2.0, seed=centre)
            r2 = B.boost(rho, 5)
            lhs, rhs = D(r2), B.boost(D(rho), 5)
            rows.append({"rule": rule, "centre": centre, "v": centre * KAPPA / m, "heating": B.rate(D, rho, B.kin),
                         "force": B.rate(D, rho, B.k[0]), "trace_rate": B.rate(D, rho, np.ones(B.D)),
                         "boost_defect": float(np.linalg.norm(lhs - rhs) / np.linalg.norm(rhs))})
    out["rows"] = rows
    # coherence between two plane waves: the reduction of a superposition of two positions is the same statement in x
    return out


def steady_populations(m, tau, cut=80):
    """Under Rule F plane waves go to plane waves: the populations obey a classical rate equation."""
    n = np.arange(-cut, cut + 1)
    E = (KAPPA * n) ** 2 / (2 * m)
    W = np.zeros((len(n), len(n)))
    for j in JS:
        for s in (1, -1):
            src = np.arange(len(n))
            dst = src + s * j
            ok = (dst >= 0) & (dst < len(n))
            rate = C0 / j ** 2 * m * m * (1 - tau * (E[dst[ok]] - E[src[ok]])) ** 2
            W[dst[ok], src[ok]] += rate
            W[src[ok], src[ok]] -= rate
    A = W.copy()
    A[0, :] = 1.0
    b = np.zeros(len(n))
    b[0] = 1.0
    p = np.linalg.solve(A, b)
    return {"m": m, "tau": tau, "kT": float((p * (KAPPA * n) ** 2).sum() / m), "one_over_4tau": 1 / (4 * tau),
            "edge_weight": float(p[:3].sum() + p[-3:].sum()), "min_p": float(p.min())}


def one_body_G(m=1.0, cut=40, tau=0.2, rule="G"):
    """For one body H_int = 0: friction against the centre of mass is no friction.  | D_G - D_D | on a state."""
    B = Bodies([m], [cut])
    rho = B.state([6], 2.0, seed=1)
    a, b = B.dissipator(rule, tau)(rho), B.dissipator("D", tau)(rho)
    return float(np.linalg.norm(a - b) / np.linalg.norm(b))


def two_bodies(ms=4.0, mp=1.0, tau=0.2, cut=(24, 20)):
    B = Bodies([ms, mp], list(cut))
    out = {"ms": ms, "mp": mp, "tau": tau}
    rows = []
    vrel = B.k[1] / mp - B.k[0] / ms
    for rule in ("D", "F", "G", "L", "LG"):
        D = B.dissipator(rule, tau)
        for cs, cp in ((0, 0), (0, 4), (-4, 4)):
            rho = B.state([cs, cp], 1.2, seed=cs + 7 * cp)

            def numbers(r):
                d = np.real(np.diag(D(r)))
                pm = float(np.real(np.sum(B.P * np.diag(r))))
                force = float(np.sum(B.P * d))
                return {"total_force": force, "cm_variance_rate": float(np.sum(B.P ** 2 * d)) - 2 * pm * force,
                        "internal_heating": float(np.sum(B.kin_int * d)), "relative_velocity_rate": float(np.sum(vrel * d)),
                        "trace_rate": float(np.sum(d))}
            n0 = numbers(rho)
            rb = B.boost(rho, 1)
            nb = numbers(rb)
            lhs, rhs = D(rb), B.boost(D(rho), 1)
            row = {"rule": rule, "source_n": cs, "probe_n": cp, "relative_velocity": float(np.real(np.sum(vrel * np.diag(rho))))}
            row.update(n0)
            row["boost_defect"] = float(np.linalg.norm(lhs - rhs) / np.linalg.norm(rhs))
            row["rates_change_under_boost"] = float(max(abs(nb[k] - n0[k]) for k in n0))
            if rule == "D":                                     # d Var(P)/dt = sum_q c_q q^2 < n_q^dag n_q >
                tot = 0.0
                for j in JS:
                    for sgn in (1, -1):
                        Lq = B.jump(sgn * j, "D", 0.0)
                        LdL = (Lq.conj().T @ Lq).tocsr()
                        tot += C0 / j ** 2 * (j * KAPPA) ** 2 * float(np.real((LdL @ rho).trace()))
                row["structure_formula"] = tot
            rows.append(row)
    out["rows"] = rows
    return out


def report():
    out = {"one_body": [one_body(1.0), one_body(2.0)],
           "steady": [steady_populations(m, tau) for m in (1.0, 2.0) for tau in (0.1, 0.2, 0.4)],
           "one_body_G_minus_D": one_body_G(), "one_body_LG_minus_D": one_body_G(rule="LG"),
           "two_bodies": [two_bodies(4.0, 1.0), two_bodies(4.0, 2.0)]}
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def rows(o, rule):
    return [x for x in o["rows"] if x["rule"] == rule]


def test_rule_d_one_body():
    for o in rep()["one_body"]:
        for x in rows(o, "D"):
            assert x["boost_defect"] < 1e-8 and abs(x["heating"] / o["heating_formula_D"] - 1) < 1e-9 and abs(x["force"]) < 1e-12


def test_rule_f_one_body_has_a_frame_and_a_temperature():
    o1, o2 = rep()["one_body"]
    f1, f2 = rows(o1, "F"), rows(o2, "F")
    assert all(x["boost_defect"] > 0.05 for x in f1) and f1[0]["heating"] > 0 > f1[1]["heating"] > f1[2]["heating"]
    g1 = -f1[1]["force"] / (f1[1]["v"] * o1["m"])
    g2 = -f2[1]["force"] / (f2[1]["v"] * o2["m"])
    assert abs(g2 / g1 - 2) < 0.05                                                  # the drag rate grows with the mass
    for x in rep()["steady"]:
        assert abs(x["kT"] / x["one_over_4tau"] - 1) < 0.02 and abs(x["edge_weight"]) < 1e-10


def test_one_body_has_no_friction_that_is_the_same_in_every_frame():
    assert rep()["one_body_G_minus_D"] < 1e-14


def test_two_bodies_frames():
    for o in rep()["two_bodies"]:
        for x in rows(o, "D") + rows(o, "G"):
            assert x["boost_defect"] < 1e-12 and x["rates_change_under_boost"] < 1e-12 and abs(x["trace_rate"]) < 1e-12
        for x in rows(o, "F"):
            assert x["boost_defect"] > 0.01
        for x in rows(o, "D"):
            assert abs(x["cm_variance_rate"] / x["structure_formula"] - 1) < 1e-9 and abs(x["total_force"]) < 1e-12


def test_rule_g_cools_the_relative_motion_and_not_the_centre_of_mass():
    o1, o2 = rep()["two_bodies"]
    for o in (o1, o2):
        d, g = rows(o, "D"), rows(o, "G")
        for a, b in zip(d, g):
            assert abs(b["cm_variance_rate"] / a["cm_variance_rate"] - 1) < 0.03
        assert g[1]["relative_velocity_rate"] < -1e-3 and g[2]["internal_heating"] < g[1]["internal_heating"] < g[0]["internal_heating"]
        assert abs(g[1]["total_force"]) > 1e-3                                       # the pair is pushed
    r1 = -rows(o1, "G")[1]["relative_velocity_rate"] / rows(o1, "G")[1]["relative_velocity"]
    r2 = -rows(o2, "G")[1]["relative_velocity_rate"] / rows(o2, "G")[1]["relative_velocity"]
    assert r2 / r1 > 1.4                                                            # and the drag depends on the probe's mass


def test_late_field_does_not_escape():
    r = rep()
    o1, o2 = r["one_body"]
    l1, l2 = rows(o1, "L"), rows(o2, "L")
    assert all(x["boost_defect"] > 0.05 for x in l1)
    assert abs((-l2[1]["force"] / (l2[1]["v"] * o2["m"])) / (-l1[1]["force"] / (l1[1]["v"] * o1["m"])) - 2) < 0.05
    assert r["one_body_LG_minus_D"] < 1e-14
    t1, t2 = r["two_bodies"]
    for o in (t1, t2):
        assert all(x["boost_defect"] > 0.01 for x in rows(o, "L")) and all(x["boost_defect"] < 1e-12 for x in rows(o, "LG"))
        for a, b in zip(rows(o, "D"), rows(o, "LG")):
            assert abs(b["cm_variance_rate"] / a["cm_variance_rate"] - 1) < 0.03
    g1 = -rows(t1, "LG")[1]["relative_velocity_rate"] / rows(t1, "LG")[1]["relative_velocity"]
    g2 = -rows(t2, "LG")[1]["relative_velocity_rate"] / rows(t2, "LG")[1]["relative_velocity"]
    assert g2 / g1 > 1.4


def run_tests():
    tests = [test_rule_d_one_body, test_rule_f_one_body_has_a_frame_and_a_temperature,
             test_one_body_has_no_friction_that_is_the_same_in_every_frame, test_two_bodies_frames,
             test_rule_g_cools_the_relative_motion_and_not_the_centre_of_mass, test_late_field_does_not_escape]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    fmt = lambda d: {a: (float("%.5g" % b) if isinstance(b, float) else b) for a, b in d.items() if a != "rows"}
    for o in r["one_body"]:
        print("one body", fmt(o))
        for x in o["rows"]:
            print("   ", fmt(x))
    print("one body, G against D:", r["one_body_G_minus_D"], " LG against D:", r["one_body_LG_minus_D"])
    for x in r["steady"]:
        print("steady", fmt(x))
    for o in r["two_bodies"]:
        print("two bodies", fmt(o))
        for x in o["rows"]:
            print("   ", fmt(x))
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_frames.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
