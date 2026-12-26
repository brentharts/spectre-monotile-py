#!/usr/bin/env python3
"""
toymodel_v18, stage S1: the equivalence principle on the clocks of v1 and v6.

Requirement R2 of PLAN.md: what the toy calls gravity must be removable locally by a change of frame.  Two clocks exist
in the repo: v1's density (a node updates with probability 1/rho) and v6's overlap (a hop carries the factor c).

PART A.  v1 (`toymodel_v1/GravitationalTimelineNetwork.py`), with node 0 as the source (v1 never updates it).

  A1 (Exact).  v1's rule is: in each sweep, node t = 1 .. L-2 in order copies node t-1 with probability 1/rho_t.  A
      re-implementation in four lines gives the same timelines as the unmodified class for 300 seeds.
  A2 (Exact; pmf sums, and Monte Carlo as a check).  Delay D of the signal per node, at uniform rho, for three schedules:
          v1's sweep in order      D = Geom(1/rho) - 1     mean rho - 1    var rho (rho - 1)     var/mean^2 = rho / (rho - 1)
          a synchronous sweep      D = Geom(1/rho)         mean rho        var rho (rho - 1)     var/mean^2 = (rho - 1) / rho
          Poisson clocks           D = Exp(rho)            mean rho        var rho^2             var/mean^2 = 1
      Definition: a uniform clock field is removable if every statistic of D in units of its own mean does not depend on rho.
      Only the Poisson schedule passes.  With sweeps, the sweep is a universal tick and rho is measurable against it.
      In v1's own schedule flat space (rho = 1) has D = 0: the signal crosses the whole timeline in one sweep.  v1 has
      no finite signal speed where there is no density, so its flat timeline is not a limit of its curved ones.
  A3 (Exact).  With a profile and Poisson clocks the arrival time at node k has mean sum rho_i and variance sum rho_i^2.
      The coordinate u = sum rho removes the profile from every mean; measured in the local unit rho_k the variance per node
      is 1 again.  What is left between neighbours is the ratio rho_(k+1) / rho_k, the redshift.  Nothing moves on a single
      timeline, so nothing falls: R2 has no content there beyond the redshift.  (Plan C2: true in this form, and thin.)

PART B.  A particle on a chain whose whole Hamiltonian carries the clock factor N(x) (Definition): H = N(x) h(k), ordered
symmetrically on bonds.  Semiclassically (Exact algebra, Hamilton's equations):

          x'' = N N' ( h'(k)^2 - h(k) h''(k) )                                                    (*)

  B1 (Numeric).  The hopping particle of v6 Stage 4, h = -2 t cos k, N = c:  (*) gives  x'' = + 4 t^2 N N'  for every k.
      Packets at k = 0, 0.5, pi/2, 2.5 on a chain with N = 1 + alpha x accelerate at 1.000 of that, all towards the
      FAST clocks.  This is the coordinate acceleration of light in a clock-only metric.  The v6 particle is massless.
      Plan C3: confirmed (Negative), with the reason.
  B2 (Numeric).  With a rest energy, h = sqrt(M^2 + 4 t^2 sin^2 k) (a two-band chain), a packet at rest falls towards
      the SLOW clocks at 4 t^2 N N' for M = 0.5, 1, 2 (0.987, 0.996, 0.999 of the prediction): the acceleration does not
      depend on the mass.  At k = 0.4 the three masses follow (*) to 1.6%; there the light one (M = 0.5) is fast enough to
      accelerate the other way, as (*) says.  In general
      (*) is N N' (2 v^2 - 1) in units of the limiting speed, a function of the local velocity only.  So the cure named
      in the plan works, and free fall is universal for particles that share N.
  B3 (Numeric).  Two species that read different clocks do not fall alike.  Seam bits give N = c, tile bits N = c^2 (v6
      E6.22, E6.23).  In the same field c(x) the ratio of the accelerations is 2 c^2 (0.72 at c = 0.6; measured 0.7204
      with a rest energy and 0.7203 without).  Plan C4: the weak equivalence principle fails between seam and tile
      particles, and holds within each kind.
  B4 (Numeric).  The clock gradient is removed by free fall.  For the massive packet, the solution in the field is
      compared with the flat solution shifted by gamma t^2 / 2 and multiplied by exp(-i m gamma x t - i m gamma^2 t^3 / 6),
      m = M / 4 t^2, gamma = 4 t^2 alpha (the Galilean transformation).  After a fall of 20 sites:
          alpha    (v/c)^2    1 - fidelity    coefficient of t^3 / (m gamma^2 / 6)
          1e-3     0.040      1.06e-2         0.966
          3e-4     0.012      3.1e-3          0.982
          1e-4     0.004      1.06e-3         0.987        (0.990 for a packet twice as wide at alpha = 3e-4)
      Penrose's cubic term is there, to 1 to 3%.  The infidelity is 0.25 to 0.27 (v/c)^2 at width 20, i.e. proportional to
      the change of N over the distance fallen, for the three alpha and three distances tried (0.49 at width 10).  N = 1 + alpha x is the Rindler form, which is flat;
      the transformation used here is its low-velocity limit, so a deviation of order (v/c)^2 is expected and is not a
      tide.  The exact (Lorentzian) transformation was not tested.

Run:  python3 t18_equivalence.py    (`--tests-only` for the checks only; about a minute)
"""
from __future__ import annotations

import contextlib
import io
import json
import math
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v1"))


# ---------------------------------------------------------------------------------------------
# PART A: v1's clock
# ---------------------------------------------------------------------------------------------
def v1_sweeps(timeline, rho, shock, new_axis, rng, max_iter=25):
    """v1's apply_gravitational_relaxation, restated: copy the predecessor with probability 1/rho."""
    tl = list(timeline)
    tl[shock] = new_axis
    for _ in range(max_iter):
        changed = False
        for t in range(1, len(tl) - 1):
            if rng.random() > 1.0 / rho[t]:
                continue
            if tl[t] != tl[t - 1]:
                tl[t] = tl[t - 1]
                changed = True
        if not changed:
            break
    return tl


def check_v1_rule(seeds=300):
    from GravitationalTimelineNetwork import GravitationalTimelineNetwork as V1
    same = 0
    for s in range(seeds):
        random.seed(s)
        net = V1(length=10)
        with contextlib.redirect_stdout(io.StringIO()):
            net.set_gravitational_well(center_index=5, weight=3.5)
        start, rho = list(net.timeline), list(net.density_profile)
        st = random.getstate()
        with contextlib.redirect_stdout(io.StringIO()):
            net.apply_gravitational_relaxation(shock_index=2, new_axis='+Z')
        random.setstate(st)
        mine = v1_sweeps(start, rho, 2, '+Z', random)
        same += mine == net.timeline
    return same, seeds


def delay_moments(rho, schedule, nmax=4000):
    """Mean and variance of the delay per node from the distribution itself."""
    p = 1.0 / rho
    if schedule == "poisson":
        return rho, rho * rho
    ks = np.arange(1, nmax)
    pmf = p * (1 - p) ** (ks - 1)
    d = ks - (1 if schedule == "v1" else 0)
    m = float((pmf * d).sum())
    return m, float((pmf * d * d).sum() - m * m)


def simulate_delay(rho, schedule, nodes=60, runs=4000, seed=1):
    """Arrival time at the last node divided by the number of nodes, by simulation of the schedule."""
    rng = np.random.default_rng(seed)
    p = 1.0 / rho
    if schedule == "poisson":
        d = rng.exponential(rho, size=(runs, nodes))
    else:
        d = rng.geometric(p, size=(runs, nodes)) - (1 if schedule == "v1" else 0)
    tot = d.sum(axis=1)
    return float(tot.mean() / nodes), float(tot.var() / nodes)


def part_a():
    same, seeds = check_v1_rule()
    rows = []
    for rho in (1.0, 1.5, 2.0, 4.0):
        for sch in ("v1", "sync", "poisson"):
            m, v = delay_moments(rho, sch)
            sm, sv = simulate_delay(rho, sch)
            rows.append({"rho": rho, "schedule": sch, "mean": m, "var": v, "cv2": (v / m ** 2) if m > 0 else None,
                         "sim_mean": sm, "sim_var": sv})
    # a profile: v1's own well (weight 3.5 at the centre of 41 nodes), Poisson clocks
    L, c, w = 41, 20, 3.5
    prof = np.array([1.0 + max(0.0, w / (1.0 + (t - c) ** 2)) for t in range(L)])
    rng = np.random.default_rng(3)
    arr = rng.exponential(prof[1:], size=(20000, L - 1)).sum(axis=1)
    return {"v1_rule_same": same, "v1_rule_seeds": seeds, "uniform": rows,
            "profile": {"sum_rho": float(prof[1:].sum()), "sum_rho2": float((prof[1:] ** 2).sum()),
                        "sim_mean": float(arr.mean()), "sim_var": float(arr.var()),
                        "largest_neighbour_ratio": float((prof[1:] / prof[:-1]).max())}}


# ---------------------------------------------------------------------------------------------
# PART B: a particle in a clock gradient
# ---------------------------------------------------------------------------------------------
def band_chain(Nfun, L, t=1.0):
    """H = -t N(bond) (|j><j+1| + h.c.), x_j = j - L/2."""
    x = np.arange(L) - L / 2
    H = np.zeros((L, L))
    nb = Nfun((x[:-1] + x[1:]) / 2)
    H[np.arange(L - 1), np.arange(1, L)] = -t * nb
    return H + H.T, x


def dirac_chain(Nfun, L, M, t=1.0):
    """H = N (M sigma_z + 2 t sin k sigma_x): orbitals (j, s) at index 2 j + s."""
    x = np.arange(L) - L / 2
    H = np.zeros((2 * L, 2 * L), dtype=complex)
    n = Nfun(x)
    for s, sg in ((0, 1.0), (1, -1.0)):
        H[2 * np.arange(L) + s, 2 * np.arange(L) + s] = sg * M * n
    nb = Nfun((x[:-1] + x[1:]) / 2)
    j = np.arange(L - 1)
    for s in (0, 1):                                   # i t N (S - S^+) sigma_x ,  S = sum |j+1><j|
        H[2 * (j + 1) + s, 2 * j + (1 - s)] += 1j * t * nb
        H[2 * j + s, 2 * (j + 1) + (1 - s)] += -1j * t * nb
    return H, x


class Evolver:
    def __init__(self, H):
        self.w, self.V = np.linalg.eigh(H)

    def positive(self, psi0):
        """Project on the positive-energy states (removes the trembling of a packet built from one spinor)."""
        c = self.V.conj().T @ psi0
        c[self.w < 0] = 0
        p = self.V @ c
        return p / np.linalg.norm(p)

    def at(self, psi0, time):
        return self.V @ (np.exp(-1j * self.w * time) * (self.V.conj().T @ psi0))


def gauss(x, x0, k0, sigma):
    g = np.exp(-(x - x0) ** 2 / (4 * sigma ** 2) + 1j * k0 * x)
    return g / np.linalg.norm(g)


def acceleration(ev, psi0, x, T, comps=1, steps=25):
    ts = np.linspace(0, T, steps)
    xs = []
    for tt in ts:
        p = np.abs(ev.at(psi0, tt)) ** 2
        if comps == 2:
            p = p[0::2] + p[1::2]
        xs.append(float((p * x).sum()))
    c = np.polyfit(ts, xs, 4)
    return 2 * c[-3]


def h_dirac(k, M, t=1.0):
    return math.sqrt(M * M + 4 * t * t * math.sin(k) ** 2)


def predicted(N, dN, hfun, k, eps=1e-4):
    h0, hp, hm = hfun(k), hfun(k + eps), hfun(k - eps)
    h1 = (hp - hm) / (2 * eps)
    h2 = (hp - 2 * h0 + hm) / eps ** 2
    return N * dN * (h1 * h1 - h0 * h2)


def dirac_packet(x, x0, k0, sigma, M, t=1.0):
    hk = np.array([[M, 2 * t * math.sin(k0)], [2 * t * math.sin(k0), -M]])
    w, v = np.linalg.eigh(hk)
    sp = v[:, 1]
    g = gauss(x, x0, k0, sigma)
    psi = np.zeros(2 * len(x), dtype=complex)
    psi[0::2], psi[1::2] = sp[0] * g, sp[1] * g
    return psi


def b1_massless(L=1200, alpha=5e-4, sigma=25.0, T=40.0):
    H, x = band_chain(lambda y: 1 + alpha * y, L)
    ev = Evolver(H)
    out = []
    for k0 in (0.0, 0.5, math.pi / 2, 2.5):
        a = acceleration(ev, gauss(x, 0.0, k0, sigma), x, T)
        out.append({"k": k0, "a": a, "predicted": 4 * alpha, "ratio": a / (4 * alpha)})
    return out


def b2_massive(L=700, alpha=5e-4, sigma=25.0, T=120.0):
    out = []
    for M in (0.5, 1.0, 2.0):
        H, x = dirac_chain(lambda y: 1 + alpha * y, L, M)
        ev = Evolver(H)
        for k0 in (0.0, 0.4):
            a = acceleration(ev, ev.positive(dirac_packet(x, 0.0, k0, sigma, M)), x, T if k0 == 0 else 40.0, comps=2)
            pr = predicted(1.0, alpha, lambda k: h_dirac(k, M), k0)
            out.append({"M": M, "k": k0, "a": a, "predicted": pr, "ratio": a / pr})
    return out


def b3_species(L=700, c0=0.6, beta=5e-4, sigma=25.0, T=120.0, M=1.0):
    c = lambda y: c0 * (1 + beta * y)
    res = {}
    for name, Nf in (("seam", c), ("tile", lambda y: c(y) ** 2)):
        H, x = dirac_chain(Nf, L, M)
        ev = Evolver(H)
        res[name] = acceleration(ev, ev.positive(dirac_packet(x, 0.0, 0.0, sigma, M)), x, T, comps=2)
        Hb, xb = band_chain(Nf, L)
        res[name + "_hop"] = acceleration(Evolver(Hb), gauss(xb, 0.0, 0.7, sigma), xb, 40.0)
    res["ratio"] = res["tile"] / res["seam"]
    res["ratio_hop"] = res["tile_hop"] / res["seam_hop"]
    res["predicted_ratio"] = 2 * c0 ** 2
    return res


def shift(f, d):
    """f(x + d) on a periodic grid by Fourier interpolation."""
    k = 2 * np.pi * np.fft.fftfreq(len(f))
    return np.fft.ifft(np.fft.fft(f) * np.exp(1j * k * d))


def b4_free_fall(L=900, alpha=3e-4, sigma=20.0, M=1.0, fall=20.0, steps=16, t=1.0):
    m = M / (4 * t * t)
    gam = 4 * t * t * alpha
    T = math.sqrt(2 * fall / gam)
    Hg, x = dirac_chain(lambda y: 1 + alpha * y, L, M)
    Hf, _ = dirac_chain(lambda y: 1 + 0 * y, L, M)
    eg, ef = Evolver(Hg), Evolver(Hf)
    psi0 = ef.positive(dirac_packet(x, 0.0, 0.0, sigma, M))
    ts = np.linspace(0, T, steps + 1)[1:]
    fid, ph = [], []
    for tt in ts:
        pg, pf = eg.at(psi0, tt), ef.at(psi0, tt)
        d = gam * tt * tt / 2
        phi = np.empty_like(pf)
        for s in (0, 1):
            phi[s::2] = shift(pf[s::2], d) * np.exp(-1j * m * gam * x * tt)
        ov = np.vdot(phi, pg)                      # without the t^3 term
        fid.append(abs(ov) ** 2)
        ph.append(np.angle(ov))
    ph = np.unwrap(np.array(ph))
    A = np.vstack([ts, ts ** 3]).T
    c1, c3 = np.linalg.lstsq(A, ph, rcond=None)[0]
    return {"alpha": alpha, "sigma": sigma, "T": T, "fall": fall, "v2": float((gam * T / (2 * t)) ** 2), "fidelity_end": float(fid[-1]),
            "t3_coefficient_ratio": float(-c3 / (m * gam ** 2 / 6)), "linear_phase_rate": float(c1),
            "phase_end": float(ph[-1]), "predicted_phase_end": float(-m * gam ** 2 * T ** 3 / 6)}


def part_b():
    return {"b1": b1_massless(), "b2": b2_massive(), "b3": b3_species(),
            "b4": [b4_free_fall(alpha=a) for a in (1e-3, 3e-4, 1e-4)] + [b4_free_fall(alpha=1e-3, fall=f) for f in (5.0, 10.0)]
            + [b4_free_fall(sigma=s) for s in (10.0, 40.0)]}


# ---------------------------------------------------------------------------------------------
# checks
# ---------------------------------------------------------------------------------------------
def test_v1_rule_is_copy_with_probability_one_over_rho():
    same, seeds = check_v1_rule()
    assert same == seeds


def test_only_poisson_clocks_make_a_uniform_field_removable():
    for rho in (1.5, 2.0, 4.0):
        m, v = delay_moments(rho, "v1")
        assert abs(m - (rho - 1)) < 1e-9 and abs(v - rho * (rho - 1)) < 1e-9
        m, v = delay_moments(rho, "sync")
        assert abs(m - rho) < 1e-9 and abs(v - rho * (rho - 1)) < 1e-9
        m, v = delay_moments(rho, "poisson")
        assert abs(v / m ** 2 - 1) < 1e-12
        for sch in ("v1", "sync", "poisson"):
            m, v = delay_moments(rho, sch)
            sm, sv = simulate_delay(rho, sch)
            assert abs(sm - m) < 0.03 * max(m, 1) and abs(sv - v) < 0.1 * max(v, 1)
    assert delay_moments(1.0, "v1") == (0.0, 0.0)          # flat v1: no delay at all


def test_massless_particle_falls_to_fast_clocks_at_every_k():
    for r in b1_massless():
        assert r["a"] > 0 and abs(r["ratio"] - 1) < 0.01


def test_massive_particle_falls_to_slow_clocks_independent_of_mass():
    for r in b2_massive():
        assert abs(r["ratio"] - 1) < 0.02
        if r["k"] == 0.0:
            assert r["a"] < 0


def test_seam_and_tile_particles_fall_differently():
    r = b3_species()
    assert abs(r["ratio"] - r["predicted_ratio"]) < 0.01 and abs(r["ratio_hop"] - r["predicted_ratio"]) < 0.01


def test_free_fall_removes_the_gradient_with_the_cubic_phase():
    r = b4_free_fall()
    assert r["fidelity_end"] > 0.99 and abs(r["t3_coefficient_ratio"] - 1) < 0.05


def run_tests():
    tests = [test_v1_rule_is_copy_with_probability_one_over_rho, test_only_poisson_clocks_make_a_uniform_field_removable,
             test_massless_particle_falls_to_fast_clocks_at_every_k,
             test_massive_particle_falls_to_slow_clocks_independent_of_mass,
             test_seam_and_tile_particles_fall_differently, test_free_fall_removes_the_gradient_with_the_cubic_phase]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    if "--report-only" not in argv:
        run_tests()
    if "--tests-only" in argv:
        return
    a, b = part_a(), part_b()
    print("\nA1  v1 rule: %d of %d seeds identical" % (a["v1_rule_same"], a["v1_rule_seeds"]))
    print("A2  rho schedule   mean     var   var/mean^2   (simulated mean, var)")
    for r in a["uniform"]:
        print("    %.1f %-8s %6.3f %7.3f   %s      (%.3f, %.3f)" % (r["rho"], r["schedule"], r["mean"], r["var"],
              "%.3f" % r["cv2"] if r["cv2"] is not None else "  -  ", r["sim_mean"], r["sim_var"]))
    print("A3  profile:", a["profile"])
    print("B1 ", [(round(r["k"], 2), round(r["ratio"], 4)) for r in b["b1"]])
    print("B2 ", [(r["M"], r["k"], round(r["a"] * 1e3, 4), round(r["ratio"], 4)) for r in b["b2"]])
    print("B3 ", {k: round(v, 6) for k, v in b["b3"].items()})
    for r in b["b4"]:
        print("B4  alpha %.0e sigma %4.0f fall %4.0f T %6.1f v2 %.4f  1-F %.2e  t^3 ratio %.4f  phase %.4f (pred %.4f)" % (
            r["alpha"], r["sigma"], r["fall"], r["T"], r["v2"], 1 - r["fidelity_end"], r["t3_coefficient_ratio"], r["phase_end"],
            r["predicted_phase_end"]))
    with open(os.path.join(HERE, "results_equivalence.json"), "w") as f:
        json.dump({"A": a, "B": b}, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
