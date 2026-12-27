#!/usr/bin/env python3
"""
toymodel_v20, stage S7 (fifth test): a back-reaction.

t20_relative.py: the relative entropy of a region obeys the field equation exactly; the count of free bits at
the cut does not change at all.  For the two to meet in a gapped state something at the cut has to answer the
energy.  Here: the smallest model in which a link variable does, and the condition under which its answer is the
relative entropy.

Definitions.  Matter: the Ising chain of t20_heat.py, N = 120, h = 2, terms s_j = - h s^z_j (site) and
b_k = - s^x_k s^x_k+1 (bond k: the agreement of neighbours).  A link variable phi_k on every bond, classical and
static (the matter is in its ground state for the given phi), with elastic energy (K/2) sum (phi_k+1 - phi_k)^2.
Two couplings, with strength lam:
    lapse      every local term is scaled: bond k by 1 + lam phi_k, site j by 1 + lam (mean of phi on its bonds);
               phi_k multiplies the whole energy at the cut, e_k = b_k + (s_k + s_k+1) / 2.
    agreement  only the agreement term is scaled: bond k by 1 + lam phi_k.
The source of phi_k is lam <e_k> (lapse) or lam <b_k> (agreement).  Its value in the ground state at phi = 0 is
removed by a counterterm (the vacuum energy must not act as a source).  R_kk' = d<source_k> / d(lam phi_k') is the
answer of the matter to the link field.  To first order in phi and in the excitation,
        (K L + lam^2 R) phi = - lam de ,      (L phi)_k = 2 phi_k - phi_k+1 - phi_k-1 ,
de the energy the excitation adds (the unitary of t20_relative.py at bond 80), solved with phi = 0 on the two
bonds at the right end (retarded data).  The prediction, if the link follows the relative entropy, is
        phi_k = (lam / K) sum_{x > k} (x - k) de_x = (lam / (K c)) x (first-law value of the region right of k).

Kill condition (set before the run): the route stops if the answer of the matter gives the link field a mass,
so that phi does not follow the prediction at a distance.

Exact statement
  E1  With the lapse coupling a uniform phi multiplies the Hamiltonian by a number and changes no state: every
      row of R sums to zero, exactly, for any matter.  No mass is induced, at any coupling.

Results (see results_backreaction.json)
  1. (Numeric) Rows of R at the middle of the chain.  Lapse: sum -8e-10, second moment -3e-7 (both zero to the
     accuracy of the finite differences): the answer of the matter starts at the fourth power of the wave number.
     Agreement: sum -0.2779, an induced mass term - 0.2779 lam^2 phi^2 / 2, of the destabilizing sign.
  2. (Numeric) Lapse coupling, K = 1.  phi against the prediction at distances 5, 10, 20, 40, 70 from the
     excitation: 1 to within 4e-8 for lam = 0.1, 4e-7 for lam = 0.3, 4e-6 for lam = 1.  The vacuum energy removed
     by the counterterm is -2.127 per bond; the excitation adds 0.743.
  3. (Numeric, Negative) Agreement coupling, K = 1: the ratio at the same distances is
            lam = 0.1      0.989     0.955     0.826     0.410     -0.140
            lam = 0.3      0.904     0.639     -0.002    0.004     -0.090
     which is sin(q d) / (q d) with q = lam sqrt(0.2779 / K) to within 0.007: the field oscillates and does not
     follow the prediction.  (With a potential of its own to stop the oscillation the field is massive and its
     answer falls off with distance instead.)

Reading.  The kill condition is not met for the lapse coupling and is met for the agreement coupling.  A link
variable whose value at a cut is (lam / K c) times the relative entropy of the region exists, on one condition:
it must multiply the whole local energy, not the agreement term alone.  Then nothing the matter does can give it
a mass (E1 is the lattice form of the reason a metric has none), and the count at the cut follows the
distinguishability of the region, at every distance, in a gapped state.  A link that only strengthens or weakens
agreement gets a mass from the matter and fails.  What is put in by hand: the elastic energy with no mass of its
own, the lapse coupling, the counterterm for the vacuum energy, and the retarded data.  The coefficient
lam / (K c) is free: it is this model's Newton constant.  This is one space dimension, a static classical link,
and first order.

Run:  python3 t20_backreaction.py    (`--tests-only` for the checks only; about ten seconds)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t20_heat as HT  # noqa: E402

N, H, X0, THETA = 120, 2.0, 80, 0.6
DIST = (5, 10, 20, 40, 70)


def majorana(ws, wb):
    A = np.zeros((2 * N, 2 * N))
    for j in range(N):
        A[2 * j, 2 * j + 1] = 2 * H * ws[j]
        if j < N - 1:
            A[2 * j + 1, 2 * j + 2] = 2.0 * wb[j]
    return A - A.T


def bonds_of(j):
    return [k for k in (j - 1, j) if 0 <= k < N - 1]


def weights(phi, mode):
    """Scale factors of the site and bond terms for a link field phi (lam = 1; phi is small)."""
    wb = 1 + phi
    ws = np.ones(N)
    if mode == "lapse":
        for j in range(N):
            ws[j] = 1 + np.mean([phi[k] for k in bonds_of(j)])
    return ws, wb


def source(G, mode):
    """<e_k> (lapse) or <b_k> (agreement) for every bond, from the covariance; the derivative of the energy in phi_k."""
    s = np.array([H * G[2 * j, 2 * j + 1] for j in range(N)])
    e = np.array([G[2 * j + 1, 2 * j + 2] for j in range(N - 1)])
    if mode == "lapse":
        for j in range(N):
            for k in bonds_of(j):
                e[k] += s[j] / len(bonds_of(j))
    return e


def response(mode, eta=1e-4):
    R = np.zeros((N - 1, N - 1))
    for k in range(N - 1):
        out = []
        for sgn in (1, -1):
            phi = np.zeros(N - 1)
            phi[k] = sgn * eta
            out.append(source(HT.gaussian(majorana(*weights(phi, mode))), mode))
        R[:, k] = (out[0] - out[1]) / (2 * eta)
    return R


def excitation(G0):
    O = np.eye(2 * N)
    a, b = 2 * X0, 2 * X0 + 2
    c, s = math.cos(THETA), math.sin(THETA)
    O[a, a], O[b, b], O[a, b], O[b, a] = c, c, -s, s
    return O @ G0 @ O.T


def solve(R, de, lam, K=1.0):
    """(K L + lam^2 R) phi = - lam de with phi = 0 on the two rightmost bonds; equations at bonds 1 .. n-2."""
    n = N - 1
    L = 2 * np.eye(n) - np.eye(n, k=1) - np.eye(n, k=-1)
    M = K * L + lam ** 2 * R
    rows, cols = np.arange(1, n - 1), np.arange(0, n - 2)
    phi = np.zeros(n)
    phi[cols] = np.linalg.solve(M[np.ix_(rows, cols)], -lam * de[rows])
    return phi


def predicted(de, lam, K=1.0):
    n = N - 1
    x = np.arange(n)
    return np.array([lam / K * np.sum((x[k + 1:] - k) * de[k + 1:]) for k in range(n)])


def report():
    G0 = HT.gaussian(majorana(np.ones(N), np.ones(N - 1)))
    G1 = excitation(G0)
    out = {}
    mid = (N - 1) // 2
    d = np.arange(N - 1) - mid
    for mode in ("lapse", "agreement"):
        R = response(mode)
        de = source(G1, mode) - source(G0, mode)
        o = {"row_sum": float(R[mid].sum()), "row_second_moment": float((R[mid] * d * d).sum()),
             "symmetry": float(np.abs(R - R.T).max()), "vacuum_source": float(source(G0, mode)[mid]),
             "added": float(de.sum()), "ratio": {}}
        for lam in ((0.1, 0.3, 1.0) if mode == "lapse" else (0.1, 0.3)):
            phi, pred = solve(R, de, lam), predicted(de, lam)
            o["ratio"][str(lam)] = [float(phi[X0 - x] / pred[X0 - x]) for x in DIST]
            if mode == "agreement":
                q = lam * math.sqrt(-o["row_sum"])
                o.setdefault("sinc", {})[str(lam)] = [float(math.sin(q * x) / (q * x)) for x in DIST]
        out[mode] = o
    print(json.dumps(out, indent=1))
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_a_lapse_gets_no_mass_from_the_matter():
    o = rep()["lapse"]
    assert abs(o["row_sum"]) < 1e-7 and abs(o["row_second_moment"]) < 1e-4 and o["symmetry"] < 1e-8
    for lam, r in o["ratio"].items():
        assert all(abs(x - 1) < 1e-5 for x in r)


def test_a_link_that_scales_only_agreement_gets_a_mass_and_fails():
    o = rep()["agreement"]
    assert o["row_sum"] < -0.2
    assert o["ratio"]["0.3"][-1] < 0.2 and o["ratio"]["0.1"][-1] < 0.9
    for lam in ("0.1", "0.3"):
        assert all(abs(a - b) < 0.01 for a, b in zip(o["ratio"][lam], o["sinc"][lam]))


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "tests passed")


def main(argv):
    r = rep()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_backreaction.json"), "w") as f:
            json.dump(r, f, indent=1)
    run_tests()


if __name__ == "__main__":
    main(sys.argv[1:])
