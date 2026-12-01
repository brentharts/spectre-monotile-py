#!/usr/bin/env python3
"""
toymodel_v14, stage S3: echo and Krylov growth on the register.  (Reference: Wolfson, arXiv:2511.03843: irreversibility as inaccessibility; a critical time
t_c = ln(delta_0 / l_hbar) / lambda after which the reversed state cannot be selected; Lanczos coefficients, hence the Krylov exponent, equal forward and backward;
a sigmoid echo  F(t) ~ erfc((t - t_c) / (sqrt 2 sigma_t)) / 2.)

Two exact finite models, both with 4096 states:
  GEO    the 12 cone-point bits of the icosahedral register,  H = -Gamma sum X_p + g sum n_p - J sum_<pq> n_p n_q   (v12: the joint model at kappa = 0);
  GAUGE  the gauged octahedron in the flux basis (v13, t13_entropy.hamiltonian): pair moves, triangle terms, and the diagonal g, J, kappa terms.

Measured:
  1. Is the model chaotic?  Ratio of consecutive level spacings <r> in the sector invariant under all symmetries of the graph (Poisson 0.386, GOE 0.531).
  2. Krylov growth of a local operator (Z on one bit; the flux of one link): Lanczos coefficients b_n of the Liouvillian, and their initial slope alpha.
     For a static Hamiltonian b_n(-L) = b_n(L) identically, so the forward/backward equality of the reference holds trivially; what is measured is alpha.
  3. The echo.  Evolve a tiling state forward with H and back with H' = H + eps V (V: the cost g on one cone point / the flip of one link):
     F(t) = |<psi| e^{iH't} e^{-iHt} |psi>|^2.  Fit a Gaussian, an exponential and the sigmoid of the reference; read off the half-life t_half(eps) and test
     t_half ~ eps^-p against t_half ~ ln(1/eps) (the reference's law, with eps in the role of the resolution).

Run:  python3 t14_echo.py [GEO] [GAUGE]     (`--tests-only` for the checks; each model takes a few minutes; writes results_echo.json)
"""
from __future__ import annotations

import itertools
import json
import math
import os
import sys
import time

import numpy as np
from scipy.optimize import curve_fit
from scipy.special import erfc

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
import t13_gauss as GA             # noqa: E402
import t13_entropy as EN           # noqa: E402


# ---------------------------------------------------------------------------------------------
# models
# ---------------------------------------------------------------------------------------------
def automorphisms(n, edges):
    adj = [[False] * n for _ in range(n)]
    for a, b in edges:
        adj[a][b] = adj[b][a] = True
    out = []

    def rec(perm):
        k = len(perm)
        if k == n:
            out.append(tuple(perm))
            return
        for v in range(n):
            if v not in perm and all(adj[k][j] == adj[v][perm[j]] for j in range(k)):
                rec(perm + [v])
    rec([])
    return out


def geo_model(Gam=1.0, g=1.0, J=1.0):
    V, edges = GA.icosahedron()
    n = 12
    S = np.arange(1 << n)
    bits = (S[:, None] >> np.arange(n)) & 1                      # sigma_p
    npair = 1 - bits                                             # n_p = 1 - sigma_p
    diag = g * npair.sum(1) - J * sum(npair[:, a] * npair[:, b] for a, b in edges)
    H = np.diag(diag.astype(float))
    for p in range(n):
        H[S ^ (1 << p), S] -= Gam
    perms = [[1 << q for q in a] for a in automorphisms(n, edges)]
    def act(perm):
        out = np.zeros_like(S)
        for p in range(n):
            out |= ((S >> p) & 1) * perm[p]
        return out
    sym = [act(p) for p in perms]
    probe = np.diag(1.0 - 2 * bits[:, 0])                        # Z on bit 0
    pert = np.diag(npair[:, 0].astype(float))                    # the cost g on one cone point
    psi = np.zeros(len(S)); psi[0] = 1.0                         # sigma = 0: the tiling with all pairs
    return {"name": "GEO", "H": H, "sym": sym, "probe": probe, "pert": pert, "psi": psi, "dim": len(S)}


def gauge_model(Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3, graph=None):
    g = graph or EN.octahedron()
    H = EN.hamiltonian(g, Gam=Gam, gc=gc, J=J, K=K, kappa=kappa).toarray()
    S = np.arange(1 << g.E)
    auts = automorphisms(g.V, g.edges)
    sym = []
    for a in auts:
        emap = [g.eidx[tuple(sorted((a[u], a[v])))] for (u, v) in g.edges]
        out = np.zeros_like(S)
        for e in range(g.E):
            out |= ((S >> e) & 1) << emap[e]
        sym.append(out)
    probe = np.diag(1.0 - 2 * ((S >> 0) & 1))                    # the flux of link 0
    pert = np.zeros((len(S), len(S))); pert[S ^ 1, S] = 1.0      # the flip of link 0 (a pair move)
    psi = np.zeros(len(S)); psi[0] = 1.0                         # no flux: every cone point uncharged
    return {"name": "GAUGE", "H": H, "sym": sym, "probe": probe, "pert": pert, "psi": psi, "dim": len(S)}


# ---------------------------------------------------------------------------------------------
# 1. level statistics in the fully symmetric sector
# ---------------------------------------------------------------------------------------------
def symmetric_sector(M):
    dim = M["dim"]
    orbit = np.arange(dim)
    for s in M["sym"]:
        orbit = np.minimum(orbit, s)
    for _ in range(4):                                           # close under composition
        for s in M["sym"]:
            orbit = np.minimum(orbit, orbit[s])
    reps, inv = np.unique(orbit, return_inverse=True)
    B = np.zeros((dim, len(reps)))
    B[np.arange(dim), inv] = 1.0
    B /= np.sqrt(B.sum(0))
    return B


def r_ratio(M):
    B = symmetric_sector(M)
    Hs = B.T @ M["H"] @ B
    assert np.abs(M["H"] @ B - B @ Hs).max() < 1e-9              # the sector is invariant
    w = np.linalg.eigvalsh(Hs)
    lo, hi = len(w) // 8, len(w) - len(w) // 8                   # drop the edges of the spectrum
    d = np.diff(w[lo:hi])
    d = d[d > 1e-10]
    r = np.minimum(d[1:], d[:-1]) / np.maximum(d[1:], d[:-1])
    return {"levels": len(w), "r": float(r.mean()), "r_err": float(r.std() / math.sqrt(len(r)))}


# ---------------------------------------------------------------------------------------------
# 2. Lanczos coefficients of the Liouvillian
# ---------------------------------------------------------------------------------------------
def lanczos(H, O, steps):
    dim = len(H)
    nrm = lambda A: math.sqrt(float((A * A).sum()) / dim)
    O0 = O / nrm(O)
    prev, cur, b = None, O0, []
    for n in range(steps):
        A = H @ cur - cur @ H
        if prev is not None:
            A = A - b[-1] * prev                                 # [H, .] is Hermitian for the trace inner product
        bn = nrm(A)
        if bn < 1e-10:
            break
        b.append(bn)
        prev, cur = cur, A / bn
    return b


def lanczos_hermitian(H, O, steps):
    """the same recursion in complex arithmetic, returning the Krylov operators as well (used by the checks)"""
    dim = len(H)
    ip = lambda A, B: (A.conj() * B).sum() / dim
    cur = O.astype(complex) / math.sqrt(ip(O, O).real)
    prev, b, ops = None, [], [cur]
    for n in range(steps):
        A = H @ cur - cur @ H
        if prev is not None:
            A = A - b[-1] * prev
        bn = math.sqrt(ip(A, A).real)
        if bn < 1e-10:
            break
        b.append(bn)
        prev, cur = cur, A / bn
        ops.append(cur)
    return b, ops


def slope(b, lo=1, hi=None):
    hi = hi or max(4, int(np.argmax(b)) + 1)
    n = np.arange(1, len(b) + 1)[lo:hi]
    return float(np.polyfit(n, np.array(b)[lo:hi], 1)[0]), hi


# ---------------------------------------------------------------------------------------------
# 3. the echo
# ---------------------------------------------------------------------------------------------
def _eig(M, eps):
    c = M.setdefault("_eig", {})
    if eps not in c:
        c[eps] = np.linalg.eigh(M["H"] + eps * M["pert"])
    return c[eps]


def echo(M, eps, ts):
    w, V = _eig(M, 0.0)
    w2, V2 = _eig(M, eps)
    c = V.T @ M["psi"]
    F = []
    for t in ts:
        fwd = V @ (np.exp(-1j * w * t) * c)
        back = V2 @ (np.exp(1j * w2 * t) * (V2.T @ fwd))
        F.append(abs(np.vdot(M["psi"], back)) ** 2)
    return np.array(F)


def fits(ts, F):
    out = {}
    forms = {"gaussian": (lambda t, tau: np.exp(-(t / tau) ** 2), [ts[len(ts) // 3]]),
             "exponential": (lambda t, tau: np.exp(-t / tau), [ts[len(ts) // 3]]),
             "sigmoid": (lambda t, tc, s: 0.5 * erfc((t - tc) / (math.sqrt(2) * s)) / (0.5 * erfc(-tc / (math.sqrt(2) * s))), [ts[len(ts) // 3], ts[len(ts) // 6]])}
    for name, (f, p0) in forms.items():
        try:
            p, _ = curve_fit(f, ts, F, p0=p0, maxfev=20000)
            res = F - f(ts, *p)
            out[name] = {"params": [float(x) for x in p], "rms": float(np.sqrt((res ** 2).mean()))}
        except Exception as e:                                   # a fit that does not converge is reported, not hidden
            out[name] = {"error": type(e).__name__}
    return out


def half_life(ts, F):
    below = np.nonzero(F < 0.5)[0]
    if len(below) == 0:
        return None
    i = below[0]
    if i == 0:
        return float(ts[0])
    return float(ts[i - 1] + (F[i - 1] - 0.5) / (F[i - 1] - F[i]) * (ts[i] - ts[i - 1]))


def echo_report(M, eps_list, tmax, steps=161):
    rows = []
    for eps in eps_list:
        ts = np.linspace(0, tmax / eps ** 0.5 if eps < 1 else tmax, steps)
        F = echo(M, eps, ts)
        th = half_life(ts, F)
        if th is not None:                                       # refit on a window of three half-lives, where the shape is decided
            ts2 = np.linspace(0, 3 * th, steps)
            F2 = echo(M, eps, ts2)
        else:
            ts2, F2 = ts, F
        rows.append({"eps": eps, "t_half": th, "F_end": float(F2[-1]), "F_floor": float(np.median(F[-steps // 5:])), "fits": fits(ts2, F2)})
    ok = [(r["eps"], r["t_half"]) for r in rows if r["t_half"]]
    law = {}
    if len(ok) >= 3:
        e, t = np.array(ok).T
        p = np.polyfit(np.log(e), np.log(t), 1)
        law["power"] = {"exponent": float(-p[0]), "rms_log": float(np.sqrt(((np.log(t) - np.polyval(p, np.log(e))) ** 2).mean()))}
        q = np.polyfit(np.log(1 / e), t, 1)
        law["log"] = {"slope": float(q[0]), "rms_rel": float(np.sqrt((((t - np.polyval(q, np.log(1 / e))) / t) ** 2).mean()))}
    return rows, law


# ---------------------------------------------------------------------------------------------
def test_symmetries_and_sector():
    for M in (geo_model(), gauge_model()):
        assert len(M["sym"]) == (120 if M["name"] == "GEO" else 48)
        for s in M["sym"][:4]:
            sub = np.arange(0, M["dim"], 7)
            assert np.abs(M["H"][np.ix_(s[sub], s)] - M["H"][sub]).max() < 1e-12     # the Hamiltonian is invariant (a sample of rows)
        assert r_ratio(M)["levels"] > 40


def test_lanczos_two_ways_and_time_reversal():
    M = gauge_model()
    H, O = M["H"][:256, :256].copy(), M["probe"][:256, :256].copy()           # any real symmetric block serves as a test matrix
    H = (H + H.T) / 2
    b1 = lanczos(H, O, 8)
    b2, ops = lanczos_hermitian(H, O, 8)
    assert np.allclose(b1, b2, rtol=1e-9), (b1, b2)
    assert max(b1) <= 2 * np.abs(np.linalg.eigvalsh(H)).max() + 1e-9          # b_n <= ||L|| <= 2 ||H||
    G = np.array([[abs((A.conj() * B).sum()) / len(H) for B in ops[:6]] for A in ops[:6]])
    assert np.abs(G - np.eye(6)).max() < 1e-8                                 # the Krylov operators are orthonormal
    assert np.allclose(lanczos_hermitian(-H, O, 8)[0], b2, rtol=1e-12)        # b_n(-L) = b_n(L): forward and backward growth are the same


def test_echo_limits():
    M = gauge_model(graph=EN.k4())
    ts = np.linspace(0, 5, 11)
    assert np.allclose(echo(M, 0.0, ts), 1.0, atol=1e-10)                      # perfect reversal
    F = echo(M, 0.5, ts)
    assert abs(F[0] - 1.0) < 1e-10 and F[-1] < 0.9


def run_tests():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.time()
        t()
        print("ok  ", t.__name__, f"({time.time() - t0:.1f}s)")
    print(f"{len(tests)} checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {}
    path = os.path.join(HERE, "results_echo.json")
    if os.path.exists(path):
        out = json.load(open(path))
    which = [a for a in argv if a in ("GEO", "GAUGE")] or ["GEO", "GAUGE"]
    for M in [m for m in (geo_model(), gauge_model()) if m["name"] in which]:
        t0 = time.time()
        res = {"dim": M["dim"], "level_statistics": r_ratio(M)}
        b = lanczos(M["H"], M["probe"], 20)
        a, hi = slope(b)
        res["lanczos"] = {"b": [float(x) for x in b], "slope": a, "fitted_up_to_n": hi, "max_b": float(max(b)), "norm_H": float(np.abs(np.linalg.eigvalsh(M["H"])).max())}
        rows, law = echo_report(M, [0.05, 0.1, 0.2, 0.5, 1.0], tmax=12.0)
        res["echo"] = rows
        res["half_life_law"] = law
        out[M["name"]] = res
        ls = res["level_statistics"]
        print(f"{M['name']}: symmetric sector {ls['levels']} levels, <r> = {ls['r']:.3f} +- {ls['r_err']:.3f} (Poisson 0.386, GOE 0.531)")
        print(f"   Lanczos b_n: {[round(x, 2) for x in b[:12]]} ...; slope {a:.3f} over n <= {hi}; largest {max(b):.2f}; ||H|| = {res['lanczos']['norm_H']:.2f}")
        for r in rows:
            f = r["fits"]
            print(f"   eps {r['eps']:5.2f}: t_half {r['t_half'] if r['t_half'] is None else round(r['t_half'], 3)}  floor {r['F_floor']:.4f}  rms of fits: "
                  + ", ".join(f"{k} {v['rms']:.4f}" if "rms" in v else f"{k} failed" for k, v in f.items()))
        print(f"   half-life law: {law}   ({time.time() - t0:.0f}s)", flush=True)
    json.dump(out, open(path, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
