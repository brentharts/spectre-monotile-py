#!/usr/bin/env python3
"""PLAN_3PLUS1 Phase 6 (S24): quartic anisotropy of the register's matter, after J. Lockwood's notes on spherical designs.

`director3d` measures G(k) = sum_s <|phi_s(k)|^2> / N around k = 0 or the staggered momentum Q, for k = 2 pi n / L on a list of
representatives n (each averaged over the permutations of its components).  Cubic symmetry (space and directors together) makes every
second-rank tensor isotropic -- the six face directions of a cube form a spherical 3-design -- so the inverse correlator is

    1 / G(k) = c0 + c2 k^2 + c4 k^4 + d sum_i k_i^4 + ...

and the first possible anisotropy is the quartic cubic invariant sum_i k_i^4 (the face directions are not a 4-design).  We report
D = d / c2 (lattice units squared).  Yardstick: a Gaussian field with nearest-neighbour coupling has D = -1/12 exactly, from
4 sum sin^2(k_i / 2) = k^2 - sum k_i^4 / 12 + ...  Comparing the register's law with the ordinary three-state Potts model (same lattice,
same mean cost) at matched correlation length separates the anisotropy of the law from that of the lattice.

  python3 t16_isotropy.py FILES...   [--nmax2 18]
"""
import argparse, json, math, os, statistics as st, sys


def load(path):
    L = open(path).read().splitlines()
    reps = [tuple(int(c) for c in w) for w in L[0].split()[1:]]
    G = [list(map(float, l.split()[1:])) for l in L[1:] if l.startswith("G ")]
    return reps, G


def fit(reps, Gmean, Lsize, nmax2):
    """least squares of 1/G on (1, k^2, k^4, sum k_i^4) over representatives with 0 < |n|^2 <= nmax2 plus n = 0"""
    rows, ys = [], []
    for n, g in zip(reps, Gmean):
        n2 = sum(c * c for c in n)
        if n2 > nmax2: continue
        k = [2 * math.pi * c / Lsize for c in n]; k2 = sum(x * x for x in k)
        rows.append([1.0, k2, k2 * k2, sum(x ** 4 for x in k)]); ys.append(1.0 / g)
    # normal equations (4x4)
    A = [[sum(r[i] * r[j] for r in rows) for j in range(4)] for i in range(4)]; b = [sum(r[i] * y for r, y in zip(rows, ys)) for i in range(4)]
    for i in range(4):
        p = max(range(i, 4), key=lambda r: abs(A[r][i])); A[i], A[p] = A[p], A[i]; b[i], b[p] = b[p], b[i]
        for r in range(i + 1, 4):
            f = A[r][i] / A[i][i]
            for c in range(i, 4): A[r][c] -= f * A[i][c]
            b[r] -= f * b[i]
    x = [0.0] * 4
    for i in range(3, -1, -1): x[i] = (b[i] - sum(A[i][c] * x[c] for c in range(i + 1, 4))) / A[i][i]
    return x


def analyse(path, Lsize=24, nmax2=18, nblocks=10):
    reps, G = load(path)
    nb = len(G) // nblocks; blocks = [G[i * nb:(i + 1) * nb] for i in range(nblocks)]
    def stats(Gs):
        gm = [st.mean(g[j] for g in Gs) for j in range(len(reps))]
        c0, c2, c4, d = fit(reps, gm, Lsize, nmax2)
        xi = math.sqrt(c2 / c0) if c0 > 0 and c2 > 0 else float("nan")
        pairs = {}
        for a, bb in (((3, 0, 0), (2, 2, 1)), ((4, 1, 0), (3, 2, 2)), ((4, 1, 1), (3, 3, 0)), ((5, 0, 0), (4, 3, 0))):
            if a in reps and bb in reps: pairs["%s/%s" % ("".join(map(str, a)), "".join(map(str, bb)))] = gm[reps.index(a)] / gm[reps.index(bb)] - 1
        return dict(D=d / c2, xi=xi, c0=c0, c2=c2, pairs=pairs)
    full = stats(G); jack = [stats([g for k, bl in enumerate(blocks) if k != i for g in bl]) for i in range(nblocks)]
    err = lambda key: math.sqrt((nblocks - 1) / nblocks * sum((j[key] - st.mean(x[key] for x in jack)) ** 2 for j in jack))
    full["D_err"] = err("D"); full["xi_err"] = err("xi"); full["samples"] = len(G)
    return full


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("files", nargs="+"); ap.add_argument("--nmax2", type=int, default=18); ap.add_argument("--out")
    a = ap.parse_args(); res = {}
    for f in a.files:
        r = analyse(f, nmax2=a.nmax2); res[os.path.basename(f)] = r
        print("%-16s xi %5.2f +- %.2f   D = d/c2 %+.4f +- %.4f  (Gaussian nearest-neighbour: %+.4f)   pairs %s" % (
            os.path.basename(f), r["xi"], r["xi_err"], r["D"], r["D_err"], -1 / 12, {k: round(v, 3) for k, v in r["pairs"].items()}))
    if a.out: json.dump(res, open(a.out, "w"), indent=1)
