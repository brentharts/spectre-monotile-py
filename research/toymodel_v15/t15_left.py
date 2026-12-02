#!/usr/bin/env python3
"""toymodel_v15, the four stages left over after S1 to S10.

L1.  Rules of the Life kind on the Spectre tile graph (one bit per tile, neighbours = tiles sharing an edge):
     the new bit is a function of the old bit and of the number of live neighbours (born on B, survives on S).
       (a) exact, on 18 consecutive tiles of the trace: bits lost in one step (18 - log2 of the number of
           images) when all tiles are updated at once, one after the other along the trace, one after the
           other against it, and in random orders;
       (b) the reversible family  x_i -> x_i + [number of live neighbours in B]  applied tile after tile: the
           sweep against the trace is exactly the inverse of the sweep along it; the damage of one flipped bit
           after t sweeps, along and against;
       (c) 224 rules on the level-4 tile graph, on a triangular torus and on the rewired tile graph: dead,
           frozen or active after 300 steps.

L2.  The competing measurements of S5 on periodic lattices (triangular, degree 6, and square, degree 4) and on
     the tile patches of levels 3 to 5, with one estimator for all: the number of pairs joining two strips a
     quarter of the system wide and a quarter apart.  It falls with the size where pairs are short and grows
     where they are long, so the curves of different sizes cross at the threshold.

L3.  S8 beyond K4: the link operators S_pq = (pair move on pq) x (fluxes of the earlier links sharing a vertex
     with pq) on any triangulated sphere, by exact Pauli-string algebra (no matrices): the algebra of the
     Majorana bilinears, the face constraints, their rank and consistency, the dimension left, and whether
     both fermion parities occur.  Dense check on the octahedron.

L4.  A move that creates two holes, in the level-2 Majorana model on icosahedral registers.  The links at two
     neighbouring bits a, b are turned off (factor 1 - s), the link ab is kept: gap along the path.  One
     parity measurement on the link ab: probability of the outcome that the dimer wants and the fidelity of
     the rest with the ground state of the register with the two holes.  The same path in the gauged model on
     the octahedron.

    python3 t15_left.py [--tests-only] [--only L1,L1w,L2,L3,L4]
"""
from __future__ import annotations

import itertools
import json
import math
import os
import random
import sys

import numpy as np
import scipy.sparse as sp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v14"))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402
import t13_square_sphere as SQ  # noqa: E402
import t13_majorana_gap as MG  # noqa: E402
import t13_entropy as V13  # noqa: E402
from t15_rules import measure_run, neighbours, rewired  # noqa: E402

MAXC = 8


# =============================================================================================== L1
def rule_table(B, S):
    T = np.zeros((2, MAXC + 1), np.uint8)
    T[0, list(B)] = 1
    T[1, list(S)] = 1
    return T


def rule_family():
    """born on a non-empty subset of {1, 2, 3}, survives on a subset of {0, .., 4}: 7 x 32 = 224 rules"""
    out = []
    for nb in range(1, 4):
        for B in itertools.combinations((1, 2, 3), nb):
            for ns in range(0, 6):
                for S in itertools.combinations(range(5), ns):
                    out.append((B, S))
    return out


def name(B, S):
    return "B" + "".join(map(str, B)) + "/S" + "".join(map(str, S))


def all_states(m):
    return ((np.arange(2 ** m)[:, None] >> np.arange(m)) & 1).astype(np.uint8)


def step_all(X, adj, T):
    c = np.rint(X.astype(np.float32) @ adj).astype(np.int64)
    return T[X, c]


def sweep(X, nb, T, order):
    Y = X.copy()
    for i in order:
        c = Y[:, nb[i]].sum(1, dtype=np.int64)
        Y[:, i] = T[Y[:, i], c]
    return Y


def bits_lost(Y):
    m = Y.shape[1]
    codes = Y.astype(np.int64) @ (1 << np.arange(m, dtype=np.int64))
    cnt = np.unique(codes, return_counts=True)[1]
    p = cnt / cnt.sum()
    return m - math.log2(len(cnt)), m + float(np.sum(p * np.log2(p)))


def trace_window(k, start, m):
    """m consecutive tiles of the trace of the level-k patch, with the edges among them"""
    pt = C.patch(k)
    ids = {t: i for i, t in enumerate(range(start, start + m))}
    E = [(ids[a], ids[b]) for a, b in pt["edges"] if a in ids and b in ids]
    seen, stack = {0}, [0]
    nbl = neighbours(m, E)
    while stack:
        for j in nbl[stack.pop()]:
            if j not in seen:
                seen.add(j)
                stack.append(j)
    return E, len(seen) == m


def exact_losses(start, m=18, k=2, random_orders=12, seed=0, rules=None):
    E, connected = trace_window(k, start, m)
    nb = [np.array(x, dtype=np.int64) for x in neighbours(m, E)]
    adj = np.zeros((m, m), np.float32)
    for a, b in E:
        adj[a, b] = adj[b, a] = 1
    X = all_states(m)
    rng = random.Random(seed)
    orders = [rng.sample(range(m), m) for _ in range(random_orders)]
    rows = []
    for B, S in (rules or rule_family()):
        T = rule_table(B, S)
        r = {"rule": name(B, S), "all_at_once": bits_lost(step_all(X, adj, T))[0], "along": bits_lost(sweep(X, nb, T, range(m)))[0],
             "against": bits_lost(sweep(X, nb, T, range(m - 1, -1, -1)))[0], "random": [bits_lost(sweep(X, nb, T, o))[0] for o in orders]}
        rows.append(r)
    al, ag = np.array([r["along"] for r in rows]), np.array([r["against"] for r in rows])
    rnd = np.array([r["random"] for r in rows])
    return {"first_tile": start, "tiles": m, "edges": len(E), "connected": connected, "rules": len(rows),
            "along_loses_less": int(np.sum(al < ag - 1e-9)), "against_loses_less": int(np.sum(ag < al - 1e-9)), "equal": int(np.sum(np.abs(al - ag) <= 1e-9)),
            "mean_bits_lost": {"all_at_once": float(np.mean([r["all_at_once"] for r in rows])), "along": float(al.mean()), "against": float(ag.mean()), "random_orders": float(rnd.mean())},
            "mean_of_along_minus_against": float((al - ag).mean()), "sd_of_along_minus_against": float((al - ag).std()),
            "sd_of_the_difference_of_two_random_orders": float((rnd[:, 0::2] - rnd[:, 1::2]).std()),
            "rows": rows}


def direction_windows(starts, m=16, k=3):
    """along and against only, on many windows of the trace: is the sign of the difference a property of the direction?"""
    rules = rule_family()
    rows = []
    X = all_states(m)
    for st in starts:
        E, connected = trace_window(k, st, m)
        if not connected:
            continue
        nb = [np.array(x, dtype=np.int64) for x in neighbours(m, E)]
        d = np.array([bits_lost(sweep(X, nb, rule_table(B, S), range(m)))[0] - bits_lost(sweep(X, nb, rule_table(B, S), range(m - 1, -1, -1)))[0] for B, S in rules])
        rows.append({"first_tile": st, "edges": len(E), "along_loses_less": int(np.sum(d < -1e-9)), "against_loses_less": int(np.sum(d > 1e-9)), "mean_of_along_minus_against": float(d.mean())})
        print("   window", rows[-1], flush=True)
    means = np.array([r["mean_of_along_minus_against"] for r in rows])
    return {"level": k, "tiles": m, "windows": rows, "windows_where_along_loses_less_on_average": int(np.sum(means < 0)), "windows_where_against_loses_less_on_average": int(np.sum(means > 0)),
            "distinct_window_means": sorted(set(np.round(means, 6).tolist())), "mean_over_windows": float(means.mean()), "se_over_windows": float(means.std(ddof=1) / math.sqrt(len(means)))}


def xor_sweeps(k, B, sweeps, trials, seed, order):
    """reversible family: x_i ^= [live neighbours in B], tile after tile in `order`.  Mean damage of one flipped bit."""
    pt = C.patch(k)
    n = len(pt["cen"])
    nb = [np.array(x, dtype=np.int64) for x in neighbours(n, pt["edges"])]
    inB = np.zeros(MAXC + 1, np.uint8)
    inB[list(B)] = 1
    rng = np.random.default_rng(seed)
    X = rng.integers(0, 2, size=(trials, n), dtype=np.uint8)
    Y = X.copy()
    Y[np.arange(trials), rng.integers(0, n, size=trials)] ^= 1
    Z = np.vstack([X, Y])
    out = []
    for _ in range(sweeps):
        for i in order:
            Z[:, i] ^= inB[Z[:, nb[i]].sum(1, dtype=np.int64)]
        d = (Z[:trials] != Z[trials:]).sum(1)
        out.append((float(d.mean()), float(d.std() / math.sqrt(trials))))
    return out


def damage_report(k, sweeps=4, trials=400):
    n = len(C.patch(k)["cen"])
    rng = random.Random(k)
    rows = []
    for B in ((1,), (2,), (3,), (2, 3), (1, 3, 5, 7)):
        along = xor_sweeps(k, B, sweeps, trials, 1, range(n))
        against = xor_sweeps(k, B, sweeps, trials, 1, range(n - 1, -1, -1))
        rnd = xor_sweeps(k, B, sweeps, trials, 1, rng.sample(range(n), n))
        rows.append({"B": list(B), "along": along, "against": against, "random_order": rnd})
    return {"level": k, "tiles": n, "trials": trials, "rows": rows}


def triangular_torus(L, kind="triangular"):
    idx = lambda x, y: (x % L) * L + (y % L)
    steps = [(1, 0), (0, 1)] + ([(1, -1)] if kind == "triangular" else [])
    E = [(idx(x, y), idx(x + dx, y + dy)) for x in range(L) for y in range(L) for dx, dy in steps]
    return L * L, E, np.repeat(np.arange(L), L)


def classes(n, E, rules, steps=300, seed=0):
    A = sp.csr_matrix((np.ones(2 * len(E), np.int32), (np.r_[[a for a, _ in E], [b for _, b in E]], np.r_[[b for _, b in E], [a for a, _ in E]])), shape=(n, n))
    rng = np.random.default_rng(seed)
    x0 = rng.integers(0, 2, size=n).astype(np.int32)
    out = []
    for B, S in rules:
        T = rule_table(B, S).astype(np.int32)
        x = x0.copy()
        act = []
        for t in range(steps):
            y = T[x, np.minimum(A @ x, MAXC)]
            if t >= steps - 20:
                act.append(float(np.mean(x != y)))
            x = y
        d, a = float(x.mean()), float(np.mean(act))
        out.append(("dead" if d < 0.005 else "frozen" if a < 0.002 else "active", d, a))
    return out


def life_at_scale():
    rules = rule_family()
    pt = C.patch(4)
    n = len(pt["cen"])
    Et = [tuple(e) for e in pt["edges"]]
    graphs = {"tiles": (n, Et), "rewired": (n, rewired(n, Et, random.Random(4))), "triangular": triangular_torus(66)[:2]}
    res = {g: classes(*v, rules) for g, v in graphs.items()}
    tab = {g: {c: sum(1 for x in r if x[0] == c) for c in ("dead", "frozen", "active")} for g, r in res.items()}
    agree = {f"tiles_and_{g}": sum(1 for a, b in zip(res["tiles"], res[g]) if a[0] == b[0]) for g in ("rewired", "triangular")}
    corr = {f"tiles_and_{g}": float(np.corrcoef([x[1] for x in res["tiles"]], [x[1] for x in res[g]])[0, 1]) for g in ("rewired", "triangular")}
    return {"rules": len(rules), "sizes": {g: v[0] for g, v in graphs.items()}, "classes": tab, "same_class": agree, "correlation_of_final_density": corr,
            "rows": [{"rule": name(*rules[i]), **{g: list(res[g][i]) for g in res}} for i in range(len(rules))]}


# =============================================================================================== L2
def strip_stats(p, quarter):
    """quarter (n,) in {0, 1, 2, 3}: which quarter of the system a tile is in.  Pairs joining quarters 0 and 2; pairs cut by the half 0 + 1."""
    P = np.array(p)
    qm = np.repeat(quarter, 2)
    return int(np.sum((qm == 0) & (qm[P] == 2))), int(np.sum((qm < 2) & (qm[P] >= 2)))


def threshold_scan(n, E, quarter, qs, burn, samples, gap=3, seed=0):
    rng = random.Random(seed)
    p = None
    rows = []
    for q in sorted(qs, reverse=True):                       # from the short-pair side down, each q starting from the last state
        p = measure_run(n, E, q, burn, rng, p)
        far, cut = [], []
        for _ in range(samples):
            p = measure_run(n, E, q, gap, rng, p)
            a, b = strip_stats(p, quarter)
            far.append(a)
            cut.append(b)
        rows.append({"q": q, "pairs_between_far_strips": float(np.mean(far)), "se": float(np.std(far) / math.sqrt(samples)), "pairs_cut_by_half": float(np.mean(cut))})
    return rows[::-1]


def lattice_scan(kind, Ls, qs, samples=40):
    out = {}
    for L in Ls:
        n, E, col = triangular_torus(L, kind)
        out[str(L)] = {"sites": n, "rows": threshold_scan(n, E, (4 * col) // L, qs, burn=max(40, L), samples=samples, seed=L)}
        print(f"   {kind}, L = {L}:", [(r["q"], round(r["pairs_between_far_strips"], 2)) for r in out[str(L)]["rows"]], flush=True)
    return out


def tile_scan(levels, qs, samples=40):
    out = {}
    for k in levels:
        pt = C.patch(k)
        n = len(pt["cen"])
        x = pt["cen"][:, 0]
        quarter = np.searchsorted(np.quantile(x, [0.25, 0.5, 0.75]), x, side="right")
        out[str(k)] = {"sites": n, "rows": threshold_scan(n, [tuple(e) for e in pt["edges"]], quarter, qs, burn=max(40, int(math.sqrt(n))), samples=samples, seed=k)}
        print(f"   tiles, level {k}:", [(r["q"], round(r["pairs_between_far_strips"], 2)) for r in out[str(k)]["rows"]], flush=True)
    return out


def crossings(scan):
    """q at which the curves of consecutive sizes cross (linear interpolation of the difference)"""
    keys = sorted(scan, key=int)
    out = []
    for a, b in zip(keys, keys[1:]):
        qs = [r["q"] for r in scan[a]["rows"]]
        d = np.array([y["pairs_between_far_strips"] - x["pairs_between_far_strips"] for x, y in zip(scan[a]["rows"], scan[b]["rows"])])
        c = [qs[i] + (qs[i + 1] - qs[i]) * d[i] / (d[i] - d[i + 1]) for i in range(len(d) - 1) if d[i] > 0 >= d[i + 1]]
        out.append({"sizes": [a, b], "crossings": [float(x) for x in c]})
    return out


# =============================================================================================== L3
def pmul(p, q):
    """Pauli strings i^k X^x Z^z as (x, z, k)"""
    return (p[0] ^ q[0], p[1] ^ q[1], (p[2] + q[2] + 2 * bin(p[1] & q[0]).count("1")) % 4)


def pcommute(p, q):
    return (bin(p[0] & q[1]).count("1") + bin(p[1] & q[0]).count("1")) % 2 == 0


def phermitian(p):
    return (p[2] - bin(p[0] & p[1]).count("1")) % 2 == 0


def edges_of(tri):
    return sorted({(min(a, b), max(a, b)) for t in tri for a, b in itertools.combinations(t, 2)})


def link_operators(E):
    at = {}
    for e, (a, b) in enumerate(E):
        at.setdefault(a, []).append(e)
        at.setdefault(b, []).append(e)
    S = []
    for e, (a, b) in enumerate(E):
        z = 0
        for f in at[a] + at[b]:
            if f < e:
                z |= 1 << f
        S.append((1 << e, z, 0))
    return S


def reduce(p, basis, m):
    """multiply p by members of the (commuting) basis until its string has no pivot of the basis"""
    for piv, b in basis:
        if ((p[0] << m) | p[1]) >> piv & 1:
            p = pmul(p, b)
    return p


def links_as_majoranas(tri, nv):
    E = edges_of(tri)
    m = len(E)
    ix = {e: i for i, e in enumerate(E)}
    S = link_operators(E)
    out = {"bits": nv, "links": m, "faces": len(tri)}
    share = lambda e, f: len(set(E[e]) & set(E[f])) == 1
    out["hermitian"] = all(phermitian(s) for s in S)
    out["anticommute_exactly_when_the_links_share_a_vertex"] = all(pcommute(S[e], S[f]) != share(e, f) for e in range(m) for f in range(e + 1, m))
    Mf = []
    for t in tri:
        a, b, c = sorted(t)
        W = pmul(pmul(S[ix[(a, b)]], S[ix[(b, c)]]), S[ix[(a, c)]])
        Mf.append((W[0], W[1], (W[2] + 3) % 4))                 # -i W: the Majoranas give +1
    out["constraints_hermitian"] = all(phermitian(M) for M in Mf)
    out["constraints_commute_with_all_links_and_each_other"] = all(pcommute(M, s) for M in Mf for s in S) and all(pcommute(M, N) for M in Mf for N in Mf)
    out["fluxes_in_a_constraint_min_max"] = [min(bin(M[1]).count("1") for M in Mf), max(bin(M[1]).count("1") for M in Mf)]
    out["constraint_is_a_plaquette_flip_times_fluxes"] = all(M[0] == sum(1 << ix[tuple(sorted(e))] for e in itertools.combinations(t, 2)) for M, t in zip(Mf, tri))
    basis, dependent = [], []
    for M in Mf:
        r = reduce(M, basis, m)
        v = (r[0] << m) | r[1]
        if v:
            basis.append((v.bit_length() - 1, r))
        else:
            dependent.append(r[2])
    out["independent_constraints"] = len(basis)
    out["expected_independent"] = m - nv + 1
    out["dependent_products_equal_plus_one"] = all(k == 0 for k in dependent)
    out["log2_dimension_left"] = m - len(basis)
    # fermion parity: the product of the bilinears of a perfect matching
    import networkx as nx
    match = nx.max_weight_matching(nx.Graph(E), maxcardinality=True)
    out["perfect_matching"] = 2 * len(match) == nv
    Pp = (0, 0, 0)
    for a, b in match:
        Pp = pmul(Pp, S[ix[(min(a, b), max(a, b))]])
    r = reduce(Pp, basis, m)
    out["parity_is_fixed_by_the_constraints"] = ((r[0] << m) | r[1]) == 0
    out["parity_commutes_with_all_links"] = all(pcommute(Pp, s) for s in S)
    out["log2_copies_of_each_parity_sector"] = (m - len(basis)) - 1 - (nv // 2 - 1) if not out["parity_is_fixed_by_the_constraints"] else None
    return out


def pauli_matrix(p, m):
    idx = np.arange(2 ** m)
    sign = np.ones(2 ** m)
    z = p[1]
    e = 0
    while z:
        if z & 1:
            sign = sign * (1 - 2 * ((idx >> e) & 1))
        z >>= 1
        e += 1
    return sp.csr_matrix(((1j ** p[2]) * sign, (idx ^ p[0], idx)), shape=(2 ** m,) * 2)


def dense_check(name="octahedron"):
    from t15_more import gammas
    S_ = SQ.Surface(name, 1, 0)
    nv, tri = S_.nv, S_.tri
    E = edges_of(tri)
    m = len(E)
    ix = {e: i for i, e in enumerate(E)}
    S = [pauli_matrix(s, m) for s in link_operators(E)]
    R = np.random.default_rng(0).normal(size=(2 ** m, 2 ** (nv - 1) + 8)).astype(complex)
    for t in tri:
        a, b, c = sorted(t)
        M = -1j * (S[ix[(a, b)]] @ S[ix[(b, c)]] @ S[ix[(a, c)]])
        R = (R + M @ R) / 2
    u, s, _ = np.linalg.svd(R, full_matrices=False)
    Q = u[:, s > 1e-8 * s[0]]
    dc = Q.shape[1]
    A = np.array(MG.kasteleyn(tri, nv), float)
    g = gammas(nv)
    Hm = sum(-0.5 * A[a, b] * 1j * g[a] @ g[b] for a, b in E)
    Hl = sum(-0.5 * A[a, b] * (Q.conj().T @ (S[ix[(a, b)]] @ Q)) for a, b in E)
    em, el = np.linalg.eigvalsh(Hm), np.linalg.eigvalsh((Hl + Hl.conj().T) / 2)
    lev = sorted(set(np.round(em, 6)))
    return {"register": name, "dimension_of_the_constrained_space": dc, "dimension_of_the_majorana_space": len(em), "levels": [float(x) for x in lev],
            "same_levels_with_proportional_multiplicity": bool(all(np.isclose(np.sum(np.abs(el - x) < 1e-6) / dc, np.sum(np.abs(em - x) < 1e-6) / len(em)) for x in lev)
                                                             and np.sum([np.sum(np.abs(el - x) < 1e-6) for x in lev]) == dc)}


# =============================================================================================== L4
def polar_orthogonal(A):
    u, s, vt = np.linalg.svd(A)
    return u @ vt, s


def ground_covariance(A):
    """G_jk = <i g_j g_k> in the ground state of H = (1/4) sum A_jk i g_j g_k"""
    U, s = polar_orthogonal(A)
    return -U, -0.25 * float(s.sum()), float(s.min())


def fidelity(G1, G2):
    """|<1|2>|^2 of two pure Gaussian states with covariances G1, G2"""
    n = len(G1)
    return float(math.sqrt(max(0.0, np.linalg.det((np.eye(n) - G1 @ G2) / 2))))


def measure_link(G, a, b, sigma):
    """covariance after finding i g_a g_b = sigma, and the probability"""
    p = (1 + sigma * G[a, b]) / 2
    G2 = G + sigma * (np.outer(G[:, a], G[b, :]) - np.outer(G[:, b], G[a, :])) / (1 + sigma * G[a, b])
    G2[[a, b], :] = 0
    G2[:, [a, b]] = 0
    G2[a, b], G2[b, a] = sigma, -sigma
    return G2, float(p)


def path_gap(A, sites, svals, keep_link=True):
    out = []
    for s in svals:
        B = A.copy()
        for p in sites:
            B[p, :] *= (1 - s)
            B[:, p] *= (1 - s)
        if keep_link and len(sites) == 2:
            a, b = sites
            B[a, b], B[b, a] = A[a, b], A[b, a]
        out.append(float(np.linalg.svd(B, compute_uv=False).min()))
    return out


def creation_majorana(a_sub, svals=None):
    S = SQ.Surface("icosahedron", a_sub, 0)
    nv = S.nv
    E = edges_of(S.tri)
    A = np.array(MG.kasteleyn(S.tri, nv), float)
    svals = np.linspace(0, 1, 41) if svals is None else svals
    G, E0, gap0 = ground_covariance(A)
    deg = np.bincount(np.array(E).ravel(), minlength=nv)
    kinds = {}
    for a, b in E:
        kinds.setdefault(tuple(sorted((int(deg[a]), int(deg[b])))), (a, b))
    rows = []
    for kind, (a, b) in sorted(kinds.items()):
        gp = path_gap(A, (a, b), svals)
        rest = [p for p in range(nv) if p not in (a, b)]
        G2h, E2, split = ground_covariance(A[np.ix_(rest, rest)])
        sigma = -int(np.sign(A[a, b]))
        Gm, prob = measure_link(G, a, b, sigma)
        Gw, probw = measure_link(G, a, b, -sigma)
        target = np.zeros_like(G)
        target[np.ix_(rest, rest)] = G2h
        target[a, b], target[b, a] = sigma, -sigma
        Hrest = A[np.ix_(rest, rest)]
        e_after = 0.25 * float(np.sum(Hrest * Gm[np.ix_(rest, rest)]))
        rows.append({"degrees_of_the_two_bits": list(kind), "link": [int(a), int(b)], "gap_along_the_path_min": min(gp), "gap_at_the_end": gp[-1], "gap_along_the_path": gp,
                     "probability_of_the_outcome_the_dimer_wants": prob, "fidelity_with_the_two_hole_ground_state": fidelity(Gm, target),
                     "fidelity_after_the_other_outcome": fidelity(Gw, target),
                     "energy_of_the_rest_after_the_other_outcome_above_its_ground_state": 0.25 * float(np.sum(Hrest * Gw[np.ix_(rest, rest)])) - E2,
                     "energy_of_the_rest_after_the_measurement_above_its_ground_state": e_after - E2, "gap_of_the_rest": split,
                     "direct_overlap_of_closed_ground_state_with_two_holes_and_dimer": fidelity(G, target)})
    one = path_gap(A, (int(np.argmax(deg)),), svals)
    return {"bits": nv, "gap_closed": gap0, "pairs": rows, "one_hole_gap_along_the_path": one, "s": [float(x) for x in svals]}


def creation_gauge(pair=(0, 2), svals=None, **kw):
    from t15_open import lowest
    g = V13.octahedron()
    svals = np.linspace(0, 1, 11) if svals is None else svals
    S = np.arange(2 ** g.E)
    x = 1 - 2 * ((S[:, None] >> np.arange(g.E)) & 1)
    gaps = []
    for s in svals:
        n = V13.charges(g).astype(float)
        for r in pair:
            n[:, r] *= (1 - s)
        ne = np.array([n[:, a] * n[:, b] for (a, b) in g.edges]).T
        diag = kw["gc"] * n.sum(1) - kw["J"] * (ne * x).sum(1)
        if kw["kappa"]:
            Zm = ne * x
            diag = diag - kw["kappa"] * 0.5 * np.einsum("se,ef,sf->s", Zm, g.W, Zm)
        M = sp.diags(diag.astype(float)).tocsr()
        for e in range(g.E):
            M = M - kw["Gam"] * sp.csr_matrix((np.ones(len(S)), (S ^ (1 << e), S)), shape=(len(S),) * 2)
        for f in g.faces_e:
            m_ = sum(1 << e for e in f)
            M = M - kw["K"] * sp.csr_matrix((np.ones(len(S)), (S ^ m_, S)), shape=(len(S),) * 2)
        w = lowest(M.tocsr(), 4)[0]
        gaps.append([float(w[0]), float(w[1] - w[0])])
    return {"couplings": kw, "pair": list(pair), "s": [float(v) for v in svals], "energy_and_gap": gaps, "gap_min": min(v[1] for v in gaps)}


# ---------------------------------------------------------------------------------------------
def test_life_on_a_path_by_hand():
    """3 tiles in a row, rule B1/S1, all at once: 000->000, 100->010, 010->101, 001->010, 110->111, 011->111, 101->000 (centre has 2), 111->101"""
    adj = np.array([[0, 1, 0], [1, 0, 1], [0, 1, 0]], np.float32)
    X = all_states(3)
    Y = step_all(X, adj, rule_table((1,), (1,)))
    got = {tuple(x): tuple(y) for x, y in zip(X.tolist(), Y.tolist())}
    assert got[(1, 0, 0)] == (0, 1, 0) and got[(0, 1, 0)] == (1, 0, 1) and got[(1, 0, 1)] == (0, 0, 0) and got[(1, 1, 1)] == (1, 0, 1) and got[(1, 1, 0)] == (1, 1, 1)
    assert abs(bits_lost(Y)[0] - (3 - math.log2(len(set(got.values()))))) < 1e-12


def test_sweep_against_the_trace_inverts_the_sweep_along_it():
    pt = C.patch(2)
    n = len(pt["cen"])
    nb = [np.array(x, dtype=np.int64) for x in neighbours(n, pt["edges"])]
    X = np.random.default_rng(0).integers(0, 2, size=(50, n), dtype=np.uint8)
    for B in ((1,), (2, 3)):
        T = np.zeros((2, MAXC + 1), np.uint8)
        T[0, list(B)] = 1
        T[1] = 1 - T[0]                                           # x ^ [c in B]
        Y = sweep(sweep(X, nb, T, range(n)), nb, T, range(n - 1, -1, -1))
        assert np.array_equal(X, Y)
        assert bits_lost(sweep(all_states(9), [np.array(x, dtype=np.int64) for x in neighbours(9, C.patch(1)["edges"])], T, range(9)))[0] == 0


def test_strips_and_crossings():
    n, E, col = triangular_torus(8)
    assert len(E) == 3 * n and np.all(np.bincount(np.array(E).ravel()) == 6)
    n, E, col = triangular_torus(8, "square")
    assert np.all(np.bincount(np.array(E).ravel()) == 4)
    quarter = (4 * col) // 8
    p = [i ^ 1 for i in range(2 * n)]
    assert strip_stats(p, quarter) == (0, 0)
    p[0], p[2 * 4 * 8] = 2 * 4 * 8, 0                               # a tile of column 0 with a tile of column 4
    p[1], p[2 * 4 * 8 + 1] = 2 * 4 * 8 + 1, 1
    assert strip_stats(p, quarter) == (2, 2)
    scan = {"8": {"rows": [{"q": 0.5, "pairs_between_far_strips": 1.0}, {"q": 0.6, "pairs_between_far_strips": 0.5}]},
            "16": {"rows": [{"q": 0.5, "pairs_between_far_strips": 2.0}, {"q": 0.6, "pairs_between_far_strips": 0.0}]}}
    assert abs(crossings(scan)[0]["crossings"][0] - (0.5 + 0.1 * 1.0 / 1.5)) < 1e-12


def test_pauli_strings_against_matrices():
    rng = random.Random(0)
    m = 4
    for _ in range(40):
        p = (rng.randrange(16), rng.randrange(16), rng.randrange(4))
        q = (rng.randrange(16), rng.randrange(16), rng.randrange(4))
        P, Q = pauli_matrix(p, m).toarray(), pauli_matrix(q, m).toarray()
        assert np.allclose(P @ Q, pauli_matrix(pmul(p, q), m).toarray())
        assert pcommute(p, q) == np.allclose(P @ Q, Q @ P) and phermitian(p) == np.allclose(P, P.conj().T)


def test_links_on_k4_and_octahedron():
    r = links_as_majoranas(list(itertools.combinations(range(4), 3)), 4)
    assert r["log2_dimension_left"] == 3 and r["dependent_products_equal_plus_one"] and r["anticommute_exactly_when_the_links_share_a_vertex"]     # the 8 of 64 states of S8
    d = dense_check("octahedron")
    assert d["dimension_of_the_constrained_space"] == 32 and d["same_levels_with_proportional_multiplicity"], d


def test_gaussian_fidelity_and_measurement_against_state_vectors():
    from t15_more import gammas
    rng = np.random.default_rng(1)
    n = 8
    g = gammas(n)

    def state(A):
        H = sum(0.25 * A[j, k] * 1j * g[j] @ g[k] for j in range(n) for k in range(n) if j != k)
        w, v = np.linalg.eigh(H)
        assert w[1] - w[0] > 1e-6
        return v[:, 0], w[0]
    A1, A2 = (lambda M: M - M.T)(rng.normal(size=(n, n))), (lambda M: M - M.T)(rng.normal(size=(n, n)))
    A2 = A1 + 0.3 * A2
    (v1, e1), (v2, e2) = state(A1), state(A2)
    G1, E1, _ = ground_covariance(A1)
    G2, E2, _ = ground_covariance(A2)
    assert abs(e1 - E1) < 1e-9 and abs(G1[0, 1] - np.real(v1.conj() @ (1j * g[0] @ g[1]) @ v1)) < 1e-9
    assert abs(abs(v1.conj() @ v2) ** 2 - fidelity(G1, G2)) < 1e-9
    for sigma in (1, -1):
        Pm = (np.eye(2 ** (n // 2)) + sigma * 1j * g[2] @ g[5]) / 2
        w = Pm @ v1
        Gm, prob = measure_link(G1, 2, 5, sigma)
        assert abs(prob - np.real(w.conj() @ w)) < 1e-9
        w = w / np.linalg.norm(w)
        assert abs(abs(w.conj() @ v2) ** 2 - fidelity(Gm, G2)) < 1e-9
        assert abs(Gm[0, 7] - np.real(w.conj() @ (1j * g[0] @ g[7]) @ w)) < 1e-9


def test_one_hole_closes_the_gap_and_a_linked_pair_does_not():
    r = creation_majorana(1, np.linspace(0, 1, 11))
    assert r["one_hole_gap_along_the_path"][-1] < 1e-12 and all(x["gap_along_the_path_min"] > 0.3 for x in r["pairs"])


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__, flush=True)
    print(len(tests), "checks passed")


def load():
    f = os.path.join(HERE, "results_left.json")
    return json.load(open(f)) if os.path.exists(f) else {}


def save(key, val):
    out = load()
    out[key] = val
    json.dump(out, open(os.path.join(HERE, "results_left.json"), "w"), indent=1, default=float)


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    only = argv[argv.index("--only") + 1].split(",") if "--only" in argv else ["L1", "L1w", "L2", "L3", "L4"]
    if "L3" in only:
        res = [links_as_majoranas(list(itertools.combinations(range(4), 3)), 4)]
        for nm, a in (("octahedron", 1), ("icosahedron", 1), ("icosahedron", 2), ("icosahedron", 3), ("icosahedron", 4)):
            S = SQ.Surface(nm, a, 0)
            res.append({"register": f"{nm} {a}", **links_as_majoranas(S.tri, S.nv)})
        for r in res:
            print("L3:", r, flush=True)
        d = dense_check("octahedron")
        print("L3, dense:", d, flush=True)
        save("L3", {"registers": res, "dense": d})
    if "L4" in only:
        res = {"majorana": [creation_majorana(a) for a in (1, 2, 3, 4)],
               "gauge": [creation_gauge(Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3), creation_gauge(Gam=1.0, gc=4.0, J=0.0, K=0.4, kappa=0.0), creation_gauge(Gam=0.2, gc=2.0, J=1.0, K=0.4, kappa=0.3),
                         creation_gauge(pair=(0, 1), Gam=1.0, gc=0.5, J=1.0, K=0.4, kappa=0.3)]}
        for r in res["majorana"]:
            print(f"L4, {r['bits']} bits: closed gap {r['gap_closed']:.4f}; one hole: gap at the end {r['one_hole_gap_along_the_path'][-1]:.1e}")
            for x in r["pairs"]:
                print("    ", {k: (round(v, 4) if isinstance(v, float) else v) for k, v in x.items() if k != "gap_along_the_path"}, flush=True)
        for r in res["gauge"]:
            print("L4, gauged octahedron:", r["couplings"], r["pair"], "gap along the path", [round(v[1], 4) for v in r["energy_and_gap"]], flush=True)
        save("L4", res)
    if "L1" in only:
        res = {"exact": [exact_losses(0), exact_losses(30)]}
        for r in res["exact"]:
            print("L1a:", {k: v for k, v in r.items() if k != "rows"}, flush=True)
            for nm in ("B3/S23", "B2/S34", "B1/S", "B123/S01234"):
                print("     ", next(x for x in r["rows"] if x["rule"] == nm), flush=True)
        res["damage"] = [damage_report(3), damage_report(4)]
        for r in res["damage"]:
            for x in r["rows"]:
                print(f"L1b, level {r['level']}, B = {x['B']}: along {[round(a, 1) for a, _ in x['along']]} (+- {[round(e, 1) for _, e in x['along']]}), against {[round(a, 1) for a, _ in x['against']]},"
                      f" random order {[round(a, 1) for a, _ in x['random_order']]}", flush=True)
        res["scale"] = life_at_scale()
        print("L1c:", {k: v for k, v in res["scale"].items() if k != "rows"}, flush=True)
        save("L1", res)
    if "L1w" in only:
        r = direction_windows(list(range(0, 559 - 16, 3)))
        print("L1a, windows:", {k: v for k, v in r.items() if k != "windows"}, flush=True)
        save("L1_windows", r)
    if "L2" in only:
        qs = [round(0.50 + 0.02 * i, 2) for i in range(16)]
        res = {}
        for kind in ("triangular", "square"):
            res[kind] = lattice_scan(kind, (24, 48, 96), qs)
            print(f"L2, {kind}: crossings", crossings(res[kind]), flush=True)
            save("L2", res)
        res["tiles"] = tile_scan((3, 4, 5), qs)
        print("L2, tiles: crossings", crossings(res["tiles"]), flush=True)
        save("L2", res)


if __name__ == "__main__":
    main(sys.argv[1:])
