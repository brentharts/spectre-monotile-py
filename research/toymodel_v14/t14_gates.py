#!/usr/bin/env python3
"""toymodel_v14, S7: the trace as an order of gates.

One Majorana mode on every tile of a Spectre patch, coupled to the tiles that share an edge with it (the free
model of v13 level 2 moved to the plane: a Definition).  A gate on a pair of tiles is exp(theta (E_ab - E_ba)),
a rotation of the two modes.  The circuit follows a curve through the tiles by a causal rule:

    when the curve arrives at a tile, the tile is coupled to each neighbour the curve has already visited
    (earliest first), with the rotation turning from the earlier tile to the later one.

U_f is the circuit of the trace, U_b the circuit of the same rule on the trace read from its other end.

  * Exact, for every graph and every order: U_b is the inverse of U_f.  Two gates that share a tile are applied
    in opposite order by the two circuits, and gates that share no tile commute.  So the rule has no arrow of
    its own, and nothing that cannot tell U from its inverse (spectrum, echo, spread) can tell the directions
    apart.
  * What can: the drift, the mean displacement after one period seen from the tile's own frame (the tile has no
    symmetry, so its frame is canonical), and the sign that the order "earlier to later" gives each vertex
    where three tiles meet (a choice of flux; reading the curve backward changes every sign).
  * Controls: other orders of the children in the hierarchy, and shuffled orders of the tiles.

    python3 t14_gates.py [--tests-only]
"""
from __future__ import annotations

import json
import math
import os
import random
import sys
from collections import Counter, defaultdict

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402


def neighbours(n, edges):
    nb = defaultdict(list)
    for i, j in edges:
        nb[i].append(j)
        nb[j].append(i)
    return nb


def gate_sequence(order, nb):
    """the causal rule along the curve `order` (a list of tiles): [(earlier tile, later tile)] in the order of application"""
    pos = {t: i for i, t in enumerate(order)}
    seq = []
    for t in order:
        for s in sorted((s for s in nb[t] if pos[s] < pos[t]), key=pos.get):
            seq.append((s, t))
    return seq


def circuit(n, seq, theta):
    U = np.eye(n)
    c, s = math.cos(theta), math.sin(theta)
    for a, b in seq:
        ra, rb = U[a].copy(), U[b].copy()
        U[a] = c * ra + s * rb
        U[b] = -s * ra + c * rb
    return U


def phases(U):
    """eigenphases in [0, pi], sorted (a real orthogonal matrix has them in conjugate pairs)"""
    return np.sort(np.abs(np.angle(np.linalg.eigvals(U))))


def cycle_type(P):
    """cycle lengths of a signed permutation matrix, with the sign of each cycle"""
    n = len(P)
    to = np.argmax(np.abs(P), axis=0)
    sign = np.sign(P[to, np.arange(n)])
    seen = np.zeros(n, bool)
    out = Counter()
    for i in range(n):
        if not seen[i]:
            j, length, sg = i, 0, 1
            while not seen[j]:
                seen[j] = True
                sg *= sign[j]
                j = to[j]
                length += 1
            out[(length, int(sg))] += 1
    return out


def spread(U, cen):
    """mean squared distance moved in one period, the weight of tile j in the image of tile i being U_ji^2"""
    W = U ** 2
    sq = (cen ** 2).sum(1)
    return float((W * (sq[:, None] + sq[None, :] - 2 * cen @ cen.T)).sum() / len(U))


def drift(U, p):
    """mean displacement in one period in the frame of the starting tile: (1/N) sum_ij U_ji^2 R_i^T (x_j - x_i)"""
    W = U ** 2                                     # W[j, i]: weight on tile j of the mode started on tile i
    cen = p["cen"]
    mean_to = W.T @ cen - cen                      # sum_j W[j, i] x_j - x_i   (columns of W sum to 1)
    local = np.einsum("nji,nj->ni", p["M"][:, :, :2], mean_to)
    return local.mean(0)


def one_way(U):
    """share of the transported weight that is not returned: |W - W^T| / (W + W^T), summed off the diagonal"""
    W = U ** 2
    off = ~np.eye(len(U), dtype=bool)
    return float(np.abs(W - W.T)[off].sum() / (W + W.T)[off].sum())


def compare(p, order, theta):
    n = len(p["cen"])
    nb = neighbours(n, p["edges"])
    Uf = circuit(n, gate_sequence(order, nb), theta)
    Ub = circuit(n, gate_sequence(order[::-1], nb), theta)
    vf, vb = drift(Uf, p), drift(Ub, p)
    rms = math.sqrt(spread(Uf, p["cen"]))
    return {"not_inverse": float(np.linalg.norm(Ub @ Uf - np.eye(n)) / math.sqrt(n)), "rms_step": rms, "one_way": one_way(Uf),
            "drift_f": vf.tolist(), "drift_b": vb.tolist(), "drift_f_over_rms": float(np.linalg.norm(vf) / rms), "drift_b_over_rms": float(np.linalg.norm(vb) / rms),
            "drift_difference_over_rms": float(np.linalg.norm(vf - vb) / rms),
            "angle_between_drifts_deg": float(np.degrees(np.arccos(np.clip(vf @ vb / (np.linalg.norm(vf) * np.linalg.norm(vb)), -1, 1))))}


def sibling_order(p, rank):
    """the curve when the children of every supertile are visited in the order given by rank"""
    d = p["digits"]
    return sorted(range(len(d)), key=lambda i: (tuple(rank[x] for x in d[i]), i))


def flux_signs(p, order):
    """For every vertex of the tiling where exactly three tiles meet: +1 if the three tiles, taken in the order of the curve, go round the vertex
    counterclockwise, -1 if clockwise.  Reading the curve backward changes every sign.  Returns the list of signs."""
    pos = {t: i for i, t in enumerate(order)}
    adjacent = set(p["edges"])
    pts = p["pts"].reshape(-1, 2)
    tree = cKDTree(pts)
    seen = np.zeros(len(pts), bool)
    signs = []
    for i in range(len(pts)):
        if seen[i]:
            continue
        grp = tree.query_ball_point(pts[i], 1e-6)
        seen[grp] = True
        tiles = sorted({g // 14 for g in grp})
        if len(tiles) != 3 or not all((a, b) in adjacent for a, b in ((tiles[0], tiles[1]), (tiles[0], tiles[2]), (tiles[1], tiles[2]))):
            continue                                # the vertex must be inside the patch: the three tiles pairwise share an edge
        ang = [math.atan2(*(p["cen"][t] - pts[i])[::-1]) for t in tiles]
        ccw = [t for _, t in sorted(zip(ang, tiles))]
        ranks = [pos[t] for t in ccw]
        k = ranks.index(min(ranks))
        r = ranks[k:] + ranks[:k]
        signs.append(1 if r[1] < r[2] else -1)
    return signs


# ---------------------------------------------------------------------------------------------
def test_chain_is_time_symmetric():
    """on a chain the rule read backward gives the inverse circuit"""
    n = 12
    nb = neighbours(n, [(i, i + 1) for i in range(n - 1)])
    order = list(range(n))
    Uf = circuit(n, gate_sequence(order, nb), 0.4)
    Ub = circuit(n, gate_sequence(order[::-1], nb), 0.4)
    assert np.allclose(Ub @ Uf, np.eye(n))


def test_circuit_is_orthogonal_and_reverse_sequence_is_inverse():
    p = C.patch(2)
    n = len(p["cen"])
    nb = neighbours(n, p["edges"])
    seq = gate_sequence(list(range(n)), nb)
    assert len(seq) == len(p["edges"])
    U = circuit(n, seq, 0.3)
    assert np.allclose(U @ U.T, np.eye(n))
    V = circuit(n, [(b, a) for a, b in seq[::-1]], 0.3)                    # the same gates undone in the reverse order
    assert np.allclose(V @ U, np.eye(n))
    assert np.allclose(phases(U), phases(U.T))                            # the spectrum cannot tell U from its inverse
    assert abs(spread(U, p["cen"]) - spread(U.T, p["cen"])) < 1e-9        # nor can the spread


def test_backward_circuit_is_the_inverse_for_any_order():
    p = C.patch(2)
    n = len(p["cen"])
    nb = neighbours(n, p["edges"])
    rng = random.Random(1)
    for trial in range(5):
        order = list(range(n))
        if trial:
            rng.shuffle(order)
        Uf = circuit(n, gate_sequence(order, nb), 0.7)
        Ub = circuit(n, gate_sequence(order[::-1], nb), 0.7)
        assert np.allclose(Ub @ Uf, np.eye(n), atol=1e-10)


def test_flux_signs_flip_on_reversal():
    p = C.patch(2)
    order = list(range(len(p["cen"])))
    a, b = flux_signs(p, order), flux_signs(p, order[::-1])
    assert len(a) > 20 and all(x == -y for x, y in zip(a, b))


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    out = {}
    rng = random.Random(7)
    for k in (2, 3, 4):
        p = C.patch(k)
        n = len(p["cen"])
        order = list(range(n))
        res = {"tiles": n, "gates": len(p["edges"]), "theta": {}}
        for theta in (0.2, 0.5, 1.0, math.pi / 2):
            res["theta"][f"{theta:.3f}"] = compare(p, order, theta)
        if k < 4:
            ctrl = {"sibling": [], "shuffled": []}
            for _ in range(100):
                rank = list(range(8))
                rng.shuffle(rank)
                ctrl["sibling"].append(compare(p, sibling_order(p, rank), 0.5))
                sh = order[:]
                rng.shuffle(sh)
                ctrl["shuffled"].append(compare(p, sh, 0.5))
            res["controls_theta_0.5"] = {name: {q: [float(np.percentile([c[q] for c in rows], x)) for x in (5, 50, 95)]
                                                for q in ("drift_f_over_rms", "drift_difference_over_rms", "angle_between_drifts_deg", "one_way")} for name, rows in ctrl.items()}
        out[str(k)] = res
        print(f"level {k}: {n} tiles, {len(p['edges'])} gates")
        for th, v in res["theta"].items():
            print(f"   theta {th}: |U_b U_f - 1| {v['not_inverse']:.1e}; rms step {v['rms_step']:.1f}; one-way share {v['one_way']:.3f}; drift/rms f {v['drift_f_over_rms']:.3f},"
                  f" b {v['drift_b_over_rms']:.3f}, difference {v['drift_difference_over_rms']:.3f}, angle {v['angle_between_drifts_deg']:.0f} deg")
        for name, v in res.get("controls_theta_0.5", {}).items():
            print(f"   controls ({name}), 5/50/95%: " + "; ".join(f"{q} {[round(x, 3) for x in w]}" for q, w in v.items()))
    flux = {}
    for k in (2, 3, 4, 5):
        p = C.patch(k)
        sg = flux_signs(p, list(range(len(p["cen"]))))
        flux[str(k)] = {"vertices_of_three_tiles": len(sg), "counterclockwise": sg.count(1), "clockwise": sg.count(-1), "mean_sign": float(np.mean(sg))}
        print(f"level {k}: flux signs of the order: {flux[str(k)]}")
    rng = random.Random(3)
    p = C.patch(3)
    ms = []
    for _ in range(300):
        rank = list(range(8))
        rng.shuffle(rank)
        ms.append(float(np.mean(flux_signs(p, sibling_order(p, rank)))))
    flux["sibling_orders_level_3"] = {"orders": len(ms), "mean_sign_5_50_95": [float(np.percentile(ms, x)) for x in (5, 50, 95)], "min": min(ms), "max": max(ms)}
    print("flux mean sign over 300 orders of the children (level 3):", flux["sibling_orders_level_3"])
    out["flux"] = flux
    json.dump(out, open(os.path.join(HERE, "results_gates.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
