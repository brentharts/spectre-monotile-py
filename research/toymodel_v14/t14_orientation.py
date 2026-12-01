#!/usr/bin/env python3
"""
toymodel_v14, stage S1: orientability and a chiral flux.  (Reference: Castagnino, Lara, Lombardi, quant-ph/0211162: an arrow of time needs a time-orientable
spacetime with a global time, and shows locally as a time-asymmetric energy flux.)

The analogue in the model is spatial, and it is tested here, not assumed:

  (a) ORIENTATION.  The registers of toymodel_v13 are tilings of one hand.  A non-orientable surface is the quotient of its orientation double cover by a free
      orientation-reversing map iota, and a hat tiling of it is a tiling of the cover that iota maps to itself, where iota turns every hat into a hat of the other hand.
      On the icosahedral register (the double cover of the 6-vertex projective plane, iota the antipodal map) all 8192 tilings of both hands are enumerated:
      iota maps each to a tiling of the other hand, none to itself.  So the projective plane carries no register: the hat selects orientable surfaces.   **Exact**
  (b) FLUX.  The level-2 model needs a sign pattern with the same flux on every face, which presupposes an orientation of the faces.  On an oriented sphere with a
      cap removed, the single-particle Hamiltonian h = iA has modes inside the bulk gap, localized on the rim, and a real wave packet built from them moves around
      the rim in one direction; reversing the flux (A -> -A, complex conjugation K) reverses it.  A one-way current on a boundary, whose direction is the sign of the
      flux: the model's local, K-odd flux.                                                                                                               **Numeric**

Run:  python3 t14_orientation.py     (`--tests-only` for the checks; writes results_orientation.json)
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "toymodel_v13"))
import t13_square_sphere as Q      # noqa: E402
import t13_majorana_gap as MG      # noqa: E402


# ---------------------------------------------------------------------------------------------
# (a) the antipodal map on the icosahedral register
# ---------------------------------------------------------------------------------------------
def antipodal_report():
    S = Q.Surface("icosahedron", 3, 0)
    U = S.pos
    key = {tuple(np.round(p, 6) + 0.0): i for i, p in enumerate(U)}
    iv = [key[tuple(np.round(-p, 6) + 0.0)] for p in U]                       # antipodal vertex
    tri_id = {frozenset(t): i for i, t in enumerate(S.tri)}
    it = [tri_id[frozenset(iv[v] for v in t)] for t in S.tri]
    ik = [S.kid[(iv[v], it[ti])] for (v, ti) in S.kite]                       # antipodal kite
    free = all(iv[v] != v for v in range(S.nv)) and all(it[t] != t for t in range(len(S.tri)))

    def image(mk):
        out = 0
        k = 0
        while mk:
            if mk & 1:
                out |= 1 << ik[k]
            mk >>= 1
            k += 1
        return out

    holes = Q.special_tiles(S)
    r = S.cover(hands=(0, 1), hole_tiles=holes, cap=10 ** 6, keep=10 ** 6)
    hand_of = {}
    tilings = {}
    for sol in r["solutions"]:
        hs = {h for _, h in sol}
        assert len(hs) == 1                                                   # the hands never mix
        tilings[frozenset(mk for mk, _ in sol)] = hs.pop()
    cache = {}
    invariant = swaps = 0
    for T, hand in tilings.items():
        img = frozenset(cache.setdefault(mk, image(mk)) for mk in T)
        if img == T:
            invariant += 1
        if img in tilings and tilings[img] != hand:
            swaps += 1
    return {"kites": len(S.kite), "tilings_both_hands": len(tilings), "per_hand": [sum(1 for h in tilings.values() if h == x) for x in (0, 1)],
            "antipodal_map_is_free": bool(free), "image_is_a_tiling_of_the_other_hand": swaps, "invariant_tilings": invariant}


# ---------------------------------------------------------------------------------------------
# (b) the rim of a cap: modes in the gap and their direction
# ---------------------------------------------------------------------------------------------
def rim_report(n=12, depth=4, window=1.5, tmax=30.0, steps=61):
    S = Q.Surface("icosahedron", n, 0)
    A = MG.kasteleyn(S.tri, S.nv)
    pos = S.pos / np.linalg.norm(S.pos, axis=1)[:, None]
    adj = {}
    for t in S.tri:
        for a in t:
            for b in t:
                if a != b:
                    adj.setdefault(a, set()).add(b)
    special = Q.special_tiles(S)
    centre = int(np.argmax([min(np.linalg.norm(pos[v] - pos[p]) for p in special) for v in range(S.nv)]))   # a cap in the flat region
    dist = {centre: 0}
    dq = deque([centre])
    while dq:
        u = dq.popleft()
        for w in adj[u]:
            if w not in dist:
                dist[w] = dist[u] + 1; dq.append(w)
    keep = [v for v in range(S.nv) if dist[v] > depth]
    rim = [v for v in keep if dist[v] == depth + 1]
    axis = pos[centre]
    e1 = np.cross(axis, [0.3, 0.5, 0.8]); e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    phi = np.array([math.atan2(pos[v] @ e2, pos[v] @ e1) for v in keep])
    idx = {v: i for i, v in enumerate(keep)}
    out = {"sites": len(keep), "removed": S.nv - len(keep), "rim_sites": len(rim)}
    start = idx[min(rim, key=lambda v: abs(math.atan2(pos[v] @ e2, pos[v] @ e1)))]
    for sign in (+1, -1):
        h = 1j * sign * A[np.ix_(keep, keep)]
        w, V = np.linalg.eigh(h)
        gapmodes = np.abs(w) < window
        P = V[:, gapmodes]
        weight_on_rim = float(np.mean([(np.abs(P[[idx[v] for v in rim], j]) ** 2).sum() for j in range(P.shape[1])])) if P.shape[1] else 0.0
        psi0 = np.zeros(len(keep), complex); psi0[start] = 1.0
        c = P.conj().T @ psi0
        norm = float((np.abs(c) ** 2).sum())
        ts = np.linspace(0, tmax, steps)
        ang = []
        for t in ts:
            psi = P @ (np.exp(-1j * w[gapmodes] * t) * c)
            ang.append(np.angle((np.abs(psi) ** 2 * np.exp(1j * phi)).sum()))
        ang = np.unwrap(ang)
        half = steps // 2
        rate = float(np.polyfit(ts[:half], ang[:half], 1)[0])
        out["flux_%+d" % sign] = {"modes_in_gap": int(gapmodes.sum()), "their_weight_on_the_rim": weight_on_rim, "packet_norm_in_gap": norm,
                                 "angular_rate": rate, "angle_swept": float(ang[half] - ang[0])}
    w = np.linalg.eigvalsh(1j * A)
    out["closed_sphere_gap"] = float(np.abs(w).min())
    return out


def test_antipodal_tilings():
    r = antipodal_report()
    assert r["antipodal_map_is_free"] and r["tilings_both_hands"] == 8192 and r["per_hand"] == [4096, 4096]
    assert r["image_is_a_tiling_of_the_other_hand"] == 8192 and r["invariant_tilings"] == 0, r


def test_rim_current_is_one_way_and_reverses_with_the_flux():
    r = rim_report(n=8, depth=3, tmax=20.0, steps=41)
    a, b = r["flux_+1"], r["flux_-1"]
    assert a["modes_in_gap"] > 0 and a["their_weight_on_the_rim"] > 0.3
    assert abs(a["angular_rate"]) > 0.02 and abs(a["angular_rate"] + b["angular_rate"]) < 0.05 * abs(a["angular_rate"]), r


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
    out = {"antipodal": antipodal_report(), "rim": {}}
    print("antipodal map on the icosahedral register:", out["antipodal"])
    for n, depth in ((8, 3), (12, 4), (16, 5)):
        r = rim_report(n=n, depth=depth)
        out["rim"][f"({n},0) cap {depth}"] = r
        a, b = r["flux_+1"], r["flux_-1"]
        print(f"({n},0), cap of depth {depth}: {r['sites']} sites, rim {r['rim_sites']}; closed gap {r['closed_sphere_gap']:.3f}; modes in the gap {a['modes_in_gap']}, "
              f"weight on the rim {a['their_weight_on_the_rim']:.2f}; angular rate {a['angular_rate']:+.4f} (flux +), {b['angular_rate']:+.4f} (flux -); swept {a['angle_swept']:+.2f} rad")
    json.dump(out, open(os.path.join(HERE, "results_orientation.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
