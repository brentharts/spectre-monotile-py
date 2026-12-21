#!/usr/bin/env python3
"""
toymodel_v16 S7 (Phase 10): moves that carry curvature on the 3D register.

On a 2-sheeted cover the two ends of a slit are hinges of degree 8 (deficit -360 degrees).  Lengthening the slit by one column of cells moves one
hinge by one cell; a slit of length 0 is flat space, so the first step creates a pair of hinges.  Here:

  (M1) For every length of a slit in a plane of the cube lattice, the tilings, as sets of chair placements, compared with those of flat space
       (SAT, all tilings): is the move a bijection of the register, and does every director ride along?
  (M2) Where a hinge may go: the number of tilings against the place of a hinge in its cube, for slits in every plane.
  (M4) Moves of a slit through the cubes: is each a bijection of the tilings that changes chairs only next to the re-glued faces?
  (M5) The move that brings a hinge to the centre of a cube: which tilings survive.
  (M3) What moving a hinge costs.  The face law of S6 gives the energy of every trit configuration at every hinge position; summing over the
       trits gives the free energy per layer as a function of the slit length (exact transfer matrices): a tension of the cut, or none.
       (M3b: its sign follows the parity of the period across the cut, so it is not a tension.)

Run:  python3 t16_moves.py [--tests-only]           (needs t16_regge.py, t16_closed3.py, t16_trits.py and the spectre repository)
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t16_regge as G  # noqa: E402

T, R, C = G.T, G.R, G.C


def slit_cover(sides, x1, y0=1, x0=1):
    """2 sheets of the torus with holes on the cube-lattice vertices, slit in the plane y = y0 over x0 <= x < x1 (x1 = x0: flat; x1 = None: the
    whole plane, a twist with no hinges).  x0 < x1 <= sides[0] (the slit does not wrap)."""
    if x1 is None:
        slits = [(1, y0, 0, 0, sides[0], 1)]
    else:
        assert x1 <= sides[0]
        slits = [(1, y0, 0, x0, x1, 1)] if x1 > x0 else []
    return G.Cover(sides, 2, slits, G.vertex_holes(sides), name="slit y=%d, x in [%s, %s)" % (y0, x0, x1))


def hinge_class(x, y):
    """the rule for a hinge of degree 8 along z at the corner point (x, y), with (u, v) = (x - 1, y - 1) mod 4 its place in a cube:
    'forbidden' if u and v are both odd (the hinge passes through the interior of a chair's 2x2x2 box), 'absorbs a trit' at (2, 2) (the centre
    line of the cube: its two sheet copies become one superchair of 112 cells with 3 states), 'free' otherwise"""
    u, v = (x - 1) % 4, (y - 1) % 4
    if u % 2 and v % 2:
        return "forbidden"
    if (u, v) == (2, 2):
        return "absorbs a trit"
    return "free"


def m1(geo, sides=(8, 4, 4), lengths=None, verbose=True):
    lengths = lengths if lengths is not None else list(range(0, sides[0])) + [None]
    base = None
    rows = []
    for d in lengths:
        cx = slit_cover(sides, None if d is None else 1 + d)
        t0 = time.time()
        tl = R.all_tilings(cx, geo)
        S = set(tl)
        if base is None:
            base, base_cx = S, cx
        same = S == base
        rows.append(dict(length="whole plane" if d is None else d, tilings=len(tl), same_as_flat=same, seconds=round(time.time() - t0, 1)))
        if verbose:
            print("M1: slit of length %s in the cube plane y = 1: %3d tilings, identical to flat space as sets of placements: %s" % (
                "the whole plane (a twist, no hinges)" if d is None else "%2d" % d, len(tl), same), flush=True)
    return rows


def m1_independent(geo, sides=(8, 4, 4), d=3):
    """every tiling of flat space, as a tiling of the cover with a slit of length d, passes the unfolded c44core.fits check on every face"""
    cx0, cx = slit_cover(sides, 1), slit_cover(sides, 1 + d)
    bad = faces = cut = 0
    for S in R.all_tilings(cx0, geo):
        nf, nb, nc = unfolded(cx, S, geo)
        faces, bad, cut = faces + nf, bad + nb, cut + nc
    return faces, bad, cut


def unfolded(cx, S, geo):
    chairs = list(S)
    owner = {c: i for i, k in enumerate(chairs) for c in k}
    faces = bad = cut = 0
    for i, key in enumerate(chairs):
        for c in key:
            for d in G.DIRS:
                st = cx.step(c, d)
                if not st or st[0] not in owner:
                    continue
                j = owner[st[0]]
                if (j, st[0]) < (i, c):
                    continue
                Pi, Pj = G.pose_unfolded(cx, key, c, (0, 0, 0)), G.pose_unfolded(cx, chairs[j], st[0], d)
                if j == i and Pi == Pj:
                    continue
                faces += 1
                nonov, nsh, ok = geo.fits(Pi, Pj)
                bad += not (nsh > 0 and ok)
                cut += cx.pos[c][0] != cx.pos[st[0]][0]
    return faces, bad, cut


def m2(geo, sides=(8, 4, 4), planes=(1, 2, 3, 4), verbose=True):
    """slits in the planes y = y0 from x = 1 to x1: the number of tilings against the class of the far hinge (the near one, at (1, y0), is free)"""
    rows = []
    want = {"forbidden": 0, "absorbs a trit": 27, "free": 81}
    for y0 in planes:
        line = []
        for x1 in list(range(2, sides[0] + 1)) + [None]:
            cx = slit_cover(sides, x1, y0=y0)
            r = T.solve(cx, geo, count=200)
            n = r["solutions"] if r["sat"] else 0
            cls = "no hinge" if x1 is None else hinge_class(x1, y0)
            assert n == want.get(cls, 81), (y0, x1, cls, n)
            rows.append(dict(plane=y0, far_hinge=None if x1 is None else (x1, y0), hinge_class=cls, tilings=n))
            line.append("%s:%d" % ("whole" if x1 is None else x1, n))
        if verbose:
            print("M2: slits in y = %d, tilings by far hinge x1: %s" % (y0, "  ".join(line)), flush=True)
    return rows


def m4(geo, sides=(8, 4, 4), steps=((2, (1, 3, 5, 7)), (3, (1, 2, 3, 4, 5))), verbose=True):
    """each move (the slit lengthened from x1 to the next x1): every tiling before against the tilings after that agree with it on every chair
    away from the cells whose faces were re-glued; a bijection has exactly one match each way"""
    rows = []
    for y0, xs in steps:
        prev = slit_cover(sides, xs[0], y0=y0)
        TP = R.all_tilings(prev, geo)
        for x1 in xs[1:]:
            cx = slit_cover(sides, x1, y0=y0)
            TN = R.all_tilings(cx, geo)
            touched = {c for c in range(len(cx.pos)) for d in G.DIRS if (prev.step(c, d) or (None,))[0] != (cx.step(c, d) or (None,))[0]}
            away = lambda S: frozenset(k for k in S if not set(k) & touched)
            fwd, bwd = {}, {}
            for S in TN:
                fwd.setdefault(away(S), []).append(S)
            for S in TP:
                bwd.setdefault(away(S), []).append(S)
            nf = sorted({len(fwd.get(away(S), [])) for S in TP})
            nb = sorted({len(bwd.get(away(S), [])) for S in TN})
            bij = nf == [1] and nb == [1]
            rows.append(dict(plane=y0, move=(x1 - 1 if x1 > xs[0] else x1, x1), before=len(TP), after=len(TN), reglued_cells=len(touched),
                             matches_forward=nf, matches_backward=nb, bijection=bij, far_hinge_class=hinge_class(x1, y0)))
            if verbose:
                print("M4: y = %d, slit end %s -> %d (%s): %d -> %d tilings, %d re-glued cells, matches per tiling %s / %s: %s" % (
                    y0, xs[xs.index(x1) - 1], x1, hinge_class(x1, y0), len(TP), len(TN), len(touched), nf, nb,
                    "a local bijection" if bij else "not a bijection"), flush=True)
            prev, TP = cx, TN
    return rows


def m5(geo, sides=(8, 4, 4), verbose=True):
    """the move that brings a hinge to the centre line of a cube (slit in y = 3, end 2 -> 3): which tilings survive, by the directors of the
    cube's two sheet copies, and the director of the merged superchair"""
    fill = R.canonical_fillings(geo)
    rot = G.rotation_trits(fill)
    A, B = slit_cover(sides, 2, y0=3), slit_cover(sides, 3, y0=3)
    TA, TB = R.all_tilings(A, geo), R.all_tilings(B, geo)
    touched = {c for c in range(len(A.pos)) for d in G.DIRS if (A.step(c, d) or (None,))[0] != (B.step(c, d) or (None,))[0]}
    away = lambda S: frozenset(k for k in S if not set(k) & touched)
    keys = {away(S) for S in TB}
    comps, _ = G.components(TA)
    where = lambda comp: __import__("collections").Counter((A.pos[c][0], (A.pos[c][1] - 1) % sides[0] // 4) for c in comp).most_common(1)[0][0]
    lab = [where(c) for c in comps]
    surv, tot = {}, {}
    for S in TA:
        t = dict(zip(lab, [G.trit_of(A, c, S, rot) for c in comps]))
        k = (t[(0, 0)], t[(1, 0)])
        tot[k] = tot.get(k, 0) + 1
        surv[k] = surv.get(k, 0) + (away(S) in keys)
    projector = all(surv[k] == (tot[k] if k[0] == k[1] else 0) for k in tot)
    cB, _ = G.components(TB)
    big = [c for c in cB if len(c) == 2 * 56]
    merged = sorted(G.trit_of(B, big[0], S, rot) for S in TB) if len(big) == 1 else None
    res = dict(survivors_by_directors={str(k): (surv[k], tot[k]) for k in sorted(tot)}, projector_onto_equal_directors=projector,
               merged_superchair_cells=[len(c) for c in cB], merged_directors={t: merged.count(t) for t in range(3)} if merged else None)
    assert projector and merged and all(merged.count(t) == 9 for t in range(3))
    if verbose:
        print("M5: the hinge reaching the centre of a cube keeps exactly the tilings whose two copies of that cube have equal directors (27 of 81);"
              " the copies merge into one superchair of 112 cells carrying that director: the move is the projector sum_t |t t><t t|")
    return res


def m3(betas, sides=(12, 8, 4), verbose=True):
    """free energy per layer (hinges along z) against the slit length, from the face law"""
    rows = []
    for d in list(range(0, sides[0])) + [None]:
        cx = slit_cover(sides, None if d is None else 1 + d)
        model = G.layer_model(cx, sides)
        F = G.free_energy(model, betas)
        rows.append(dict(length="whole plane" if d is None else d, sites=model["sites"], F=F))
        if verbose:
            print("M3: slit length %5s: F per layer %s" % ("whole" if d is None else d, "  ".join("b=%g %.6f" % (b, v) for b, v in F.items())),
                  flush=True)
    return rows


def m3b(betas, verbose=True):
    """the cost of a slit against the period across it: per superchair crossed, for y-periods of 2 and 3 superchairs"""
    rows = []
    for sides in ((8, 8, 4), (12, 8, 4), (8, 12, 4)):
        F = {d: G.free_energy(G.layer_model(slit_cover(sides, None if d is None else 1 + d), sides), betas) for d in (0, 4, None)}
        per = {b: (F[None][b] - F[0][b]) / (sides[0] // 4) for b in betas}
        first = {b: F[4][b] - F[0][b] for b in betas}
        rows.append(dict(sides=sides, y_period_superchairs=sides[1] // 4, first_superchair=first, whole_plane_per_superchair=per))
        if verbose:
            print("M3b: %s (y period %d superchairs): free energy of the slit per superchair crossed %s" % (
                "x".join(map(str, sides)), sides[1] // 4, "  ".join("b=%g %+.4f" % (b, v) for b, v in per.items())), flush=True)
    assert all(v > 0 for v in rows[0]["whole_plane_per_superchair"].values()) and all(v < 0 for v in rows[2]["whole_plane_per_superchair"].values())
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    a = ap.parse_args()
    geo = C.Geometry(T.SOLID)
    out = {}
    out["M1"] = m1(geo, lengths=[0, 1, 2, 4] if a.tests_only else None)
    assert all(r["same_as_flat"] for r in out["M1"])
    nf, nb, nc = m1_independent(geo, d=3)
    assert nb == 0 and nc > 0
    out["M1_independent"] = dict(faces=nf, failing=nb, across_cut=nc)
    print("M1: the 81 flat tilings on the cover with a slit of length 3: %d faces, %d across the cut, every one passes the unfolded check" % (nf, nc))
    out["M2"] = m2(geo, planes=(2, 3) if a.tests_only else (1, 2, 3, 4))
    out["M4"] = m4(geo, steps=((2, (1, 3)), (3, (2, 3, 4))) if a.tests_only else ((2, (1, 3, 5, 7)), (3, (1, 2, 3, 4, 5))))
    out["M5"] = m5(geo)
    betas = [0.1, 0.5, 50.0]
    out["M3"] = m3(betas, sides=(8, 8, 4) if a.tests_only else (12, 8, 4))
    out["M3b"] = m3b(betas)
    if a.tests_only:
        print("all tests passed")
        return
    json.dump(out, open(os.path.join(HERE, "results_moves.json"), "w"), indent=1, default=lambda o: float(o) if hasattr(o, "dtype") else str(o))
    print("-> results_moves.json")


if __name__ == "__main__":
    main()
