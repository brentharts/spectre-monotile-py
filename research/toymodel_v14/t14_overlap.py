#!/usr/bin/env python3
"""toymodel_v14, S9: a vector that only the frontier of the overlap carries?

Level k of the Spectre patch is drawn on level k+1 with no offset (OVERLAP.md of the `spectre` repository).  A
fragment F is a piece of (old tile a) n (new tile b); the tiles have opposite hands.  Its displacement is

    d(F) = c(b) - c(a)            centroid of the new tile minus centroid of the old one (tile edge = 1)

and D(X) = sum over the fragments of X of area(F) d(F).  The overlap O_k splits into the paired part
S_k = P_k n R(P_k), R: x -> -x, and the unpaired part U_k (cut by the other seven children of P_(k+1)).

  * Exact per level: the mirror sends a paired fragment with displacement (dx, dy) to a paired fragment with
    displacement (dx, -dy).  So D(S_k) has no component along the axis.
  * Exact per level: D of any set of fragments is a boundary term.  Since sum area(F) c(F) is the same integral
    whichever level it is grouped by,
        D = sum_b area(b n X) (c(b) - c(b n X)) - sum_a area(a n X) (c(a) - c(a n X)),
    and a tile that lies wholly inside X contributes nothing.  Only tiles cut by the edge of X count.
  * Measured: D(S_k), D(U_k), their growth with the level, the direction of D(U_k) against the direction from
    the centroid of P_k to the centroid of P_(k+1) (the trivial reading: "the newer level is over there"),
    and D(S) under the offsets of spectre_overlap_offset.py (glide 0 or not).

Definitions: the centroid of a tile is that of its polygon; the weight is the area of the fragment.

Set SPECTRE_DIR to a clone of brentharts/spectre (default: a sibling of this repository).  Needs shapely.
    python3 t14_overlap.py [--tests-only]         (writes results_overlap.json and fig_overlap.png; about 15 s)
"""
from __future__ import annotations

import json
import math
import os
import sys
from collections import Counter, defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def _spectre_overlap():
    d = os.environ.get("SPECTRE_DIR")
    for c in ([d] if d else []) + [os.path.join(HERE, "..", "..", "..", "spectre")]:
        if c and os.path.exists(os.path.join(c, "spectre_overlap.py")):
            if c not in sys.path:
                sys.path.insert(0, c)
            import spectre_overlap
            import spectre_overlap_offset
            return spectre_overlap, spectre_overlap_offset
    raise SystemExit("set SPECTRE_DIR to a clone of brentharts/spectre (needs spectre_overlap.py)")


SO, OO = _spectre_overlap()
from shapely.geometry import Polygon  # noqa: E402

_centroid_cache = {}


def centroids(k):
    """polygon centroids of the tiles of level k, Nx2"""
    if k not in _centroid_cache:
        _centroid_cache[k] = np.array([[*Polygon(V).centroid.coords[0]] for _, V in SO.patch(k)])
    return _centroid_cache[k]


def displacements(k, motion=None, frags=None):
    """fragments of step k with their displacement: list of (area, dx, dy, child, i, j, cx, cy)"""
    frags = SO.overlap(k, motion) if frags is None else frags
    ca, cb = centroids(k), centroids(k + 1)
    if motion is not None:
        ca = SO.moved(ca, motion)
    return [(f["area"], *(cb[f["j"]] - ca[f["i"]]), f["child"], f["i"], f["j"], f["cx"], f["cy"]) for f in frags]


def total(rows):
    r = np.array([(a * dx, a * dy, a) for a, dx, dy, *_ in rows]) if rows else np.zeros((1, 3))
    return r[:, :2].sum(0), float(r[:, 2].sum())


def mirror_pairs_ok(rows, tol=4):
    """is the multiset {(area, dx, dy)} of the paired fragments equal to {(area, dx, -dy)}?"""
    a = Counter((round(r[0], tol), round(r[1], tol) + 0.0, round(r[2], tol) + 0.0) for r in rows)
    b = Counter((round(r[0], tol), round(r[1], tol) + 0.0, round(-r[2], tol) + 0.0) for r in rows)
    return a == b


def boundary_form(rows, k, motion=None):
    """D from the tiles cut by the edge of the set only; returns (D, cut old tiles, old tiles met, cut new, new met)"""
    ca, cb = centroids(k), centroids(k + 1)
    if motion is not None:
        ca = SO.moved(ca, motion)
    area_a = [Polygon(V).area for _, V in SO.patch(k)][0]
    old, new = defaultdict(lambda: np.zeros(3)), defaultdict(lambda: np.zeros(3))
    for a, dx, dy, ch, i, j, cx, cy in rows:
        old[i] += (a, a * cx, a * cy)
        new[j] += (a, a * cx, a * cy)
    D = np.zeros(2)
    cut = [0, 0]
    for n, (grp, cen, sign) in enumerate(((new, cb, 1.0), (old, ca, -1.0))):
        for t, (a, mx, my) in grp.items():
            D += sign * (a * cen[t] - np.array([mx, my]))
            if a < area_a - 1e-7:
                cut[n] += 1
    return D, cut[1], len(old), cut[0], len(new)


def step(k):
    rows = displacements(k)
    S = [r for r in rows if r[3] == 0]
    U = [r for r in rows if r[3] != 0]
    DS, aS = total(S)
    DU, aU = total(U)
    Dall, _ = total(rows)
    Db, cut_old, n_old, cut_new, n_new = boundary_form(rows, k)
    DbU = boundary_form(U, k)
    shift = centroids(k + 1).mean(0) - centroids(k).mean(0)
    ang = lambda v: round(math.degrees(math.atan2(v[1], v[0])), 2)
    return dict(k=k, paired=len(S), unpaired=len(U), area_S=round(aS, 4), area_U=round(aU, 4),
                D_S=[round(float(v), 6) for v in DS], D_U=[round(float(v), 6) for v in DU],
                mean_d_S=[round(float(v), 5) for v in DS / aS], mean_d_U=[round(float(v), 5) for v in DU / aU],
                abs_D_U=round(float(np.hypot(*DU)), 4), angle_D_U=ang(DU),
                patch_shift=[round(float(v), 4) for v in shift], angle_patch_shift=ang(shift),
                mirror_pairs=mirror_pairs_ok(S),
                boundary_identity_error=float(np.abs(Dall - Db).max()),
                tiles_cut_old=cut_old, tiles_old_in_overlap=n_old, tiles_cut_new=cut_new, tiles_new_in_overlap=n_new,
                tiles_cut_U=[DbU[1], DbU[2], DbU[3], DbU[4]],
                mean_abs_d=round(float(np.mean([np.hypot(r[1], r[2]) for r in rows])), 4))


def offset_cases(k=2):
    out = []
    for m in ((0, 0, 0), (0, 1.3, 0), (30, 0, 0), (17, 0, 0), (0, 0, 0.2), (0, 0, 1.3), (17, 0.8, -0.4)):
        m = tuple(float(v) for v in m)
        rows = displacements(k, m)
        S = [r for r in rows if r[3] == 0]
        DS, aS = total(S)
        _, _, (axis, glide, _, u) = OO.exchange_map(m)
        n = np.array([-u[1], u[0]])
        out.append(dict(k=k, angle=m[0], dx=m[1], dy=m[2], axis=round(axis, 3), glide=round(glide, 6),
                        D_S_along_axis=round(float(DS @ u), 6), D_S_across_axis=round(float(DS @ n), 6), area_S=round(aS, 4)))
    return out


def figure(rows, out=None):
    """fig_overlap.png: the displacements at step 2, the size of D per unit area, and its direction"""
    plt = SO._style()
    from matplotlib.patches import Patch
    k = 2
    fr = SO.overlap(k)
    disp = displacements(k, frags=fr)
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.9), gridspec_kw=dict(width_ratios=[1.25, 1, 1], wspace=0.55))
    ax = axs[0]
    SO._fills(ax, fr, lambda f: "#f0c9dc" if f["child"] else ("#b9d6ea" if f["cx"] < 0 else "#f6dca6"))
    SO._outlines(ax, SO.patch(k), "#000000", 0.25, zorder=3)
    big = sorted(disp, key=lambda r: -r[0])[:140]
    X = np.array([(r[6], r[7], r[1], r[2]) for r in big])
    col = [SO.C_UNPAIRED if r[3] else (SO.C_LEFT if r[6] < 0 else SO.C_RIGHT) for r in big]
    ax.quiver(X[:, 0], X[:, 1], X[:, 2], X[:, 3], color=col, angles="xy", scale_units="xy", scale=1.6, width=0.006, zorder=5)
    P = np.vstack([V for _, V in SO.patch(k)])
    ax.set_xlim(P[:, 0].min() - 1, P[:, 0].max() + 1); ax.set_ylim(P[:, 1].min() - 1, P[:, 1].max() + 1)
    ax.plot([0, 0], ax.get_ylim(), color="k", lw=0.5, ls=(0, (4, 3)), zorder=4)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("Step 2: old tile to new tile")
    ax.legend(handles=[Patch(color=SO.C_LEFT, label="paired, left"), Patch(color=SO.C_RIGHT, label="paired, right"),
                       Patch(color=SO.C_UNPAIRED, label="unpaired")], loc="upper left", bbox_to_anchor=(-0.05, 0.03), ncol=1,
              handlelength=1)
    ks = [r["k"] for r in rows]
    ax = axs[1]
    for key, akey, c, lab in (("D_S", "area_S", SO.C_LEFT, "paired"), ("D_U", "area_U", SO.C_UNPAIRED, "unpaired")):
        v = [math.hypot(*r[key]) / r[akey] for r in rows]
        ax.plot(ks, v, "-o", color=c, ms=4, lw=1.2)
        ax.text(ks[-1] + 0.12, v[-1], lab, color=c, va="center", fontsize=8)
    ax.set_yscale("log"); ax.set_xticks(ks); ax.set_xlim(ks[0] - 0.3, ks[-1] + 1.4)
    ax.set_xlabel("step k"); ax.set_ylabel("|D| / area (tile edges)")
    ax.set_title("D per area falls")
    ax = axs[2]
    ax.plot(ks, [r["angle_D_U"] for r in rows], "-o", color=SO.C_UNPAIRED, ms=4, lw=1.2)
    ax.plot(ks, [r["angle_patch_shift"] for r in rows], "-s", color="#555555", ms=4, lw=1.2)
    ax.text(ks[-1] + 0.12, rows[-1]["angle_D_U"], "D(U)", color=SO.C_UNPAIRED, va="center", fontsize=8)
    ax.text(ks[-1] + 0.12, rows[-1]["angle_patch_shift"], "patch\nshift", color="#555555", va="center", fontsize=8)
    ax.set_xticks(ks); ax.set_xlim(ks[0] - 0.3, ks[-1] + 1.4); ax.set_ylim(-90, 0)
    ax.set_xlabel("step k"); ax.set_ylabel("direction (degrees)")
    ax.set_title("D(U) near the patch shift")
    for a_, s_ in zip(axs, "abc"):
        SO._letter(a_, s_)
    out = out or os.path.join(HERE, "fig_overlap.png")
    fig.savefig(out); plt.close(fig)
    return out


def tests():
    n = 0
    for k in (1, 2, 3):
        s = step(k)
        assert s["mirror_pairs"], k                                   # 1 per level: (dx, dy) <-> (dx, -dy) on the paired part
        assert abs(s["D_S"][1]) < 1e-6, s["D_S"]                      # 2: no component along the axis
        assert s["boundary_identity_error"] < 1e-6                    # 3: D is a boundary term
        assert s["abs_D_U"] > 1.0
    n += 3
    for c in offset_cases(2):                                         # 4: glide 0 <=> the along-axis part vanishes
        if c["glide"] < 1e-9:
            assert abs(c["D_S_along_axis"]) < 1e-6, c
        else:
            assert abs(c["D_S_along_axis"]) > 1e-3, c
    n += 1
    print(f"t14_overlap: {n} checks passed")


def main(argv):
    tests()
    if "--tests-only" in argv:
        return
    rows = [step(k) for k in (1, 2, 3, 4)]
    off = offset_cases(2)
    for a, b in zip(rows, rows[1:]):
        b["growth_abs_D_U"] = round(b["abs_D_U"] / a["abs_D_U"], 3)
        b["growth_area_U"] = round(b["area_U"] / a["area_U"], 3)
        b["growth_tiles_cut"] = round((b["tiles_cut_old"] + b["tiles_cut_new"]) / (a["tiles_cut_old"] + a["tiles_cut_new"]), 3)
    json.dump({"edge": 1.0, "steps": rows, "offsets_step2": off}, open(os.path.join(HERE, "results_overlap.json"), "w"), indent=1)
    print('wrote', figure(rows))
    for r in rows:
        print({k: r[k] for k in ("k", "D_S", "D_U", "mean_d_S", "mean_d_U", "abs_D_U", "angle_D_U", "angle_patch_shift", "patch_shift",
                                 "tiles_cut_old", "tiles_old_in_overlap", "tiles_cut_new", "tiles_new_in_overlap", "tiles_cut_U", "mean_abs_d",
                                 "boundary_identity_error")}, {k: v for k, v in r.items() if k.startswith("growth")})
    for c in off:
        print(c)


if __name__ == "__main__":
    main(sys.argv[1:])
