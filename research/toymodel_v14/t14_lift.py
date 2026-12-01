#!/usr/bin/env python3
"""toymodel_v14, S14: why the overlap of two levels does not repeat (the 4D lift).

Every vertex of the Spectre patch (edge 1) is an element of Z[zeta_12], zeta = e^{i pi/6}:

    x = p + q w + z (r + s w),   w = e^{i pi/3}, z = e^{i pi/6},   (p, q, r, s) integers          (lift4d.py)

and its Galois conjugate (zeta -> zeta^5) is  x* = p + q w^5 + z^5 (r + s w^5).  For one level of the patch:

  * Numeric: x* = c' conj(x) + const + u with |u| bounded as the level grows.  The lifted level lies within a
    bounded distance of a plane E in R^4, and u is its internal coordinate.  (This is the statement of lift4d.py
    that the conjugate is not the internal space, with the slope made explicit.)
  * Numeric: c' is not real, and it is replaced by its complex conjugate at the next level.  Reason: the mirror
    R: x -> -conj(x) commutes with the conjugation of the ring, so R maps E to the plane with slope conj(c').
    The mirror does not preserve E.

Consequence for the overlap of level k and level k+1 (opposite hands, no offset).  Let a new tile lie on an old
tile at position x, and let d be the lifted difference of their first vertices.  Its physical part is bounded
(the tiles overlap) and its conjugate is

    d* = (conj(c') - c') conj(x) + const + bounded,          |conj(c') - c'| = 2 |Im c'| = 0.98

  * so d* grows in proportion to the distance from one point, and d, an integer vector, takes a number of values
    proportional to the area: the overlap has no finite set of local pictures and no patch frequencies;
  * and one pose gives the position: x is read off d* with a bounded error.  The address of S11, explained.
  * Control: for two tiles of the same level d* is bounded and d takes finitely many values.

Definitions: the pose of S11 (the new tile nearest the centroid of the old one), lifted through the first
vertex of each tile; positions are the old tiles more than 6 edges from the edge of both levels.

    python3 t14_lift.py [--tests-only]        (writes results_lift.json and fig_lift.png; about 2 min, level 6 included)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402

S3 = math.sqrt(3)
Z = np.exp(1j * math.pi / 6)
W = Z * Z


def lift(xy):
    """points (n, 2) of Z[zeta_12] given as floats -> integers (p, q, r, s), and whether each lift is unique.
    x = p + q/2 + (sqrt3/2) r,  y = (sqrt3/2) q + r/2 + s: each coordinate is split into its rational and its
    sqrt(3) part by search over the integer multiplying sqrt(3)."""
    xy = np.asarray(xy, float)
    rmax = int(4 * np.abs(xy).max()) + 50
    cand = np.arange(-rmax, rmax + 1)
    irr = np.zeros((len(xy), 2), np.int64)
    rat2 = np.zeros((len(xy), 2), np.int64)
    ok = np.ones(len(xy), bool)
    for col in (0, 1):
        v = 2 * xy[:, col]
        for i0 in range(0, len(v), 2000):
            blk = v[i0:i0 + 2000, None] - S3 * cand[None, :]
            err = np.abs(blk - np.rint(blk))
            j = err.argmin(1)
            ok[i0:i0 + 2000] &= (err[np.arange(len(j)), j] < 1e-7) & ((err < 1e-6).sum(1) == 1)
            irr[i0:i0 + 2000, col] = cand[j]
            rat2[i0:i0 + 2000, col] = np.rint(v[i0:i0 + 2000] - S3 * cand[j])
    r, q = irr[:, 0], irr[:, 1]
    p2, s2 = rat2[:, 0] - q, rat2[:, 1] - r
    ok &= (p2 % 2 == 0) & (s2 % 2 == 0)
    return np.c_[p2 // 2, q, r, s2 // 2], ok


def phys(v):
    return v[:, 0] + v[:, 1] * W + Z * (v[:, 2] + v[:, 3] * W)


def star(v, j=5):
    zz = Z ** j
    return v[:, 0] + v[:, 1] * zz * zz + zz * (v[:, 2] + v[:, 3] * zz * zz)


_LEVEL = {}


def level(k):
    """the lifted first vertices of the tiles of level k, and the fit x* = c x + c' conj(x) + const + u"""
    if k not in _LEVEL:
        p = C.patch(k)
        a = p["pts"][:, 0, :] / 10.0
        v, ok = lift(a)
        x, y = phys(v), star(v)
        assert ok.all() and np.abs(x - (a[:, 0] + 1j * a[:, 1])).max() < 1e-7
        X = np.c_[x, np.conj(x), np.ones(len(x))]
        coef = np.linalg.lstsq(X, y, rcond=None)[0]
        _LEVEL[k] = dict(v=v, x=x, star=y, coef=coef, u=y - X @ coef)
    return _LEVEL[k]


def level_row(k):
    L = level(k)
    c, cp = L["coef"][0], L["coef"][1]
    return dict(level=k, tiles=len(L["x"]), c=[c.real, c.imag], c_prime=[cp.real, cp.imag], abs_c_prime_squared=abs(cp) ** 2,
                patch_radius=float(np.abs(L["x"]).max()), star_max=float(np.abs(L["star"]).max()),
                internal_max=float(np.abs(L["u"]).max()), internal_rms=float(np.sqrt((np.abs(L["u"]) ** 2).mean())),
                largest_integer=int(np.abs(L["v"]).max()))


def _rot(M):
    return np.rint(np.degrees(np.arctan2(M[:, 1, 0], M[:, 0, 0])) / 30).astype(int) % 12


def step(k, margin=6.0):
    """the lifted pose of the nearest new tile on each old tile, steps k -> k+1"""
    old, new = C.patch(k), C.patch(k + 1)
    Lo, Ln = level(k), level(k + 1)
    co, cn = old["cen"] / 10.0, new["cen"] / 10.0
    d, nb = cKDTree(cn).query(co)
    dbo = cKDTree(co[old["boundary"]]).query(co)[0]
    dbn = cKDTree(cn[new["boundary"]]).query(co)[0]
    idx = np.where((d < 3.0) & (dbo > margin) & (dbn > margin))[0]
    nb = nb[idx]
    dv = Ln["v"][nb] - Lo["v"][idx]
    dstar = star(dv)
    pos = co[idx, 0] + 1j * co[idx, 1]
    X = np.c_[pos, np.conj(pos), np.ones(len(pos))]
    coef = np.linalg.lstsq(X, dstar, rcond=None)[0]
    res = dstar - X @ coef
    pred = Ln["coef"][1] - Lo["coef"][1]
    centre = -np.conj(coef[2] / coef[1])                      # where the two levels are in register
    xhat = np.conj((dstar - coef[2]) / coef[1])               # the position read from the pose
    err = np.abs(xhat - pos)
    poses = {(*map(int, a), int(b), int(c)) for a, b, c in zip(dv, _rot(old["M"][idx]), _rot(new["M"][nb]))}
    n2 = cKDTree(co).query(co[idx], k=2)[1][:, 1]
    dv2 = Lo["v"][n2] - Lo["v"][idx]
    same = {(*map(int, a), int(b), int(c)) for a, b, c in zip(dv2, _rot(old["M"][idx]), _rot(old["M"][n2]))}
    row = dict(k=k, positions=int(len(idx)), patch_radius=float(np.abs(pos).max()),
               physical_part_max=float(np.abs(phys(dv)).max()), conjugate_part_max=float(np.abs(dstar).max()),
               slope_conj=[coef[1].real, coef[1].imag], slope_linear=[coef[0].real, coef[0].imag], predicted_slope_conj=[pred.real, pred.imag],
               R2=float(1 - (np.abs(res) ** 2).sum() / (np.abs(dstar - dstar.mean()) ** 2).sum()),
               residual_max=float(np.abs(res).max()), residual_rms=float(np.sqrt((np.abs(res) ** 2).mean())),
               register_point=[centre.real, centre.imag],
               position_error_rms=float(np.sqrt((err ** 2).mean())), position_error_max=float(err.max()),
               distinct_poses=len(poses), distinct_poses_same_level=len(same),
               same_level_conjugate_part_max=float(np.abs(star(dv2)).max()))
    return row, dict(pos=pos, dstar=dstar, centre=centre, err=err)


# ---------------------------------------------------------------------------------------------
def test_lift_is_exact_and_unique():
    L = level(3)
    assert L["v"].dtype == np.int64 and len(L["v"]) == 559
    # a unit edge at 30 degrees lifts to (0, 0, 1, 0), at 90 degrees to (0, 0, 0, 1)
    v, ok = lift(np.array([[math.cos(math.pi / 6), 0.5], [0.0, 1.0], [0.5, S3 / 2]]))
    assert ok.all() and v.tolist() == [[0, 0, 1, 0], [0, 0, 0, 1], [0, 1, 0, 0]]


def test_each_level_lies_near_a_plane_with_a_non_real_slope():
    rows = [level_row(k) for k in (3, 4, 5)]
    assert all(r["internal_max"] < 4.0 for r in rows), rows                       # bounded while the patch grows by 2.8 per level
    assert rows[2]["star_max"] > 2.5 * rows[1]["star_max"] > 6 * rows[0]["star_max"] / 2.9
    assert all(abs(complex(*r["c"])) < 0.01 for r in rows)                         # antilinear: x* ~ conj(x)
    im = [r["c_prime"][1] for r in rows]
    assert all(abs(abs(v) - 0.49) < 0.01 for v in im) and im[0] * im[1] < 0 and im[1] * im[2] < 0   # conjugated at each level


def test_pose_is_linear_in_position_and_never_repeats():
    row, _ = step(4)
    assert row["R2"] > 0.99 and row["residual_max"] < 8.0
    assert abs(complex(*row["slope_conj"]) - complex(*row["predicted_slope_conj"])) < 0.01
    assert row["distinct_poses"] == row["positions"] and row["distinct_poses_same_level"] < 100
    assert row["position_error_max"] < 8.0 and row["patch_radius"] > 200


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def figure(steps, extra, out=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "legend.fontsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
                         "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "axes.titlelocation": "left",
                         "savefig.dpi": 300, "savefig.bbox": "tight"})
    c_a, c_b, c_g = "#CC79A7", "#0072B2", "#555555"
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.6), gridspec_kw=dict(wspace=0.6))
    ax = axs[0]
    L = level(5)
    ax.scatter(L["u"].real, L["u"].imag, s=0.3, color=c_g, alpha=0.5, lw=0, rasterized=True)
    ax.set_aspect("equal"); ax.set_xlabel("Re u"); ax.set_ylabel("Im u"); ax.set_xlim(-4.2, 4.2); ax.set_ylim(-4.2, 4.2)
    ax.set_title("Level 5: internal part")
    ax = axs[1]
    k = max(extra)
    e = extra[k]
    rr = np.abs(e["pos"] - e["centre"])
    ax.scatter(rr, np.abs(e["dstar"]), s=1.2, color=c_a, alpha=0.5, lw=0, rasterized=True)
    row = [s for s in steps if s["k"] == k][0]
    sl = abs(complex(*row["slope_conj"]))
    ax.plot([0, rr.max()], [0, sl * rr.max()], color="k", lw=0.7, ls=(0, (4, 3)))
    ax.text(0.05, 0.93, f"slope {sl:.2f}", transform=ax.transAxes, fontsize=8, va="top")
    ax.set_xlabel("distance from register point"); ax.set_ylabel("|d*| of the pose")
    ax.set_title(f"Step {k}: pose drifts")
    ax = axs[2]
    ks = [s["k"] for s in steps]
    ax.plot([s["positions"] for s in steps], [s["distinct_poses"] for s in steps], "-o", color=c_a, ms=4, lw=1.2)
    ax.plot([s["positions"] for s in steps], [s["distinct_poses_same_level"] for s in steps], "-s", color=c_b, ms=4, lw=1.2)
    ax.text(steps[0]["positions"], steps[-1]["distinct_poses"], "new tile\non old tile", color=c_a, fontsize=8, ha="left", va="top")
    ax.text(steps[-1]["positions"], steps[-1]["distinct_poses_same_level"] * 1.6, "two tiles of\none level", color=c_b, fontsize=8, ha="right", va="bottom")
    ax.set_xscale("log"); ax.set_yscale("log"); ax.set_xlabel("positions"); ax.set_ylabel("different lifted poses")
    ax.set_title("Two levels never repeat")
    for a_, s_ in zip(axs, "abc"):
        a_.annotate(s_, xy=(0, 1), xycoords="axes fraction", xytext=(-5, 6), textcoords="offset points", fontsize=10, fontweight="bold", ha="right", va="baseline")
    out = out or os.path.join(HERE, "fig_lift.png")
    fig.savefig(out); plt.close(fig)
    return out


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    levels = [level_row(k) for k in (2, 3, 4, 5, 6)]
    for r in levels:
        print(f"level {r['level']}: {r['tiles']} tiles, radius {r['patch_radius']:.1f}; c = {r['c'][0]:+.4f}{r['c'][1]:+.4f}i, c' = {r['c_prime'][0]:+.4f}{r['c_prime'][1]:+.4f}i, "
              f"|c'|^2 = {r['abs_c_prime_squared']:.5f}; |x*| max {r['star_max']:.1f}; internal |u| max {r['internal_max']:.3f} rms {r['internal_rms']:.3f}")
    steps, extra = [], {}
    for k in (3, 4, 5):
        row, ex = step(k)
        steps.append(row); extra[k] = ex
        print(f"step {k}: {row['positions']} positions, radius {row['patch_radius']:.0f}; |d| max {row['physical_part_max']:.2f}, |d*| max {row['conjugate_part_max']:.1f}; "
              f"slope {row['slope_conj'][0]:+.4f}{row['slope_conj'][1]:+.4f}i (predicted {row['predicted_slope_conj'][0]:+.4f}{row['predicted_slope_conj'][1]:+.4f}i), R2 {row['R2']:.5f}, "
              f"residual max {row['residual_max']:.2f}; register point ({row['register_point'][0]:.2f}, {row['register_point'][1]:.2f}); "
              f"position from one pose: rms {row['position_error_rms']:.2f}, max {row['position_error_max']:.2f}; "
              f"poses {row['distinct_poses']} of {row['positions']}; same level {row['distinct_poses_same_level']} (|d*| max {row['same_level_conjugate_part_max']:.2f})")
    json.dump({"edge": 1.0, "two_minus_sqrt3": 2 - S3, "levels": levels, "steps": steps}, open(os.path.join(HERE, "results_lift.json"), "w"), indent=1)
    print("wrote", figure(steps, extra))


if __name__ == "__main__":
    main(sys.argv[1:])
