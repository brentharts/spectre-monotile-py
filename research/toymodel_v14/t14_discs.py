#!/usr/bin/env python3
"""toymodel_v14, S11: the overlap of two levels in a window.

Level k of the Spectre patch is drawn on level k+1 with no offset (OVERLAP.md of the `spectre` repository; the
two levels have opposite hands).  The discs of S6 (t14_collar.py) are run on the pair: a disc of radius r is
centred on a tile c of the older level, and three descriptions are taken, all without labels:

    A      the old tiles whose centroid is in the disc, seen from c                  (the patch of S6)
    B      the new tiles whose centroid is in the disc, seen from the new tile n nearest the centre
    J      old and new tiles together, seen from c                                   (the overlap in the disc)
    pose   the new tile n seen from c: displacement and rotation

J is a function of (A, B, pose) apart from which tiles fall in the disc.  Measured over the positions of c
(uniform on the old tiles whose disc stays inside both levels), with plug-in entropies:

    H(J | A)       bits of the overlap that the older level alone does not hold     (stop condition: 0)
    H(J | A, B)    bits that neither level holds alone: the relative placement
    H(pose)        and the number of different poses against the number of positions

and, because plug-in entropies saturate at log2(positions), the same on random subsamples of the positions and
at two steps (k = 4: about 1000 positions; k = 5: about 15000).  If the placement bits grow with the number of
positions and not with the radius, the overlap does not have finitely many local pictures and a disc of it
records where it is.

Definitions: as S6 (a tile is in the disc when its centroid is; coordinates in hundredths, edge 10; rotation in
units of 30 degrees); the new tile nearest the centre gives the frame of B; the margin to the edge is 30.

    python3 t14_discs.py [--tests-only]        (writes results_discs.json and fig_discs.png; about 2 min)
"""
from __future__ import annotations

import json
import math
import os
import sys
from collections import Counter

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_collar as C  # noqa: E402


def keys(M, cen, idx, frame, origin):
    """tiles idx (placements M, centroids cen) seen from a frame (2x2 orthogonal) at origin: sorted integer tuples"""
    d = (cen[idx] - origin) @ frame
    v = M[idx, :, 0] @ frame                                   # the tile's first axis in the frame
    rot = np.rint(np.degrees(np.arctan2(v[:, 1], v[:, 0])) / 30).astype(int) % 12
    q = np.rint(d * 100).astype(int)
    return tuple(sorted((int(x), int(y), int(r)) for (x, y), r in zip(q, rot)))


def centres(old, new, r, margin=30.0):
    dn = cKDTree(new["cen"]).query(old["cen"])[0]
    dbo = cKDTree(old["cen"][old["boundary"]]).query(old["cen"])[0]
    dbn = cKDTree(new["cen"][new["boundary"]]).query(old["cen"])[0]
    return np.where((dn < 30.0) & (dbo > r + margin) & (dbn > r + margin))[0]


def describe(k, r, margin=30.0):
    """per position: hashes of A, B, J, pose; whether the nearest new tile is in child 0 (the paired part); |x| of the centre"""
    old, new = C.patch(k), C.patch(k + 1)
    to, tn = cKDTree(old["cen"]), cKDTree(new["cen"])
    n_old = len(old["cen"])
    out = []
    for c in centres(old, new, r, margin):
        o = old["cen"][c]
        fr = old["M"][c][:, :2]
        ia = np.array(sorted(to.query_ball_point(o, r)))
        ib = np.array(sorted(tn.query_ball_point(o, r)))
        n = int(tn.query(o)[1])
        A = keys(old["M"], old["cen"], ia, fr, o)
        BA = keys(new["M"], new["cen"], ib, fr, o)
        B = keys(new["M"], new["cen"], ib, new["M"][n][:, :2], new["cen"][n])
        pose = keys(new["M"], new["cen"], np.array([n]), fr, o)[0]
        out.append((hash(A), hash(B), hash((A, BA)), pose, n < n_old, round(abs(float(o[0])), 2), len(ia), len(ib)))
    return out


def H(items):
    return C.entropy(Counter(items))


def summarise(rows):
    n = len(rows)
    A = [r[0] for r in rows]; B = [r[1] for r in rows]; J = [r[2] for r in rows]; P = [r[3] for r in rows]
    hA, hB, hJ, hAB, hP = H(A), H(B), H(J), H(list(zip(A, B))), H(P)
    cj = Counter(J)
    return dict(positions=n, log2_positions=math.log2(n), classes_A=len(set(A)), classes_B=len(set(B)), classes_J=len(cj), poses=len(set(P)),
                H_A=hA, H_B=hB, H_AB=hAB, H_J=hJ, H_pose=hP,
                H_J_given_A=hJ - hA, H_J_given_AB=hJ - hAB, H_pose_given_A=H(list(zip(A, P))) - hA,
                I_A_B=hA + hB - hAB, share_of_positions_with_unique_J=sum(1 for v in cj.values() if v == 1) / n)


def subsample_curve(rows, fractions=(1 / 8, 1 / 4, 1 / 2, 1.0), reps=20, seed=0):
    """H(J | A), H(J | A, B) and the number of poses on random subsets of the positions (mean over reps)"""
    rng = np.random.default_rng(seed)
    out = []
    for f in fractions:
        m = max(2, int(round(f * len(rows))))
        acc = []
        for _ in range(1 if f == 1.0 else reps):
            sub = [rows[i] for i in rng.choice(len(rows), m, replace=False)]
            s = summarise(sub)
            acc.append((s["H_J_given_A"], s["H_J_given_AB"], s["poses"], s["H_A"], s["H_pose"]))
        a = np.mean(acc, axis=0)
        out.append(dict(positions=m, H_J_given_A=float(a[0]), H_J_given_AB=float(a[1]), poses=float(a[2]), H_A=float(a[3]), H_pose=float(a[4])))
    return out


def measure(k, radii):
    out = []
    for r in radii:
        rows = describe(k, r)
        if len(rows) < 50:
            continue
        s = summarise(rows)
        s.update(k=k, radius=r, old_tiles_per_disc=float(np.mean([x[6] for x in rows])), new_tiles_per_disc=float(np.mean([x[7] for x in rows])),
                 share_paired=float(np.mean([x[4] for x in rows])), subsamples=subsample_curve(rows))
        for name, sel in (("paired", True), ("unpaired", False)):
            part = [x for x in rows if x[4] == sel]
            if len(part) >= 50:
                q = summarise(part)
                s[name] = {kk: q[kk] for kk in ("positions", "classes_A", "classes_J", "poses", "H_A", "H_J_given_A", "H_J_given_AB", "H_pose")}
        # does the pose fix the distance to the mirror axis on the paired part?
        par = [x for x in rows if x[4]]
        if par:
            byp = {}
            for x in par:
                byp.setdefault(x[3], set()).add(x[5])
            s["paired_poses_with_one_distance_to_axis"] = sum(1 for v in byp.values() if len(v) == 1) / len(byp)
            s["paired_distances_to_axis"] = len({x[5] for x in par})
        out.append(s)
    return out


def nesting(k, r):
    """share of the local pictures of step k (poses, and whole discs J) that occur again at step k+1.
    The keys are taken in the old tile's own frame, so a picture and its mirror image have the same key."""
    a, b = describe(k, r), describe(k + 1, r)
    pa, pb = {x[3] for x in a}, {x[3] for x in b}
    ja, jb = {x[2] for x in a}, {x[2] for x in b}
    return dict(k=k, radius=r, poses_k=len(pa), poses_k1=len(pb), poses_found_again=len(pa & pb) / len(pa),
                discs_k=len(ja), discs_k1=len(jb), discs_found_again=len(ja & jb) / len(ja))


# ---------------------------------------------------------------------------------------------
def test_keys_are_frame_free():
    """A computed here equals the patch of S6, and J does not change when both levels are moved together"""
    old = C.patch(3)
    idx = np.arange(40)
    a = keys(old["M"], old["cen"], idx, old["M"][5][:, :2], old["cen"][5])
    # positions as in S6 (the rotation is read in the tile's own frame here, so its sign convention differs)
    assert sorted(t[:2] for t in a) == sorted(t[:2] for t in C.rel_keys(old, 5, idx))
    th = 0.7
    Q = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    M2 = np.einsum("ij,njk->nik", Q, old["M"][:, :, :2])
    cen2 = old["cen"] @ Q.T + np.array([3.0, -8.0])
    b = keys(np.concatenate([M2, np.zeros((len(M2), 2, 1))], axis=2), cen2, idx, M2[5], cen2[5])
    assert a == b


def test_opposite_hands_and_a_function_of_parts():
    old, new = C.patch(3), C.patch(4)
    assert np.sign(np.linalg.det(old["M"][0][:, :2])) == -np.sign(np.linalg.det(new["M"][0][:, :2]))
    rows = describe(3, 40.0)
    assert len(rows) > 50
    # J is determined by (A, B, pose) and the tile counts: no two different J for one (A, B, pose)
    seen = {}
    for a, b, j, p, *_ in rows:
        assert seen.setdefault((a, b, p), j) == j


def test_overlap_is_not_a_function_of_the_old_patch():
    s = summarise(describe(4, 60.0))
    assert s["classes_J"] > s["classes_A"] and s["H_J_given_A"] > 0.5, s


def run_tests():
    tests = [v for n, v in sorted(globals().items()) if n.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(len(tests), "checks passed")


def figure(res, out=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "legend.fontsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
                         "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "axes.titlelocation": "left",
                         "savefig.dpi": 300, "savefig.bbox": "tight"})
    c_old, c_j, c_jab, c_k4 = "#555555", "#CC79A7", "#0072B2", "#E69F00"
    r5 = [r for r in res if r["k"] == 5]
    r4 = [r for r in res if r["k"] == 4]
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.7), gridspec_kw=dict(wspace=0.5))
    ax = axs[0]
    x = [r["radius"] for r in r5]
    for key, c, lab in (("H_A", c_old, "old level, H(A)"), ("H_J_given_A", c_j, "overlap given old, H(J|A)")):
        ax.plot(x, [r[key] for r in r5], "-o", color=c, ms=4, lw=1.2, label=lab)
    ax.plot(x, [r["log2_positions"] for r in r5], color="k", lw=0.6, ls=(0, (4, 3)), label="log2(positions)")
    ax.set_xlabel("radius (edge 10)"); ax.set_ylabel("bits"); ax.set_ylim(0, 15)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=1, handlelength=1.4)
    ax.set_title("Step 5: bits in a disc")
    ax = axs[1]
    for rr, c in ((r5, c_j), (r4, c_k4)):
        for r in rr:
            if r["radius"] not in (60.0, 150.0):
                continue
            n = [s["positions"] for s in r["subsamples"]]
            ax.plot(n, [s["H_J_given_A"] for s in r["subsamples"]], "-o" if r["radius"] == 60.0 else "--s", color=c, ms=3.5, lw=1.1)
    ax.set_xscale("log"); ax.set_xlabel("positions sampled"); ax.set_ylabel("H(J | A), bits")
    ax.text(0.03, 0.97, "step 5", color=c_j, transform=ax.transAxes, va="top", fontsize=8)
    ax.text(0.03, 0.89, "step 4", color=c_k4, transform=ax.transAxes, va="top", fontsize=8)
    ax.text(0.97, 0.05, "solid: radius 60\ndashed: radius 150", transform=ax.transAxes, ha="right", va="bottom", fontsize=7, color="#555555")
    ax.set_title("It grows with the sample")
    ax = axs[2]
    for rr, c, lab in ((r5, c_j, "step 5"), (r4, c_k4, "step 4")):
        r = [q for q in rr if q["radius"] == 60.0][0]
        n = [s["positions"] for s in r["subsamples"]]
        ax.plot(n, [s["poses"] for s in r["subsamples"]], "-o", color=c, ms=3.5, lw=1.1)
        ax.text(n[-1], r["subsamples"][-1]["poses"] * 1.25, lab, color=c, fontsize=8, ha="right", va="bottom")
    lim = [100, 30000]
    ax.plot(lim, lim, color="k", lw=0.6, ls=(0, (4, 3)))
    ax.text(900, 250, "dashed: every\npose new", fontsize=7, color="#555555", ha="left", va="top")
    ax.set_xscale("log"); ax.set_yscale("log"); ax.set_xlabel("positions sampled"); ax.set_ylabel("different poses")
    ax.set_title("Poses of new tile on old")
    for a_, s_ in zip(axs, "abc"):
        a_.annotate(s_, xy=(0, 1), xycoords="axes fraction", xytext=(-5, 6), textcoords="offset points", fontsize=10, fontweight="bold", ha="right", va="baseline")
    out = out or os.path.join(HERE, "fig_discs.png")
    fig.savefig(out); plt.close(fig)
    return out


def main(argv):
    run_tests()
    if "--tests-only" in argv:
        return
    res = measure(4, (30.0, 60.0, 100.0, 150.0)) + measure(5, (30.0, 60.0, 100.0, 150.0, 220.0))
    nest = [nesting(3, 30.0), nesting(4, 30.0), nesting(4, 60.0)]
    for q in nest:
        print(q)
    json.dump({"edge": 10.0, "discs": res, "nesting": nest}, open(os.path.join(HERE, "results_discs.json"), "w"), indent=1)
    for r in res:
        print(f"k={r['k']} r={r['radius']:.0f}: {r['positions']} positions (log2 {r['log2_positions']:.2f}), tiles {r['old_tiles_per_disc']:.1f}+{r['new_tiles_per_disc']:.1f}, "
              f"classes A {r['classes_A']} B {r['classes_B']} J {r['classes_J']} poses {r['poses']}; H(A) {r['H_A']:.2f} H(B) {r['H_B']:.2f} I(A;B) {r['I_A_B']:.2f} "
              f"H(J|A) {r['H_J_given_A']:.2f} H(J|A,B) {r['H_J_given_AB']:.2f} H(pose) {r['H_pose']:.2f} H(pose|A) {r['H_pose_given_A']:.2f}; unique J {r['share_of_positions_with_unique_J']:.3f}; "
              f"paired share {r['share_paired']:.2f}; pose->|x| unique {r.get('paired_poses_with_one_distance_to_axis', float('nan')):.3f}")
        print("     subsamples:", [(s["positions"], round(s["H_J_given_A"], 2), round(s["H_J_given_AB"], 2), round(s["poses"])) for s in r["subsamples"]])
        for name in ("paired", "unpaired"):
            if name in r:
                q = r[name]
                print(f"     {name}: {q['positions']} positions, A {q['classes_A']}, J {q['classes_J']}, poses {q['poses']}, H(J|A) {q['H_J_given_A']:.2f}, H(J|A,B) {q['H_J_given_AB']:.2f}")
    print("wrote", figure(res))


if __name__ == "__main__":
    main(sys.argv[1:])
