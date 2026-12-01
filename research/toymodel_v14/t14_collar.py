#!/usr/bin/env python3
"""toymodel_v14, S6: what composing a finite region loses.

Substituting a patch loses nothing: every supertile of one label is the same arrangement of tiles (checked).
Composing is the inverse on infinite tilings, but a finite region has supertiles that stick out of it; their
tiles cannot be composed and are dropped.  This file counts, for discs cut out of a level-5 Spectre patch,

  * the share of tiles that lie in no complete supertile of height j inside the disc,
  * over all positions of the disc, the entropy of the disc's patch P given what is left after composing j
    times, H(P | C_j) (bits lost), and H(C_j | P) (bits that composing needs from outside the disc: C_j is read
    off the hierarchy of the big patch, and the same patch can sit in the hierarchy in more than one way).

Definitions: a tile is in the disc when its centroid is; the disc is centred on a tile and described in that
tile's frame; C_j(P) is the set of complete height-j supertiles, each as the set of its tiles; the measure on
positions is the uniform one on the tiles of the level-5 patch whose disc stays inside the patch.

    python3 t14_collar.py [--tests-only]
"""
from __future__ import annotations

import json
import math
import os
import sys
from collections import Counter, defaultdict

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_trace as T  # noqa: E402

LAMBDA = math.sqrt(4 + math.sqrt(15))
_CACHE = {}


def patch(k, a=10.0, b=10.0):
    """the level-k patch with its hierarchy.  Returns a dict:
    M (n,2,3) placements in order of the trace, label, pts (n,14,2), cen (n,2), anc (n,k) ids of the ancestors at heights 1..k, digits (n,k) the index of the child at each level from the top,
    anc_label {(height, id): label}, edges [(i, j)] tiles that share an edge, boundary (n,) bool."""
    if (k, a, b) in _CACHE:
        return _CACHE[(k, a, b)]
    sp = T._spectre()
    tiles = sp.buildSpectreTiles(k, a, b)
    base = np.array(sp.SPECTRE_POINTS, float)
    M, label, anc, anc_label, digits = [], [], [], {}, []
    counter = [0]

    def height(node):
        if not isinstance(node, sp.MetaTile) or len(node.tiles) < 3:
            return 0
        return 1 + max(height(c) for c in node.tiles)

    def walk(node, tr, path, name, dig):
        if isinstance(node, sp.MetaTile):
            h = height(node)
            if h > 0:
                counter[0] += 1
                path = path + [(h, counter[0])]
                anc_label[(h, counter[0])] = name
            for n_child, ((c, m), nm) in enumerate(zip(zip(node.tiles, node.transformations), _child_names(sp, node, name))):
                walk(c, sp.mul(tr, m), path, nm, dig + [n_child] if h > 0 else dig)
        else:
            M.append(np.array(tr, float))
            label.append(node.label)
            anc.append([i for _, i in sorted(path)])
            digits.append(dig)
    walk(tiles["Delta"], sp.IDENTITY, [], "Delta", [])
    M = np.array(M)
    pts = np.einsum("nij,pj->npi", M[:, :, :2], base) + M[:, None, :, 2]
    cen = pts.mean(1)
    mid = 0.5 * (pts + np.roll(pts, -1, axis=1)).reshape(-1, 2)
    pairs = cKDTree(mid).query_pairs(1e-6, output_type="ndarray")
    shared = np.zeros(len(mid), bool)
    shared[pairs.ravel()] = True
    edges = sorted({(min(i, j), max(i, j)) for i, j in (pairs // 14) if i != j})
    out = {"k": k, "M": M, "label": label, "pts": pts, "cen": cen, "anc": np.array(anc), "digits": np.array(digits), "anc_label": anc_label, "edges": edges,
           "boundary": ~shared.reshape(-1, 14).all(1)}
    _CACHE[(k, a, b)] = out
    return out


def _child_names(sp, node, name):
    """labels of the children as far as they can be read off the nodes themselves"""
    out = []
    for c in node.tiles:
        out.append(getattr(c, "label", None) or "?")
    return out


def rel_keys(p, c, idx):
    """the tiles `idx` seen from tile c: integer tuples (x, y in hundredths, rotation in units of 30 degrees)"""
    R = p["M"][c][:, :2]
    d = (p["cen"][idx] - p["cen"][c]) @ R
    rot = np.rint((np.degrees(np.arctan2(p["M"][idx, 1, 0], p["M"][idx, 0, 0])) - math.degrees(math.atan2(R[1, 0], R[0, 0]))) / 30).astype(int) % 12
    q = np.rint(d * 100).astype(int)
    return [(int(x), int(y), int(r)) for (x, y), r in zip(q, rot)]


def supertile_shapes(k=4):
    """for every height: the number of supertiles and the number of different arrangements of tiles among them (seen from their first tile)"""
    p = patch(k)
    out = {}
    for h in range(1, k + 1):
        groups = defaultdict(list)
        for i, a in enumerate(p["anc"][:, h - 1]):
            groups[int(a)].append(i)
        shapes = Counter()
        for g in groups.values():
            shapes[tuple(sorted(rel_keys(p, g[0], np.array(g))))] += 1
        out[h] = {"supertiles": len(groups), "arrangements": len(shapes), "sizes": sorted({len(g) for g in groups.values()})}
    return out


def entropy(counter):
    n = sum(counter.values())
    return -sum(v / n * math.log2(v / n) for v in counter.values())


def measure(k=5, radii=(100.0, 150.0, 220.0, 320.0, 470.0), margin=30.0):
    p = patch(k)
    n = len(p["cen"])
    tree = cKDTree(p["cen"])
    dist_b = cKDTree(p["cen"][p["boundary"]]).query(p["cen"])[0]
    size = [Counter(p["anc"][:, h].tolist()) for h in range(k)]
    out = []
    for r in radii:
        centres = np.where(dist_b > r + margin)[0]
        HP = Counter()
        HC = [Counter() for _ in range(k)]
        HPC = [Counter() for _ in range(k)]                   # joint (P, C_j): C_j is read off the hierarchy of the big patch, not off P
        pair = [Counter() for _ in range(k - 1)]              # (C_j, C_j+1) to test that C_j+1 is a function of C_j
        lost = np.zeros(k)
        ntiles = 0
        for c in centres:
            idx = np.array(sorted(tree.query_ball_point(p["cen"][c], r)))
            keys = rel_keys(p, c, idx)
            pk = hash(tuple(sorted(keys)))
            HP[pk] += 1
            ntiles += len(idx)
            prev = None
            for h in range(k):
                groups = defaultdict(list)
                for t, key in zip(idx, keys):
                    groups[p["anc"][t, h]].append(key)
                comp = [tuple(sorted(g)) for a, g in groups.items() if len(g) == size[h][a]]
                lost[h] += len(idx) - sum(len(g) for g in comp)
                ck = hash(tuple(sorted(comp)))
                HC[h][ck] += 1
                HPC[h][(pk, ck)] += 1
                if prev is not None:
                    pair[h - 1][(prev, ck)] += 1
                prev = ck
        hp = entropy(HP)
        row = {"radius": r, "positions": int(len(centres)), "tiles_per_disc": ntiles / len(centres), "patches": len(HP), "H_P_bits": hp, "levels": []}
        for h in range(k):
            joint = entropy(HPC[h])
            row["levels"].append({"j": h + 1, "share_of_tiles_lost": float(lost[h] / ntiles), "classes": len(HC[h]),
                                  "bits_lost": joint - entropy(HC[h]),                 # H(P | C_j)
                                  "bits_needed_from_outside": joint - hp,              # H(C_j | P)
                                  "patches_with_more_than_one_composition": len(HPC[h]) - len(HP)})
        row["C_next_is_function_of_C"] = [len(pair[h]) == len({a for a, _ in pair[h]}) for h in range(k - 1)]
        row["bits_the_next_composition_needs_from_the_dropped_collar"] = [entropy(pair[h]) - entropy(HC[h]) for h in range(k - 1)]      # H(C_j+1 | C_j)
        out.append(row)
    return out


# ---------------------------------------------------------------------------------------------
def test_patch_counts_and_adjacency():
    p = patch(3)
    assert len(p["cen"]) == 559 and p["anc"].shape == (559, 3)
    deg = Counter(np.array(p["edges"]).ravel().tolist())
    inner = [deg[i] for i in range(559) if not p["boundary"][i]]
    assert inner and min(inner) >= 3, min(inner)                      # an inner tile has at least three neighbours
    area = 0.5 * abs(np.sum(p["pts"][0][:, 0] * np.roll(p["pts"][0][:, 1], -1) - p["pts"][0][:, 1] * np.roll(p["pts"][0][:, 0], -1)))
    assert all(abs(0.5 * abs(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - q[:, 1] * np.roll(q[:, 0], -1))) - area) < 1e-6 for q in p["pts"])


def test_substitution_is_deterministic():
    """all supertiles of one height and one size are the same arrangement, so substituting adds no information"""
    s = supertile_shapes(4)
    for h, v in s.items():
        assert v["arrangements"] == len(v["sizes"]), (h, v)          # one arrangement with the Mystic and one without
    assert s[1]["sizes"] == [8, 9]


def test_composing_loses_and_is_monotone():
    rows = measure(4, radii=(40.0,), margin=30.0)
    r = rows[0]
    assert all(l["patches_with_more_than_one_composition"] == 0 for l in r["levels"]), r       # the complete supertiles of a disc are determined by the disc
    b = [l["bits_lost"] for l in r["levels"]]
    f = [l["share_of_tiles_lost"] for l in r["levels"]]
    assert b[0] > 0 and all(b[i] <= b[i + 1] + 1e-9 for i in range(len(b) - 1)), b
    assert all(f[i] <= f[i + 1] + 1e-12 for i in range(len(f) - 1)) and f[-1] == 1.0, f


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
    shapes = supertile_shapes(5)
    print("supertiles and their arrangements by height:", shapes)
    rows = measure(5)
    for r in rows:
        print(f"radius {r['radius']:.0f}: {r['positions']} positions, {r['tiles_per_disc']:.1f} tiles per disc, {r['patches']} patches, H(P) = {r['H_P_bits']:.2f} bits;"
              f" C_j+1 a function of C_j: {r['C_next_is_function_of_C']}, H(C_j+1 | C_j) = {[round(x, 4) for x in r['bits_the_next_composition_needs_from_the_dropped_collar']]}")
        for l in r["levels"]:
            print(f"    composed {l['j']} times: share of tiles lost {l['share_of_tiles_lost']:.3f}, classes {l['classes']}, bits lost {l['bits_lost']:.2f},"
                  f" bits needed from outside {l['bits_needed_from_outside']:.3f} ({l['patches_with_more_than_one_composition']} extra compositions)")
    json.dump({"inflation": LAMBDA, "shapes": {str(h): v for h, v in shapes.items()}, "discs": rows}, open(os.path.join(HERE, "results_collar.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
