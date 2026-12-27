#!/usr/bin/env python3
"""
toymodel_v20, stage S5: the initial state as a Spectre tiling.  How many free bits does a tiling have?

The proposal (PLAN.md Section 0): the initial state forms into a perfect glass, a hat or Spectre tiling.  S3 and S4
showed that fixing events are limited by the supply of free bits.  So the first question about a tiling as the
initial state is a count: how many bits are free in it.

Definitions.  The nine tiles of the Spectre substitution (Gamma, Delta, Theta, Lambda, Xi, Pi, Sigma, Phi, Psi) and
its table (spectre_patch.py: which tile fills each of the 8 slots of a supertile; Gamma has 7).  A tiling of the
hull, seen from one of its tiles, is given by that tile's address: its slot in its supertile, that supertile's slot
in the next, and so on.  The first k steps fix the level-k supertile around the tile, and so every tile in it.
"Bits" is the entropy of the first k steps for a tile taken at random.

Results
  1. (Exact numerics) The substitution multiplies the number of tiles by 4 + sqrt(15) = 7.873 per level.  Tile
     frequencies: Gamma, Delta, Sigma 0.127 each; Phi 0.222; Psi 0.175; Xi, Pi 0.095 each; Theta, Lambda 0.016 each.
  2. (Exact numerics) The bits that fix the level-k supertile around a tile, and the tiles it fixes:
            level k          1        2        3        4        5        6
            tiles (mean)     7.9      62.1     489      3849     30304    238580
            bits                     5.87     8.85     11.82    14.80    17.78    20.75
            bits - log2(tiles)   2.890    2.890    2.890    2.890    2.890    2.890
     The bits are the logarithm of the number of tiles plus a constant, 2.89 (which of the nine types the supertile is).  All the information in a
     Spectre tiling is where you are in it.  Every Spectre tiling looks the same around a suitable tile; nothing
     else is free.  (The 12 orientations and the mirror image add log2 24 = 4.6 bits, once.)
  3. (Exact) So a region of n tiles of a perfect tiling has log2 n free bits, against n log2 9 = 3.17 n for nine
     tile types with no rule.  Not an area law (bits ~ sqrt(n)) and not a volume law: a logarithm.  If n tiles are
     looked at one by one, at most log2 n of the n events can fix anything; the rest are already known.  At level
     4 that is 14.8 bits for 3849 tiles, where an area law would give of order 62 and nine free types 12200.
  4. (Reading) By S3 and S4 (E3) this is a classical world of facts: a perfect tiling as the initial state is a
     state with almost nothing left to fix.  That fits the proposal's end ("a perfect glass"), and not a beginning
     from which events keep lowering the entropy: the tiling is where the supply has run out.  The budget of free
     bits has to sit in what is not yet tiling: 3.17 bits a tile for forming the tiling from tiles with no rule,
     or the local flips that a tiling allows (the pair qubits of v6 to v18, one bit for each flippable pair), which
     are a volume of bits and not a boundary of them.  The area law that S6 and S7 need is in neither.

Not done: the count of flippable pairs per tile; a rule of events that forms the tiling from disorder and its
rate; the hat; a constraint that would tie the bulk's bits to a boundary (the gauged register of v18 is the place
to look).

Run:  python3 t20_tiling.py    (`--tests-only` for the checks only; a second)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from spectre_patch import SUBSTITUTIONS, TILE_NAMES     # noqa: E402


def matrix():
    """M[P, c] = number of tiles of type c in a supertile of type P."""
    M = np.zeros((9, 9))
    for P, kids in SUBSTITUTIONS.items():
        for c in kids:
            if c is not None:
                M[TILE_NAMES.index(P), TILE_NAMES.index(c)] += 1
    return M


def frequencies(M):
    w, v = np.linalg.eig(M.T)
    i = int(np.argmax(w.real))
    f = np.abs(v[:, i].real)
    return float(w[i].real), f / f.sum()


def levels(kmax=6):
    M = matrix()
    lam, f = frequencies(M)
    out, Nk = [], np.eye(9)
    for k in range(1, kmax + 1):
        Nk = M @ Nk                                               # Nk[P, c]: tiles of type c in a level-k supertile P
        n = Nk.sum(axis=1)                                        # tiles in a level-k supertile of type P
        prob = f / lam ** k                                       # each tile of a supertile of type P, for a random tile
        assert abs(float(np.sum(n * prob)) - 1) < 1e-9
        bits = float(-np.sum(n * prob * np.log2(prob)))
        tiles = float(np.sum(n * prob * n))                       # the mean size of the supertile a random tile is in
        out.append({"k": k, "tiles": tiles, "bits": bits, "log2_tiles": float(np.sum(n * prob * np.log2(n)))})
    return lam, f, out


def report():
    lam, f, lv = levels()
    out = {"lambda": lam, "frequencies": {t: float(x) for t, x in zip(TILE_NAMES, f)}, "levels": lv,
           "children": {t: sum(c is not None for c in SUBSTITUTIONS[t]) for t in TILE_NAMES}}
    print("lambda", lam, 4 + math.sqrt(15))
    print("frequencies", {t: round(float(x), 4) for t, x in zip(TILE_NAMES, f)})
    for r in lv:
        print({k: float("%.5g" % v) for k, v in r.items()}, "diff", round(r["bits"] - r["log2_tiles"], 4))
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_inflation_factor():
    assert abs(rep()["lambda"] - (4 + math.sqrt(15))) < 1e-9
    assert rep()["children"]["Gamma"] == 7 and all(v == 8 for t, v in rep()["children"].items() if t != "Gamma")
    assert abs(sum(rep()["frequencies"].values()) - 1) < 1e-12


def test_bits_are_the_logarithm_of_the_tiles():
    for r in rep()["levels"]:
        assert abs(r["bits"] - r["log2_tiles"]) < 3.5, r          # H(type) at most log2 9
        assert abs(r["bits"] - r["k"] * math.log2(rep()["lambda"])) < 3.5
    d = [r["bits"] - r["k"] * math.log2(rep()["lambda"]) for r in rep()["levels"]]
    assert abs(d[-1] - d[-2]) < 1e-3                              # the difference settles: bits = k log2(lambda) + const
    c = [r["bits"] - r["log2_tiles"] for r in rep()["levels"]]
    assert max(c) - min(c) < 1e-3 and 2.8 < c[0] < 3.0


def test_almost_nothing_is_free():
    r = rep()["levels"][3]
    assert r["bits"] < 0.01 * r["tiles"] and r["bits"] < 0.25 * r["tiles"] ** 0.5         # below a volume law and below an area law
    assert math.log2(9) * r["tiles"] > 500 * r["bits"]


def run_tests():
    tests = [test_inflation_factor, test_bits_are_the_logarithm_of_the_tiles, test_almost_nothing_is_free]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_tiling.json"), "w") as f_:
            json.dump(r, f_, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
