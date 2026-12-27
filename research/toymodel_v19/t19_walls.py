#!/usr/bin/env python3
"""
toymodel_v19, stage S0: the walls of v18 as tests.  A baseline; no new physics.

v18 ended at four walls (PLAN.md Section 0).  Each is a statement with assumptions.  This module imports v18's code
and checks, today, the numbers that the later stages of v19 are compared with.

  W2  no kernel of delays is cold across a band           (v18 S28; assumes a positive kernel and a slow rule)
  W3  a field of finite speed heats the strip              (v18 S29; assumes delays put in pair by pair, least noise)
  W1  reduction, equivalence, bounded energy: not all three (v18 S20; assumes the field has no state)
  W4  a probe with two bands drains                        (v18 S19; assumes one particle, no filled vacuum)

W2 and W3 are recomputed here from v18's rate equations (seconds).  W1 and W4 need v18's trajectories and
generators (about 8 minutes); they are run with `--full`, which calls v18's own tests for those two modules.  Without
`--full` this module only checks that their result files are present.

Results (recomputed here; energies are steady, above the ground state, per diamond)
  1. (Numeric) The baseline of v18's rigid delay: 0.153 at d = 0.4; 1.284 with no delay.
  2. (Numeric) W2.  The least p over a band of ratio 10 at the best mean delay: sharp 0.281, ball 0.277, gauss 0.297,
     one relaxation time 0.407; the bound on the mean of Im phi is 0.804.  On the strip a spread is no colder:
     0.204 (ball) and 0.211 (gauss) against 0.152 (sharp).
  3. (Numeric) W3.  A delay that grows by 0.4 per site of distance: 1.126.  The local rule at the same step: 0.504.
  4. (Exact) Two bodies: <X> = sin(w ds) / (1 + 2 b^2 sin^2(w (dx - ds) / 2) / (a^2 - b^2)), from the rate formula.

Run:  python3 t19_walls.py    (`--tests-only` for the checks only; a few seconds; `--full` adds W1 and W4, 8 minutes)
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
V18 = os.path.join(HERE, "..", "toymodel_v18")
sys.path.insert(0, V18)
import t18_kernel as K      # noqa: E402
import t18_rates as R       # noqa: E402
import t18_retpair as RP    # noqa: E402


def report():
    out = {}
    out["rigid_delay"] = R.rate_energy(1.0, 1.0, 0.4)[0]
    out["no_delay"] = R.rate_energy(1.0, 1.0, 0.0)[0]
    out["band_10"] = [r for r in K.band_table((10,))][0]
    out["strip_kernels"] = {x["kernel"]: x["least_energy"] for x in K.strip_table()[0]}
    E, V, rate = RP.site_rates(0.1, RP.ramp(0.4, 0.4))
    out["ramp_0.4"] = RP.steady_energy(rate, V)[0]
    a = (0.1 / 4) * R.M[0] / 2
    rows = []
    for kk in np.geomspace(0.3, 6, 14):
        for d0 in np.arange(0.2, 0.9, 0.05):
            E, V, rate = RP.local_rates(0.1, RP.ramp(d0, 0.4), kk * a)
            rows.append(RP.steady_energy(rate, V)[0])
    out["local_0.4"] = min(rows)
    out["v18_files"] = {f: os.path.exists(os.path.join(V18, f)) for f in ("results_frames.json", "results_probef.json")}
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_baseline():
    assert abs(rep()["rigid_delay"] - 0.1535) < 5e-4 and abs(rep()["no_delay"] - 1.2835) < 5e-4


def test_w2_no_kernel_is_cold_across_a_band():
    b = rep()["band_10"]
    assert max(b[k] for k in K.KINDS) < 0.42 < b["bound"] and abs(b["exp"] - 0.407) < 2e-3 and abs(b["sharp"] - 0.281) < 2e-3
    s = rep()["strip_kernels"]
    assert s["sharp"] == min(s.values()) and abs(s["ball"] - 0.204) < 2e-3 and abs(s["gauss"] - 0.211) < 2e-3


def test_w3_a_finite_speed_heats_under_least_noise():
    assert abs(rep()["ramp_0.4"] - 1.126) < 2e-3 and abs(rep()["local_0.4"] - 0.504) < 2e-3
    for a, b, ds, dx in ((0.1, 0.05, 0.3, 1.1), (0.2, -0.15, 0.7, 0.2)):
        assert abs(RP.p_two(a, b, ds, dx) - RP.two_body_rates(a, b, ds, dx)) < 1e-12


def test_w1_w4_files():
    assert all(rep()["v18_files"].values()), rep()["v18_files"]


def full():
    """W1 and W4: v18's own tests for the trade-off (S20) and the falling probe (S19)."""
    for mod in ("t18_frames.py", "t18_probef.py"):
        p = subprocess.run([sys.executable, mod, "--tests-only"], cwd=V18, capture_output=True, text=True)
        tail = p.stdout.strip().splitlines()[-1] if p.stdout.strip() else p.stderr[-300:]
        print(mod, "exit", p.returncode, "|", tail, flush=True)
        assert p.returncode == 0, mod


def run_tests():
    tests = [test_baseline, test_w2_no_kernel_is_cold_across_a_band, test_w3_a_finite_speed_heats_under_least_noise, test_w1_w4_files]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    print({k: v for k, v in r.items() if k != "band_10"}, flush=True)
    run_tests()
    if "--full" in argv:
        full()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_walls.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
