#!/usr/bin/env python3
"""
toymodel_v18, stage S24: what sets the window of delays in which a late field cools the strip.

S23 found, at one strength (G = kappa / 2), that a late field cools the strip and restores its mode for delays near
0.4 / g and not for 0 or 1.6 / g.  Two readings: the window is set by the strip (its tunnelling g), or by the rule (its
own time, which grows as 1 / G).  Here the delays are filled in at G = kappa / 2, and the strength is lowered five times.

Uses t18_stripd.late_field unchanged (ring of 6 diamonds, g = kappa = 1, twin trajectories).

Results
  1. (Numeric) The window at G = kappa / 2, filled in (S23's delays marked *):
            delay d                       0*       0.2*     0.3      0.4*     0.5      0.6      0.8*     1.6*
            energy above ground / site    1.109    0.455    0.233    0.144    0.202    0.348    0.658    1.144
            frequency / width             -        8.9      16.0     22.1     10.9     5.7      2.1      -
     One minimum, at d = 0.4.
  2. (Numeric) The rule five times weaker, G = kappa / 10 (200 pairs of trajectories, burn-in 120):
            delay d                       0        0.4      1.6      3.2      6.4
            energy above ground / site    0.928    0.091    1.006    0.932    0.950
            largest response              0.040    0.802    0.018    0.097    0.107
            frequency / width             -        91       -        -        -
     The rule's own time is now 35, and delays of 1.6, 3.2 and 6.4 still do not cool.  The upper edge of the window
     did not move with the rule.  (The hot runs start in the ground state and have not reached the fully mixed
     value 1.27 after the burn-in.)
  3. (Numeric; corrected by S27: the steady energy is 0.154 for both rules, the weaker one warms more slowly)
     After these burn-ins a weaker rule gives a colder strip and a sharper mode at the same delay: 0.091 against 0.144 above the
     ground energy, frequency over width 91 against 22.
  4. (Numeric; added with S25) No second window.  One pair with a slow rule is cooled again a whole period later
     (S22 item 6: its lean goes as sin(2 Gamma d)), and the delays 1.6, 3.2, 6.4 of item 2 lie near half and whole
     periods of a flip (2 g d = 3.2, 6.4, 12.8), where one pair is not cooled either.  So the strip was run at
     2 g d = pi/2, 3 pi/2, 5 pi/2, same rule (single runs):
            delay d                       0.785    2.356    3.927
            energy above ground / site    0.571    0.944    0.844
            largest response              0.218    0.058    0.154
     At the pair's best delay the strip is half as hot as with no delay and six times hotter than at d = 0.4.  A
     period later it is 0.08 below the value with no delay: an echo at most, and from single runs.  The flips of
     the strip have a band of frequencies, not one, and only delays short against all of them cool.
  5. (Reading; corrects S22 and S23) The window is set by the strip, not by the rule.  The late field cools while the
     delay is short against the tunnelling: d g below about 0.7, the best near 0.4.  The first-order argument of S22
     replaces Z(t) by Z + d dZ/dt, which holds while the flip has turned little in the time d; a quarter of its
     period is pi / (4 g) = 0.79.  S22's one-pair runs showed the other limit, the rule's own time, at short delays.
     So the friction is lost when the delay exceeds either the rule's own time or about a quarter of the body's own
     period, whichever is shorter.  If the delay is a distance over a speed, bodies whose own motion is slow against
     the crossing time of their field are cooled, and fast ones are not.

Not done: the edge located more finely than between 0.6 and 0.8; a ring longer than 6; a derivation.

Run:  python3 t18_stripw.py    (`--tests-only` for the checks only; about 9 minutes; needs results_stripd.json)
"""
from __future__ import annotations

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_stripd as SD  # noqa: E402


def row(G, d, **kw):
    r = SD.late_field(G, d, **kw)[0]
    r["rule_time"] = 1.0 / (0.5 * G * SD.M[0])           # 1 / (kappa + g^2) for one diamond: C_00 = (G/4) M_0, kappa + g^2 = 2 C_00
    print("row", {k: (float("%.4g" % v) if isinstance(v, float) else v) for k, v in r.items()}, flush=True)
    return r


def report():
    out = {"strong": [row(0.5, d) for d in (0.3, 0.5, 0.6)],
           "weak": [row(0.1, d, ntraj=200, burn=120.0) for d in (0.0, 0.4, 1.6, 3.2, 6.4)],
           "weak_quarters": [row(0.1, k * math.pi / 4, ntraj=200, burn=120.0) for k in (1, 3, 5)]}
    with open(os.path.join(HERE, "results_stripd.json")) as f:
        out["strong_s23"] = json.load(f)["late_field"]
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_one_minimum_at_the_strong_rule():
    r = rep()
    e = {x["delay"]: x["energy_above_ground_per_site"] for x in r["strong"] + r["strong_s23"]}
    d = sorted(e)
    assert d == [0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.6]
    v = [e[k] for k in d]
    assert all(a > b for a, b in zip(v[:3], v[1:4])) and all(a < b for a, b in zip(v[3:-1], v[4:]))


def test_window_does_not_move_with_the_rule():
    w = {x["delay"]: x for x in rep()["weak"]}
    assert w[0.4]["energy_above_ground_per_site"] < 0.15 and w[0.4]["sharpness"] > 40 and w[0.4]["fit_residual"] < 0.01
    for d in (1.6, 3.2, 6.4):
        assert d < 0.25 * w[d]["rule_time"] and w[d]["energy_above_ground_per_site"] > 0.85
        assert w[d]["chi_max"] < 0.2 * w[0.4]["chi_max"]


def test_weaker_rule_is_colder_and_sharper():
    w = {x["delay"]: x for x in rep()["weak"]}
    s23 = {x["delay"]: x for x in rep()["strong_s23"]}
    assert w[0.4]["energy_above_ground_per_site"] < s23[0.4]["energy_above_ground_per_site"] and w[0.4]["sharpness"] > 2 * s23[0.4]["sharpness"]


def test_no_second_window():
    """S22: one pair is cooled again when the delay is a whole period later (2 g d = 5 pi / 2).  The strip is not."""
    e = [x["energy_above_ground_per_site"] for x in rep()["weak_quarters"]]
    best = [x for x in rep()["weak"] if x["delay"] == 0.4][0]["energy_above_ground_per_site"]
    assert e[0] > 3 * best and e[1] > 0.8 and e[2] > 0.7


def run_tests():
    tests = [test_one_minimum_at_the_strong_rule, test_window_does_not_move_with_the_rule, test_weaker_rule_is_colder_and_sharper,
             test_no_second_window]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_stripw.json"), "w") as f:
            json.dump(rep(), f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
