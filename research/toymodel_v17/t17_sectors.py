"""t17_sectors.py - do the start sectors of README S11 merge?  (README S13; 'Next' item 1)

S11 found, on one seed and 10 000 sweeps, that slices started as staircase or block spheres keep the distances of
a round sphere while slices grown from the 8-cube start are 14 to 17% longer.  This script repeats the three
starts (a) on more seeds at the same length and (b) on runs eight times longer, measured over their last 8000
sweeps only, and compares the mean distance between the cubes of a slice at fixed slice size.

It uses the patched engine of t17_start.py (loader, move-type print, rejection counters) unchanged.

  python3 t17_sectors.py run [short|long]   short: seeds 11, 12 at 2000 + 8000 sweeps;  long: seed 7 at 72 000 + 8000
  python3 t17_sectors.py table              reads work/sector_*.txt, prints the table, writes results_sectors.json
  python3 t17_sectors.py --tests            checks of the interpolation
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t17_start as S
import t17_staircase as TS

HERE, WORK = S.HERE, S.WORK
ROUND = [(196, 4.58), (281, 5.22)]        # round three-sphere of v16 S36 (README S11): cubes, mean distance
SIZES = (170, 200, 230)                   # slice sizes at which the starts are compared


def interp(points, n):
    """Mean distance at size n, linear in ln n between the two measured sizes that bracket n (None outside)."""
    import math
    pts = sorted(points)
    for (a, ra), (b, rb) in zip(pts, pts[1:]):
        if a <= n <= b:
            w = (math.log(n) - math.log(a)) / (math.log(b) - math.log(a)) if b > a else 0.0
            return ra + w * (rb - ra)
    return None


def round_r(n):
    """Round-sphere reference: r proportional to n^(1/3) through the measured point nearest in size (the two differ by 0.5%)."""
    a, ra = min(ROUND, key=lambda p: abs(p[0] - n))
    return ra * (n / a) ** (1.0 / 3.0)


def jobs(kind):
    s3, n3 = S.write_start("stair3", TS.pile(3))
    b3, nb = S.write_start("block3", S.block(3))
    starts = [("stair3", s3, 8 * n3), ("block3", b3, 8 * nb), ("min", None, 8 * n3)]
    if kind == "short":
        return [(f"{name}_s{seed}_t2000", st, N4, 2000, seed) for seed in (11, 12) for name, st, N4 in starts]
    return [(f"{name}_s7_t72000", st, N4, 72000, 7) for name, st, N4 in starts]


def run(kind):
    S.build()
    todo = jobs(kind)
    procs = []
    for name, start, N4, therm, seed in todo:
        env = dict(os.environ, **S.ENV)
        if start:
            env["CAUSAL_START"] = start
        out = open(os.path.join(WORK, f"sector_{name}.txt"), "w")
        args = S.ARGS.format(T=8, N4=N4, therm=therm, meas=8000, every=200, seed=seed).split()
        import subprocess
        procs.append(subprocess.Popen([os.path.join(WORK, "causal_start")] + args, stdout=out, stderr=subprocess.DEVNULL, env=env))
        if len(procs) == 2:
            for p in procs:
                p.wait()
            procs = []
    for p in procs:
        p.wait()


def table():
    rows = []
    files = [f for f in sorted(os.listdir(WORK)) if f.startswith("sector_") and f.endswith(".txt")]
    files += [f for f in ("start_run_stair3.txt", "start_run_block3.txt", "start_run_min.txt") if os.path.exists(os.path.join(WORK, f))]
    for f in files:
        if not any(l.startswith("P ") for l in open(os.path.join(WORK, f))):      # a run that has not reached its measurements
            continue
        r = S.parse(os.path.join(WORK, f))
        if not r["Z"]:
            continue
        if f.startswith("sector_"):
            start, seed, therm = f[len("sector_"):-4].split("_")
            seed, therm = int(seed[1:]), int(therm[1:])
        else:
            start, seed, therm = f[len("start_run_"):-4], 7, 2000
        pts = [(z["N"], z["r"]) for z in r["Z"] if z["count"] >= 20]
        ratio = {n: (interp(pts, n) / round_r(n) if interp(pts, n) else None) for n in SIZES}
        tot = sum(r["moves"])
        rows.append(dict(start=start, seed=seed, sweeps_before=therm, k4=r["k4"], points=[(round(n, 1), round(x, 3)) for n, x in pts],
                         ratio_to_round={n: (round(v, 3) if v else None) for n, v in ratio.items()},
                         share_17=(r["moves"][0] + r["moves"][6]) / tot, share_26=(r["moves"][1] + r["moves"][5]) / tot,
                         share_35=(r["moves"][2] + r["moves"][4]) / tot, share_4=r["moves"][3] / tot, moves=tot,
                         last_profile=r["profiles_last"]))
    if not any(x["seed"] == 7 and x["sweeps_before"] == 2000 for x in rows):         # the three runs of S11, from their results file
        old = json.load(open(os.path.join(HERE, "results_start.json")))["runs"]
        for start, r in old.items():
            pts = [(z["N"], z["r"]) for z in r["Z"] if z["count"] >= 20]
            tot = sum(r["moves"])
            rows.append(dict(start=start, seed=7, sweeps_before=2000, k4=r["k4"], points=[(round(n, 1), round(x, 3)) for n, x in pts],
                             ratio_to_round={n: (round(interp(pts, n) / round_r(n), 3) if interp(pts, n) else None) for n in SIZES},
                             share_17=(r["moves"][0] + r["moves"][6]) / tot, share_26=(r["moves"][1] + r["moves"][5]) / tot,
                             share_35=(r["moves"][2] + r["moves"][4]) / tot, share_4=r["moves"][3] / tot, moves=tot,
                             last_profile=r["profiles_last"], source="results_start.json"))
    rows.sort(key=lambda x: (x["sweeps_before"], x["start"], x["seed"]))
    print("start   seed  sweeps before  k4      r / round at " + ", ".join(map(str, SIZES)) + "    types 1,7  2,6   3,5   4")
    for x in rows:
        rr = "  ".join("  -  " if x["ratio_to_round"][n] is None else f"{x['ratio_to_round'][n]:.3f}" for n in SIZES)
        print(f"{x['start']:7s} {x['seed']:3d}  {x['sweeps_before']:6d}       {x['k4']:.3f}   {rr}           "
              f"{100 * x['share_17']:.1f}%  {100 * x['share_26']:.1f}%  {100 * x['share_35']:.2f}%  {100 * x['share_4']:.2f}%")
    json.dump(dict(args=S.ARGS, env=S.ENV, round=ROUND, sizes=SIZES, runs=rows), open(os.path.join(HERE, "results_sectors.json"), "w"), indent=1)
    return rows


def tests():
    assert abs(interp([(100, 4.0), (200, 5.0)], 100) - 4.0) < 1e-12 and abs(interp([(100, 4.0), (200, 5.0)], 200) - 5.0) < 1e-12
    assert interp([(100, 4.0), (200, 5.0)], 250) is None and 4.0 < interp([(100, 4.0), (200, 5.0)], 150) < 5.0
    assert abs(round_r(196) - 4.58) < 1e-12 and abs(round_r(281) - 5.22) < 1e-12
    assert abs(round_r(232) / round_r(196) - (232 / 196) ** (1 / 3)) < 1e-12
    print("t17_sectors tests passed")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--tests":
        tests()
    elif a and a[0] == "run":
        run(a[1] if len(a) > 1 else "short")
        table()
    else:
        table()
