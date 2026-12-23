"""S29: parallel tempering in delta for thin 3+1 histories (`causal.c` in server mode, CAUSAL_THIN=1, po = 5).

The profile of thin histories freezes at delta = 0 and mixes at delta <= -5 (S27, S28).  Replicas at a ladder of delta
exchange couplings; the delta-dependent part of the action is delta * NS + k4 * N4 with NS = sum_t N_t, so the exchange
of the replicas i, j holding neighbouring couplings c, c+1 is accepted with probability

    min(1, exp(-[(delta_{c+1} - delta_c)(NS_i - NS_j) + (k4_{c+1} - k4_c)(N4_i - N4_j)])).

Warm-up tunes each coupling's k4 (swaps on), then k4 is fixed.  Output per coupling: the profile statistics of
t16_thin3.profile (f1, width, memory, neighbour correlation); and swap acceptances, round trips, the path of every replica.

  python3 t16_thin3_pt.py --T 20 --N4 2000 --ladder 0,-0.25,... --warm 300 --blocks 3000 --sweeps 5 --every 4 --out NAME.json
  python3 t16_thin3_pt.py --test
"""
import argparse, cmath, json, math, os, random, subprocess, sys

import t16_causal_pt as pt
import t16_thin3 as th


def run(T, N4, k2s, k2t, ladder, eps, warm, blocks, sweeps, every, seed, check=False, log=sys.stdout, k4init=None):
    os.environ["CAUSAL_THIN"] = "1"
    R = len(ladder); rng = random.Random(seed); k4 = list(k4init) if k4init else [5.7 - 0.8 * d for d in ladder]
    reps = [pt.Replica(T, N4, k2s, k2t, k4[c], eps, seed * 1000 + c, po=5) for c in range(R)]
    at = list(range(R)); last_end = [None] * R; last_end[at[0]] = 0; last_end[at[-1]] = 1
    trips = [0] * R; tries = [0] * (R - 1); acc = [0] * (R - 1); path = []; meas = {c: [] for c in range(R)}; who = {c: [] for c in range(R)}; AN = [None] * R
    for b in range(warm + blocks):
        for c in range(R): reps[at[c]].send("S %d %.6f %.6f %.6f %.6f" % (sweeps, k2t, k4[c], eps, ladder[c]))
        for c in range(R):
            r = reps[at[c]].read(); AN[at[c]] = (int(r[4]), int(r[2]))        # NS, N4
        if b < warm:
            for c in range(R): k4[c] += max(-0.5, min(0.5, eps * (AN[at[c]][1] - N4)))
        for c in range(b % 2, R - 1, 2):
            i, j = at[c], at[c + 1]
            d = (ladder[c + 1] - ladder[c]) * (AN[i][0] - AN[j][0]) + (k4[c + 1] - k4[c]) * (AN[i][1] - AN[j][1])
            if b >= warm: tries[c] += 1
            if d <= 0 or rng.random() < math.exp(-d):
                at[c], at[c + 1] = j, i
                if b >= warm: acc[c] += 1
        for end, c in ((0, 0), (1, R - 1)):
            rp = at[c]
            if last_end[rp] is not None and last_end[rp] != end and end == 0 and b >= warm: trips[rp] += 1
            last_end[rp] = end
        pos = [0] * R
        for c in range(R): pos[at[c]] = c
        path.append(pos)
        if b >= warm and (b - warm) % every == 0:
            for c in range(R): reps[at[c]].send("P")
            for c in range(R):
                meas[c].append(list(map(int, reps[at[c]].read()[1:]))); reps[at[c]].read(); who[c].append(at[c])
        if (b + 1) % 100 == 0:
            print("block %d: swap acc %s  trips %d" % (b + 1, " ".join("%.2f" % (acc[c] / tries[c]) if tries[c] else "-" for c in range(R - 1)), sum(trips)), file=log, flush=True)
    if check:
        for rp in reps:
            rp.send("C"); assert rp.read() == ["C", "ok"]
    for rp in reps: rp.close()
    per = {}
    for c in range(R):
        if not meas[c]: continue
        r = th.profile(meas[c]); r.pop("corr")
        # per measurement: f1 (concentration) and the smallest slice, for the histograms that tell two states apart
        r["f1_series"] = [round(abs(sum(n * cmath.exp(2j * math.pi * t / T) for t, n in enumerate(p))) / sum(p), 3) for p in meas[c]]
        r["min_series"] = [min(p) for p in meas[c]]; r["replica_series"] = who[c]
        r["replica_changes"] = sum(1 for x, y in zip(who[c], who[c][1:]) if x != y) / max(1, len(who[c]) - 1)
        per["%g" % ladder[c]] = r
    return dict(T=T, N4=N4, k2s=k2s, k2t=k2t, ladder=ladder, eps=eps, warm=warm, blocks=blocks, sweeps_per_block=sweeps, every=every, seed=seed, k4=k4,
                swap_acceptance=[acc[c] / tries[c] if tries[c] else None for c in range(R - 1)], round_trips=trips, path=path[::10], per_coupling=per)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--T", type=int, default=20); ap.add_argument("--N4", type=int, default=2000); ap.add_argument("--k2s", type=float, default=1.0)
    ap.add_argument("--k2t", type=float, default=0.5); ap.add_argument("--ladder", default="0,-1,-2,-3"); ap.add_argument("--eps", type=float, default=0.002)
    ap.add_argument("--warm", type=int, default=300); ap.add_argument("--blocks", type=int, default=3000); ap.add_argument("--sweeps", type=int, default=5)
    ap.add_argument("--every", type=int, default=4); ap.add_argument("--seed", type=int, default=1); ap.add_argument("--out", default=""); ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    if not os.environ.get("THIN3_PT_NOBUILD"): subprocess.run(["cc", "-O3", "-march=native", "-o", pt.BIN, os.path.join(pt.HERE, "causal.c"), "-lm"], check=True)
    if a.test:
        r = run(6, 600, 1.0, 0.5, [0.0, -1.0, -2.0, -3.0], 0.002, 20, 40, 2, 5, 1, check=True)
        assert all(sorted(p) == list(range(4)) for p in r["path"])
        print("delta tempering test: 4 thin replicas, 60 blocks, every replica consistent after the run, swaps %s" % [round(x, 2) for x in r["swap_acceptance"]])
        return
    ladder = [float(x) for x in a.ladder.split(",")]
    r = run(a.T, a.N4, a.k2s, a.k2t, ladder, a.eps, a.warm, a.blocks, a.sweeps, a.every, a.seed)
    if a.out: json.dump(r, open(a.out, "w"))
    print("swap acceptance", [round(x, 2) for x in r["swap_acceptance"]], "round trips", sum(r["round_trips"]))
    for d in ladder:
        s = r["per_coupling"]["%g" % d]
        print("delta %5.2f  f1 %.3f (%.3f/%.3f)  width %.2f (flat %.2f)  min %.0f max %.0f  nbr %+.2f  memory %s" % (
            d, s["f1"], *s["f1_halves"], s["width"], s["flat_width"], s["min_slice"], s["max_slice"], s["neighbour_correlation"], s["memory"]))


if __name__ == "__main__":
    main()
