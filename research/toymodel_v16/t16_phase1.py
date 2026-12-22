#!/usr/bin/env python3
"""PLAN_3PLUS1 Phase 1: the coupling space (k2s, k2t, delta) of the causal histories, with the prism coupling delta (README S20).

Each point is one run of `causal` (po = 5: all updates, cluster slides included) at T, N4 with k4 tuned during thermalization; optional starting
couplings for the two-start test (CAUSAL_DELTA0 for the first half of thermalization).  Per point it records the observables that S15 to S20
showed are needed before any profile is read: largest-slice share and its histogram, whether the largest slice moves, fraction of equal
neighbouring slices, neighbour correlation, the centred profile, sorted slice volumes, move fraction, mean |dS| of shifts, the spectral dimension.

  python3 t16_phase1.py run DIR T N4 k2s POINTS [--jobs 1] [--therm 3000] [--meas 3000] [--seed 7]
        POINTS: comma-separated k2t:delta or k2t:delta:delta0 (delta0 = starting delta for the first half of thermalization)
  python3 t16_phase1.py analyse DIR [--out FILE]
"""
import argparse, json, os, statistics as st, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "causal")
sys.path.insert(0, HERE)


def fname(T, N4, k2s, k2t, d, d0, seed):
    return "c_T%d_N%d_s%g_t%g_d%g%s_seed%d.txt" % (T, N4, k2s, k2t, d, "" if d0 is None else "_from%g" % d0, seed)


def run_point(DIR, T, N4, k2s, k2t, d, d0, therm, meas, seed):
    env = dict(os.environ, CAUSAL_DELTA=str(d))
    if d0 is not None: env["CAUSAL_DELTA0"] = str(d0)
    out = os.path.join(DIR, fname(T, N4, k2s, k2t, d, d0, seed))
    with open(out + ".part", "w") as f:
        subprocess.run([BIN, str(T), str(N4), str(k2s), str(k2t), "-", str(4.0 / N4), str(therm), str(meas), "20", "5", "120", str(seed), "0", "5"],
                       stdout=f, env=env, check=True)
    os.replace(out + ".part", out)
    return out


def indicators(path):
    L = open(path).read().splitlines()
    P = [list(map(int, l.split()[1:])) for l in L if l.startswith("P ")]
    M = [l.split() for l in L if l.startswith("M ")]
    T = len(P[0]); n = len(P); h = n // 2
    share = [max(p) / sum(p) for p in P]
    pos = [p.index(max(p)) for p in P]
    def corr(p):
        m = st.mean(p); v = sum((x - m) ** 2 for x in p)
        return sum((p[t] - m) * (p[(t + 1) % T] - m) for t in range(T)) / v if v else 0.0
    # centred profile: rotate so the largest slice sits in the middle, then average
    cen = [st.mean(p[(t + p.index(max(p)) - T // 2) % T] for p in P) for t in range(T)]
    hist = [0] * 10
    for s in share: hist[min(9, int(s * 10))] += 1
    S = {int(l.split()[1]): float(l.split()[2]) for l in L if l.startswith("S ")}
    import math
    def ds(a, b):
        xs = [s for s in S if a <= s <= b and S[s] > 0]
        if len(xs) < 3: return None
        lx = [math.log(s) for s in xs]; ly = [math.log(S[s]) for s in xs]; mx = st.mean(lx); my = st.mean(ly)
        return -2 * sum((x - mx) * (y - my) for x, y in zip(lx, ly)) / sum((x - mx) ** 2 for x in lx)
    H = [l.split() for l in L if l.startswith("H ")]
    return dict(samples=n, k4=float(next(l.split()[1] for l in L if l.startswith("K "))),
                largest_share=st.mean(share), largest_share_halves=[st.mean(share[:h]), st.mean(share[h:])], largest_share_hist=hist,
                largest_moves=sum(1 for a, b in zip(pos, pos[1:]) if a != b) / max(1, n - 1),
                equal_neighbours=st.mean(sum(1 for t in range(T) if p[t] == p[(t + 1) % T]) / T for p in P),
                neighbour_correlation=st.mean(corr(p) for p in P), moves_fraction=st.mean(float(m[2]) / float(m[1]) for m in M),
                N4=st.mean(float(m[1]) for m in M), centred_profile=[round(x, 1) for x in cen],
                sorted_volumes=[round(st.mean(sorted(p, reverse=True)[i] for p in P)) for i in range(T)],
                shift_mean_abs_dS=float(H[0][2]) if H else None,
                d_s={"5-15": ds(5, 15), "15-40": ds(15, 40), "40-120": ds(40, 120)})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd"); ap.add_argument("dir"); ap.add_argument("rest", nargs="*")
    ap.add_argument("--jobs", type=int, default=1); ap.add_argument("--therm", type=int, default=3000); ap.add_argument("--meas", type=int, default=3000)
    ap.add_argument("--seed", type=int, default=7); ap.add_argument("--out", default="")
    a = ap.parse_args()
    if a.cmd == "run":
        T, N4, k2s, pts = int(a.rest[0]), int(a.rest[1]), float(a.rest[2]), a.rest[3]
        os.makedirs(a.dir, exist_ok=True)
        jobs = []
        for p in pts.split(","):
            x = [float(v) for v in p.split(":")]
            jobs.append((x[0], x[1], x[2] if len(x) > 2 else None))
        with ThreadPoolExecutor(a.jobs) as ex:
            for out in ex.map(lambda j: run_point(a.dir, T, N4, k2s, j[0], j[1], j[2], a.therm, a.meas, a.seed), jobs):
                print("done", os.path.basename(out), flush=True)
    elif a.cmd == "analyse":
        res = {}
        for f in sorted(os.listdir(a.dir)):
            if f.endswith(".txt"):
                res[f[:-4]] = indicators(os.path.join(a.dir, f))
        for k, i in res.items():
            print("%-40s k4 %6.2f share %.3f (%.3f/%.3f) moves-of-largest %.2f equal %.2f corr %+.2f moves %.3f |dS| %s d_s %s top %s" % (
                k, i["k4"], i["largest_share"], *i["largest_share_halves"], i["largest_moves"], i["equal_neighbours"], i["neighbour_correlation"],
                i["moves_fraction"], "%.2f" % i["shift_mean_abs_dS"] if i["shift_mean_abs_dS"] is not None else "-",
                {k2: (round(v, 2) if v else None) for k2, v in i["d_s"].items()}, i["sorted_volumes"][:4]))
        if a.out:
            json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
