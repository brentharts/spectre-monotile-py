#!/usr/bin/env python3
"""toymodel_v16 S18: parallel tempering in k2t for the causal histories of `causal.c` (po = 3 updates).

Each replica is a `causal` process in server mode (CAUSAL_SERVE): it runs blocks of sweeps at the couplings it is given and reports
A = sum_t (V_t + 2 N_t) and N4.  The coupling-dependent part of the action is -k2t A + k4 N4 (k2s, eps, N4bar common), so exchanging the
couplings of the replicas X_i, X_j at neighbouring couplings c_i, c_j is accepted with probability

    min(1, exp(-[(k2t_j - k2t_i)(A_j - A_i) + (k4_j - k4_i)(N4_i - N4_j)])).

Stages: warm-up (each coupling's k4 tuned on whatever replica holds it, swaps already on), then measurement with k4 fixed.  Diagnostics: swap
acceptance per pair, the coupling index of every replica after every block, round trips between the two ends of the ladder, and the flow
f(c) = fraction of replicas at coupling c whose last visited end was the lower one.  Measurements: the slice volumes of the replica holding each
coupling, every `every` blocks.

  python3 t16_causal_pt.py --T 20 --N4 5000 --ladder 0,0.1,...  --warm 200 --blocks 1000 --sweeps 2 --every 5 --out NAME.json
  python3 t16_causal_pt.py --test     a short checked run: consistency checks on every replica after the run, swap bookkeeping
"""
import argparse, json, math, os, random, statistics as st, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "causal")


class Replica:
    def __init__(self, T, N4, k2s, k2t, k4, eps, seed, nsrc=0, po=3):
        env = dict(os.environ, CAUSAL_SERVE="1")
        self.p = subprocess.Popen([BIN, str(T), str(N4), str(k2s), str(k2t), str(k4), str(eps), "0", "0", "1", str(nsrc), "0", str(seed), "0", str(po)],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env, bufsize=1)

    def send(self, line):
        self.p.stdin.write(line + "\n"); self.p.stdin.flush()

    def read(self):
        return self.p.stdout.readline().split()

    def close(self):
        self.send("Q"); out = self.p.stdout.read(); self.p.wait()
        return {l.split()[1]: (int(l.split()[2]), int(l.split()[3])) for l in out.splitlines() if l.startswith("A ")}


def profile_stats(P):
    n = len(P[0]); m = st.mean(sum(p) for p in P) / n
    def corr(p):
        x = [p[t] for t in range(n)]; y = [p[(t + 1) % n] for t in range(n)]; mx = st.mean(x)
        vx = sum((a - mx) ** 2 for a in x)
        return sum((a - mx) * (b - mx) for a, b in zip(x, y)) / vx if vx else 0.0
    srt = [sorted(p, reverse=True) for p in P]
    return dict(samples=len(P), largest_share=st.mean(max(p) / sum(p) for p in P),
                largest_share_samples=[round(max(p) / sum(p), 4) for p in P],
                big_slices=st.mean(sum(1 for x in p if x > 1.5 * m) for p in P), minimal_slices=st.mean(p.count(8) for p in P),
                equal_neighbours=st.mean(sum(1 for t in range(n) if p[t] == p[(t + 1) % n]) / n for p in P),
                neighbour_correlation=st.mean(corr(p) for p in P), sorted_volumes=[round(st.mean(s[i] for s in srt)) for i in range(n)])


def run(T, N4, k2s, ladder, eps, warm, blocks, sweeps, every, seed, k4init, check=False, log=sys.stdout):
    R = len(ladder); rng = random.Random(seed)
    k4 = list(k4init) if k4init else [6.5] * R
    reps = [Replica(T, N4, k2s, ladder[c], k4[c], eps, seed * 1000 + c) for c in range(R)]
    at = list(range(R))                       # at[c] = replica holding coupling c
    last_end = [None] * R                     # per replica: 0 (lower end) or 1 (upper end) last visited
    last_end[at[0]] = 0; last_end[at[-1]] = 1
    trips = [0] * R; tries = [0] * (R - 1); acc = [0] * (R - 1)
    flow_up = [0] * R; flow_n = [0] * R
    path = []                                 # coupling index of every replica, after every block
    meas = {c: [] for c in range(R)}
    AN = [None] * R
    for b in range(warm + blocks):
        for c in range(R):
            reps[at[c]].send("S %d %.6f %.6f" % (sweeps, ladder[c], k4[c]))
        for c in range(R):
            r = reps[at[c]].read(); AN[at[c]] = (float(r[1]), int(r[2]), int(r[3]))
        if b < warm:                          # tune each coupling's k4 on the replica holding it
            for c in range(R):
                dk = 0.5 * 2 * eps * (AN[at[c]][1] - N4)
                k4[c] += max(-0.5, min(0.5, dk))
        for c in range(b % 2, R - 1, 2):      # swaps, alternating even / odd pairs
            i, j = at[c], at[c + 1]
            d = (ladder[c + 1] - ladder[c]) * (AN[j][0] - AN[i][0]) + (k4[c + 1] - k4[c]) * (AN[i][1] - AN[j][1])
            if b >= warm: tries[c] += 1
            if d <= 0 or rng.random() < math.exp(-d):
                at[c], at[c + 1] = j, i
                if b >= warm: acc[c] += 1
        for end, c in ((0, 0), (1, R - 1)):
            rp = at[c]
            if last_end[rp] is not None and last_end[rp] != end and end == 0 and b >= warm:
                trips[rp] += 1                # a round trip is completed on returning to the lower end
            last_end[rp] = end
        pos = [0] * R
        for c in range(R): pos[at[c]] = c
        path.append(pos)
        if b >= warm:
            for c in range(R):
                if last_end[at[c]] is not None:
                    flow_n[c] += 1; flow_up[c] += last_end[at[c]] == 0
            if (b - warm) % every == 0:
                for c in range(R):
                    reps[at[c]].send("P")
                for c in range(R):
                    meas[c].append(list(map(int, reps[at[c]].read()[1:]))); reps[at[c]].read()
        if (b + 1) % 50 == 0:
            print("block %d: k4 %s  swap acc %s  trips %d" % (b + 1, " ".join("%.2f" % x for x in k4),
                  " ".join("%.2f" % (acc[c] / tries[c]) if tries[c] else "-" for c in range(R - 1)), sum(trips)), file=log, flush=True)
    if check:
        for rp in reps:
            rp.send("C"); assert rp.read() == ["C", "ok"]
    accs = [rp.close() for rp in reps]
    return dict(T=T, N4=N4, k2s=k2s, ladder=ladder, eps=eps, warm=warm, blocks=blocks, sweeps_per_block=sweeps, every=every, seed=seed,
                k4=k4, swap_acceptance=[acc[c] / tries[c] if tries[c] else None for c in range(R - 1)], round_trips=trips,
                flow_lower=[flow_up[c] / flow_n[c] if flow_n[c] else None for c in range(R)],
                path=path, per_coupling={str(ladder[c]): profile_stats(meas[c]) for c in range(R) if meas[c]},
                update_acceptance={k: [sum(a[k][0] for a in accs), sum(a[k][1] for a in accs)] for k in accs[0]})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--T", type=int, default=20); ap.add_argument("--N4", type=int, default=5000)
    ap.add_argument("--k2s", type=float, default=1.0); ap.add_argument("--ladder", default="0,0.25,0.5,0.75,1")
    ap.add_argument("--eps", type=float, default=0.0004); ap.add_argument("--warm", type=int, default=200)
    ap.add_argument("--blocks", type=int, default=1000); ap.add_argument("--sweeps", type=int, default=2)
    ap.add_argument("--every", type=int, default=5); ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--k4", default=""); ap.add_argument("--out", default="")
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    subprocess.run(["cc", "-O3", "-march=native", "-o", BIN, os.path.join(HERE, "causal.c"), "-lm"], check=True)
    if a.test:
        r = run(8, 1000, 1.0, [0.0, 0.5, 1.0, 2.0], 0.002, 20, 40, 2, 5, 1, None, check=True)
        assert all(sorted(p) == list(range(4)) for p in r["path"])
        print("parallel tempering test: 4 replicas, 60 blocks, every replica consistent after the run, swaps %s, ladder kept a permutation" %
              r["swap_acceptance"])
        return
    ladder = [float(x) for x in a.ladder.split(",")]
    k4 = [float(x) for x in a.k4.split(",")] if a.k4 else None
    r = run(a.T, a.N4, a.k2s, ladder, a.eps, a.warm, a.blocks, a.sweeps, a.every, a.seed, k4)
    if a.out:
        json.dump(r, open(a.out, "w"))
    for c, k in enumerate(ladder):
        s = r["per_coupling"].get(str(k))
        if s:
            print("k2t %5.2f k4 %6.2f  flow %.2f  largest share %.3f  big slices %.1f  minimal %.1f  corr %+.2f  equal %.2f  top %s" % (
                k, r["k4"][c], r["flow_lower"][c] or 0, s["largest_share"], s["big_slices"], s["minimal_slices"], s["neighbour_correlation"],
                s["equal_neighbours"], s["sorted_volumes"][:5]))
    print("swap acceptance", ["%.2f" % x for x in r["swap_acceptance"]], "round trips", r["round_trips"])


if __name__ == "__main__":
    main()
