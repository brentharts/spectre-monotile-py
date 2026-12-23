"""S26: thin layers in 3+1 (PLAN_3PLUS1 Phase 2b).

Thin mode of causal.c (env CAUSAL_THIN=1): every step holds pairwise independent moves (no move
consumes a cube another creates, no two consume a common cube), so every 4-cube of a step acts on the
slice below it and spans one time unit.  This script runs the scan and summarises it.

Run:
  python3 t16_thin3.py run DIR [--points "0:0,0.5:0,..."] [--T 10] [--N4 2000]   (k2t:delta pairs; k2s = 1)
  python3 t16_thin3.py analyse DIR [DIR ...] [--out results_thin3.json]

The analysis adds, to the indicators of t16_phase1.py, the slice fraction N_slices / N4 at each
measurement (from the "X" lines) with its normalised fourth cumulant g4 = k4 / k2^2 (S23: g4 near -1
or below marks two coexisting phases).
"""
import argparse, json, os, statistics as st, subprocess, sys

import cmath, math

import t16_phase1 as p1


def profile(path, last=1.0):
    """Slice-volume profile of one run, centred on the circular centre of mass of each configuration
    (not on its largest slice, which would bias the peak upward).
    width: r.m.s. circular distance from the centre (a flat profile gives T / sqrt(12));
    f1: |first Fourier mode| / total, 0 for a flat profile;
    corr: the volume-volume correlator C(D) = T <sum_t N_t N_{t+D}> / <(sum_t N_t)^2>, 1 for a flat profile."""
    P = [list(map(int, l.split()[1:])) for l in open(path).read().splitlines() if l.startswith("P ")]
    P = P[len(P) - int(len(P) * last):]            # last: use only the final fraction of the measurements
    T = len(P[0]); cen = [0.0] * T; W = []; F1 = []; C = [0.0] * T; tot2 = 0.0
    for p in P:
        tot = sum(p); z = sum(n * cmath.exp(2j * math.pi * t / T) for t, n in enumerate(p))
        c = (cmath.phase(z) % (2 * math.pi)) * T / (2 * math.pi); F1.append(abs(z) / tot)
        d = [((t - c + T / 2) % T) - T / 2 for t in range(T)]
        W.append(math.sqrt(sum(n * x * x for n, x in zip(p, d)) / tot))
        sh = int(round(c))
        for t in range(T): cen[t] += p[(t + sh - T // 2) % T] / len(P)
        for D in range(T): C[D] += sum(p[t] * p[(t + D) % T] for t in range(T))
        tot2 += tot * tot
    def ov(p, q):
        mp = st.mean(p); mq = st.mean(q); num = sum((x - mp) * (y - mq) for x, y in zip(p, q))
        den = math.sqrt(sum((x - mp) ** 2 for x in p) * sum((y - mq) ** 2 for y in q)); return num / den if den else 0.0
    # memory of the profile: correlation of the slice volumes (same slice labels, no re-centring) between measurements a lag apart
    memory = {str(lag): round(st.mean(ov(P[i], P[i + lag]) for i in range(len(P) - lag)), 3) for lag in (1, 10, 50, 100, len(P) - 1) if lag < len(P)}
    h = len(P) // 2
    return dict(T=T, memory=memory, N3=st.mean(sum(p) for p in P), width=st.mean(W), width_halves=[st.mean(W[:h]), st.mean(W[h:])], flat_width=T / math.sqrt(12),
                f1=st.mean(F1), f1_halves=[st.mean(F1[:h]), st.mean(F1[h:])], centred=[round(x, 1) for x in cen], corr=[round(T * c / tot2, 4) for c in C],
                min_slice=st.mean(min(p) for p in P), max_slice=st.mean(max(p) for p in P), measurements=len(P),
                neighbour_correlation=st.mean(ov(p, p[1:] + p[:1]) for p in P))


def fraction_cumulants(path):
    X = [l.split() for l in open(path).read().splitlines() if l.startswith("X ")]
    fr = [float(x[2]) / float(x[4]) for x in X]
    m = st.mean(fr); k2 = st.pvariance(fr)
    k4 = st.mean([(f - m) ** 4 for f in fr]) - 3 * k2 * k2
    return dict(slice_fraction=m, slice_fraction_sd=k2 ** 0.5, g4=k4 / k2 ** 2 if k2 else None, n=len(fr))


def run_tests(binary="./causal"):
    """checked thin runs with and without the re-layering update (po = 7, 5), and agreement of the two mixes at a fixed k4"""
    env = dict(os.environ, CAUSAL_THIN="1")
    for po in (5, 7):
        for d in ("0", "-3"):
            r = subprocess.run([binary, "10", "2000", "1.0", "0.5", "-", "0.002", "300", "20", "5", "0", "0", "3", "1", str(po)], env=dict(env, CAUSAL_DELTA=d), capture_output=True, text=True)
            assert r.returncode == 0 and "causal:" not in r.stderr, r.stderr[-300:]
            acc = {l.split()[1]: (int(l.split()[2]), int(l.split()[3])) for l in r.stdout.splitlines() if l.startswith("A ")}
            print("checked thin run, po %d, delta %s: consistent at every measurement; accepted %s" % (po, d, {k: v[1] for k, v in acc.items() if v[0]}))
    obs = {}
    for po in (5, 7):
        rows = []
        for seed in range(1, 9):
            r = subprocess.run([binary, "6", "600", "1.0", "0.5", "5.7774", "0.002", "2000", "4000", "20", "0", "0", str(seed), "0", str(po)], env=dict(env, CAUSAL_DELTA="0"), capture_output=True, text=True, check=True)
            M = [l.split() for l in r.stdout.splitlines() if l.startswith("M ")]; P = [list(map(int, l.split()[1:])) for l in r.stdout.splitlines() if l.startswith("P ")]
            rows.append((st.mean(float(m[1]) for m in M), st.mean(float(m[2]) for m in M), st.mean(max(p) / sum(p) for p in P)))
        obs[po] = [(st.mean(c), st.stdev(c) / len(c) ** 0.5) for c in zip(*rows)]
    z = [abs(a[0] - b[0]) / math.hypot(a[1], b[1]) for a, b in zip(obs[5], obs[7])]
    print("mixes 5 and 7 at T 6, N 600, k4 5.7774 (8 seeds each): N4 %.1f+-%.1f vs %.1f+-%.1f, moves %.1f+-%.1f vs %.1f+-%.1f, largest share %.3f+-%.3f vs %.3f+-%.3f; max |z| %.1f" % (
        *obs[5][0], *obs[7][0], *obs[5][1], *obs[7][1], *obs[5][2], *obs[7][2], max(z)))
    assert max(z) < 3.5
    print("all tests passed")


def T_half(r): return r["T"] // 2 + 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["run", "analyse", "profile", "tests"]); ap.add_argument("dirs", nargs="*")
    ap.add_argument("--points", default="0:0,0.5:0,1:0,2:0,0:-3,0.5:-3,1:-3,2:-3,0.5:-5,0.5:-6,0.5:-7,0.5:-8")
    ap.add_argument("--T", type=int, default=10); ap.add_argument("--N4", type=int, default=2000)
    ap.add_argument("--out", default="results_thin3.json"); ap.add_argument("--last", type=float, default=1.0)
    a = ap.parse_args()
    if a.cmd == "tests": return run_tests()
    if a.cmd == "run":
        env = dict(os.environ, CAUSAL_THIN="1")
        subprocess.run([sys.executable, "t16_phase1.py", "run", a.dirs[0], str(a.T), str(a.N4), "1", a.points], env=env, check=True)
        return
    if a.cmd == "profile":
        res = {}
        for d in a.dirs:
            for f in sorted(os.listdir(d)):
                if not f.endswith(".txt"): continue
                r = profile(os.path.join(d, f), a.last); r.update(fraction_cumulants(os.path.join(d, f))); r["d_s"] = p1.indicators(os.path.join(d, f))["d_s"]; res[f] = r
                print("%-36s N3 %6.0f width %.2f (%.2f/%.2f; flat %.2f) f1 %.3f (%.3f/%.3f) min %.0f max %.0f nbr %+.2f" % (
                    f[:-4], r["N3"], r["width"], *r["width_halves"], r["flat_width"], r["f1"], *r["f1_halves"], r["min_slice"], r["max_slice"], r["neighbour_correlation"]))
                print("   memory (lag in measurements)", r["memory"]); print("   centred", [round(x) for x in r["centred"]]); print("   corr", [round(x, 2) for x in r["corr"][:T_half(r)]])
        json.dump(res, open(a.out, "w"), indent=1); return
    res = {}
    for d in a.dirs:
        for f in sorted(os.listdir(d)):
            if not f.endswith(".txt"): continue
            path = os.path.join(d, f)
            r = p1.indicators(path); r.update(fraction_cumulants(path)); res[f] = r
            print("%-40s share %.3f corr %+.2f moves %.3f fraction %.3f g4 %+.2f d_s %s" % (
                f[:-4], r["largest_share"], r["neighbour_correlation"], r["moves_fraction"],
                r["slice_fraction"], r["g4"], r.get("d_s")))
    json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
