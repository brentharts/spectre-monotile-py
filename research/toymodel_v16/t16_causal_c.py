#!/usr/bin/env python3
"""
toymodel_v16 S15: the C engine for the causal histories of S12 to S14 (`causal.c`, strict mode with separate timelike and spacelike couplings),
its validation against `t16_causal.py`, and scans at the scale of causal dynamical triangulations: tens of slices, 10^4 to 10^5 4-cubes.

Phase indicators, as in CDT: the slice-volume profile (each measurement centred on its centre of volume, circular in time, then averaged), the
correlation of neighbouring slice volumes (none in a branched-polymer phase), the share of the volume in the largest slice (all of it in a
crumpled phase), and the spectral dimension of the 4D dual graph (de Sitter phase: about 4 at large scales, about 2 at short ones).

  python3 t16_causal_c.py --tests-only     build; checked runs; the C and Python engines at the same fixed k4 (short)
  python3 t16_causal_c.py --validate       the same comparison, longer
  python3 t16_causal_c.py --analyse DIR [--out NAME]    analyse c_s{k2s}_t{k2t}.txt files of a scan -> NAME (results_causal_c.json)

S16: `causal ... check po` with po = 1 runs the updates on the step as a partial order (each 4D history weighted once; S15's list updates
weighted a history by its number of orderings of commuting moves).  Its tests: checked runs, and two different update mixes (po = 1, 2) at the
same fixed k4, which agree only if each update is balanced with respect to the same measure.  The comparison with `t16_causal.py` is for po = 0.

S17: po = 3, 4 add two updates that move a spike: a hop (a cancellable pair deleted at slice u and a fresh pair inserted at u +- 1, accepted
together) and a relocation (an empty step, i.e. a repeated slice, removed and another slice repeated instead).  Tested the same way (mixes 3, 4).

S20: CAUSAL_DELTA = d adds d per prism 4-cube (slice cube), an extra coupling that makes single shifts cheap; CAUSAL_DELTA0 thermalizes the first
half at another value.

S19: po = 5, 6 add the cluster slide (a tower of overlapping straddle pairs moved to the neighbouring slice in one update).  Tested with three
mixes (3, which has no slides, 5 and 6) on a small history that mixes (T = 4, N4bar = 200).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import statistics as st
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "causal")


def build():
    subprocess.run([sys.executable, os.path.join(HERE, "gen_cubical_tables.py")], check=True, capture_output=True)
    subprocess.run(["cc", "-O3", "-march=native", "-o", BIN, os.path.join(HERE, "causal.c"), "-lm"], check=True)


def run_c(T, N4, k2s, k2t, k4, eps, therm, meas, every, nsrc, smax, seed, check=0, po=0, env=None):
    args = [BIN, str(T), str(N4), str(k2s), str(k2t), "-" if k4 is None else str(k4), str(eps), str(therm), str(meas), str(every), str(nsrc),
            str(smax), str(seed), str(check), str(po)]
    out = subprocess.run(args, capture_output=True, text=True, env=dict(os.environ, **(env or {})))
    if out.returncode:
        raise RuntimeError(out.stderr)
    return parse(out.stdout)


def parse(text):
    P, M, A, S, k4 = [], [], {}, {}, None
    for line in text.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "P":
            P.append([int(x) for x in p[1:]])
        elif p[0] == "M":
            M.append(dict(N4=int(p[1]), moves=int(p[2]), dist=float(p[3])))
        elif p[0] == "A":
            A[p[1]] = (int(p[2]), int(p[3]))
        elif p[0] == "S":
            S[int(p[1])] = float(p[2])
        elif p[0] == "K":
            k4 = float(p[1])
    return dict(P=P, M=M, A=A, S=S, k4=k4)


def blocked(v, nb=10):
    n = len(v)
    nb = min(nb, n)
    b = [st.mean(v[i * n // nb:(i + 1) * n // nb]) for i in range(nb)]
    return st.mean(v), (st.stdev(b) / math.sqrt(nb) if nb > 1 else 0.0)


def tau_int(x, cut=6.0):
    """integrated autocorrelation time (in measurements), self-consistent window W >= cut * tau"""
    n = len(x)
    if n < 8:
        return None
    m = st.mean(x)
    v = sum((a - m) ** 2 for a in x) / n
    if v == 0:
        return None
    tau = 0.5
    for w in range(1, n // 2):
        tau += sum((x[i] - m) * (x[i + w] - m) for i in range(n - w)) / (n - w) / v
        if w >= cut * tau:
            break
    return tau


def centred(profile):
    """rotate a periodic profile so that its centre of volume (circular mean) sits at index T // 2"""
    T = len(profile)
    c = sum(n * math.cos(2 * math.pi * t / T) for t, n in enumerate(profile))
    s = sum(n * math.sin(2 * math.pi * t / T) for t, n in enumerate(profile))
    t0 = int(round(math.atan2(s, c) / (2 * math.pi) * T)) % T
    shift = (t0 - T // 2) % T
    return [profile[(t + shift) % T] for t in range(T)]


def indicators(r):
    P = r["P"]
    T = len(P[0])
    avg = [st.mean(c[t] for c in map(centred, P)) for t in range(T)]
    xs = [p[t] for p in P for t in range(T)]
    ys = [p[(t + 1) % T] for p in P for t in range(T)]
    mx, my = st.mean(xs), st.mean(ys)
    sx = math.sqrt(sum((a - mx) ** 2 for a in xs))
    sy = math.sqrt(sum((b - my) ** 2 for b in ys))
    corr = sum((a - mx) * (b - my) for a, b in zip(xs, ys)) / (sx * sy) if sx > 0 and sy > 0 else None
    share = st.mean(max(p) / sum(p) for p in P)
    # frozen stretches: a step without moves leaves slice t+1 an exact copy of slice t (equal volumes); a profile made of such copies is not a
    # smooth blob even when its average is peaked
    frozen = st.mean(sum(1 for t in range(T) if p[t] == p[(t + 1) % T]) / T for p in P)
    tot = sum(avg)
    tc = sum(t * n for t, n in enumerate(avg)) / tot
    width = math.sqrt(sum((t - tc) ** 2 * n for t, n in enumerate(avg)) / tot)
    S = r["S"]
    ds = {}
    for lo, hi in ((5, 15), (10, 30), (30, 90), (60, 180)):
        if lo in S and hi in S:
            ds["%d-%d" % (lo, hi)] = -2 * math.log(S[hi] / S[lo]) / math.log(hi / lo)
    M = r["M"]
    shares = [max(p) / sum(p) for p in P]
    return dict(tau_largest_share=tau_int(shares), N4=blocked([m["N4"] for m in M]), moves_fraction=st.mean(m["moves"] / m["N4"] for m in M), mean_dist=blocked([m["dist"] for m in M]),
                profile=[round(x, 1) for x in avg], peak_over_mean=max(avg) / st.mean(avg), width=width, neighbour_correlation=corr,
                largest_slice_share=share, min_slice=min(min(p) for p in P), equal_neighbours=frozen, d_s=ds, k4=r["k4"],
                acceptance={k: (a[1] / a[0] if a[0] else 0) for k, a in r["A"].items()}, samples=len(P))


def analyse(d, name="results_causal_c.json"):
    out = {}
    for f in sorted(glob.glob(os.path.join(d, "c_s*_t*.txt"))):
        k2s, k2t = re.findall(r"c_s(-?[\d.]+)_t(-?[\d.]+)\.txt", f)[0]
        r = parse(open(f).read())
        if not r["P"]:
            continue
        ind = indicators(r)
        out["k2s=%s,k2t=%s" % (k2s, k2t)] = ind
        print("k2s %4s k2t %4s: N4 %6.0f moves %.2f  peak/mean %.2f  neighbour corr %+.2f  equal neighbours %.2f  largest share %.2f  d_s %s" % (
            k2s, k2t, ind["N4"][0], ind["moves_fraction"], ind["peak_over_mean"], ind["neighbour_correlation"] or float("nan"),
            ind["equal_neighbours"], ind["largest_slice_share"], {k: round(v, 2) for k, v in ind["d_s"].items()}))
    json.dump(out, open(os.path.join(HERE, name), "w"), indent=1)
    return out


def mix_test(seeds, meas, mixes=(1, 2), T=6, N4=600, k2s=1, k2t=2, eps_run=0.0005, eps_tune=0.002, every=10, tune_po=None, tune_sweeps=800):
    """S16: the partial-order updates in two different mixes at the same fixed k4 (T = 6, N4bar = 600, k2s = 1, k2t = 2); S17: mixes 3, 4"""
    k4 = run_c(T, N4, k2s, k2t, None, eps_tune, tune_sweeps, 0, 10, 0, 0, 9, po=mixes[0] if tune_po is None else tune_po)["k4"]
    rows = {}
    for po in mixes:
        v = []
        for sd in range(seeds):
            r = run_c(T, N4, k2s, k2t, k4, eps_run, 300, meas, every, 0, 0, sd + 1, po=po)
            v.append((st.mean(m["N4"] for m in r["M"]), st.mean(m["moves"] for m in r["M"]), st.mean(max(p) / sum(p) for p in r["P"])))
        rows[po] = [blocked([x[i] for x in v], seeds) for i in range(3)]
    z = max(abs(rows[x][i][0] - rows[y][i][0]) / math.hypot(rows[x][i][1], rows[y][i][1]) for i in range(3) for x in mixes for y in mixes if x < y)
    a, b = mixes[0], mixes[-1]
    print("update mixes %s (first, last shown) at T %d k2s %g k2t %g, k4 %.4f: N4 %.1f+-%.1f vs %.1f+-%.1f, moves %.1f+-%.1f vs %.1f+-%.1f, largest share %.3f+-%.3f vs "
          "%.3f+-%.3f, max |z| %.1f" % (mixes, T, k2s, k2t, k4, rows[a][0][0], rows[a][0][1], rows[b][0][0], rows[b][0][1], rows[a][1][0], rows[a][1][1],
                                        rows[b][1][0], rows[b][1][1], rows[a][2][0], rows[a][2][1], rows[b][2][0], rows[b][2][1], z), flush=True)
    assert z < 3.5
    return dict(mixes=mixes, T=T, N4=N4, k2s=k2s, k2t=k2t, k4=k4, results={str(k): v for k, v in rows.items()}, max_z=z)


def compare(meas, seeds):
    """C and Python at the same fixed k4 (T = 4, N4bar = 300; k4 tuned first by the C engine)"""
    sys.path.insert(0, HERE)
    import t16_causal as Py
    rows = []
    for k2s, k2t in ((0.0, 0.0),):
        k4 = run_c(4, 300, k2s, k2t, None, 0.002, 600, 10, 5, 0, 0, 3)["k4"]
        cs = []
        for seed in range(seeds):
            r = run_c(4, 300, k2s, k2t, k4, 0.01, 500, meas, 5, 0, 0, seed + 20)
            cs.append((st.mean(m["N4"] for m in r["M"]), st.mean(m["moves"] for m in r["M"]), st.mean(sum(p) / 4 for p in r["P"])))
        c = [blocked([x[i] for x in cs], seeds) for i in range(3)]

        class A:
            pass
        a = A()
        a.T, a.N4, a.k2, a.k2t, a.k4, a.fixed_k4, a.eps, a.therm, a.meas, a.every, a.nsrc, a.smax, a.seed, a.out, a.regular, a.strict = \
            4, 300, k2s, k2t, k4, True, 0.01, 500, meas, 5, 1, 2, 7, "", False, True
        s = Py.run(a)["samples"]
        p = [blocked([x["N4"] for x in s]), blocked([x["moves"] for x in s]), blocked([sum(x["slices"]) / 4 for x in s])]
        z = max(abs(c[i][0] - p[i][0]) / math.hypot(c[i][1], p[i][1]) for i in range(3))
        rows.append(dict(k2s=k2s, k2t=k2t, k4=k4, C=c, Py=p, max_z=z))
        print("k2s %g k2t %g k4 %.4f | C: N4 %.1f+-%.1f moves %.1f+-%.1f slice %.1f+-%.1f | Py: N4 %.1f+-%.1f moves %.1f+-%.1f slice %.1f+-%.1f | max |z| %.1f" % (
            k2s, k2t, k4, c[0][0], c[0][1], c[1][0], c[1][1], c[2][0], c[2][1], p[0][0], p[0][1], p[1][0], p[1][1], p[2][0], p[2][1], z), flush=True)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    ap.add_argument("--validate", action="store_true")
    ap.add_argument("--analyse")
    ap.add_argument("--out", default="results_causal_c.json")
    a = ap.parse_args()
    build()
    if a.analyse:
        analyse(a.analyse, a.out)
        return
    for T, N4, k2s, k2t in ((4, 400, 0.0, 0.0), (6, 1500, -3.0, -2.0), (8, 3000, 1.0, -1.0)):
        r = run_c(T, N4, k2s, k2t, None, 4.0 / N4, 100, 60, 10, 2, 20, 1, check=1)
        print("checked: T %d N4 %d k2s %g k2t %g: %d measurements, every step reaches the next slice, slices closed regular 3-manifolds, strict "
              "conditions, 4D dual graph 8-regular" % (T, N4, k2s, k2t, len(r["P"])))
    for T, N4, k2s, k2t in ((4, 400, 0.0, 0.0), (8, 3000, 1.0, 2.0), (12, 4000, -1.0, 0.0)):
        r = run_c(T, N4, k2s, k2t, None, 4.0 / N4, 100, 60, 10, 2, 20, 1, check=1, po=1)
        print("checked (partial-order updates): T %d N4 %d k2s %g k2t %g: %d measurements, also no step holds a move and its inverse" % (
            T, N4, k2s, k2t, len(r["P"])))
    for T, N4, k2s, k2t in ((8, 3000, 1.0, 2.0), (10, 3000, 1.0, 0.5)):
        r = run_c(T, N4, k2s, k2t, None, 4.0 / N4, 100, 60, 10, 2, 20, 1, check=1, po=3)
        print("checked (with hops and relocations): T %d N4 %d k2s %g k2t %g: %d measurements" % (T, N4, k2s, k2t, len(r["P"])))
    mix = [mix_test(seeds=6 if a.validate else 4, meas=6000 if a.validate else 2000)]
    mix.append(mix_test(seeds=6 if a.validate else 4, meas=4000 if a.validate else 2000, mixes=(3, 4), T=8, N4=800, k2s=1, k2t=0.5))
    for T, N4, k2s, k2t in ((6, 800, 1.0, 2.0), (8, 3000, 1.0, 0.5), (12, 4000, 0.0, 0.0)):
        r = run_c(T, N4, k2s, k2t, None, 4.0 / N4, 300, 100, 10, 2, 20, 1, check=1, po=5)
        print("checked (with cluster slides): T %d N4 %d k2s %g k2t %g: %d measurements" % (T, N4, k2s, k2t, len(r["P"])))
    for d in (-4.0, -6.6):
        r = run_c(10, 2000, 1.0, 0.5, None, 0.002, 300, 60, 10, 2, 20, 1, check=1, po=5, env=dict(CAUSAL_DELTA=str(d)))
        print("checked (prism coupling delta %g): T 10 N4 2000 k2s 1 k2t 0.5: %d measurements" % (d, len(r["P"])))
    mix.append(mix_test(seeds=8 if a.validate else 6, meas=20000 if a.validate else 8000, mixes=(3, 5, 6), T=4, N4=200, k2s=1, k2t=0.5,
                        eps_run=0.005, eps_tune=0.02, every=2, tune_po=5, tune_sweeps=1000))
    assert mix[-1]["results"]["5"][0][0] > 100, "the small balance test collapsed to the minimal history"
    rows = compare(meas=4000 if a.validate else 1500, seeds=6 if a.validate else 3)
    if a.validate:
        json.dump(dict(python_comparison_po0=rows, two_mixes_po1=mix), open(os.path.join(HERE, "results_causal_c_validation.json"), "w"), indent=1)
    print("all tests passed")


if __name__ == "__main__":
    main()
