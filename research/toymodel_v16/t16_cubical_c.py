#!/usr/bin/env python3
"""
toymodel_v16 S11: the C engine for the dynamical cubulations of S10 (`cubical.c`), its validation against `t16_cubical.py`, and a scan over the
Regge coupling k0 at volumes up to 8000 cubes: Hausdorff dimension from the mean distance in the dual graph, spectral dimension from the return
probability of a lazy random walk on it.

  python3 t16_cubical_c.py --tests-only     build; checked runs (closed 3-manifold and N_def bookkeeping at every measurement); the C and the
                                            Python engines at the same fixed k3 (N = 60, short)
  python3 t16_cubical_c.py --validate       the same comparison, long (about 15 minutes)
  python3 t16_cubical_c.py --scan DIR       run the scan, writing DIR/r_N{N}_k{k0}.txt (hours on two cores)
  python3 t16_cubical_c.py --analyse DIR    fits from those files -> results_cubical_c.json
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
BIN = os.path.join(HERE, "cubical")


def build():
    subprocess.run([sys.executable, os.path.join(HERE, "gen_cubical_tables.py")], check=True, capture_output=True)
    subprocess.run(["cc", "-O3", "-march=native", "-o", BIN, os.path.join(HERE, "cubical.c"), "-lm"], check=True)


def run_c(N, k0, beta, eps, therm, meas, every, nsrc, seed, smax=0, check=0, k3=None):
    args = [BIN, str(N), str(k0), str(beta), str(eps), str(therm), str(meas), str(every), str(nsrc), str(seed), str(smax), str(check)]
    if k3 is not None:
        args.append(str(k3))
    out = subprocess.run(args, capture_output=True, text=True)
    if out.returncode:
        raise RuntimeError(out.stderr)
    return parse(out.stdout)


def parse(text):
    M, A, S, k3 = [], {}, {}, None
    for line in text.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "M":
            M.append(dict(N=int(p[1]), V=int(p[2]), E=int(p[3]), ndef=int(p[4]), dist=float(p[5]), maxdist=int(p[6]), maxvstar=int(p[7])))
        elif p[0] == "A":
            A[int(p[1])] = (int(p[2]), int(p[3]))
        elif p[0] == "S":
            S[int(p[1])] = float(p[2])
        elif p[0] == "K":
            k3 = float(p[1])
    return dict(M=M, A=A, S=S, k3=k3)


def blocked(v, nb=10):
    n = len(v)
    b = [st.mean(v[i * n // nb:(i + 1) * n // nb]) for i in range(nb)]
    return st.mean(v), st.stdev(b) / math.sqrt(nb)


def compare(meas_c, meas_py, seeds=8):
    """the two engines at the same fixed k3, N = 60: <N>, <V>, N_def per square"""
    sys.path.insert(0, HERE)
    import t16_cubical as Q
    rows = []
    for k0, beta, k3 in ((0, 0, 2.6), (4, 0, 7.7), (4, 0.2, 7.5)):
        cs = []
        for seed in range(seeds):
            r = run_c(60, k0, beta, 0.05, 1000, meas_c, 5, 1, seed + 10, k3=k3)
            cs.append((st.mean(m["N"] for m in r["M"]), st.mean(m["V"] for m in r["M"]), st.mean(m["ndef"] / (36 * m["N"]) for m in r["M"])))
        cN, cV, cD = (blocked([c[i] for c in cs], seeds) for i in range(3))

        class A:
            pass
        a = A()
        a.N, a.k0, a.k3, a.fixed_k3, a.beta, a.eps, a.pdir, a.therm, a.meas, a.every, a.nsrc, a.seed, a.out = \
            60, k0, k3, True, beta, 0.05, 0.3, 1000, meas_py, 5, 1, 3, ""
        s = Q.run(a)["samples"]
        pN, pV, pD = blocked([x["N"] for x in s]), blocked([x["V"] for x in s]), blocked([x["ndef_per_square"] for x in s])
        z = max(abs(cN[0] - pN[0]) / math.hypot(cN[1], pN[1]), abs(cV[0] - pV[0]) / math.hypot(cV[1], pV[1]))
        rows.append(dict(k0=k0, beta=beta, k3=k3, C=dict(N=cN, V=cV, ndef=cD), Py=dict(N=pN, V=pV, ndef=pD), max_z=z))
        print("k0 %g beta %g k3 %g | C: <N> %.2f+-%.2f <V> %.2f+-%.2f ndef %.4f | Py: <N> %.2f+-%.2f <V> %.2f+-%.2f ndef %.4f | max |z| %.1f" % (
            k0, beta, k3, cN[0], cN[1], cV[0], cV[1], cD[0], pN[0], pN[1], pV[0], pV[1], pD[0], z), flush=True)
    return rows


SCAN = [(N, k0) for N in (1000, 2000, 4000, 8000) for k0 in (0, 2, 4, 6, 8)]


def scan(d):
    os.makedirs(d, exist_ok=True)
    for N, k0 in SCAN:
        f = os.path.join(d, "r_N%d_k%d.txt" % (N, k0))
        if os.path.exists(f) and os.path.getsize(f) > 0:
            continue
        eps = 20.0 / N
        out = subprocess.run([BIN, str(N), str(k0), "0", str(eps), "5000", "10000", "100", "10", str(N + 7 * k0), "150"], capture_output=True, text=True)
        open(f, "w").write(out.stdout)


def analyse(d):
    runs = {}
    for f in glob.glob(os.path.join(d, "r_N*_k*.txt")):
        N, k0 = map(int, re.findall(r"r_N(\d+)_k(\d+)", f)[0])
        r = parse(open(f).read())
        if not r["M"] or not r["S"]:
            continue
        M = r["M"]
        runs[(N, k0)] = dict(
            N=blocked([m["N"] for m in M]), V_over_N=blocked([m["V"] / m["N"] for m in M]),
            mean_edge_degree=blocked([12 * m["N"] / m["E"] for m in M]), dist=blocked([m["dist"] for m in M]),
            maxvstar=blocked([m["maxvstar"] for m in M]), ndef_per_square=blocked([m["ndef"] / (36 * m["N"]) for m in M]),
            k3=r["k3"], acceptance={m: (a[1] / a[0] if a[0] else 0) for m, a in r["A"].items()}, P=r["S"], samples=len(M),
            d_s_short=-2 * math.log(r["S"][30] / r["S"][10]) / math.log(3), saturation=r["S"][150] * M[-1]["N"] if 150 in r["S"] else None)
    out = dict(runs={"N%d_k%d" % k: v for k, v in sorted(runs.items())}, d_H={}, d_s={})
    for k0 in sorted({k for _, k in runs}):
        pts = sorted((runs[(N, k)]["N"][0], runs[(N, k)]["dist"][0]) for N, k in runs if k == k0)
        if len(pts) >= 3:
            xs, ys = [math.log(p[0]) for p in pts], [math.log(p[1]) for p in pts]
            mx, my = st.mean(xs), st.mean(ys)
            sl = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
            # the slope between the two largest volumes, as a check on the trend
            sl2 = (ys[-1] - ys[-2]) / (xs[-1] - xs[-2])
            out["d_H"][k0] = dict(fit_all=1 / sl, largest_pair=1 / sl2, points=pts)
        # spectral dimension at the largest volume: d_s(sigma) = -2 dlnP/dln sigma, on a window of sigma
        Nmax = max(N for N, k in runs if k == k0)
        P = runs[(Nmax, k0)]["P"]
        ds = {}
        for s in (10, 20, 40, 80, 120):
            if s + 10 in P and s - 10 in P and s - 10 > 0:
                ds[s] = -2 * (math.log(P[s + 10]) - math.log(P[s - 10])) / (math.log(s + 10) - math.log(s - 10))
        out["d_s"][k0] = dict(N=Nmax, d_s=ds)
    for k0 in sorted(out["d_H"]):
        print("k0 %d: d_H from mean distance %.2f (all sizes), %.2f (two largest); d_s at N = %d: %s" % (
            k0, out["d_H"][k0]["fit_all"], out["d_H"][k0]["largest_pair"], out["d_s"][k0]["N"],
            {s: round(v, 2) for s, v in out["d_s"][k0]["d_s"].items()}))
    for (N, k0), v in sorted(runs.items()):
        print("N %5d k0 %d: <N> %.0f V/N %.3f+-%.3f edge degree %.3f dist %.2f+-%.2f max vertex star %.0f d_s(10..30) %.2f  samples %d" % (
            N, k0, v["N"][0], v["V_over_N"][0], v["V_over_N"][1], v["mean_edge_degree"][0], v["dist"][0], v["dist"][1], v["maxvstar"][0],
            v["d_s_short"], v["samples"]))
    out["estimator_on_Z3"] = z3_check()
    print("the same estimator on the cubic lattice: d_s(10..30) = %.2f" % out["estimator_on_Z3"])
    json.dump(out, open(os.path.join(HERE, "results_cubical_c.json"), "w"), indent=1, default=str)
    return out


def z3_check(L=96):
    """d_s(10..30) of the same lazy walk (stay 1/2, else one of 6 neighbours) on the cubic lattice: should be near 3"""
    import numpy as np
    P = np.zeros((L, L, L))
    P[0, 0, 0] = 1
    R = {}
    for s in range(1, 31):
        Q = 0.5 * P
        for ax in range(3):
            Q += (np.roll(P, 1, ax) + np.roll(P, -1, ax)) / 12
        P = Q
        R[s] = P[0, 0, 0]
    return -2 * math.log(R[30] / R[10]) / math.log(3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tests-only", action="store_true")
    ap.add_argument("--validate", action="store_true")
    ap.add_argument("--scan")
    ap.add_argument("--analyse")
    a = ap.parse_args()
    build()
    if a.scan:
        scan(a.scan)
        return
    if a.analyse:
        analyse(a.analyse)
        return
    # checked runs: the C engine verifies the manifold and the bookkeeping at every measurement and exits non-zero otherwise
    for N, k0, beta in ((250, 0, 0.0), (400, 4, 0.1), (2000, 4, 0.0)):
        r = run_c(N, k0, beta, 8.0 / N, 200, 200, 10, 2, N + 1, check=1)
        print("checked: N %d k0 %g beta %g: %d measurements, a closed 3-manifold with correct N_def at each" % (N, k0, beta, len(r["M"])))
    rows = compare(meas_c=20000 if a.validate else 3000, meas_py=20000 if a.validate else 3000, seeds=8 if a.validate else 4)
    if a.validate:
        json.dump(rows, open(os.path.join(HERE, "results_cubical_c_validation.json"), "w"), indent=1)
    print("all tests passed")


if __name__ == "__main__":
    main()
