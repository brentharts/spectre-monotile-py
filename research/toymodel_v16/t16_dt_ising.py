#!/usr/bin/env python3
"""
toymodel_v16, Phase 2 of PLAN_2PLUS1_GRAVITY.md: does the register with moving curvature sit in the universality class of 2D quantum gravity?

S1 (t16_pachner.py) showed that a 2-2 flip carries the register |G, sigma> to |G', sigma> and changes V(sigma) = 7|F| - sum_<pq> sigma_p sigma_q by
sigma_a sigma_b - sigma_c sigma_d.  So exp(-beta V) over triangulations and bits is a spin model on a dynamical triangulation.  With s = 2 sigma - 1,

    -beta V - g sum_p (1 - sigma_p) = K sum_<pq> s_p s_q + sum_p (K deg_p + g/2) s_p + const,      K = beta / 4,

so the register is Ising with a field proportional to each vertex's degree.  g = -3 beta removes the mean, and what is left, K (deg_p - 6) s_p, couples
each spin to the curvature of its vertex (deg - 6 = -deficit / 60 degrees).  Three variants are run by dt_ising.c:

    A   Ising on dynamical triangulations (no field): Kazakov's model, exactly solved (Phys. Lett. A 119, 140, 1986; Boulatov-Kazakov, Phys. Lett. B
        186, 379, 1987): alpha = -1, beta = 1/2, gamma = 2, delta = 5, nu d_H = 3.  At the critical point, by finite-size scaling in the volume N,
        <|m|> ~ N^(-beta/(nu d_H)) = N^(-1/6) and chi = N (<m^2> - <|m|>^2) ~ N^(gamma/(nu d_H)) = N^(2/3).
    B   the register's own weight: A plus the curvature field.  Whether this field is irrelevant (B in the class of A) is the question of this phase.
    Q   a frozen random triangulation (the control): the Onsager class is expected, <|m|> ~ N^(-1/16), chi ~ N^(7/8).

Pass (PLAN_2PLUS1_GRAVITY.md, Phase 2): A reproduces -1/6 and 2/3 (the code is right), and B agrees with A within errors.  Kill: B differs from A.
Smoke run (N <= 1000, short): A crosses near K = 0.243, Q near 0.272.  B does not behave like A: it orders already between K = 0.05 and 0.1, its
degree spread <|deg - 6|> grows with K (2.11 to 2.20, while A's stays 2.12), and for K >= 0.18 its |m| stays at 0.3 to 0.6 with U near 2/3:
up-spins gather on high-degree vertices and the sum of the degree excess (-12 on the sphere) fixes the share.  The full run decides.

Usage:
    python3 t16_dt_ising.py --smoke                 a few minutes: small sizes, checks that A, B and Q run and that A orders (used to set the grid)
    python3 t16_dt_ising.py --run [--jobs 8]        the full scan (hours): N = 250 .. 8000, a grid of K about the crossing, 3 variants -> data/
    python3 t16_dt_ising.py --analyse               Binder crossings, exponents at K_c, figure fig_dt_ising.png, results_dt_ising.json
Needs gcc; compiles dt_ising.c on first use.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "dt_ising")
DATA = os.path.join(HERE, "data")
EXPECT = {"A": {"m": -1 / 6, "chi": 2 / 3, "name": "Ising on dynamical triangulations (Boulatov-Kazakov)"},
          "B": {"m": -1 / 6, "chi": 2 / 3, "name": "register weight (curvature field), if the field is irrelevant"},
          "Q": {"m": -1 / 16, "chi": 7 / 8, "name": "frozen random triangulation (Onsager)"}}


def build():
    src = os.path.join(HERE, "dt_ising.c")
    if not os.path.exists(EXE) or os.path.getmtime(EXE) < os.path.getmtime(src):
        subprocess.run(["gcc", "-O3", "-march=native", "-o", EXE, src, "-lm"], check=True)
    out = subprocess.run([EXE, "test"], capture_output=True, text=True, check=True).stdout.strip()
    return out


def one_run(args):
    N, K, var, therm, meas, seed, fpv = args
    path = os.path.join(DATA, f"{var}_N{N}_K{K:.5f}_s{seed}.npy")
    if os.path.exists(path):
        return path
    out = subprocess.run([EXE, str(N), f"{K:.6f}", var, str(therm), str(meas), str(seed), str(fpv)], capture_output=True, text=True, check=True).stdout
    arr = np.array([[float(x) for x in line.split()] for line in out.splitlines() if line.strip()], dtype=np.float32)
    np.save(path, arr)
    return path


def scan(Ns, Ks, variants, therm, meas, seeds, fpv, jobs):
    os.makedirs(DATA, exist_ok=True)
    tasks = [(N, K, v, therm * max(1, N // 1000), meas, s, fpv) for v in variants for N in Ns for K in Ks for s in seeds]
    tasks.sort(key=lambda t: -t[0])                              # big runs first
    with ProcessPoolExecutor(max_workers=jobs) as ex:
        for i, p in enumerate(ex.map(one_run, tasks), 1):
            if i % 20 == 0 or i == len(tasks):
                print(f"{i}/{len(tasks)} runs", flush=True)


def load():
    rows = {}
    for f in sorted(os.listdir(DATA)):
        if not f.endswith(".npy"):
            continue
        var, n, k, s = f[:-4].split("_")
        key = (var, int(n[1:]), round(float(k[1:]), 5))
        rows.setdefault(key, []).append(np.load(os.path.join(DATA, f)))
    return rows


def moments(chunks, nboot=200, rng=np.random.default_rng(0)):
    """Binder U, <|m|>, chi/N-free susceptibility (per N: N(<m^2>-<|m|>^2) is formed by the caller), with bootstrap errors over blocks."""
    m = np.concatenate([c[:, 0] for c in chunks]).astype(float)
    blocks = np.array_split(m, 20)
    def stats(ms):
        a, m2, m4 = np.mean(np.abs(ms)), np.mean(ms ** 2), np.mean(ms ** 4)
        return np.array([1 - m4 / (3 * m2 ** 2), a, m2 - a * a])
    est = stats(m)
    boots = np.array([stats(np.concatenate([blocks[i] for i in rng.integers(0, len(blocks), len(blocks))])) for _ in range(nboot)])
    return est, boots.std(axis=0)


def crossing(Ks, U1, U2):
    d = np.asarray(U1) - np.asarray(U2)
    for i in range(len(Ks) - 1):
        if d[i] == 0:
            return Ks[i]
        if d[i] * d[i + 1] < 0:
            return Ks[i] + (Ks[i + 1] - Ks[i]) * d[i] / (d[i] - d[i + 1])
    return None


def analyse(make_figure=True):
    rows = load()
    out = {}
    for var in sorted({k[0] for k in rows}):
        Ns = sorted({k[1] for k in rows if k[0] == var})
        Ks = sorted({k[2] for k in rows if k[0] == var})
        tab = {}
        for N in Ns:
            for K in Ks:
                if (var, N, K) in rows:
                    est, err = moments(rows[(var, N, K)])
                    tab[(N, K)] = dict(U=est[0], dU=err[0], am=est[1], dam=err[1], chi=N * est[2], dchi=N * err[2])
        cross = []
        for N1, N2 in zip(Ns, Ns[1:]):
            ks = [K for K in Ks if (N1, K) in tab and (N2, K) in tab]
            if len(ks) >= 2:
                c = crossing(ks, [tab[(N1, K)]["U"] for K in ks], [tab[(N2, K)]["U"] for K in ks])
                if c is not None:
                    cross.append(dict(N1=N1, N2=N2, K=c))
        res = dict(sizes=Ns, couplings=Ks, crossings=cross, expected=EXPECT.get(var))
        if cross:
            Kc = float(np.mean([c["K"] for c in cross[-2:]]))
            res["K_c"] = Kc
            am, chi = [], []
            for N in Ns:
                ks = [K for K in Ks if (N, K) in tab]
                if len(ks) >= 2 and ks[0] <= Kc <= ks[-1]:
                    am.append((N, float(np.interp(Kc, ks, [tab[(N, K)]["am"] for K in ks]))))
                    chi.append((N, float(np.interp(Kc, ks, [tab[(N, K)]["chi"] for K in ks]))))
            if len(am) >= 3:
                lx = np.log([a[0] for a in am])
                res["slope_m"] = float(np.polyfit(lx, np.log([a[1] for a in am]), 1)[0])
                res["slope_chi"] = float(np.polyfit(lx, np.log([c[1] for c in chi]), 1)[0])
            chimax = [(N, max(tab[(N, K)]["chi"] for K in Ks if (N, K) in tab)) for N in Ns]
            if len(chimax) >= 3:
                res["slope_chimax"] = float(np.polyfit(np.log([c[0] for c in chimax]), np.log([c[1] for c in chimax]), 1)[0])
        res["table"] = {f"N{N}_K{K}": v for (N, K), v in tab.items()}
        out[var] = res
        e = EXPECT.get(var, {})
        print(f"{var}: K_c = {res.get('K_c', float('nan')):.4f}; <|m|> ~ N^{res.get('slope_m', float('nan')):+.3f} (expect {e.get('m', float('nan')):+.3f}),"
              f" chi ~ N^{res.get('slope_chi', float('nan')):+.3f} (expect {e.get('chi', float('nan')):+.3f}), chi_max ~ N^{res.get('slope_chimax', float('nan')):+.3f}")
    json.dump(out, open(os.path.join(HERE, "results_dt_ising.json"), "w"), indent=1)
    if make_figure and out:
        figure(out)
    return out


def figure(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    vs = sorted(out)
    fig, axes = plt.subplots(2, len(vs), figsize=(5.5 * len(vs), 9), dpi=130, squeeze=False)
    for j, v in enumerate(vs):
        r = out[v]
        for N in r["sizes"]:
            ks = [K for K in r["couplings"] if f"N{N}_K{K}" in r["table"]]
            axes[0, j].errorbar(ks, [r["table"][f"N{N}_K{K}"]["U"] for K in ks], [r["table"][f"N{N}_K{K}"]["dU"] for K in ks], marker="o", ms=3, label=f"N={N}")
        if "K_c" in r:
            axes[0, j].axvline(r["K_c"], color="k", ls="--", lw=0.8)
        axes[0, j].set_title(f"{v}: {EXPECT[v]['name']}", fontsize=9)
        axes[0, j].set_xlabel("K")
        axes[0, j].set_ylabel("Binder U")
        axes[0, j].legend(fontsize=7)
        if "K_c" in r:
            Ns = r["sizes"]
            for key, lab, col in (("am", "<|m|>", "#1f77b4"), ("chi", "chi", "#d62728")):
                ys = []
                for N in Ns:
                    ks = [K for K in r["couplings"] if f"N{N}_K{K}" in r["table"]]
                    ys.append(np.interp(r["K_c"], ks, [r["table"][f"N{N}_K{K}"][key] for K in ks]))
                axes[1, j].loglog(Ns, ys, "o-", color=col, label=lab)
            axes[1, j].set_title(f"at K_c = {r['K_c']:.4f}: slopes {r.get('slope_m', float('nan')):+.3f}, {r.get('slope_chi', float('nan')):+.3f}"
                                 f"\n(expected {EXPECT[v]['m']:+.3f}, {EXPECT[v]['chi']:+.3f})", fontsize=9)
            axes[1, j].set_xlabel("N (vertices)")
            axes[1, j].legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(os.path.join(HERE, "fig_dt_ising.png"), bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--analyse", action="store_true")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--sizes", type=str, default="250,500,1000,2000,4000,8000")
    ap.add_argument("--kmin", type=float, default=None)
    ap.add_argument("--kmax", type=float, default=None)
    ap.add_argument("--nk", type=int, default=13)
    ap.add_argument("--meas", type=int, default=20000)
    ap.add_argument("--therm", type=int, default=2000)
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--variants", type=str, default="A,B,Q")
    a = ap.parse_args()
    print(build())
    if a.smoke:
        global DATA
        DATA = os.path.join(HERE, "data_smoke")
        for v in a.variants.split(","):
            lo, hi = GRID[v]
            Ks = list(np.round(np.linspace(a.kmin or lo, a.kmax or hi, 8), 5))
            scan([125, 250, 500], Ks, [v], 300, 1500, [1, 2], 10, a.jobs)
        analyse(make_figure=False)
    if a.run:
        for v in a.variants.split(","):
            lo, hi = GRID[v]
            Ks = list(np.round(np.linspace(a.kmin or lo, a.kmax or hi, a.nk), 5))
            scan([int(x) for x in a.sizes.split(",")], Ks, [v], a.therm, a.meas, list(range(1, a.seeds + 1)), 10, a.jobs)
        analyse()
    if a.analyse and not a.run:
        analyse()


# Coupling grids from the smoke run (N = 125 to 1000): A crosses near K = 0.243, Q near 0.272; B orders between K = 0.05 and 0.1, and at
# K >= 0.18 its |m| stays at 0.3 to 0.6 with U near 2/3: the curvature field lets up-spins gather on high-degree vertices.
GRID = {"A": (0.21, 0.28), "Q": (0.24, 0.31), "B": (0.03, 0.17)}

if __name__ == "__main__":
    main()
