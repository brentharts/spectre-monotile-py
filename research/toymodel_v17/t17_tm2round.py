"""t17_tm2round.py - the two-slice kernel of round slices, while they last (README S15; H8 in its weaker form)

v16 S34 and S39 measured the effective action of two slices on the engine's own (stacked) slices: the kinetic term
Var(n - m) = (Gamma / 4)(n + m) is there, and the potential term mu N^(1/3), which shows as k4c(N4) = lambda - c N4^(-2/3),
is weak or absent.  S13 found that a history started on staircase or block spheres keeps slices with the distances of a
round sphere for about 10^4 sweeps.  This script measures the same two things on such slices inside that window:

  T = 2, both slices loaded with the same sphere of n cubes, N4bar = 2.44 n (so that the slices keep about n cubes),
  the model proper (no term by hand: CAUSAL_MU unset), k2s = 1, k2t = 0.5, delta = -1.5, k4 = 6.9 fixed, eps = 4 / N4bar,
  1000 sweeps discarded and 8000 measured, several seeds, and next to each a run of the same N4bar from the engine's own
  start with 20 000 sweeps discarded and 30 000 measured.

  k4c = k4 + 2 eps (<N4> - N4bar)       the derivative of ln Z of the state the run is in
  Var(n - m), n + m                     the kinetic term
  r / r_round at the mean slice size    is the slice still round?  (CAUSAL_SLICEDIM)

  python3 t17_tm2round.py run            about 80 minutes on two cores
  python3 t17_tm2round.py table          reads work/tm2r_*.txt, prints, writes results_tm2round.json
  python3 t17_tm2round.py --tests
"""
import json
import math
import os
import statistics as st
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t17_start as S
import t17_staircase as TS
import t17_sectors as SE

HERE, WORK = S.HERE, S.WORK
ENV = dict(CAUSAL_THIN="1", CAUSAL_DELTA="-1.5", CAUSAL_SLICEDIM="1")
K4 = 6.9
FILL = 2.44                               # N4bar per slice cube: v16 S34 has 18% of N4 in moves at T = 2
STARTS = [("stair2", lambda: TS.pile(2)), ("block3", lambda: S.block(3)), ("stair3", lambda: TS.pile(3)),
          ("block4", lambda: S.block(4)), ("stair4", lambda: TS.pile(4))]
SEEDS = (1, 2, 3, 4)


def n4bar(n):
    return int(round(FILL * n))


def jobs():
    out = []
    for name, make in STARTS:
        path, n = S.write_start(name, make())
        N = n4bar(n)
        for seed in SEEDS:
            out.append((f"tm2r_{name}_s{seed}_N{N}.txt", path, N, 1000, 8000, seed))
        out.append((f"tm2r_min{n}_s1_N{N}.txt", None, N, 20000, 30000, 1))
    return out


def run():
    S.build()
    todo = sorted(jobs(), key=lambda j: -j[2] * (j[3] + j[4]))       # longest first
    live = []
    while todo or live:
        while todo and len(live) < 2:
            fn, start, N, therm, meas, seed = todo.pop(0)
            env = dict(os.environ, **ENV)
            env.pop("CAUSAL_MU", None)
            if start:
                env["CAUSAL_START"] = start
            args = f"2 {N} 1 0.5 {K4} {4.0 / N:.8f} {therm} {meas} 4 0 0 {seed} 0 5".split()
            out = open(os.path.join(WORK, fn), "w")
            live.append(subprocess.Popen([os.path.join(WORK, "causal_start")] + args, stdout=out, stderr=subprocess.DEVNULL, env=env))
        live[0].wait()
        live = [p for p in live if p.poll() is None]


def load(path):
    M, P, Z = [], [], []
    for l in open(path):
        f = l.split()
        if len(f) < 2 or not l.endswith("\n"):
            continue
        if f[0] == "M":
            M.append(int(f[1]))
        elif f[0] == "P":
            P.append((int(f[1]), int(f[2])))
        elif f[0] == "Z":
            Z.append((float(f[3]), float(f[4]), int(f[2])))
    n = min(len(M), len(P))
    return M[:n], P[:n], Z


def blocks_err(x, nb=8):
    k = len(x) // nb
    b = [st.mean(x[i * k:(i + 1) * k]) for i in range(nb)]
    return st.pstdev(b) / math.sqrt(nb - 1)


def one(path, N):
    M, P, Z = load(path)
    if len(M) < 100:
        return None
    eps = 4.0 / N
    d = [a - b for a, b in P]
    s = [a + b for a, b in P]
    nmean = st.mean(s) / 2
    big = [(n, r) for n, r, c in Z if c >= 20]
    near = min(big, key=lambda z: abs(z[0] - nmean)) if big else None
    return dict(samples=len(M), mean_N4=st.mean(M), k4c=K4 + 2 * eps * (st.mean(M) - N), k4c_err=2 * eps * blocks_err(M),
                slice=nmean, var=st.pvariance(d),
                var_over_s=st.pvariance(d) / st.mean(s), ratio_to_round=(near[1] / SE.round_r(near[0]) if near else None),
                ratio_at=(near[0] if near else None))


def fit_c(pts):
    """k4c = lambda + c N4^(-2/3) by weighted least squares -> lambda, c, error of c, chi2, dof."""
    import numpy as np
    x = np.array([p["mean_N4"] for p in pts]) ** (-2.0 / 3.0)
    y = np.array([p["k4c"] for p in pts])
    e = np.array([max(p["k4c_err"], 5e-4) for p in pts])
    X = np.vstack([np.ones(len(x)), x]).T / e[:, None]
    cov = np.linalg.inv(X.T @ X)
    sol = cov @ X.T @ (y / e)
    chi2 = float((((np.vstack([np.ones(len(x)), x]).T @ sol - y) / e) ** 2).sum())
    return dict(lam=float(sol[0]), c=float(sol[1]), c_err=float(math.sqrt(cov[1, 1])), chi2=chi2, dof=len(x) - 2)


def table():
    rows = []
    for name, make in STARTS:
        n = len(TS.boundary(make()))
        N = n4bar(n)
        seeds = [one(os.path.join(WORK, f"tm2r_{name}_s{sd}_N{N}.txt"), N) for sd in SEEDS if os.path.exists(os.path.join(WORK, f"tm2r_{name}_s{sd}_N{N}.txt"))]
        seeds = [x for x in seeds if x]
        mn = one(os.path.join(WORK, f"tm2r_min{n}_s1_N{N}.txt"), N) if os.path.exists(os.path.join(WORK, f"tm2r_min{n}_s1_N{N}.txt")) else None
        if not seeds:
            continue
        k = [x["k4c"] for x in seeds]
        err = max(st.pstdev(k) / math.sqrt(max(len(k) - 1, 1)), math.sqrt(sum(x["k4c_err"] ** 2 for x in seeds)) / len(k))
        rd = dict(start=name, cubes=n, N4bar=N, seeds=len(seeds), mean_N4=st.mean(x["mean_N4"] for x in seeds), k4c=st.mean(k), k4c_err=err,
                  k4c_by_seed=[round(v, 4) for v in k], slice=st.mean(x["slice"] for x in seeds),
                  var_over_s=st.mean(x["var_over_s"] for x in seeds), var_over_s_by_seed=[round(x["var_over_s"], 2) for x in seeds],
                  ratio_to_round=[round(x["ratio_to_round"], 3) if x["ratio_to_round"] else None for x in seeds], own=mn)
        rows.append(rd)
    print("start    cubes  N4bar  slice   k4c round start (seeds)          k4c own start     difference      Var(n-m)/(n+m) round / own   r/round, round / own")
    for r in rows:
        o = r["own"]
        diff = f"{r['k4c'] - o['k4c']:+.4f} +- {math.hypot(r['k4c_err'], o['k4c_err']):.4f}" if o else "      -"
        print(f"{r['start']:8s} {r['cubes']:4d}  {r['N4bar']:5d}  {r['slice']:6.1f}  {r['k4c']:.4f} +- {r['k4c_err']:.4f} "
              + (f"   {o['k4c']:.4f} +- {o['k4c_err']:.4f}  " if o else "          -          ") + diff
              + f"    {r['var_over_s']:.2f} / " + (f"{o['var_over_s']:.2f}" if o else "-")
              + f"      {st.mean(x for x in r['ratio_to_round'] if x):.3f} / " + (f"{o['ratio_to_round']:.3f}" if o and o["ratio_to_round"] else "-"))
    res = dict(env=ENV, k4=K4, fill=FILL, rows=rows)
    if len(rows) >= 3:
        res["fit_round"] = fit_c(rows)
        own = [r["own"] for r in rows if r["own"]]
        if len(own) >= 3:
            res["fit_own"] = fit_c(own)
        for k in ("fit_round", "fit_own"):
            if k in res:
                f = res[k]
                print(f"{k}: k4c = {f['lam']:.4f} + ({f['c']:+.3f} +- {f['c_err']:.3f}) N4^(-2/3), chi2 / dof = {f['chi2']:.1f} / {f['dof']}")
    json.dump(res, open(os.path.join(HERE, "results_tm2round.json"), "w"), indent=1)
    return res


def tests():
    assert n4bar(256) == 625 and n4bar(64) == 156
    assert [len(TS.boundary(m())) for _, m in STARTS] == [64, 216, 256, 512, 640]
    pts = [dict(mean_N4=N, k4c=6.9 - 0.7 * N ** (-2 / 3), k4c_err=0.001) for N in (150, 500, 600, 1200, 1500)]
    f = fit_c(pts)
    assert abs(f["c"] + 0.7) < 1e-9 and abs(f["lam"] - 6.9) < 1e-9 and f["chi2"] < 1e-12
    assert abs(blocks_err([0, 2] * 40)) < 1e-12
    print("t17_tm2round tests passed")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--tests":
        tests()
    elif a and a[0] == "run":
        run()
        table()
    else:
        table()
