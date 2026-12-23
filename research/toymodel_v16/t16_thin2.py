#!/usr/bin/env python3
"""PLAN_3PLUS1 Phase 2b (S25): thin 1+1 histories with their own moves (`thin2.c`), against exactly solved 2D CDT.

Pass test (README S21, S22): the slice length of 2D CDT is distributed as L exp(-c L) (Ambjorn, Loll 1998; Zohren, hep-th/0609177), so
<L^2>/<L>^2 = 3/2, skewness sqrt(2), connected fourth cumulant kappa4/kappa2^2 = 3 (the Wick/connected split after J. Lockwood's notes),
and the correlation length xi of L(t) along time grows in proportion to <L> (Hausdorff dimension 2).

  python3 t16_thin2.py --tests             checked runs, and the balance test (two window sizes, same equilibrium)
  python3 t16_thin2.py --cdt [--delta 0]   the 2D comparison on T = 200 -> results_thin2.json
"""
import argparse, json, math, os, statistics as st, subprocess
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__)); BIN = os.path.join(HERE, "thin2")


def build():
    subprocess.run(["cc", "-O3", "-march=native", "-o", BIN, os.path.join(HERE, "thin2.c"), "-lm"], check=True)


def run(T, N, k4, d, eps, amax, therm, meas, every, seed, check=0):
    out = subprocess.run([BIN, str(T), str(N), "-" if k4 is None else str(k4), str(d), str(eps), str(amax), str(therm), str(meas), str(every), str(seed), str(check)],
                         capture_output=True, text=True, check=True).stdout
    P = [list(map(int, l.split()[1:])) for l in out.splitlines() if l.startswith("P")]
    M = [list(map(int, l.split()[1:])) for l in out.splitlines() if l.startswith("M")]
    A = [int(x) for x in next(l for l in out.splitlines() if l.startswith("A")).split()[1:]]
    return P, M, A, float(next(l.split()[1] for l in out.splitlines() if l.startswith("K")))


def stats(P, T):
    L = [x for p in P for x in p]; mL = st.mean(L); k2 = st.pvariance(L)
    k3 = st.mean((x - mL) ** 3 for x in L); m4 = st.mean((x - mL) ** 4 for x in L)
    C = []
    for dt in range(T // 2):
        c = st.mean((p[t] - mL) * (p[(t + dt) % T] - mL) for p in P for t in range(0, T, 2)) / k2
        C.append(c)
        if c < 0.05: break
    return dict(mean_L=mL, ratio_L2=st.mean(x * x for x in L) / mL ** 2, skewness=k3 / k2 ** 1.5, connected_quartic=(m4 - 3 * k2 * k2) / k2 ** 2,
                xi=sum(C) - 0.5, xi_over_L=(sum(C) - 0.5) / mL)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--tests", action="store_true"); ap.add_argument("--cdt", action="store_true")
    ap.add_argument("--delta", type=float, default=0.0); ap.add_argument("--sizes", default="10,20,40"); ap.add_argument("--meas", type=int, default=2000)
    a = ap.parse_args(); build()
    if a.tests:
        for T, N, d, amax in ((4, 200, 0.0, 3), (20, 2000, 0.0, 3), (50, 5000, -1.0, 4)):
            P, M, A, k4 = run(T, N, None, d, 4.0 / N, amax, 200, 50, 5, 1, check=1)
            print("checked: T %d N2 %d delta %g amax %d: %d measurements; slices are cycles, layers tile their slices in order, counts" % (T, N, d, amax, len(P)))
        # balance: windows up to 3 and up to 4 edges must give the same equilibrium at the same fixed k4
        k4 = run(10, 600, None, 0.0, 4.0 / 600, 3, 1000, 0, 5, 9)[3]
        rows = {}
        for amax in (3, 4):
            def one(seed):
                P, M, A, _ = run(10, 600, k4, 0.0, 1.0 / 600, amax, 500, 4000, 2, seed)
                s = stats(P, 10); return st.mean(m[0] for m in M), st.mean(m[1] for m in M), s["ratio_L2"]
            with ThreadPoolExecutor(2) as ex: v = list(ex.map(one, range(1, 7)))
            rows[amax] = [(st.mean(x[i] for x in v), st.stdev(x[i] for x in v) / math.sqrt(len(v))) for i in range(3)]
        z = max(abs(rows[3][i][0] - rows[4][i][0]) / math.hypot(rows[3][i][1], rows[4][i][1]) for i in range(3))
        print("balance (k4 %.4f): N2 %.1f+-%.1f vs %.1f+-%.1f, blocks %.1f+-%.1f vs %.1f+-%.1f, <L^2>/<L>^2 %.4f+-%.4f vs %.4f+-%.4f, max |z| %.1f" % (
            k4, *rows[3][0], *rows[4][0], *rows[3][1], *rows[4][1], *rows[3][2], *rows[4][2], z))
        assert z < 3.5
        print("all tests passed")
    if a.cdt:
        res = []
        for Lt in [int(x) for x in a.sizes.split(",")]:
            N = int(200 * Lt / 0.77)
            P, M, A, k4 = run(200, N, None, a.delta, 4.0 / N, 4, 600, a.meas, 2, 11)
            s = stats(P, 200); s.update(T=200, N2=N, delta=a.delta, k4=k4, blocks_fraction=st.mean(m[1] / m[0] for m in M), acceptance=A, samples=len(P))
            h = len(P) // 2; s["ratio_L2_halves"] = [stats(P[:h], 200)["ratio_L2"], stats(P[h:], 200)["ratio_L2"]]
            res.append(s)
            print("thin T 200 N2 %5d delta %4.1f: <L> %6.1f  <L^2>/<L>^2 %.3f (1.5; halves %.3f %.3f)  skew %.2f (1.41)  k4/k2^2 %.2f (3)  xi %5.1f  xi/<L> %.3f  "
                  "blocks/N2 %.3f" % (N, a.delta, s["mean_L"], s["ratio_L2"], *s["ratio_L2_halves"], s["skewness"], s["connected_quartic"], s["xi"], s["xi_over_L"],
                                      s["blocks_fraction"]), flush=True)
        json.dump(res, open(os.path.join(HERE, "results_thin2.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
