#!/usr/bin/env python3
"""PLAN_3PLUS1 Phase 1 (S23): the Fisher-matrix diagnostic of a coupling space, after James Lockwood's notes.

For an ensemble with weight exp(-sum_a g_a O_a), the Fisher information in the couplings g is the covariance of the conjugates O:
I_ab = Cov(O_a, O_b) (per unit volume here).  Lockwood's notes ("The Leech Lattice, Fisher Information, and Quartic Couplings Across Bosonic
String, Superstring, and M-Theory", Section 0.2) split a fourth moment into a disconnected Wick part built from the Fisher matrix and a
connected fourth cumulant.  Normalized, g4 = kappa_4 / kappa_2^2 of a conjugate O measures how far its distribution is from Gaussian:
  * at a continuous transition (and away from transitions) g4 -> 0 as the volume grows; I grows slowly (like L^(alpha/nu));
  * where two phases coexist (first order) the distribution has two peaks and g4 tends to a negative limit (-2 for equal weights), while
    I grows like the volume.
This is the energy-cumulant criterion of Challa, Landau, Binder, Phys. Rev. B 34, 1841 (1986), in centred form; their
B = (1 - <E^4>/<E^2>^2)/3 is printed alongside.

  python3 t16_fisher.py --bench      the textbook check: 2D q-state Potts at beta_c = ln(1 + sqrt q), q = 2 (continuous) and q = 10 (first order)
  python3 t16_fisher.py --causal FILE ... : Fisher matrix and g4 of the conjugates recorded by causal (lines "X A NS SM N4")
"""
import argparse, json, math, os, statistics as st, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))


def moments(x):
    m = st.mean(x); d = [v - m for v in x]
    k2 = st.mean(v * v for v in d); k3 = st.mean(v ** 3 for v in d); m4 = st.mean(v ** 4 for v in d)
    raw2 = st.mean(v * v for v in x); raw4 = st.mean(v ** 4 for v in x)
    return dict(mean=m, var=k2, g3=k3 / k2 ** 1.5 if k2 else 0.0, g4=(m4 - 3 * k2 * k2) / (k2 * k2) if k2 else 0.0,
                clb=(1 - raw4 / raw2 ** 2) / 3 if raw2 else 0.0)


def fisher(series, volume):
    """series: dict name -> list (same length); returns the covariance matrix per unit volume and the moments of each"""
    names = list(series)
    cov = [[(st.mean(a * b for a, b in zip(series[p], series[q])) - st.mean(series[p]) * st.mean(series[q])) / volume for q in names] for p in names]
    return dict(names=names, fisher=cov, moments={n: moments(series[n]) for n in names})


def bench():
    subprocess.run(["cc", "-O3", "-march=native", "-o", os.path.join(HERE, "potts2d"), os.path.join(HERE, "potts2d.c"), "-lm"], check=True)
    jobs = []
    for q, Ls, meas in ((2, (8, 16, 32), 100000), (10, (8, 12, 16), 400000)):
        bc = math.log(1 + math.sqrt(q))
        for L in Ls:
            for x in (-0.03, -0.02, -0.01, 0.0, 0.01):
                jobs.append((q, L, bc * (1 + x), meas))
    def one(j):
        q, L, b, meas = j
        out = subprocess.run([os.path.join(HERE, "potts2d"), str(q), str(L), "%.8f" % b, "2000", str(meas), "1"], capture_output=True, text=True, check=True).stdout
        E = [float(l.split()[1]) for l in out.splitlines() if l.startswith("E")]
        r = fisher({"E": E}, L * L); return q, L, b, r["fisher"][0][0], r["moments"]["E"]
    res = {}
    with ThreadPoolExecutor(2) as ex:
        for q, L, b, I, m in ex.map(one, jobs):
            res.setdefault((q, L), []).append((b, I, m))
    out = []
    for (q, L), rows in sorted(res.items()):
        Imax = max(rows, key=lambda r: r[1]); gmin = min(rows, key=lambda r: r[2]["g4"])
        print("q %2d L %2d: Fisher (Var E / N) max %.3f at beta %.4f;  g4 = kappa4/kappa2^2 min %+.3f at beta %.4f;  CLB B min %+.4f" % (
            q, L, Imax[1], Imax[0], gmin[2]["g4"], gmin[0], min(r[2]["clb"] for r in rows)), flush=True)
        out.append(dict(q=q, L=L, fisher_max=Imax[1], beta_fisher_max=Imax[0], g4_min=gmin[2]["g4"], beta_g4_min=gmin[0],
                        clb_min=min(r[2]["clb"] for r in rows), rows=[dict(beta=r[0], fisher=r[1], **r[2]) for r in rows]))
    json.dump(out, open(os.path.join(HERE, "results_fisher_bench.json"), "w"), indent=1)


def causal(files, out=None):
    res = {}
    for f in files:
        X = [list(map(float, l.split()[1:])) for l in open(f) if l.startswith("X ")]
        if not X: continue
        names = ["A", "NS", "SM", "N4"]
        series = {n: [x[i] for x in X] for i, n in enumerate(names)}
        series["k2s_conj"] = [3 * a + b for a, b in zip(series["NS"], series["SM"])]   # the action multiplies -k2s by 3 NS + SM
        r = fisher(series, st.mean(series["N4"]))
        res[os.path.basename(f)] = r
        m = r["moments"]
        print("%-44s I_AA %.2f I_NSNS %.2f I_k2s %.2f  g4: A %+.2f NS %+.2f k2s %+.2f  (samples %d)" % (
            os.path.basename(f), r["fisher"][0][0], r["fisher"][1][1], r["fisher"][4][4], m["A"]["g4"], m["NS"]["g4"], m["k2s_conj"]["g4"], len(X)))
    if out: json.dump(res, open(out, "w"), indent=1)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--bench", action="store_true"); ap.add_argument("--causal", nargs="*"); ap.add_argument("--out")
    a = ap.parse_args()
    if a.bench: bench()
    if a.causal: causal(a.causal, a.out)
