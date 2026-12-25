"""S34: the effective transfer matrix of thin 3+1 histories from two-slice systems (after Ambjorn, Gizbert-Studnicki,
Goerlich, Jurkiewicz, "The transfer matrix in four-dimensional CDT", JHEP 09 (2012) 017, arXiv:1205.3791).

With T = 2 the two steps join the same two slices, so the probability of the slice volumes is

    P(n, m)  proportional to  <n| M |m> <m| M |n> = <n|M|m>^2          (M symmetric: reversing a layer is a bijection).

In CDT's de Sitter phase  -ln <n|M|m> = (n - m)^2 / (Gamma (n + m)) + mu ((n + m) / 2)^(1/3) - lambda (n + m) / 2,
and the kinetic term with the N^(1/3) potential is what gives the cos^3 blob with extent N4^(1/4).
Here the same two things are measured, for T = 2 and for longer chains of slices:

  kinetic term     Var(n - m | s = n + m) = Gamma s / 4 if the form holds (the factor 4: P is M squared)
  potential        through its derivative.  With the volume term eps (N4 - N4bar)^2 a run at fixed k4 settles where
                       d ln Z_T / dN4 = k4c(N4) = k4 + 2 eps (<N4> - N4bar),
                   so a ladder of N4bar gives k4c as a function of the volume.  A potential term mu N^(1/3) per slice gives
                   k4c(N4) = lambda - c N4^(-2/3); an entropy exponent (a term in ln N4) gives c / N4.
                   Fit:  k4c = lambda + c N4^(-p)  with p = 2/3, p = 1, and p free.

  python3 t16_tm2.py run DIR [--T 2 --k2t 0.5 --delta -1.5 --k4 6.90]
  python3 t16_tm2.py analyse DIR [--out results_tm2.json]
  python3 t16_tm2.py scan DIR --points 0:0.5:-1.5,2:0.5:-1.5,... [--out results_tm2_scan.json]     (k2s:k2t:delta)
"""
import argparse, json, math, os, re, statistics as st, subprocess, sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LADDER = [(60, 400000), (100, 400000), (150, 300000), (220, 300000), (300, 200000), (450, 200000), (600, 150000), (900, 100000), (1200, 80000), (1800, 60000)]   # N4bar, sweeps


def eps_of(N): return 4.0 / N


SCAN_LADDER = [(100, 300000), (200, 200000), (400, 120000), (800, 80000), (1600, 50000)]


def pilot(T, k2s, k2t, delta, k4guess, N=300, sweeps=40000, seed=5):
    """k4c of a small system from one run at a guessed k4 (iterated once if the guess was far)"""
    env = dict(os.environ, CAUSAL_THIN="1", CAUSAL_DELTA=str(delta)); k4 = k4guess
    for it in range(3):
        r = subprocess.run([os.path.join(HERE, "causal"), str(T), str(N), str(k2s), str(k2t), str(k4), str(eps_of(N)), str(sweeps // 4), str(sweeps), "4", "0", "0", str(seed), "0", "5"],
                           env=env, capture_output=True, text=True)
        M = [int(l.split()[1]) for l in r.stdout.splitlines() if l.startswith("M ")]; M = M[len(M) // 4:]
        new = k4 + 2 * eps_of(N) * (st.mean(M) - N)
        if abs(new - k4) < 0.3: return new
        k4 = new
    return k4


def run(d, T, k2t, delta, k4, k2s=1.0, seed=5, jobs=2, ladder=None):
    os.makedirs(d, exist_ok=True)
    env = dict(os.environ, CAUSAL_THIN="1", CAUSAL_DELTA=str(delta), CAUSAL_HINGE="1"); todo = list(ladder or LADDER); live = []
    while todo or live:
        while todo and len(live) < jobs:
            N, sw = todo.pop(0); path = os.path.join(d, "w_%d.txt" % N)
            cmd = "%s %d %d %g %g %g %g %d %d 4 0 0 %d 0 5 | grep -E '^(M|P|K|J) ' > %s" % (os.path.join(HERE, "causal"), T, N, k2s, k2t, k4, eps_of(N), sw // 10, sw, seed, path)
            live.append(subprocess.Popen(cmd, shell=True, env=env))
        live[0].wait(); live = [p for p in live if p.poll() is None]


def load(path):
    N = int(re.search(r"(?:w_|_N)(\d+)", os.path.basename(path)).group(1)); M = []; P = []; k4 = None
    for l in open(path):
        if not l.endswith("\n") or len(l.split()) < 2: continue          # a partial last line of a run still going
        if l.startswith("M "): M.append(int(l.split()[1]))
        elif l.startswith("P "): P.append(tuple(map(int, l.split()[1:])))
        elif l.startswith("K "): k4 = float(l.split()[1])
    n = min(len(M), len(P)); w = min(len(p) for p in P[:n]); M = np.array(M[:n]); P = np.array([p for p in P[:n] if len(p) == len(P[0])][:n]); M = M[:len(P)]
    return N, M, P, k4


def tau_int(x):
    x = x - x.mean(); nfft = 1 << int(np.ceil(np.log2(2 * len(x)))); F = np.fft.rfft(x, nfft); ac = np.fft.irfft(F * np.conj(F))[:len(x) // 4]; ac /= ac[0]
    return 0.5 + float(sum(ac[1:next((i for i in range(1, len(ac)) if ac[i] < 0.05), len(ac))]))


def analyse(d, out, skip=0.2, blocks=10, lo_list=(0, 2)):
    pts = []; kin = []
    for f in sorted((x for x in os.listdir(d) if x.startswith("w_")), key=lambda x: int(re.search(r"\d+", x).group())):
        N, M, P, k4 = load(os.path.join(d, f)); k = int(len(M) * skip); M = M[k:].astype(float); P = P[k:]; T = P.shape[1]
        e = eps_of(N); B = [b.mean() for b in np.array_split(M, blocks)]
        k4c = k4 + 2 * e * (M.mean() - N); err = 2 * e * float(np.std(B)) / math.sqrt(blocks); tau = tau_int(M)
        s = (P[:, 0] + P[:, 1]).astype(float); dd = (P[:, 0] - P[:, 1]).astype(float)
        vb = [float(np.var(b)) for b in np.array_split(dd, blocks)]
        pts.append(dict(N4bar=N, T=T, k4=k4, mean_N4=float(M.mean()), k4c=float(k4c), k4c_err=err, tau_samples=tau, samples=len(M), slice_mean=float(P.mean()),
                        moves_fraction=float(1 - P.sum(axis=1).mean() / M.mean())))
        kin.append(dict(N4bar=N, s=float(s.mean()), var=float(np.var(dd)), var_err=float(np.std(vb) / math.sqrt(blocks)), excess_kurtosis=float(((dd - dd.mean()) ** 4).mean() / np.var(dd) ** 2 - 3)))
        if out: print("N4bar %5d: <N4> %7.1f  k4c %.4f +- %.4f  tau %5.0f samples of %d  slice %.0f  Var(n-m) %.0f +- %.0f (Var / s %.2f)" % (
            N, M.mean(), k4c, err, tau, len(M), P.mean(), kin[-1]["var"], kin[-1]["var_err"], kin[-1]["var"] / kin[-1]["s"]))
    x = np.array([p["mean_N4"] for p in pts]); y = np.array([p["k4c"] for p in pts]); e = np.array([max(p["k4c_err"], 5e-4) for p in pts])
    def fit(pw, lo=0):
        X = np.vstack([np.ones(len(x) - lo), x[lo:] ** (-pw)]).T; sol = np.linalg.lstsq(X / e[lo:, None], y[lo:] / e[lo:], rcond=None)[0]
        chi2 = float(((((X @ sol) - y[lo:]) / e[lo:]) ** 2).sum()); return dict(p=pw, lam=float(sol[0]), c=float(sol[1]), chi2=chi2, dof=len(x) - lo - 2)
    res = dict(points=pts, kinetic=kin, fits={})
    for lo in lo_list:
        tag = "all" if lo == 0 else "N4bar >= %d" % pts[lo]["N4bar"]
        free = min((fit(q / 50, lo) for q in range(10, 126)), key=lambda r: r["chi2"])
        res["fits"][tag] = {"p = 2/3 (N^(1/3) potential)": fit(2 / 3, lo), "p = 1 (ln N)": fit(1.0, lo), "p = 1/2": fit(0.5, lo), "p free": free}
        for name, r in res["fits"][tag].items():
            if out: print("k4c = lambda + c N4^(-p), %-12s %-28s lambda %.4f  c %+.3f  chi2/dof %.2f%s" % (tag, name, r["lam"], r["c"], r["chi2"] / max(1, r["dof"]), "  (p = %.2f)" % r["p"] if name == "p free" else ""))
    sx = np.array([k["s"] for k in kin]); vx = np.array([k["var"] for k in kin]); ve = np.array([max(k["var_err"], 1e-6) for k in kin])
    A = np.vstack([sx, np.ones_like(sx)]).T; sol = np.linalg.lstsq(A / ve[:, None], vx / ve, rcond=None)[0]; pl = np.polyfit(np.log(sx), np.log(vx), 1)
    res["kinetic_fit"] = dict(Gamma=float(4 * sol[0]), s0=float(-sol[1] / sol[0]), power=float(pl[0]))
    if out: print("kinetic term: Var(n - m) = (Gamma / 4)(s - s0): Gamma %.2f, s0 %.1f; as a power law Var ~ s^%.3f; excess kurtosis %.2f to %.2f" % (
        res["kinetic_fit"]["Gamma"], res["kinetic_fit"]["s0"], pl[0], min(k["excess_kurtosis"] for k in kin), max(k["excess_kurtosis"] for k in kin)))
    X = np.vstack([np.ones(len(x)), x ** (-2 / 3)]).T / e[:, None]; cov = np.linalg.inv(X.T @ X); sol = cov @ X.T @ (y / e)
    res["c_two_thirds"] = dict(lam=float(sol[0]), c=float(sol[1]), c_err=float(math.sqrt(cov[1, 1])), spread=float(y.max() - y.min()))
    if out: json.dump(res, open(out, "w"), indent=1)
    return res


def compose(files, out, skip=0.2, blocks=10):
    """Composition test (BOOK_INSIGHTS Section 2).  If the weight of a periodic chain of T slices is a product of two-slice kernels
    with the kinetic term (n - m)^2 / (Gamma (n + m)), then for small fluctuations about equal slices of mean size nbar

        Var(n_i - n_{i+d}) = Gamma nbar d (T - d) / T          (a random-walk bridge on the circle),

    with one Gamma for every T and every separation d.  Reported: Gamma_eff(d) = Var(n_i - n_{i+d}) T / (nbar d (T - d))."""
    res = {}
    for f in files:
        N, M, P, k4 = load(f); k = int(len(M) * skip); P = P[k:].astype(float); T = P.shape[1]; nbar = P.mean(); row = {}
        for d in range(1, T // 2 + 1):
            D = np.concatenate([P[:, i] - P[:, (i + d) % T] for i in range(T if 2 * d != T else T // 2)]) if False else None
            vals = []; vb = []
            for part in np.array_split(P, blocks):
                v = np.mean([np.var(part[:, i] - part[:, (i + d) % T]) for i in range(T)]); vb.append(v * T / (nbar * d * (T - d)))
            row[d] = (float(np.mean(vb)), float(np.std(vb) / math.sqrt(blocks)))
        # mode by mode: <|n_k|^2> / nbar with n_k = sum_t (n_t - mean) e^(2 pi i k t / T) / sqrt(T).  A nearest-slice kinetic kernel gives
        # Gamma / (2 lambda_k), lambda_k = 2 - 2 cos(2 pi k / T); independent noise on each slice gives the same value at every k.
        F = np.fft.fft(P - P.mean(axis=1, keepdims=True), axis=1) / math.sqrt(T); spec = {}
        for kk in range(1, T // 2 + 1):
            bl = [float(np.mean(np.abs(b[:, kk]) ** 2)) / nbar for b in np.array_split(F, blocks)]
            spec[str(kk)] = dict(value=float(np.mean(bl)), err=float(np.std(bl) / math.sqrt(blocks)), lam=float(2 - 2 * math.cos(2 * math.pi * kk / T)))
        tau = tau_int(P[:, 0] - P[:, 1])
        rel = float(np.std(P[:, 0] - P.mean(axis=1)) / nbar)
        res[os.path.basename(f)] = dict(T=T, nbar=float(nbar), gamma_eff={str(d): v for d, v in row.items()}, spectrum=spec, tau_samples=tau, samples=len(P), relative_fluctuation=rel,
                                        min_slice=float(P.min()), k4=k4)
        print("T %d  nbar %.0f  Gamma_eff(d): %s   (rel. fluctuation of a slice %.2f, smallest slice seen %.0f, tau %.0f of %d samples)" % (
            T, nbar, "  ".join("d=%d: %.2f +- %.2f" % (d, v[0], v[1]) for d, v in row.items()), rel, P.min(), tau, len(P)))
        print("      spectrum <|n_k|^2>/nbar, k = 1..%d: %s" % (T // 2, "  ".join("%.2f" % spec[str(kk)]["value"] for kk in range(1, T // 2 + 1))))
    if out: json.dump(res, open(out, "w"), indent=1)
    return res


def hinge(dirs, out, skip=0.2, blocks=10):
    """BOOK_INSIGHTS 4B: the hinge sum h2 = sum over the edges of a slice of (degree - 4)^2 against the slice size n, from two-slice
    ladders (J lines).  A round cubulated three-sphere has h2 = 16 n^(1/3); a slice with a fixed density of hinges has h2 ~ n.
    Fit per ladder: h2 = a n + b n^(1/3).  With the term g * h2 in the action, g * b is what it adds to the N^(1/3) potential, to
    first order in g.  Also k4c per volume, with the spread between the directories given (different seeds) as its error."""
    res = {}
    by = {}
    for d in dirs:
        for f in sorted(os.listdir(d)):
            if not f.startswith("w_"): continue
            path = os.path.join(d, f); N, M, P, k4 = load(path); J = [tuple(map(int, l.split()[1:3])) for l in open(path) if l.startswith("J ") and l.endswith("\n") and len(l.split()) == 3]
            k = int(len(M) * skip); M = M[k:].astype(float); J = np.array(J[int(len(J) * skip):], float); T = P.shape[1]
            by.setdefault(N, []).append(dict(k4c=k4 + 2 * eps_of(N) * (M.mean() - N), n=float(J[:, 1].mean() / T), h2=float(J[:, 0].mean() / T),
                                             h2_err=float(np.std([b[:, 0].mean() / T for b in np.array_split(J, blocks)]) / math.sqrt(blocks)), moves=float(1 - P[k:].sum(axis=1).mean() / M.mean())))
    rows = []
    for N in sorted(by):
        r = by[N]; kc = [x["k4c"] for x in r]
        rows.append(dict(N4bar=N, n=float(np.mean([x["n"] for x in r])), h2=float(np.mean([x["h2"] for x in r])), h2_spread=float(np.std([x["h2"] for x in r])) if len(r) > 1 else r[0]["h2_err"],
                         k4c=float(np.mean(kc)), k4c_spread=float(abs(kc[0] - kc[-1]) / 2) if len(kc) > 1 else None, moves=float(np.mean([x["moves"] for x in r])), runs=len(r)))
        q = rows[-1]; print("N4bar %5d: slice n %6.1f  h2 %8.1f +- %.1f  h2/n %.3f  round sphere 16 n^(1/3) = %.1f  k4c %.4f +- %s  moves %.3f" % (
            N, q["n"], q["h2"], q["h2_spread"], q["h2"] / q["n"], 16 * q["n"] ** (1 / 3), q["k4c"], "%.4f" % q["k4c_spread"] if q["k4c_spread"] is not None else "-", q["moves"]))
    n = np.array([q["n"] for q in rows]); h = np.array([q["h2"] for q in rows]); e = np.array([max(q["h2_spread"], 0.002 * q["h2"]) for q in rows])
    X = np.vstack([n, n ** (1 / 3)]).T / e[:, None]; cov = np.linalg.inv(X.T @ X); sol = cov @ X.T @ (h / e); chi2 = float((((X * e[:, None]) @ sol - h) / e) @ (((X * e[:, None]) @ sol - h) / e))
    X3 = np.vstack([n, n ** (1 / 3), np.ones_like(n)]).T / e[:, None]; sol3 = np.linalg.lstsq(X3, h / e, rcond=None)[0]
    print("fit h2 = a n + b n^(1/3): a %.4f +- %.4f  b %+.2f +- %.2f  chi2/dof %.1f   (with a constant: a %.4f b %+.2f const %+.1f)" % (sol[0], math.sqrt(cov[0, 0]), sol[1], math.sqrt(cov[1, 1]), chi2 / max(1, len(n) - 2), *sol3))
    x = np.array([q["N4bar"] for q in rows], float); y = np.array([q["k4c"] for q in rows]); ke = np.array([max(q["k4c_spread"] or 0.01, 0.003) for q in rows])
    Xk = np.vstack([np.ones(len(x)), x ** (-2 / 3)]).T / ke[:, None]; ck = np.linalg.inv(Xk.T @ Xk); sk = ck @ Xk.T @ (y / ke)
    print("k4c = lambda + c N4^(-2/3) with the spread between seeds as error: c %+.2f +- %.2f" % (sk[1], math.sqrt(ck[1, 1])))
    res = dict(rows=rows, a=float(sol[0]), a_err=float(math.sqrt(cov[0, 0])), b=float(sol[1]), b_err=float(math.sqrt(cov[1, 1])), chi2_dof=chi2 / max(1, len(n) - 2), c=float(sk[1]), c_err=float(math.sqrt(ck[1, 1])))
    if out: json.dump(res, open(out, "w"), indent=1)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["run", "analyse", "scan", "compose", "hinge", "ladder"]); ap.add_argument("dir", nargs="+")
    ap.add_argument("--points", default="", help="scan: k2s:k2t:delta, comma separated"); ap.add_argument("--k2s", type=float, default=1.0)
    ap.add_argument("--T", type=int, default=2); ap.add_argument("--k2t", type=float, default=0.5); ap.add_argument("--delta", type=float, default=-1.5); ap.add_argument("--k4", type=float, default=6.90)
    ap.add_argument("--out", default="results_tm2.json"); ap.add_argument("--seed", type=int, default=5)
    a = ap.parse_args()
    if a.cmd == "compose": compose(a.dir, a.out); sys.exit(0)
    if a.cmd == "hinge": hinge(a.dir, a.out); sys.exit(0)
    a.dir = a.dir[0]
    if a.cmd == "scan":
        # two-slice scan of couplings: pilot for k4c, then a short ladder of volumes; one line per coupling
        allres = {}
        for pt_ in a.points.split(","):
            k2s, k2t, delta = map(float, pt_.split(":")); d = os.path.join(a.dir, "s%g_t%g_d%g" % (k2s, k2t, delta))
            if not os.path.exists(os.path.join(d, "w_1600.txt")):
                k4 = pilot(a.T, k2s, k2t, delta, 2.6 + 3 * k2s - 0.82 * delta); print("k2s %g k2t %g delta %g: pilot k4c %.3f" % (k2s, k2t, delta, k4), flush=True)
                run(d, a.T, k2t, delta, round(k4, 3), k2s=k2s, ladder=SCAN_LADDER)
            r = analyse(d, None, lo_list=(0,)); allres[pt_] = r
            print("SCAN k2s %g k2t %g delta %g: k4c %s  spread %.3f  c(N^-2/3) %+.2f +- %.2f  Gamma %.1f (power %.2f)  moves %.3f" % (
                k2s, k2t, delta, " ".join("%.3f" % p["k4c"] for p in r["points"]), r["c_two_thirds"]["spread"], r["c_two_thirds"]["c"], r["c_two_thirds"]["c_err"],
                r["kinetic_fit"]["Gamma"], r["kinetic_fit"]["power"], r["points"][-1]["moves_fraction"]), flush=True)
        json.dump(allres, open(a.out, "w"), indent=1)
    elif a.cmd == "ladder":      # the five-volume ladder at these couplings (and CAUSAL_G, CAUSAL_MU from the environment), k4 from a pilot
        k4 = a.k4 if a.k4 > 0 and "--k4" in sys.argv else pilot(a.T, a.k2s, a.k2t, a.delta, 2.6 + 3 * a.k2s - 0.82 * a.delta, seed=a.seed)
        run(a.dir, a.T, a.k2t, a.delta, round(k4, 3), k2s=a.k2s, seed=a.seed, ladder=SCAN_LADDER)
    elif a.cmd == "run": run(a.dir, a.T, a.k2t, a.delta, a.k4, k2s=a.k2s)
    else: analyse(a.dir, a.out)
