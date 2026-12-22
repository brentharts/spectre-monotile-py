#!/usr/bin/env python3
"""PLAN_3PLUS1 Phase 2: the causal-history construction in 1+1 dimensions (`causal2.c`) against exactly solved 2D CDT.

2D CDT (Ambjorn, Loll 1998; review Zohren, hep-th/0609177): the ground state of H = -L d2/dL2 - 2 d/dL + 2 Lambda L on L^2(R+, L dL) is
psi_0 ~ exp(-sqrt(2 Lambda) L), so a slice length L is distributed as L exp(-2 sqrt(2 Lambda) L): <L> = 1/sqrt(2 Lambda),
<L^2>/<L>^2 = 3/2; the gap is 2 sqrt(2 Lambda), so the correlation length of L(t) along time grows in proportion to <L> (Hausdorff dimension 2).
Tested on long histories (T = 200 >> the correlation length).

S22: the whole distribution, not only its second moment.  L exp(-c L) is a Gamma distribution of shape 2, so every cumulant is fixed:
kappa_2 / kappa_1^2 = 1/2 (that is <L^2>/<L>^2 = 3/2), skewness kappa_3 / kappa_2^(3/2) = sqrt(2), and the connected fourth cumulant
kappa_4 / kappa_2^2 = 3.  Splitting the fourth moment into its Wick part (built from the variance, i.e. the Fisher information of the
family in its linear coupling) and the connected cumulant follows James Lockwood's notes "The Leech Lattice, Fisher Information, and
Quartic Couplings Across Bosonic String, Superstring, and M-Theory" (Section 0.2), here applied to the slice-length distribution.  Also
recorded: the Fisher matrix of the couplings (k4, delta), i.e. the covariance of their conjugates (N2, sum of slice lengths) per slice.

  python3 t16_causal2.py --tests     checked runs, deep and thin steps
  python3 t16_causal2.py --cdt [--thin] [--deltas -1,-2]     the 2D comparison -> results_causal2.json
"""
import argparse, json, os, statistics as st, subprocess

HERE = os.path.dirname(os.path.abspath(__file__)); BIN = os.path.join(HERE, "causal2")


def build():
    subprocess.run(["cc", "-O3", "-march=native", "-o", BIN, os.path.join(HERE, "causal2.c"), "-lm"], check=True)


def run(T, N, d, therm, meas, every, seed, check=0, thin=0):
    out = subprocess.run([BIN, str(T), str(N), "-", str(d), str(4.0 / N), str(therm), str(meas), str(every), str(seed), str(check), str(thin)],
                         capture_output=True, text=True, check=True).stdout
    P = [list(map(int, l.split()[1:])) for l in out.splitlines() if l.startswith("P")]
    M = [list(map(int, l.split()[1:])) for l in out.splitlines() if l.startswith("M")]
    A = {l.split()[1]: [int(l.split()[2]), int(l.split()[3])] for l in out.splitlines() if l.startswith("A ")}
    return P, M, A, float(next(l.split()[1] for l in out.splitlines() if l.startswith("K")))


def cdt_point(T, N, d, thin):
    P, M, A, k4 = run(T, N, d, 600, 1200, 4, 11, thin=thin)
    L = [x for p in P for x in p]; mL = st.mean(L); var = st.pvariance(L)
    C = []
    for dt in range(T // 2):
        c = st.mean((p[t] - mL) * (p[(t + dt) % T] - mL) for p in P for t in range(0, T, 2)) / var
        C.append(c)
        if c < 0.05: break
    h = len(P) // 2
    k2 = var; k3 = st.mean((x - mL) ** 3 for x in L); m4 = st.mean((x - mL) ** 4 for x in L); k4c = m4 - 3 * k2 * k2
    S = [sum(p) for p in P]; N2s = [m[0] for m in M]
    cov = lambda a, b: st.mean(x * y for x, y in zip(a, b)) - st.mean(a) * st.mean(b)
    fisher = [[cov(N2s, N2s) / T, cov(N2s, S) / T], [cov(S, N2s) / T, cov(S, S) / T]]
    return dict(T=T, N2=N, delta=d, thin=thin, k4=k4, mean_L=mL, ratio_L2=st.mean(x * x for x in L) / mL ** 2,
                skewness=k3 / k2 ** 1.5, connected_quartic=k4c / k2 ** 2, wick_part=3.0, fisher_per_slice_k4_delta=fisher,
                ratio_L2_halves=[st.mean(x * x for p in q for x in p) / st.mean(x for p in q for x in p) ** 2 for q in (P[:h], P[h:])],
                xi=sum(C) - 0.5, xi_over_L=(sum(C) - 0.5) / mL, moves_fraction=st.mean(m[1] / m[0] for m in M), acceptance=A)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--tests", action="store_true"); ap.add_argument("--cdt", action="store_true")
    ap.add_argument("--thin", action="store_true"); ap.add_argument("--deltas", default="-1,-2")
    a = ap.parse_args(); build()
    if a.tests:
        for thin in (0, 1):
            for T, N, d in ((6, 300, 0.0), (20, 2000, -1.0), (40, 4000, -2.0)):
                P, M, A, k4 = run(T, N, d, 200, 100, 10, 2, check=1, thin=thin)
                print("checked (%s steps): T %d N2 %d delta %g: %d measurements; every slice one cycle, every step reaches the next slice, flags, "
                      "strict rules%s" % ("thin" if thin else "deep", T, N, d, len(P), ", moves of a step independent" if thin else ""))
        print("all tests passed")
    if a.cdt:
        res = []
        for d in [float(x) for x in a.deltas.split(",")]:
            for L in (10, 20, 40):
                f = 0.5 if d > -1.5 else 0.18
                r = cdt_point(200, int(200 * L / (1 - f)), d, int(a.thin)); res.append(r)
                print("%s T 200 N2 %5d delta %4.1f: <L> %6.1f  <L^2>/<L>^2 %.3f (1.5)  skew %.2f (1.41)  k4/k2^2 %.2f (3)  xi %5.1f  xi/<L> %.3f  "
                      "moves/N2 %.3f" % ("thin" if a.thin else "deep", r["N2"], d, r["mean_L"], r["ratio_L2"], r["skewness"], r["connected_quartic"], r["xi"],
                                         r["xi_over_L"], r["moves_fraction"]), flush=True)
        json.dump(res, open(os.path.join(HERE, "results_causal2.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
