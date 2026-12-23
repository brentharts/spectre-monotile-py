#!/usr/bin/env python3
"""PLAN_3PLUS1 Phase 2b (S25): the exact transfer matrix of thin 1+1 cubical histories.

A thin layer is a cyclic word of blocks P (1 -> 1), B1 (1 -> 3), B2 (2 -> 2), B3 (3 -> 1) on the slice below.  For unmarked slices (as the
Monte Carlo samples them) a periodic history of T layers has weight Tr prod_t M(L_t, L_{t+1}) with

    M(L, L') = x^{L'} * sum over block tilings of a marked L-cycle with total output L' of y^{#B},     x = exp(-(k4 + delta)), y = exp(-k4)

(marking each slice multiplies by prod L_t and A(L, L') = M(L, L') L' for marked slices, so the marks cancel).  Tilings of a marked
cycle: the block covering position 0 can sit at any of its in_b offsets, the rest is a linear tiling.  Slices of fewer than 3 edges are
excluded.  For T -> infinity a slice length is distributed as P(L) = l(L) r(L) / sum, with l, r the left and right leading eigenvectors;
the correlation length along time is 1 / ln(lambda_0 / |lambda_1|).  Every block changes the length by an even amount, so the parity of a
slice never changes: M splits into an odd and an even sector, and a history stays in one (the Monte Carlo, started from triangles, in the
odd one).  Everything is computed within one sector (default odd).  Compared with 2D CDT: <L^2>/<L>^2 = 3/2, skewness sqrt(2),
kappa4/kappa2^2 = 3 (the Wick/connected split after J. Lockwood's notes), xi proportional to <L>.

  python3 t16_transfer.py --k4 0.63 [--delta 0] [--lmax 400]
  python3 t16_transfer.py --approach [--delta 0]     scan k4 down toward k4_c -> results_transfer.json
"""
import argparse, json, math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BLOCKS = [(1, 1, 0), (1, 3, 1), (2, 2, 1), (3, 1, 1)]   # (in, out, is a move square)


def transfer(k4, delta, lmax):
    x, y = math.exp(-(k4 + delta)), math.exp(-k4)
    omax = 3 * lmax
    lin = np.zeros((lmax + 1, omax + 1)); lin[0, 0] = 1.0                 # linear tilings: lin[n][o] = sum of y^#B over tilings of n inputs with o outputs
    for n in range(1, lmax + 1):
        for (i, o, b) in BLOCKS:
            if n >= i: lin[n, o:] += (y if b else 1.0) * lin[n - i, :omax + 1 - o]
    cyc = np.zeros((lmax + 1, omax + 1))
    for n in range(3, lmax + 1):
        for (i, o, b) in BLOCKS:
            if n >= i: cyc[n, o:] += i * (y if b else 1.0) * lin[n - i, :omax + 1 - o]
    M = np.zeros((lmax + 1, lmax + 1))
    for L in range(3, lmax + 1):
        for Lp in range(3, lmax + 1):
            M[L, Lp] = cyc[L, Lp] * x ** Lp
    return M


def symmetric(k4, delta, lmax, parity):
    """S(L, L') = A(L, L') x^((L + L')/2) / sqrt(L L'), with A(L, L') = n(L, L') L' the layer count between marked cycles.  A is
    symmetric (reversing a layer in time, B1 <-> B3, is a bijection), so S is symmetric and similar to M (S = D M D^-1,
    D = diag(L^(-1/2) x^(L/2))): same spectrum, and P(L) = psi_0(L)^2 for its leading eigenvector.  Stable near k4_c."""
    x, y = math.exp(-(k4 + delta)), math.exp(-k4)
    # each block carries its own weight y^[move] x^out, which keeps the entries of order one near k4_c (no overflow); the factor
    # x^((L + L')/2) of S is then x^((L - L')/2) times the x^L' already inside
    wts = [(i, o, (y if b else 1.0) * x ** o) for (i, o, b) in BLOCKS]
    lin = np.zeros((lmax + 1, 3 * lmax + 1)); lin[0, 0] = 1.0
    for n in range(1, lmax + 1):
        for (i, o, wb) in wts:
            if n >= i: lin[n, o:] += wb * lin[n - i, :3 * lmax + 1 - o]
    idx = [L for L in range(3, lmax + 1) if L % 2 == parity]
    A = np.zeros((len(idx), len(idx)))
    Lp_arr = np.array(idx, dtype=float)
    for a_, L in enumerate(idx):
        cyc = np.zeros(3 * lmax + 1)
        for (i, o, wb) in wts:
            if L >= i: cyc[o:] += i * wb * lin[L - i, :3 * lmax + 1 - o]
        A[a_, :] = cyc[idx] * Lp_arr * x ** ((L - Lp_arr) / 2) / np.sqrt(L * Lp_arr)
    return idx, A


def analyse(k4, delta=0.0, lmax=400, parity=1):
    idx, S = symmetric(k4, delta, lmax, parity)
    asym = float(np.abs(S - S.T).max() / np.abs(S).max())
    w, V = np.linalg.eigh(0.5 * (S + S.T)); order = np.argsort(-np.abs(w)); lam0 = w[order[0]]
    p = V[:, order[0]] ** 2; p /= p.sum(); Ls = np.array(idx, dtype=float)
    m = (p * Ls).sum(); k2 = (p * (Ls - m) ** 2).sum(); k3 = (p * (Ls - m) ** 3).sum(); m4 = (p * (Ls - m) ** 4).sum()
    lam1 = abs(w[order[1]])
    w = w.astype(complex)
    tail = p[-20:].sum()
    return dict(k4=k4, delta=delta, lmax=lmax, parity=parity, asymmetry=asym, lambda1=float(lam1), lambda1_real=float(w[order[1]].real), lambda1_imag=float(w[order[1]].imag), lambda0=float(lam0), mean_L=float(m), ratio_L2=float((p * Ls ** 2).sum() / m ** 2),
                skewness=float(k3 / k2 ** 1.5), connected_quartic=float((m4 - 3 * k2 * k2) / k2 ** 2), xi=float(1 / math.log(abs(lam0) / lam1)),
                xi_over_L=float(1 / math.log(abs(lam0) / lam1) / m), truncation_tail=float(tail))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--k4", type=float); ap.add_argument("--delta", type=float, default=0.0)
    ap.add_argument("--lmax", type=int, default=400); ap.add_argument("--approach", action="store_true")
    a = ap.parse_args()
    fmt = "k4 %.5f: lambda0 %.6f  <L> %7.2f  <L^2>/<L>^2 %.4f (1.5)  skew %.3f (1.414)  k4/k2^2 %.3f (3)  xi %7.2f  xi/<L> %.4f  tail %.1e"
    if a.k4 is not None:
        r = analyse(a.k4, a.delta, a.lmax)
        print(fmt % (r["k4"], r["lambda0"], r["mean_L"], r["ratio_L2"], r["skewness"], r["connected_quartic"], r["xi"], r["xi_over_L"], r["truncation_tail"]))
    if a.approach:
        res = []
        for k4 in (0.70, 0.66, 0.64, 0.63, 0.625, 0.622, 0.6205, 0.6195, 0.619):
            r = analyse(k4, a.delta, a.lmax); res.append(r)
            print(fmt % (r["k4"], r["lambda0"], r["mean_L"], r["ratio_L2"], r["skewness"], r["connected_quartic"], r["xi"], r["xi_over_L"], r["truncation_tail"]), flush=True)
        json.dump(res, open(os.path.join(HERE, "results_transfer.json"), "w"), indent=1)
