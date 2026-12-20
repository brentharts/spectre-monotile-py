#!/usr/bin/env python3
"""prime_zeta.py - the primes in log space: the Fourier transform of Lambda(n) / sqrt(n) peaks at the zeta zeros.

In u = ln x the explicit formula for Chebyshev's psi(x) = sum_{n <= x} Lambda(n) reads

        psi(e^u) - e^u = - sum_rho e^{rho u} / rho + ...,    rho = 1/2 + i gamma_k  (on RH),

so the prime powers, weighted by the von Mangoldt function Lambda(n) = ln p for n = p^m and balanced by
n^{-1/2} (the critical line), oscillate in u with the angular frequencies gamma_k.  The transform

        A(gamma) = | sum_{n <= N} Lambda(n) n^{-1/2} w(ln n) exp(-i gamma ln n) |

with a Hann window w on [ln 2, ln N] is the partial Dirichlet series of -zeta'/zeta at s = 1/2 + i gamma
and has a lobe at every gamma_k, of width 2 pi / ln N (the Rayleigh resolution of a record of length ln N).
This is the log-space diffraction of the primes: in prime_diffract.py the primes are compared with a lattice
and a quasicrystal on the integer line, where only the rational peaks a/q show; here, in the coordinate
the explicit formula lives in, the peaks are the zeros.

Two backends compute A(gamma): ``direct`` (the sum, chunked, fine for N up to ~10^5) and ``nufft`` (a
type-1 non-uniform FFT: finufft when installed, else a Gaussian-gridding NUFFT in numpy, Greengard-Lee, which
is tested here against the direct sum).  The zero-padded transform is sampled finer than the lobe width,
each lobe is refined by a parabola, and the report lists, for every zero gamma_k from mpmath (or a table),
the nearest peak, the offset, and the error of the consecutive spacing.  At N = 2 x 10^6 the lobes are 0.43
wide but their centres sit on the zeros to about 0.002 (the first 25 zeros, mean |offset| 0.002): the width
is the resolution, not the accuracy, once neighbouring zeros are resolved.

CLI: python3 prime_zeta.py [--n 2000000] [--backend nufft|direct] [--gamma-max 92] [--tests-only] [--no-show] [--save PNG]
"""
import argparse
import math
import sys
import time

import numpy as np

# Imaginary parts of the first 30 nontrivial zeros of zeta (Odlyzko's tables), used when mpmath is absent.
REFERENCE_GAMMAS = np.array([
    14.134725142, 21.022039639, 25.010857580, 30.424876126, 32.935061588,
    37.586178159, 40.918719012, 43.327073281, 48.005150881, 49.773832478,
    52.970321478, 56.446247697, 59.347044003, 60.831778525, 65.112544048,
    67.079810529, 69.546401711, 72.067157674, 75.704690699, 77.144840069,
    79.337375020, 82.910380854, 84.735492981, 87.425274613, 88.809111208,
    92.491899271, 94.651344041, 95.870634228, 98.831194218, 101.317851006,
])


# ------------------------------------------------------------------ the primes
def mangoldt(n_max):
    """(n = 2..n_max as float, Lambda(n)): ln p at the prime powers p^m, 0 elsewhere.  A numpy sieve:
    n_max = 10^7 takes ~ 100 MB and a second."""
    is_prime = np.ones(n_max + 1, dtype=bool)
    is_prime[:2] = False
    for k in range(2, math.isqrt(n_max) + 1):
        if is_prime[k]:
            is_prime[k * k::k] = False
    primes = np.flatnonzero(is_prime)
    lam = np.zeros(n_max + 1)
    lam[primes] = np.log(primes)
    for p in primes[primes <= math.isqrt(n_max)]:
        pk = int(p) * int(p)
        while pk <= n_max:
            lam[pk] = math.log(int(p))
            pk *= int(p)
    return np.arange(2, n_max + 1, dtype=float), lam[2:]


def balanced_weights(ns, lam, window=True):
    """Lambda(n) / sqrt(n), times a Hann window in u = ln n when ``window``; and u."""
    u = np.log(ns)
    w = lam / np.sqrt(ns)
    if window:
        t = (u - u[0]) / (u[-1] - u[0])
        w = w * (0.5 - 0.5 * np.cos(2.0 * np.pi * t))
    return u, w


# ------------------------------------------------------------------ the transforms
def direct_transform(u, w, gammas, chunk=256):
    """A(gamma) = |sum_j w_j exp(-i gamma u_j)| by the plain sum, chunked over gamma."""
    out = np.empty(len(gammas))
    for s in range(0, len(gammas), chunk):
        g = np.asarray(gammas[s:s + chunk])[:, None]
        out[s:s + chunk] = np.abs(np.exp(-1j * g * u[None, :]) @ w)
    return out


def _gaussian_gridding_nufft(x, w, n_modes, m_sp=12):
    """Type-1 NUFFT, Greengard & Lee (2004): F(k) = sum_j w_j exp(-i k x_j) for k = -n_modes/2 .. n_modes/2 - 1,
    x in [-pi, pi).  Gaussian kernel of half-width m_sp points on a grid oversampled twice; the FFT is
    divided by the kernel's Fourier transform.  Accuracy ~ 1e-6 for m_sp = 12."""
    R = 2
    mr = R * n_modes
    h = 2.0 * np.pi / mr
    tau = math.pi * m_sp / (n_modes * n_modes * R * (R - 0.5))
    grid = np.zeros(mr, dtype=complex)
    xi = (x + np.pi) / h                       # position in grid units
    m0 = np.floor(xi).astype(np.int64)
    for off in range(-m_sp + 1, m_sp + 1):
        d = (xi - (m0 + off)) * h              # distance to the grid point, in x
        np.add.at(grid, (m0 + off) % mr, w * np.exp(-d * d / (4.0 * tau)))
    G = np.fft.fft(grid)                       # G[q] = sum_m grid[m] exp(-2 pi i q m / mr), m = 0..mr-1
    # the grid point m sits at x_m = -pi + m h, so sum_m grid[m] exp(-i k x_m) = exp(i k pi) G[k mod mr]
    k = np.arange(-n_modes // 2, n_modes // 2)
    Gk = G[k % mr] * np.exp(1j * k * np.pi)
    phi_hat = math.sqrt(4.0 * np.pi * tau) * np.exp(-tau * k.astype(float) ** 2)
    return k, h * Gk / phi_hat


def nufft_transform(u, w, gamma_max, pad=8, eps=1e-9):
    """(gammas, A(gammas), backend): the transform on the grid gamma = 2 pi q / (pad * span), q >= 0, up to
    gamma_max, span = u_max - u_min; ``pad`` samples each lobe (width 2 pi / span) pad times."""
    u_min, u_max = float(u.min()), float(u.max())
    span = (u_max - u_min) * pad               # zero padding: a finer frequency grid
    x = 2.0 * np.pi * (u - u_min) / span - np.pi
    q_max = int(math.floor(gamma_max * span / (2.0 * np.pi)))
    n_modes = 1 << (2 * q_max + 16).bit_length()
    try:
        import finufft  # type: ignore
        modes = finufft.nufft1d1(x.astype(np.float64), w.astype(np.complex128), n_modes, eps=eps, isign=-1)
        k = np.arange(-n_modes // 2, n_modes // 2)
        backend = "finufft"
    except ImportError:
        k, modes = _gaussian_gridding_nufft(x, w, n_modes)
        backend = "gaussian-gridding nufft (numpy)"
    sel = (k >= 0) & (k <= q_max)
    gammas = 2.0 * np.pi * k[sel] / span
    # the modes are at x; gamma u = k (x + pi) + ... so undo the phase of the shift (it does not change |.|)
    return gammas, np.abs(modes[sel]), backend


def transform(ns, lam, gamma_max=92.0, backend="nufft", window=True, pad=8, n_direct=None):
    """(gammas, A, backend name) by either backend; the direct one on a grid of ``n_direct`` points."""
    u, w = balanced_weights(ns, lam, window)
    if backend == "direct":
        n_direct = n_direct or int(gamma_max * pad * (u[-1] - u[0]) / (2.0 * np.pi))
        gammas = np.linspace(0.0, gamma_max, n_direct)
        return gammas, direct_transform(u, w, gammas), "direct sum"
    return nufft_transform(u, w, gamma_max, pad)


# ------------------------------------------------------------------ peaks and zeros
def zeta_zeros(count=30):
    """gamma_k, k = 1..count: by mpmath when installed (count <= 30 is a second), else the table."""
    try:
        import mpmath as mp
        mp.mp.dps = 15
        return np.array([float(mp.im(mp.zetazero(k))) for k in range(1, count + 1)])
    except ImportError:
        return REFERENCE_GAMMAS[:count].copy()


def refine_peaks(gammas, amps, gamma_min=5.0, frac=0.15):
    """Local maxima of ``amps`` with gamma > gamma_min above median + frac (max - median) of that range,
    refined by a 3-point parabola; returns (positions, heights)."""
    sel = amps[gammas > gamma_min]             # the lobe of the pole at s = 1, near gamma = 0, is left out
    thr = np.median(sel) + frac * (sel.max() - np.median(sel))
    pos, hts = [], []
    for i in range(1, len(amps) - 1):
        if amps[i] >= amps[i - 1] and amps[i] > amps[i + 1] and amps[i] >= thr and gammas[i] > gamma_min:
            y0, y1, y2 = amps[i - 1], amps[i], amps[i + 1]
            den = y0 - 2.0 * y1 + y2
            dl = 0.5 * (y0 - y2) / den if abs(den) > 1e-15 else 0.0
            dl = float(np.clip(dl, -0.5, 0.5))
            pos.append(gammas[i] + dl * (gammas[i + 1] - gammas[i]))
            hts.append(y1 - 0.25 * (y0 - y2) * dl)
    return np.array(pos), np.array(hts)


def zero_report(peaks, zeros):
    """For each zero: the nearest peak, the signed offset, and the error of the spacing to the next zero."""
    rows = []
    if len(peaks) == 0:
        return rows
    near = [int(np.argmin(np.abs(peaks - g))) for g in zeros]
    for k, g in enumerate(zeros):
        p = float(peaks[near[k]])
        gap_err = float("nan")
        if k + 1 < len(zeros) and near[k + 1] != near[k]:
            gap_err = (float(peaks[near[k + 1]]) - p) - (float(zeros[k + 1]) - float(g))
        rows.append({"k": k + 1, "gamma": float(g), "peak": p, "offset": p - float(g), "gap_err": gap_err})
    return rows


def print_report(rows, resolution):
    print(f"{'k':>3} {'gamma_k':>11} {'peak':>11} {'offset':>9} {'gap err':>9}")
    print("-" * 48)
    for r in rows:
        gap = f"{r['gap_err']:+9.4f}" if math.isfinite(r["gap_err"]) else f"{'n/a':>9}"
        print(f"{r['k']:3d} {r['gamma']:11.6f} {r['peak']:11.4f} {r['offset']:+9.4f} {gap}")
    if rows:
        off = np.array([abs(r["offset"]) for r in rows])
        gaps = np.array([abs(r["gap_err"]) for r in rows if math.isfinite(r["gap_err"])])
        print("-" * 48)
        print(f"mean |offset| {off.mean():.4f}, median {np.median(off):.4f}, max {off.max():.4f}; "
              f"lobe width 2 pi / ln N = {resolution:.3f}")
        if len(gaps):
            print(f"mean |gap error| {gaps.mean():.4f}")


# ------------------------------------------------------------------ the tests
def test_mangoldt_sums_to_chebyshev_psi():
    ns, lam = mangoldt(1000)
    assert abs(lam.sum() - 996.681) < 0.01                 # psi(1000)
    assert abs(lam[(ns == np.floor(ns)) & (lam > 0) & (np.log(ns) == lam)].sum() - 956.245) < 0.01  # theta(1000)
    assert abs(lam[2 - 2] - math.log(2)) < 1e-12 and abs(lam[8 - 2] - math.log(2)) < 1e-12
    assert lam[12 - 2] == 0.0 and abs(lam[49 - 2] - math.log(7)) < 1e-12


def test_gaussian_gridding_nufft_matches_the_direct_sum():
    rng = np.random.default_rng(1)
    x = rng.uniform(-np.pi, np.pi, 3000)
    w = rng.normal(size=3000) + 1j * rng.normal(size=3000)
    k, F = _gaussian_gridding_nufft(x, w, 256)
    exact = np.exp(-1j * np.outer(k, x)) @ w
    assert np.max(np.abs(F - exact)) < 1e-5 * np.max(np.abs(exact)), np.max(np.abs(F - exact))


def test_nufft_backend_agrees_with_the_direct_transform():
    ns, lam = mangoldt(20000)
    u, w = balanced_weights(ns, lam)
    g, A, backend = nufft_transform(u, w, 60.0, pad=4)
    D = direct_transform(u, w, g)
    assert np.max(np.abs(A - D)) < 1e-6 * D.max(), (backend, np.max(np.abs(A - D)) / D.max())


def test_the_first_zero_is_the_first_lobe():
    ns, lam = mangoldt(200000)
    g, A, _ = transform(ns, lam, gamma_max=40.0)
    peaks, _ = refine_peaks(g, A, gamma_min=8.0)
    assert len(peaks) and abs(peaks[0] - 14.134725) < 0.25, peaks[:3]


def test_the_first_ten_zeros_are_found_within_the_lobe_width():
    ns, lam = mangoldt(1_000_000)
    g, A, _ = transform(ns, lam, gamma_max=52.0)
    peaks, _ = refine_peaks(g, A, gamma_min=8.0)
    rows = zero_report(peaks, REFERENCE_GAMMAS[:10])
    off = np.array([abs(r["offset"]) for r in rows])
    res = 2.0 * np.pi / math.log(1_000_000)
    assert off.max() < 0.5 * res and off.mean() < 0.2 * res, (off, res)


def test_validation():
    z = zeta_zeros(5)
    assert np.allclose(z, REFERENCE_GAMMAS[:5], atol=1e-6)


def run_tests(verbose=True):
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    failed = 0
    for t in tests:
        try:
            t()
            if verbose:
                print("ok   ", t.__name__)
        except Exception as e:  # noqa: BLE001
            failed += 1
            print("FAIL ", t.__name__, "-", e)
    print(f"{len(tests) - failed}/{len(tests)} tests passed")
    return failed == 0


# ------------------------------------------------------------------ the figure
def show_zeta(n_max=2_000_000, backend="nufft", gamma_max=92.0, save=None, show=True):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = time.perf_counter()
    ns, lam = mangoldt(n_max)
    t1 = time.perf_counter()
    g_win, A_win, name = transform(ns, lam, gamma_max, backend, window=True)
    g_raw, A_raw, _ = transform(ns, lam, gamma_max, backend, window=False)
    t2 = time.perf_counter()
    zeros = zeta_zeros(30)
    zeros = zeros[zeros <= gamma_max]
    peaks, heights = refine_peaks(g_win, A_win)
    rows = zero_report(peaks, zeros)
    res = 2.0 * np.pi / math.log(n_max)
    print(f"N = {n_max:,}: sieve {t1 - t0:.2f} s, {name} {t2 - t1:.2f} s, {len(peaks)} peaks")
    print_report(rows, res)

    fig, axes = plt.subplots(3, 1, figsize=(13, 11), dpi=150, gridspec_kw={"height_ratios": [3, 3, 2]})
    for ax, g, A, title in ((axes[0], g_raw, A_raw, r"$\Lambda(n)\,n^{-1/2}$, no window: the lobes leak into each other"),
                            (axes[1], g_win, A_win, r"$\Lambda(n)\,n^{-1/2}$, Hann window in $u = \ln n$: one lobe per zero")):
        for z in zeros:
            ax.axvline(z, color="#444444", linestyle="--", linewidth=0.7, alpha=0.6)
        ax.plot(g, A, color="#0f9d58", linewidth=0.9)
        ax.set_title(title, loc="left", fontsize=10.5, fontweight="bold")
        ax.set_ylabel(r"$|A(\gamma)|$")
        ax.set_xlim(5.0, gamma_max)                 # the lobe of the pole at s = 1 sits at gamma = 0, off scale
        ax.set_ylim(0.0, 1.25 * A[g > 8.0].max())
        ax.grid(True, alpha=0.25)
    axes[1].scatter(peaks, heights, color="#db4437", s=18, zorder=4, label="refined peaks")
    for k, z in enumerate(zeros[:6], start=1):
        axes[1].text(z + 0.3, axes[1].get_ylim()[1] * 0.9, rf"$\gamma_{{{k}}}$", fontsize=8)
    axes[1].legend(loc="upper right", fontsize=9)

    ax = axes[2]
    offs = np.array([r["offset"] for r in rows])
    lim = max(3.0 * np.abs(offs).max(), 1e-3) if len(offs) else res
    ax.axhline(0, color="#222222", linewidth=0.8)
    ax.stem([r["gamma"] for r in rows], offs, linefmt="#db4437", markerfmt="o", basefmt=" ")
    ax.set_xlim(5.0, gamma_max)
    ax.set_ylim(-lim, lim)
    ax.set_ylabel("peak - zero")
    ax.set_xlabel(r"$\gamma$  (zeros of $\zeta(1/2 + i\gamma)$ dashed)")
    ax.set_title(f"offset of each lobe's centre from the zero: mean |offset| {np.abs(offs).mean():.4f}, "
                 f"a lobe is {res:.3f} wide", loc="left", fontsize=10.5, fontweight="bold")
    ax.grid(True, alpha=0.25)
    fig.suptitle(f"The primes in log space: N = {n_max:,}, {name}, lobe width 2 pi / ln N = {res:.3f}", fontsize=12.5)
    fig.subplots_adjust(left=0.07, right=0.98, top=0.93, bottom=0.07, hspace=0.45)
    if save:
        plt.savefig(save, bbox_inches="tight")
        print("saved", save)
    if show:
        plt.show()
    plt.close(fig)
    return rows


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--n", type=int, default=2_000_000, help="use the prime powers up to N (default 2,000,000)")
    p.add_argument("--backend", choices=("nufft", "direct"), default="nufft", help="how to transform (default nufft)")
    p.add_argument("--gamma-max", type=float, default=92.0, help="top of the frequency axis (default 92)")
    p.add_argument("--skip-tests", action="store_true", help="only make the figure")
    p.add_argument("--tests-only", action="store_true", help="run the self tests and exit (no plot)")
    p.add_argument("--no-show", action="store_true", help="do not open a window (use with --save)")
    p.add_argument("--save", metavar="PNG", help="also save the figure to this file")
    a = p.parse_args(argv)
    if not a.skip_tests:
        ok = run_tests()
        if a.tests_only:
            return 0 if ok else 1
        if not ok:
            return 1
    show_zeta(a.n, a.backend, a.gamma_max, save=a.save, show=not a.no_show)
    return 0


if __name__ == "__main__":
    sys.exit(main())
