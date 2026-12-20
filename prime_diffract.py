#!/usr/bin/env python3
"""prime_diffract.py - one-dimensional diffraction: a periodic lattice, a Fibonacci chain, the primes, and the Spectre.

Four signals, four spectra I(f) = |sum_n s_n exp(-2 pi i f n)|^2 / N, intensity per site:

  1. a periodic lattice (every ``period``-th integer): Bragg peaks at f = m / period;
  2. the Fibonacci chain (0 -> 01, 1 -> 0, mapped to +-1 about its mean): a quasicrystal, sharp peaks at
     the golden-ratio positions f = {m / phi} and no period at all;
  3. the indicator of the primes 1_P(n), raw and detrended by the prime-number density 1 / ln n.  The primes
     are not structureless: sum_{p <= N} exp(-2 pi i p a/q) ~ (mu(q) / phi(q)) pi(N) (the Ramanujan sum, by
     Dirichlet's theorem), so there are peaks at the rationals a/q with squarefree q - at 1/2, 1/3, 1/5, 1/6
     but none at 1/4 - whose intensity per site grows like N / ln^2 N, a logarithm short of a Bragg peak;
  4. the Spectre monotile: the structure factor of the tile centroids of a substitution patch
     (spectre_patch), cut along the direction of its strongest peak, against |k| in cycles per mean tile
     spacing d = sqrt(area of one tile): Bragg peaks at one cycle per tile spacing, growing with the patch.

The test: when the sample is 4 times longer the peak intensity per site is 4 times larger for the lattice, the
Fibonacci chain and the Spectre (Bragg peaks), and 4 (ln N / ln 4N)^2 times larger for the primes.  The circle
sieve (prime_sieve.py) is the prime side of that picture: the periodic chains are the lattices and give the
peaks at a/q, the primes are what they leave.

CLI: python3 prime_diffract.py [--n 4096] [--period 6] [--levels 4] [--tests-only] [--no-show] [--save PNG]
"""
import argparse
import math
import sys

import numpy as np

PHI = (1.0 + math.sqrt(5.0)) / 2.0


# ------------------------------------------------------------------ the signals
def sieve_primes(n_max):
    """Boolean mask, mask[n] is True iff n is prime (n = 0..n_max)."""
    is_prime = np.zeros(n_max + 1, dtype=bool)
    if n_max >= 2:
        is_prime[2:] = True
        for k in range(2, math.isqrt(n_max) + 1):
            if is_prime[k]:
                is_prime[k * k::k] = False
    return is_prime


def fibonacci_word(length):
    """The Fibonacci substitution word 0 -> 01, 1 -> 0, as a string of at least ``length`` letters."""
    seq = "0"
    while len(seq) < length:
        seq = "".join("01" if ch == "0" else "0" for ch in seq)
    return seq[:length]


def fibonacci_chain(length):
    """The Fibonacci word as +-1, mean removed."""
    arr = np.array([1.0 if ch == "0" else -1.0 for ch in fibonacci_word(length)])
    return arr - arr.mean()


def lattice_signal(n_max, period):
    s = ((np.arange(n_max) % period) == 0).astype(float)
    return s - s.mean()


def prime_signals(n_max):
    """(raw indicator 1_P(n), detrended 1_P(n) - 1/ln n with the mean removed), n = 1..n_max."""
    ns = np.arange(1, n_max + 1, dtype=float)
    raw = sieve_primes(n_max)[1:].astype(float)
    det = raw - 1.0 / np.log(np.maximum(ns, 2.0))
    return raw, det - det.mean()


# ------------------------------------------------------------------ the spectra
def diffraction_1d(signal, freqs, chunk=512):
    """I(f) = |sum_n signal[n] exp(-2 pi i f n)|^2 / N on an arbitrary grid of f (cycles per step)."""
    n = np.arange(len(signal), dtype=float)
    out = np.empty(len(freqs))
    for s in range(0, len(freqs), chunk):
        f = np.asarray(freqs[s:s + chunk], dtype=float)
        ft = np.exp(-2j * np.pi * np.outer(f, n)) @ signal
        out[s:s + chunk] = np.abs(ft) ** 2 / len(signal)
    return out


def spectre_centroids(levels=3, a=1.0, b=1.0):
    """(centroids (N, 2) of the tiles of a Spectre substitution patch, mean tile spacing d)."""
    import spectre_operator as so
    import spectre_patch as sp
    patch = sp.SpectrePatch(levels, a, b)
    C = np.array([poly.mean(axis=0) for poly in patch.polygons()])
    return C, math.sqrt(so.spectre_area(a, b))


def structure_factor(points, k, chunk=4096):
    """|sum_j exp(i k.x_j)|^2 / N for k of shape (..., 2)."""
    flat = np.asarray(k, dtype=float).reshape(-1, 2)
    S = np.zeros(len(flat), dtype=complex)
    for s in range(0, len(flat), chunk):
        S[s:s + chunk] = np.exp(1j * (flat[s:s + chunk] @ points.T)).sum(axis=1)
    return (np.abs(S) ** 2 / len(points)).reshape(np.shape(k)[:-1])


def spectre_peak_direction(points, d, f_lo=0.8, f_hi=1.2, n=121):
    """Angle (radians) of the strongest structure-factor peak with f_lo < |k| d / 2 pi < f_hi."""
    ax = np.linspace(-f_hi, f_hi, n) * 2.0 * np.pi / d
    gx, gy = np.meshgrid(ax, ax)
    f = np.hypot(gx, gy) * d / (2.0 * np.pi)
    I = np.where((f > f_lo) & (f < f_hi), structure_factor(points, np.stack([gx, gy], axis=-1)), 0.0)
    i, j = np.unravel_index(np.argmax(I), I.shape)
    return math.atan2(gy[i, j], gx[i, j])


def spectre_cut(levels=3, f_max=3.0, n_f=1500, angle=None):
    """(f, I(f), number of tiles, angle): the structure factor of the tile centroids of a Spectre patch along
    a line through the origin at ``angle`` (default: through the strongest peak near one cycle per spacing),
    against f = |k| d / (2 pi)."""
    C, d = spectre_centroids(levels)
    if angle is None:
        angle = spectre_peak_direction(C, d)
    f = np.linspace(0.0, f_max, n_f)
    kmag = 2.0 * np.pi * f / d
    k = np.stack([kmag * math.cos(angle), kmag * math.sin(angle)], axis=-1)
    return f, structure_factor(C, k), len(C), angle


def peak_positions(f, I, n_peaks, f_min=0.0, separation=0.02):
    """The ``n_peaks`` highest local maxima of I with f > f_min, at least ``separation`` apart (so the
    sidelobes of a strong peak do not count), sorted by height."""
    idx = [i for i in range(1, len(I) - 1) if I[i] >= I[i - 1] and I[i] > I[i + 1] and f[i] > f_min]
    idx.sort(key=lambda i: -I[i])
    out = []
    for i in idx:
        if all(abs(f[i] - f[j]) >= separation for j in out):
            out.append(i)
        if len(out) == n_peaks:
            break
    return np.array([f[i] for i in out])


# ------------------------------------------------------------------ the tests
def test_lattice_bragg_peaks_sit_at_multiples_of_one_over_the_period():
    f = np.linspace(0.0, 0.5, 4001)
    for period in (3, 6, 7):
        I = diffraction_1d(lattice_signal(2400, period), f)
        want = np.array([m / period for m in range(1, period) if m / period < 0.49])
        got = np.sort(peak_positions(f, I, len(want), f_min=0.01))
        assert np.allclose(got, want, atol=2e-3), (period, got, want)


def test_fibonacci_peaks_sit_at_fractional_parts_of_m_over_phi():
    f = np.linspace(0.0, 0.5, 8001)
    I = diffraction_1d(fibonacci_chain(2584), f)
    got = np.sort(peak_positions(f, I, 3, f_min=0.01))
    cands = sorted({min(x, 1 - x) for x in ((m / PHI) % 1.0 for m in range(1, 9))})
    for g in got:
        assert min(abs(g - c) for c in cands) < 2e-3, (g, cands)
    assert any(abs(g - (2 / PHI - 1)) < 2e-3 for g in got)   # f = 1/phi^2 = 0.382..., the strongest


def test_primes_peak_at_a_over_q_for_squarefree_q_only_with_ramanujan_weights():
    N = 20000
    raw = prime_signals(N)[0]
    f = np.array([1 / 2, 1 / 3, 1 / 5, 1 / 6, 1 / 4, 1 / 8, 1 / 9, 1 / math.sqrt(10)])
    amp = np.sqrt(diffraction_1d(raw, f) * N)          # |sum_p exp(-2 pi i f p)|
    piN = raw.sum()
    want = piN * np.array([1, 1 / 2, 1 / 4, 1 / 2, 0, 0, 0, 0])   # |mu(q)| / phi(q); 1/sqrt(10) is no peak
    assert np.allclose(amp[:4], want[:4], rtol=0.05), (amp[:4] / piN)
    assert (amp[4:] < 0.02 * piN).all(), (amp[4:] / piN)


def test_peak_growth_with_the_sample_bragg_for_the_lattice_a_log_short_for_the_primes():
    def top(sig, f0):                        # the peak height, on a grid fine enough to resolve it
        return diffraction_1d(sig, np.linspace(f0 - 2e-3, f0 + 2e-3, 2001)).max()
    r_latt = top(lattice_signal(8192, 6), 1 / 6) / top(lattice_signal(2048, 6), 1 / 6)
    r_fib = top(fibonacci_chain(6765), 1 / PHI ** 2) / top(fibonacci_chain(1597), 1 / PHI ** 2)
    r_prime = top(prime_signals(8192)[1], 0.5) / top(prime_signals(2048)[1], 0.5)
    assert abs(r_latt - 4.0) < 0.2, r_latt
    assert abs(r_fib - 6765 / 1597) < 0.5, r_fib
    want = 4.0 * (math.log(2048) / math.log(8192)) ** 2     # pi(N)^2 / N ~ N / ln^2 N
    assert abs(r_prime - want) < 0.3, (r_prime, want)


def test_spectre_peak_grows_with_the_patch_like_a_bragg_peak():
    f3, I3, n3, ang = spectre_cut(3, f_max=1.5, n_f=600)
    f4, I4, n4, _ = spectre_cut(4, f_max=1.5, n_f=600, angle=ang)
    m = f3 > 0.3
    p3, p4 = f3[m][np.argmax(I3[m])], f4[m][np.argmax(I4[m])]
    assert abs(p3 - 1.0) < 0.05 and abs(p4 - p3) < 0.02, (p3, p4)   # one cycle per tile spacing
    ratio = I4[m].max() / I3[m].max()
    assert ratio > 0.5 * n4 / n3, (ratio, n4 / n3)


def test_validation():
    assert fibonacci_word(13) == "0100101001001"
    assert sieve_primes(30).sum() == 10
    I = diffraction_1d(lattice_signal(600, 6), np.array([0.0, 1 / 6, 0.25]))
    assert I[1] > 50 * I[2] and I[0] < 1e-9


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
def show_spectra(n_max=4096, period=6, levels=4, save=None, show=True):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    freqs = np.linspace(0.0, 0.5, 2500)
    raw, det = prime_signals(n_max)
    rows = [
        (freqs, diffraction_1d(lattice_signal(n_max, period), freqs),
         f"periodic lattice (period {period}): Bragg peaks at m/{period}", "#1f77b4", "f (cycles per step)"),
        (freqs, diffraction_1d(fibonacci_chain(n_max), freqs),
         "Fibonacci chain: a quasicrystal, sharp peaks at {m/phi}", "#9467bd", "f (cycles per step)"),
        (freqs, diffraction_1d(raw, freqs), f"primes 1_P(n), n <= {n_max}: peaks at a/q, q squarefree "
         "(1/2, 1/3, 1/5, 1/6; none at 1/4), weight mu(q)/phi(q)", "#0f9d58", "f (cycles per step)"),
        (freqs, diffraction_1d(det, freqs), "primes detrended by 1/ln n: the same peaks without the drift at f -> 0",
         "#d95f02", "f (cycles per step)"),
    ]
    fs, Is, nt, ang = spectre_cut(levels)
    rows.append((fs, Is, f"Spectre monotile, {nt} tile centroids ({levels} substitution levels), "
                 f"cut at {math.degrees(ang):.1f} deg: Bragg peaks", "#c0392b", "|k| d / 2 pi (cycles per tile spacing d)"))

    fig, axes = plt.subplots(len(rows), 1, figsize=(12, 12.5), dpi=150)
    for ax, (f, I, title, color, xlabel) in zip(axes, rows):
        ax.plot(f, I, color=color, linewidth=0.9)
        ax.set_ylabel("I(f) per site", fontsize=9)
        ax.set_title(title, loc="left", fontsize=10.5, fontweight="bold")
        ax.grid(True, alpha=0.25)
        ax.set_xlim(f[0], f[-1])
        ax.set_xlabel(xlabel, fontsize=9)
    axes[-1].set_ylim(0, Is[fs > 0.3].max() * 1.15)
    fig.suptitle("Diffraction: periodic lattice, quasicrystal, primes, Spectre", fontsize=13, y=0.995)
    plt.tight_layout(rect=[0, 0, 1, 0.98])
    if save:
        plt.savefig(save, bbox_inches="tight")
        print("saved", save)
    if show:
        plt.show()
    plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--n", type=int, default=4096, help="length of the 1D signals (default 4096)")
    p.add_argument("--period", type=int, default=6, help="period of the lattice row (default 6)")
    p.add_argument("--levels", type=int, default=4, help="substitution levels of the Spectre patch (default 4)")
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
    show_spectra(a.n, a.period, a.levels, save=a.save, show=not a.no_show)
    return 0


if __name__ == "__main__":
    sys.exit(main())
