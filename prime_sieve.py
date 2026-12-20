#!/usr/bin/env python3
"""prime_sieve.py - the prime circle sieve: primes as the integers no periodic chain of circles lands on.

For every step k >= 2 a chain of circles of diameter k is laid along the number line, the m-th circle
spanning [(m-1)k, mk] with its centre at (m - 1/2)k, so the chain's circles meet the line exactly at the
multiples of k.  An integer n >= 2 is composite when some chain with k < n lands on it, and prime when no
chain but its own does.  Chains with k <= sqrt(N) suffice to certify every n <= N (--sqrt-cutoff), which is
the circle picture of the usual sieve.  The number of chains landing on a composite n (its "knot count")
is tau(n) - 2, the proper divisors of n other than 1: 12 is a knot of 2, 3, 4 and 6.

The sieve rule is the decision here, not trial division; the tests check it against trial division.

CLI: python3 prime_sieve.py [--n 15] [--sqrt-cutoff] [--full-circles] [--tests-only] [--no-show] [--save PNG]
See PRIME_MONOTILE.md for how this sits next to the Spectre.
"""
import argparse
import math
import sys

import numpy as np


# ------------------------------------------------------------------ the sieve
def chain_hits(n_max, k_limit=None):
    """hits[n] = number of chains with 2 <= k <= k_limit, k < n, whose circles land on n (n = 0..n_max)."""
    if k_limit is None:
        k_limit = n_max - 1
    hits = np.zeros(n_max + 1, dtype=int)
    for k in range(2, max(min(k_limit, n_max - 1), 1) + 1):
        hits[2 * k::k] += 1          # the chain lands on k itself, but that is its own circle, not a hit
    return hits


def circle_sieve(n_max, sqrt_cutoff=False):
    """Primes up to n_max by the circle rule: n >= 2 is prime iff no chain with k < n lands on it."""
    k_limit = math.isqrt(n_max) if sqrt_cutoff else n_max - 1
    hits = chain_hits(n_max, k_limit)
    return [n for n in range(2, n_max + 1) if hits[n] == 0]


def knot_count(n):
    """Number of chains landing on n: the divisors d of n with 2 <= d < n (tau(n) - 2 for n >= 2)."""
    return sum(1 for d in range(2, n) if n % d == 0)


def trial_division_primes(n_max):
    out = []
    for n in range(2, n_max + 1):
        if all(n % d for d in range(2, math.isqrt(n) + 1)):
            out.append(n)
    return out


# ------------------------------------------------------------------ the tests
def test_circle_rule_agrees_with_trial_division():
    for N in (2, 3, 10, 15, 100, 500):
        assert circle_sieve(N) == trial_division_primes(N), N


def test_sqrt_cutoff_certifies_the_same_primes():
    for N in (15, 50, 100, 1000):
        assert circle_sieve(N, sqrt_cutoff=True) == circle_sieve(N), N


def test_knot_count_is_tau_minus_two():
    from sympy import divisor_count
    for n in range(2, 200):
        assert knot_count(n) == int(divisor_count(n)) - 2, n
    hits = chain_hits(200)
    for n in range(2, 201):
        assert hits[n] == knot_count(n), n


def test_chain_circles_land_on_the_multiples():
    for k in range(2, 12):
        for m in range(1, 8):
            centre, r = (m - 0.5) * k, k / 2.0
            assert abs((centre - r) - (m - 1) * k) < 1e-12 and abs((centre + r) - m * k) < 1e-12


def test_validation():
    assert circle_sieve(15) == [2, 3, 5, 7, 11, 13]
    assert knot_count(12) == 4 and knot_count(30) == 6 and knot_count(49) == 1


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
def show_sieve(n_max=15, sqrt_cutoff=False, full_circles=False, save=None, show=True):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Arc

    k_limit = math.isqrt(n_max) if sqrt_cutoff else n_max - 1
    hits = chain_hits(n_max, k_limit)
    primes = set(circle_sieve(n_max, sqrt_cutoff))

    fig, ax = plt.subplots(figsize=(max(10, n_max * 0.85), 6.2), dpi=150)
    ax.axhline(0, color="#222222", linewidth=1.6, zorder=2)
    cmap = plt.get_cmap("tab10")

    for k in range(2, max(k_limit, 2) + 1):
        if k > n_max:
            break
        color = cmap((k - 2) % 10)
        for m in range(1, math.ceil(n_max / k) + 1):
            cx = (m - 0.5) * k
            if full_circles:
                ax.add_patch(plt.Circle((cx, 0), k / 2.0, fill=False, edgecolor=color,
                                        linewidth=1.3, alpha=0.55, zorder=1))
            else:
                ax.add_patch(Arc((cx, 0), width=k, height=k, theta1=0, theta2=180,
                                 edgecolor=color, linewidth=1.8, alpha=0.72, zorder=1))

    for n in range(1, n_max + 1):
        if n == 1:
            color, size = "#666666", 90
        elif n in primes:
            color, size = "#0f9d58", 160
        else:
            color = "#db4437" if hits[n] >= 2 else "#f4b400"
            size = 130 + 35 * hits[n]
        ax.scatter([n], [0], s=size, color=color, edgecolors="white", linewidth=1.2, zorder=4)
        ax.text(n, -0.55 if full_circles else -0.45, str(n), ha="center", va="top", fontsize=10,
                fontweight="bold" if n in primes else "normal", color="#111111")

    handles = [
        plt.Line2D([0], [0], marker="o", color="w", label="prime (no chain lands)", markerfacecolor="#0f9d58", markersize=10),
        plt.Line2D([0], [0], marker="o", color="w", label="composite (1 chain)", markerfacecolor="#f4b400", markersize=10),
        plt.Line2D([0], [0], marker="o", color="w", label="knot (2+ chains)", markerfacecolor="#db4437", markersize=10),
    ]
    for k in range(2, min(k_limit, 6) + 1):
        handles.append(plt.Line2D([0], [0], color=cmap((k - 2) % 10), lw=2, label=f"k = {k} chain"))
    cut = f"k <= sqrt({n_max}) = {k_limit}" if sqrt_cutoff else f"k <= {k_limit}"
    ax.set_title(f"Prime circle sieve up to {n_max} ({cut}); {len(primes)} primes", fontsize=13, pad=14)
    ax.set_xlim(0.2, n_max + 0.8)
    ax.set_ylim(-max(3.5, n_max * 0.35) if full_circles else -1.4, max(3.5, n_max * 0.42))
    ax.set_yticks([])
    ax.set_xticks([])
    for s in ("top", "right", "left", "bottom"):
        ax.spines[s].set_visible(False)
    ax.legend(handles=handles, loc="upper left", ncol=2, fontsize=8.5, frameon=True)
    plt.tight_layout()
    if save:
        plt.savefig(save, bbox_inches="tight")
        print("saved", save)
    if show:
        plt.show()
    plt.close(fig)
    return sorted(primes)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--n", type=int, default=15, help="sieve up to N (default 15)")
    p.add_argument("--sqrt-cutoff", action="store_true", help="only chains with k <= sqrt(N)")
    p.add_argument("--full-circles", action="store_true", help="draw whole circles, not the upper arcs")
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
    primes = show_sieve(a.n, a.sqrt_cutoff, a.full_circles, save=a.save, show=not a.no_show)
    print(f"primes up to {a.n}:", primes)
    return 0


if __name__ == "__main__":
    sys.exit(main())
