#!/usr/bin/env python3
"""spectre_frobenius.py - the Frobenius at a prime p acting on the Spectre's inflation.

The Spectre inflation acts on the 4D lift Z[zeta_12] = Z^4 by an integer matrix whose essential block has
characteristic polynomial f(x) = x^4 - 8 x^2 + 1 (lift4d_matrix.py), with roots +-lambda, +-1/lambda,
lambda = (sqrt 6 + sqrt 10) / 2, lambda^2 = 4 + sqrt 15.  The splitting field of f is K = Q(sqrt 6, sqrt 10),
Galois group (Z/2)^2, and the Frobenius element of a prime p in Gal(K/Q) is the pair of Legendre symbols
((6/p), (10/p)).  It acts on the eigenvalues:

    (6/p), (10/p) = (+, +)  lambda -> lambda        f splits, order of M mod p divides p - 1
                    (-, +)  lambda -> 1/lambda      divides p + 1
                    (+, -)  lambda -> -1/lambda     divides 2 (p + 1)
                    (-, -)  lambda -> -lambda       divides 2 (p - 1)

so the ORDER of the inflation matrix M modulo p - the period of the Spectre's inflation on the lattice mod p,
an "F-structure" on the 4-dimensional module (Z/p)^4 - is decided by the Frobenius of p in the inflation's own
number field.  By Chebotarev each class has density 1/4, and since (6/p) depends on p mod 24 and (10/p) on
p mod 40, the class is a function of p mod 120: the circle sieve's chains of diameter 120 (prime_sieve.py)
sort the primes into the four Frobenius classes.  The primes 2, 3, 5 ramify in K: there f has repeated
roots mod p and M mod p is not semisimple - the three marked points of this structure.

This is the one place where "Frobenius" and the monotile meet on exact ground; whether it has anything to do
with shtukas is discussed, as a hypothesis, in PRIME_MONOTILE.md section 5.

CLI: python3 spectre_frobenius.py [--pmax 2000] [--tests-only] [--no-show] [--save PNG]
"""
import argparse
import math
import sys

import numpy as np
import sympy
from sympy import legendre_symbol, primerange

F_COEFFS = [1, 0, -8, 0, 1]                                  # x^4 - 8 x^2 + 1
M = np.array([[0, 0, 0, -1], [1, 0, 0, 0], [0, 1, 0, 8], [0, 0, 1, 0]], dtype=np.int64)   # companion of f
RAMIFIED = (2, 3, 5)
CLASS_NAMES = {(1, 1): "split: lambda -> lambda", (-1, 1): "lambda -> 1/lambda",
               (1, -1): "lambda -> -1/lambda", (-1, -1): "lambda -> -lambda"}


def frobenius_class(p):
    """((6/p), (10/p)) for an unramified prime p."""
    return (legendre_symbol(6, p), legendre_symbol(10, p))


def predicted_period(p):
    """The number the order of M mod p must divide, by the Frobenius class of p."""
    return {(1, 1): p - 1, (-1, 1): p + 1, (1, -1): 2 * (p + 1), (-1, -1): 2 * (p - 1)}[frobenius_class(p)]


def _matpow_mod(A, e, p):
    R = np.eye(4, dtype=np.int64)
    B = A % p
    while e:
        if e & 1:
            R = (R @ B) % p
        B = (B @ B) % p
        e >>= 1
    return R


def order_mod(p, bound=None):
    """The multiplicative order of M modulo p: the least k with M^k = I mod p.  The order divides
    ``bound`` (default 2 (p^2 - 1), which every class divides), so only its divisors are tried."""
    bound = bound or 2 * (p * p - 1)
    I = np.eye(4, dtype=np.int64)
    for d in sorted(sympy.divisors(bound)):
        if np.array_equal(_matpow_mod(M, d, p), I):
            return d
    return None


def is_semisimple_mod(p):
    """f has no repeated root mod p  <=>  gcd(f, f') = 1 in F_p[x]."""
    x = sympy.symbols("x")
    f = sympy.Poly(F_COEFFS, x, modulus=p)
    return sympy.gcd(f, f.diff(x)).degree() == 0


def class_table(p_max):
    """Rows (p, class, order, predicted bound) for the unramified primes up to p_max."""
    rows = []
    for p in primerange(7, p_max + 1):
        rows.append((p, frobenius_class(p), order_mod(p, predicted_period(p)), predicted_period(p)))
    return rows


# ------------------------------------------------------------------ the tests
def test_companion_matrix_has_the_inflation_polynomial():
    x = sympy.symbols("x")
    cp = sympy.Matrix(M.tolist()).charpoly(x).as_expr()
    assert sympy.expand(cp - (x ** 4 - 8 * x ** 2 + 1)) == 0
    import lift4d_matrix as LM
    B, _ = LM.block_matrix()
    assert sympy.expand(sympy.Matrix(B).charpoly(x).as_expr() - cp) == 0


def test_lambda_is_half_root6_plus_root10_in_the_field_q_root6_root10():
    lam = (math.sqrt(6) + math.sqrt(10)) / 2
    assert abs(lam ** 2 - (4 + math.sqrt(15))) < 1e-12
    assert abs(lam ** 4 - 8 * lam ** 2 + 1) < 1e-9
    assert abs(((math.sqrt(6) - math.sqrt(10)) / 2) * lam + 1) < 1e-12      # conjugate = -1/lambda


def test_the_order_of_the_inflation_mod_p_follows_the_frobenius_class():
    for p, cls, order, bound in class_table(2000):
        assert order is not None and bound % order == 0, (p, cls, order, bound)
    # and it is not just dividing 2 (p^2 - 1): the finer bound is sharp for most primes, and wrong across classes
    sharp = sum(1 for p, cls, order, bound in class_table(500) if order == bound)
    assert sharp >= 50, sharp
    for p in (7, 11, 13, 17, 19, 23, 29):
        o = order_mod(p)
        others = [b for c, b in (((1, 1), p - 1), ((-1, 1), p + 1), ((1, -1), 2 * (p + 1)), ((-1, -1), 2 * (p - 1)))
                  if c != frobenius_class(p)]
        assert o == predicted_period(p) or any(b % o for b in others), p


def test_exactly_two_three_five_ramify():
    for p in primerange(2, 200):
        assert is_semisimple_mod(p) == (p not in RAMIFIED), p
    assert sympy.factorint(abs(sympy.discriminant(sympy.Poly(F_COEFFS, sympy.symbols("x"))))).keys() <= set(RAMIFIED)


def test_the_class_is_a_function_of_p_mod_120_and_each_class_has_eight_residues():
    by_res = {}
    for p in primerange(7, 20000):
        by_res.setdefault(p % 120, set()).add(frobenius_class(p))
    assert all(len(s) == 1 for s in by_res.values())
    assert len(by_res) == 32                                   # phi(120) = 32 residues
    counts = {}
    for r, s in by_res.items():
        counts[next(iter(s))] = counts.get(next(iter(s)), 0) + 1
    assert counts == {c: 8 for c in CLASS_NAMES}, counts


def test_chebotarev_each_class_is_a_quarter_of_the_primes():
    n = {c: 0 for c in CLASS_NAMES}
    for p in primerange(7, 50000):
        n[frobenius_class(p)] += 1
    tot = sum(n.values())
    for c, k in n.items():
        assert abs(k / tot - 0.25) < 0.01, (c, k / tot)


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
def show_frobenius(p_max=2000, save=None, show=True):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = class_table(p_max)
    cols = {(1, 1): "#0f9d58", (-1, 1): "#3498db", (1, -1): "#e67e22", (-1, -1): "#db4437"}
    fig, axes = plt.subplots(1, 3, figsize=(18, 5.6), dpi=130, gridspec_kw={"width_ratios": [3, 2, 1.6]})

    ax = axes[0]
    ps = np.array([r[0] for r in rows], float)
    for c, name in CLASS_NAMES.items():
        sel = [r for r in rows if r[1] == c]
        ax.scatter([r[0] for r in sel], [r[2] for r in sel], s=9, color=cols[c], label=f"({'+' if c[0] > 0 else '-'}, {'+' if c[1] > 0 else '-'}): {name}")
    ax.plot(ps, 2 * (ps + 1), "k:", lw=0.7)
    ax.plot(ps, ps + 1, "k:", lw=0.7)
    ax.text(ps[-1], 2 * ps[-1], " 2(p+1)", fontsize=8, va="center")
    ax.text(ps[-1], ps[-1], " p+1", fontsize=8, va="center")
    ax.set_xlabel("prime p")
    ax.set_ylabel("order of the inflation matrix mod p")
    ax.set_title("the period of the Spectre inflation mod p, by Frobenius class ((6/p), (10/p))", fontsize=10)
    ax.legend(fontsize=8, loc="upper left")
    ax.grid(True, alpha=0.25)

    ax = axes[1]
    run = {c: [] for c in CLASS_NAMES}
    cnt = {c: 0 for c in CLASS_NAMES}
    for i, r in enumerate(rows, start=1):
        cnt[r[1]] += 1
        for c in CLASS_NAMES:
            run[c].append(cnt[c] / i)
    for c in CLASS_NAMES:
        ax.plot(ps, run[c], color=cols[c], lw=1.2)
    ax.axhline(0.25, color="k", ls="--", lw=0.8)
    ax.set_ylim(0.1, 0.4)
    ax.set_xlabel("primes up to p")
    ax.set_ylabel("fraction of primes in the class")
    ax.set_title("Chebotarev: each class is a quarter of the primes", fontsize=10)
    ax.grid(True, alpha=0.25)

    ax = axes[2]
    res = {}
    for p, c, _, _ in rows:
        res.setdefault(p % 120, c)
    for r in range(120):
        th = 2 * np.pi * r / 120
        if r in res:
            ax.scatter([np.cos(th)], [np.sin(th)], s=60, color=cols[res[r]], zorder=3)
            ax.text(1.13 * np.cos(th), 1.13 * np.sin(th), str(r), fontsize=6, ha="center", va="center")
        elif math.gcd(r, 120) == 1:
            ax.scatter([np.cos(th)], [np.sin(th)], s=20, color="#bbbbbb", zorder=2)
    ax.add_patch(plt.Circle((0, 0), 1, fill=False, color="#999999", lw=0.8))
    ax.set_aspect("equal")
    ax.set_xlim(-1.3, 1.3)
    ax.set_ylim(-1.3, 1.3)
    ax.set_axis_off()
    ax.set_title("the class is p mod 120:\n8 residues per class on the chain of diameter 120", fontsize=10)
    plt.tight_layout()
    if save:
        plt.savefig(save, bbox_inches="tight")
        print("saved", save)
    if show:
        plt.show()
    plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--pmax", type=int, default=2000, help="largest prime in the figure (default 2000)")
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
    show_frobenius(a.pmax, save=a.save, show=not a.no_show)
    return 0


if __name__ == "__main__":
    sys.exit(main())
