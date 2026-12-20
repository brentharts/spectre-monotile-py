# The circle sieve, the Spectre and the zeros: aperiodicity on the line and in the plane

Five scripts put the primes next to the monotile - three with the same instrument, the diffraction pattern, one with graph
colourings, one with the Frobenius of a prime in the inflation's number field - and label what comes out **Exact** (an identity or a finite enumeration, tested), **Numeric** (tested to a stated tolerance) or
**Hypothesis** (not shown). There is no theorem linking primes, aperiodic monotiles and shtukas, and nothing below
claims one; the last section says what survives of that analogy once the first two have been computed.

| | `prime_sieve.py` | `prime_diffract.py` | `prime_zeta.py` | `spectre_colors.py`, `hat_colors.py` | `spectre_frobenius.py` |
|---|---|---|---|---|---|
| object | chains of circles on the number line | lattice, Fibonacci chain, primes, Spectre patch | the prime powers in `u = ln n` | tile and vertex graphs, the substitution tree | the inflation matrix mod `p` |
| local rule | a chain of diameter `k` lands on the multiples of `k` | a period, a substitution, a sieve, the Spectre substitution | the explicit formula | a colour permutation per supertile slot | Frobenius of `p` in `Q(sqrt 6, sqrt 10)` |
| what is left | the primes: no chain lands | Bragg peaks or none | one lobe per zeta zero | chromatic number 4, a bipartite vertex graph, leg-free colourings or not | four classes, periodic mod 120 |
| figure | `figures/prime_sieve.png` | `figures/prime_diffract.png` | `figures/prime_zeta.png` | `figures/spectre_colors.png` | `figures/spectre_frobenius.png` |

## 1. The circle sieve (`prime_sieve.py`)

![the circle sieve up to 15](figures/prime_sieve.png)

For every `k >= 2` a chain of circles of diameter `k` is laid on the number line; the `m`-th circle spans `[(m-1)k, mk]`,
so the chain meets the line exactly at the multiples of `k`. The rule: `n >= 2` is **prime when no chain with `k < n` lands on it**.

- **Exact:** the rule gives the primes (tested against trial division up to 500), and the chains with `k <= sqrt N` certify
  every `n <= N` (same set up to 1000).
- **Exact:** the number of chains landing on `n` is `tau(n) - 2`, the proper divisors other than 1 (`sympy.divisor_count`, `n < 200`):
  12 is a knot of the chains 2, 3, 4 and 6; a prime square `p^2` is touched by one chain only.

This is the sieve of Eratosthenes drawn as periodic circles, nothing more; the circles are there so that the next script can
ask what each row's "periodic chains" do in Fourier space.

## 2. Diffraction on the line and in the plane (`prime_diffract.py`)

![lattice, Fibonacci, primes, Spectre](figures/prime_diffract.png)

The same quantity for four samples, `I(f) = |sum_n s_n exp(-2 pi i f n)|^2 / N`, the intensity per site. The test of
order is how the peak grows with the sample: a **Bragg peak** has intensity per site proportional to `N`.

- **Exact / Numeric:** the periodic lattice has peaks at `f = m / period` (to `2e-3`), and the peak at `1/6` grows by `4.00 +- 0.2`
  when `N` is quadrupled.
- **Numeric:** the Fibonacci chain (`0 -> 01, 1 -> 0`), a quasicrystal, has its peaks at the fractional parts of `m / phi`
  (strongest at `1/phi^2 = 0.382`), and the peak grows like `N` (ratio `6765/1597 +- 0.5` for two Fibonacci-number lengths).
  Aperiodic, and still pure point.
- **Exact (Dirichlet) / Numeric:** the primes are **not** structureless on the line. `sum_{p <= N} exp(-2 pi i p a/q) ~ (mu(q)/phi(q)) pi(N)`
  (the Ramanujan sum), so there are peaks at the rationals `a/q` with `q` **squarefree** - at `1/2, 1/3, 1/5, 1/6` with relative
  heights `1, 1/2, 1/4, 1/2` (tested to 5 % at `N = 20000`) - and **none at `1/4`, `1/8`, `1/9`** (below 2 % of `pi(N)`), and none at
  an irrational `f`. These peaks grow like `pi(N)^2 / N ~ N / ln^2 N`: the measured growth ratio `4 (ln 2048 / ln 8192)^2 = 2.86`
  (to 0.3), a logarithm short of a Bragg peak. The circle sieve's chains *are* these peaks: the chain of diameter `q` is the
  periodic part, and `mu(q)` records whether the chains of the prime factors of `q` cancel. Detrending by `1 / ln n` removes only
  the drift at `f -> 0`; the rational peaks stay. The arithmetic order of the primes beyond this lives in `ln n`, which is section 3.
- **Numeric:** the Spectre. The structure factor of the **tile centroids** of a substitution patch (`spectre_patch.SpectrePatch`),
  cut along the direction of the strongest peak, has Bragg peaks at `|k| d / 2 pi = 1.01` (`d = sqrt` of the tile area, one cycle
  per tile spacing) and at 2.02, in six directions 60 degrees apart, and the peak grows with the patch (from 559 to 4401 tiles the
  intensity per tile grows by 6.3, the tile count by 7.9; the test asks for half the count). A quasicrystal, like the Fibonacci row.
  Two things learnt on the way: the exact form-factor diffraction of the curved tiles (`spectre_diffract.py`) is dominated by the
  envelope of the tile shape and shows these peaks only faintly, so the point set is the right object for this comparison; and a
  direction average at fixed `|k|` washes the peaks out (a line of constant `|k|` crosses a peak of width `1/R` for a fraction
  `1/R` of its angles), so the cut is through a peak, found on a coarse 2D grid first.

So on the integer line: lattice and Spectre and Fibonacci chain are pure point; the primes are pure point at the rationals with
`mu(q)/phi(q)` weights and a logarithmic deficit, which is the analytic form of "the primes are what the periodic chains leave".

## 3. The primes in log space (`prime_zeta.py`)

![the zeta zeros as lobes](figures/prime_zeta.png)

In `u = ln x` the explicit formula `psi(e^u) - e^u = - sum_rho e^{rho u} / rho + ...` makes the prime powers, weighted by
`Lambda(n)` and balanced by `n^{-1/2}`, oscillate with the angular frequencies `gamma_k` of the zeros `rho = 1/2 + i gamma_k`.
`A(gamma) = |sum_{n <= N} Lambda(n) n^{-1/2} w(ln n) e^{-i gamma ln n}|` with a Hann window `w` is the partial Dirichlet
series of `-zeta'/zeta` on the critical line, and the figure shows it.

- **Exact:** `sum_{n <= 1000} Lambda(n) = psi(1000) = 996.681`, `theta(1000) = 956.245`.
- **Numeric:** the numpy Gaussian-gridding NUFFT (Greengard-Lee, 12-point kernel, 2x oversampling) matches the direct sum to
  `1e-5` on random data and to `1e-6` of the peak on the primes up to 20000; `finufft` is used instead when installed.
- **Numeric:** at `N = 2 x 10^6` the lobes are `2 pi / ln N = 0.433` wide, and their refined centres sit on the first 25 zeros
  (from `mpmath.zetazero`) with mean `|offset| = 0.002`, max `0.007`, consecutive-spacing error `0.003` on average. The lobe width
  is the resolution, not the accuracy: once neighbouring zeros are resolved (the closest pair below 92, `59.35` and `60.83`, is
  three lobe widths apart) the centre is found far inside the lobe. The test asks for the first ten zeros within half a lobe at
  `N = 10^6`.
- **Numeric:** without the window the lobes ride on the `1 / gamma` tail of the pole at `s = 1` and leak into each other (top panel).

## 4. Colourings: the tile graph, the vertex graph, and what the substitution can colour (`spectre_colors.py`, `einstein_tiling/hat_colors.py`)

![tile and vertex colourings of the Spectre](figures/spectre_colors.png)

`einstein_tiling/einstein.py` four-colours the Hat's tile graph with a SAT solver. The same solver answers the sharper
questions, for the Hat and for the Spectre.

- **Exact:** the tile graph (tiles adjacent when they share an edge) has **chromatic number 4** for both tilings. Four
  suffice by the four-colour theorem; the 38 hats within radius 10 of a level-3 supertile are not 3-colourable, nor are the
  71 Spectres of a level-2 supertile (both UNSAT).
- **Exact:** the vertex graph (corners and the edges between them) is **bipartite** for both, and for the same reason:
  with the flat vertex counted every tile has 14 corners, so every face of the planar graph is a 14-gon. Drop the flat
  vertex and the faces are 13-gons and the graph is not 2-colourable (tested on 559 Spectres and 377 hats). The 14th
  vertex of this repository's time models is also what makes the tiling's corners a chessboard. For the Hat the reason
  is the kite grid: the 14 corners alternate between grid-edge midpoints and other grid points, so the colouring is
  "midpoint or not", on any surface. On the curved Hat Trick ball the pentagon holes are 10-gons and the corner graph is
  still bipartite: curvature does not frustrate the chessboard (`qwla/CORNER_MAJORANA.md`, section 1; **Negative** for
  the guess that it would).
- **Automatic colourings.** A colouring the substitution generates: a colour for each level-0 tile and a permutation of the
  colours for each slot of each supertile rule, the colour of a tile being the product of the permutations along its
  address in the supertile tree. Such a colouring `c` satisfies `c(sigma P) = pi(c(P))` for every patch `P`: it is an
  isomorphism between the colouring and its pull-back under the substitution with no exceptional tile. Whether a proper
  one exists through `n` levels is a finite SAT problem (CaDiCaL through `python-sat`).
  - **Exact, Hat** (H7/H8 rule, 13 slots): a proper automatic **4-colouring exists through 2 levels and not through 3**
    (UNSAT in 0.4 s). So no 4-colouring of the Hat tiling is generated by that rule with one permutation per slot. With
    **5 colours** one exists through 3 levels (8 s); level 4 was not decided in 20 minutes.
  - **Exact, Spectre** (nine labels, 63 slots): a proper automatic 4-colouring exists through level 2 for all nine labels
    (0.1 s) and through level 3 for the Delta supertile of 559 tiles (57 s). All nine labels at level 3: not decided in 25 minutes.
  - **Exact, Hat with memory:** let the permutation depend on two levels of address (a tile's slot and its parent's
    slot: 96 context permutations instead of 13). Then a proper automatic 4-colouring of the 377-hat level-3 supertile
    **exists** (3 s; `hat_colors.automaton_coloring(3, depth=2)`). Level 4 (2584 hats) was not decided in 25 minutes.
    So the Hat's negative is about the memory of the automaton, not about the tiling: one level of memory is not
    enough and two is, at least through level 3.
  - **Exact / Numeric, legs:** for the one-level automaton, the fewest monochromatic edges it must leave in the
    377-hat supertile (902 edges) is **at least 1** (the leg-free problem is UNSAT) and **at most 17** (a recorded
    automaton, found by a descending cardinality search; the bounds "at most 16" and "at most 6" were not decided
    in 25 minutes each). A leg inside the level-2 reference colouring is copied into all six H8 sub-blocks, so a
    minimum below 6 would have to lie entirely on sub-block boundaries, which is where the 17 of the recorded
    automaton sit. Enumerating 300 level-2-proper automata at random gave nothing better than 29, so the descending
    search is doing real work.
  - **Hypothesis:** the Spectre admits an automatic 4-colouring with one level of memory at every level, and the Hat
    needs two; the nine labels of the Spectre's substitution carry the memory the Hat's two labels lack. The exact
    minimum number of legs of the Hat's one-level automaton, and whether it grows with the supertile like the
    boundary or like the area, are open.

## 5. Frobenius on the inflation (`spectre_frobenius.py`)

![the Frobenius classes of the Spectre inflation](figures/spectre_frobenius.png)

The one place where "Frobenius" and the monotile meet on exact ground. The Spectre inflation acts on the 4D lift
`Z[zeta_12] = Z^4` by an integer matrix whose essential block has characteristic polynomial `f(x) = x^4 - 8x^2 + 1`
(`lift4d_matrix.py`), roots `+-lambda, +-1/lambda`, `lambda = (sqrt 6 + sqrt 10)/2`. Its splitting field is
`K = Q(sqrt 6, sqrt 10)`, Galois group `(Z/2)^2`, and the Frobenius element of a prime `p` is the pair of Legendre symbols
`((6/p), (10/p))`.

- **Exact:** the order of the inflation matrix `M` modulo `p` (its period on the lattice mod `p`) is governed by that
  Frobenius: it divides `p - 1` when `(6/p) = (10/p) = 1` (`lambda` fixed), `p + 1` when `lambda -> 1/lambda`, `2(p + 1)`
  when `lambda -> -1/lambda`, `2(p - 1)` when `lambda -> -lambda`. Tested for every prime below 2000; the bound is
  attained for most of them, and the four bounds are not interchangeable.
- **Exact:** exactly the primes `2, 3, 5` ramify: there `f` has a repeated root mod `p` and `M mod p` is not semisimple.
- **Exact:** the class is a function of `p mod 120` (`(6/p)` depends on `p mod 24`, `(10/p)` on `p mod 40`), eight
  of the 32 units mod 120 per class. The circle sieve's chain of diameter 120 sorts the primes into the four classes.
- **Numeric:** Chebotarev, each class is a quarter of the primes (to 1 % below 50 000); the split class runs below
  1/4 at small `p` (the usual bias toward non-residues).

## 6. What is left of the three-way analogy

- *Periodic vs aperiodic.* Shown, and sharper than the analogy: the Spectre and the Fibonacci chain are aperiodic **and** pure point;
  the primes on the line are pure point only at the rationals, with the `mu(q)/phi(q)` law and a `1 / ln^2 N` deficit, and their
  sharp "peaks" at the zeros appear only in `ln n`. The Spectre has no coordinate change in which its spectrum becomes continuous;
  the primes have no coordinate in which it becomes a lattice. **Exact/Numeric** as listed above.
- *Knots and the substitution hierarchy.* The knot count of the sieve is `tau(n) - 2` (**Exact**); the Spectre's hierarchy is its
  substitution with inflation `lambda^2 = 4 + sqrt 15` (`lift4d_matrix.py`, `TILE_E8_BRIDGE.md`). Both are multiplicative scalings, but
  the sieve's scales are all the integers and the tiling's are the powers of one number: "analogous" only in the word.
  **Hypothesis**, and a weak one.
- *Frobenius.* There is a real Frobenius in the story, and section 5 computes with it: the Frobenius element of each prime
  `p` in the inflation's number field `Q(sqrt 6, sqrt 10)` decides the period of the Spectre's inflation mod `p`, the three
  ramified primes `2, 3, 5` are its marked points, and the classes are periodic mod 120. **Exact.** The notes' pairing of
  Frobenius with the chain shift of the circle sieve is this, made precise: the chains are residue classes, and the Frobenius
  of `p` is read off the chain of diameter 120 that `p` sits on.
- *Shtukas and legs.* A shtuka is a bundle `E` with an isomorphism `Frob^* E -> E` away from finitely many legs. The closest
  object computed here is a colouring `c` of the tiling with an isomorphism `sigma^* c -> c` (section 4), where the
  substitution `sigma` plays Frobenius and a tile where the isomorphism fails is a leg. In that vocabulary: the Hat's
  one-level automatic 4-colourings all have legs (between 1 and 17 per level-3 supertile), its two-level ones need none
  through level 3, and the Spectre's one-level ones need none through level 3 for the Delta supertile. The memory of the
  automaton is what the number of legs trades against, which is at least a computable statement. On the Hat Trick ball the
  same vocabulary meets a computation: a Majorana model on the hat corners carries a chirality `+-i` on every odd face, the
  sphere forces one defect exactly when the number of flipped neighbouring rings is odd, and the fermion energy is the
  icosahedral coupling of the 12 cone points (`qwla/CORNER_MAJORANA.md`). Whether this is more than vocabulary - whether the moduli of such colourings
  carry anything like the structure of a moduli stack of shtukas - is **Hypothesis**, and nothing on the Fargues-Fontaine
  curve or on `Spec Z` is computed here.

## Reproduce

    python3 prime_sieve.py --tests-only              # 5 tests
    python3 prime_diffract.py --tests-only           # 6 tests, ~ 3 s
    python3 prime_zeta.py --tests-only               # 6 tests, ~ 5 s (one at N = 10^6)
    python3 spectre_colors.py --tests-only           # 6 tests, ~ 10 s (SAT; needs python-sat)
    python3 spectre_frobenius.py --tests-only        # 6 tests, ~ 2 s
    cd ../einstein_tiling && python3 hat_colors.py --tests-only   # 10 tests, ~ 25 s
    make test figures                                # includes the three, writes figures/prime_*.png
    python3 prime_zeta.py --skip-tests --n 10000000 --no-show --save figures/prime_zeta_1e7.png   # ~ 1 min, lobes 0.39 wide
