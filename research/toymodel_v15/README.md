# toymodel_v15: dynamics

Plan and references: `PLAN.md`. Labels: **Exact**, **Numeric**, **Counted**, **Definition**, **Hypothesis**, **Negative**. Nothing here is a derivation of gravity or of an arrow of time. Needs the `spectre` repository (`SPECTRE_DIR`) and `../toymodel_v14`.

## S1: measurements along the trace (`t15_measure.py`, 3 checks)

One Majorana mode on every tile of a Spectre patch, as in v14 S7. There a pair of neighbouring tiles was rotated, and the circuit read backward was exactly the inverse. Here the parity of the pair is measured.

**Definitions.** The state is a pairing of the modes (one parity fixed per pair). Measuring the parity of `(a, b)` when `a` is paired with `c` and `b` with `d` gives the pairing with `(a, b)` and `(c, d)`, whatever the outcome; the outcome sets signs only. So a sweep is a deterministic map on pairings, and the entanglement of a region is half a bit per pair it cuts. With an odd number of tiles one mode outside the patch is added and never measured. A sweep measures every pair of neighbouring tiles once, by the causal rule of v14 S7 along the trace (`F`) or along the trace read backward (`B`, the same measurements in the opposite order). The mechanism is that of Holdhusen, McAmis and Rahmani (arXiv:2609.28743), with Majorana pairs for Bell pairs.

* **The sweep is not invertible (Exact, level 1).** Of the 945 pairings of the 9 tiles and the outside mode, 3 are left after one sweep and 1 after two, for `F` and for `B`. `B` after `F` gives back the start for 3 of the 945.
* **It forgets its start (Counted).** Share of the modes whose partner is the same for 40 random starts:

| level | modes | measurements per sweep | after 1 sweep | 2 | 4 | 12 | transient | period |
|---|---|---|---|---|---|---|---|---|
| 2 | 72 | 152 | 0.722 | 0.861 | 0.917 | 0.917 | 3 to 4 | 2 |
| 3 | 560 | 1362 | 0.668 | 0.811 | 0.889 | 0.925 | 7 to 8 | 22 |
| 4 | 4402 | 11412 | 0.645 | 0.801 | 0.876 | 0.936 | 34 to 35 | 420 |

  After the transient the state goes round a cycle; the modes not forgotten are a few percent of the tiles, scattered over the patch (figure, a). `B` after `F` restores 0.11 to 0.13 of the pairs.
* **Forward and backward forget at the same rate (Counted; not proved).** The shares above are identical for `F` and `B` at every level and every number of sweeps, and so are the periods. The two sweeps are the same measurements in opposite orders; an exact relation is likely and has not been looked for.
* **They do not end in the same kind of state (Counted).** Share of the tiles paired with a neighbouring tile in the cycle: 0.197, 0.161, 0.141 after forward sweeps at levels 2, 3, 4, and 0.225, 0.208, 0.195 after backward sweeps. Most pairs are long, and the backward sweep leaves more short ones at every level. Not yet compared with other orders.
* **The cycle obeys a boundary law, a random pairing does not (Numeric, level 4).** Discs of radius 60 to 470 about the centre cut 24 to 177 edges of the tile graph. Entanglement after forward sweeps: 7.0, 12.5, 18.4, 31.9, 54.3, 82.5 bits, that is 0.29 to 0.47 bits per edge cut; after backward sweeps 5.0 to 92.8. A random pairing has 7 to 344 bits and passes one bit per edge cut from the fifth radius on. The paper's bound for the gauged model is one bit (`ln 2`) per boundary link; this is a different model and the comparison is of scale only. The rise from 0.29 to 0.47 is the part of the state that is not forgotten.
* **Other orders (Counted, level 3, 30 each).** Orders of the children: forgotten after one sweep 0.59 to 0.73 (median 0.64; the trace 0.67), period from 1 to about 700 (median 10; the trace 22). Shuffled orders of the tiles forget faster: 0.76 to 0.80 after one sweep. So the rate is a property of hierarchical orders, as the drift of v14 S7 was, and the trace is not special among them.

![measure](fig_measure.png)

*S1. (a) Level 3 after 12 forward sweeps: pairs that are the same for every start (lines) and tiles whose partner still depends on the start (dots). (b) Share of modes forgotten against the number of sweeps. (c) Entanglement of a disc against the number of edges it cuts, level 4.*

**Reading.** This is the first dynamics in the series that is not reversible, and it is exact at thousands of tiles. Its arrow is put in by hand: a measurement forgets. What the tiling and its order add: a cycle whose length grows with the level (2, 22, 420), a residue of modes that remember, and a difference between the states reached by forward and by backward sweeps, although the two forget at the same rate. Limits: pairings only (no superpositions of pairings), outcomes ignored, one random start for the cycle, discs about one centre.

## S2: the gauging map as a non-invertible cellular automaton (`t15_gauging.py`, 5 checks)

Full account: [`NONINVERTIBLE_GAUGING.md`](../../NONINVERTIBLE_GAUGING.md) at the top of the repository.

Seifnashri and Shao (arXiv:2611.22928) ask three things of a map of local operators: completely positive, unital and locality-preserving on connected regions; dualizable (its dual for the trace is again such a map; the same as trace-preserving); pure (not a mixture). Their model case is the Kramers-Wannier map of a chain. The map tested here is its analogue on a graph with a bit on every vertex and a link on every edge:

`D |s> = |domain walls of s>`, so that `D X_p = A_p D` and `D Z_p Z_q = tau^z_pq D` (`A_p` the product of `tau^x` on the links at `p`), and `phi(a) = D a D^+ / 2` on the flat link states (every closed loop of `tau^z` equal to +1). All statements are **Exact** on K4 (16 to 8 dimensions) and the octahedron (64 to 32), by matrices over all Pauli strings.

* **It is the paper's model.** On the states of K4 that obey the Gauss law `G_p = -Z_p A_p` and are flat (8 of them), the bit `-Z_p` and the pair move `Y_pq = X_p X_q tau^z_pq` have the same traces of all 1024 products as `phi(X_p)` and `phi(Z_p Z_q)`: the same representation. With `X` and `Z` exchanged on the vertices, the gauged model's bits and pair moves are the image of a plain spin model under `phi`.
* **Completely positive, unital, pure.** `phi(a) = V^+ a V` with one isometry `V = D^+ / sqrt 2` from the flat states onto the even spin states; its Choi matrix has rank 1 (K4).
* **Not invertible.** `phi` is zero exactly on the strings with an odd number of `Z` (the charged ones), multiplicative on the others, and onto all operators of the flat sector. `D^+ D = 1 + eta` with `eta` the flip of all spins, and `D D^+ = 2` on the flat sector.
* **Locality.** `X_p` goes to the star of `p` and `Z_p Z_q` to a string of links. On the icosahedron (over F_2) the string can be brought onto the links at `p` and `q` for all 60 pairs at distance 1 and 2 and for none of the 6 antipodal pairs: local on connected regions, not on disconnected ones, as for Kramers-Wannier.
* **Dualizable up to one operator.** `phi` preserves the trace of every Pauli string except one: the flip of all spins has trace 0 and its image is the identity. So the dual, `phi*(b) = D^+ b D`, sends the identity to `1 + eta`. On a closed finite surface the second condition fails by exactly the global symmetry operator; on operators that leave one vertex alone it holds.
* **Fusion.** `phi* phi (a) = (1 + eta) a (1 + eta) / 2` and `phi phi* (b) = 2 b`.
* **The sweep of S1 is not pure.** A parity measurement with the outcome forgotten has Choi rank 2.
* **With one bit removed the map is invertible and not local.** Remove the bit of one vertex and keep its links (the seam of v13 S4). Then `D` is unitary onto the flat states, nothing is erased, `Z_p` goes to the string of links from `p` to the hole and the flip of all spins to the star of the hole. A link operator equivalent to that string has at least as many links as the distance to the hole: 1, 2, 3 for 5, 5, 1 bits of the icosahedron. These are the dressed single flips, the second flux sector and the seam flux of v13 S4.

![gauging](fig_gauging.png)

*S2. (a) Closed octahedron register. (b) One bit removed. (c) Icosahedron, closed: pairs whose image stays on the links at the two bits, by distance.*

**Reading.** The gauging that turns ring flips into pair moves is a non-invertible map of exactly the kind the reference defines: one isometry, no randomness, local, and it forgets the charged operators. H15.2 holds with the stated exception, which is a finite-size effect of a closed surface (the reference works on an infinite chain, where the flip of all spins is not a local operator). This is a statement about a map between two descriptions, not yet a dynamics: `phi` goes from vertices to links, and to iterate it one needs a second map from links to the vertices of a larger graph. The (3,0) subdivision of v13 is a candidate, not tried.

## S2b: the gauging map as a sequential circuit along the trace (`t15_sequential.py`, 3 checks)

Spins on the tiles of a Spectre patch, links between tiles that share an edge. Two layers of reversible gates: (1) every link takes up the wall between its two spins; (2) every tile, the last visited first, empties its spin into its parent, a neighbour visited before it (**Definition**: the most recent one). A tile with no earlier neighbour has no parent: a root.

* **The circuit does the map (Exact, as a linear map over F_2; octahedron, and tile graphs of levels 2 and 3 both ways).** Afterwards the links hold the domain walls and only the roots hold a spin. With one root this is the unitary map of S2 with the root as the hole; the non-invertible map of the closed surface is this circuit followed by forgetting the root.
* **Layer 2 has to run against the curve (Exact).** Run along the curve it does not empty the spins: a parent must still be full when its child is emptied. The inverse, from walls back to spins, runs along the curve, roots first. So gauging and ungauging are sweeps in opposite directions.
* **The trace has many roots, fewer forward than backward (Exact per level).**

| level | tiles | supertiles of height 1 | roots, forward | roots, backward | largest distance to a root, forward / backward | longest chain |
|---|---|---|---|---|---|---|
| 2 | 71 | 8 | 7 | 8 | 4 / 3 | 20 |
| 3 | 559 | 63 | 45 | 63 | 6 / 3 | 68 |
| 4 | 4401 | 496 | 317 | 496 | 6 / 3 | 222 |
| 5 | 34649 | 3905 | 2333 | 3905 | 6 / 3 | 737 |

  Read backward, exactly one tile of every height-1 supertile arrives touching nothing visited before. Read forward this happens less often (0.88, 0.71, 0.64, 0.60 of the supertiles): 6.7% of the tiles at level 5 against 11.3%.
* **Other orders (Counted, level 3, 100 orders of the children).** Roots forward 17 to 103 (median 66), backward 46 to 122 (median 71); forward has fewer in 59 of 100. Shuffled orders: 93 to 108. The trace (45 and 63) has few roots both ways, and the sign of the difference is not a property of hierarchical orders.

**Reading.** Along the trace the gauging circuit is the many-hole case of S2: invertible, with every erased operator turned into a string to a root at most 6 tiles away forward (3 backward), at the price of keeping one spin in about 15. So dense holes give back both invertibility and locality; a closed register has neither hole nor string and forgets. The direction enters twice: the circuit must run against the order, and the order has fewer roots forward. The first is true of any order; the second is a property of this one.

## S2c: the three limits of S2 and S2b (`t15_limits.py`, 4 checks)

S2 ended with three things not checked. They are now.

**A. Which Hamiltonian the map carries: a duality, not a symmetry (Exact, K4 and the octahedron, three sets of couplings each).** In the basis of link fluxes the paper's `H_gauge` with `J = kappa = 0` commutes with every triangle term `B_f`, and on the flat sector its spectrum is, to 1e-14, that of

`-Gamma sum_<pq> Z_p Z_q - (g/2) sum_p X_p + g V/2 - K F` on the even sector:

the transverse-field Ising model on the register graph. The pair move is the Ising coupling and the cost `g` of a pair-bearing cone point is the transverse field. So `phi` does not map `H_gauge` to itself; it maps it to a different and simpler model. The `J` term (and with it the dipole term) does not stay in the flat sector: `tau^x_e` changes `B_f` on the two triangles at `e` (norm of the leak 1.04 and 2.94 at `J = 0.3`). **Argument:** on a family of registers the competition between `Gamma` and `g`, on flat states and without the matter terms, is therefore the Ising transition of the register graph; not computed here.

**Iterating the map stops after one step (Exact).** `phi* phi` applied twice is twice `phi* phi`: up to the factor it is a projection (onto the operators that commute with the flip of all spins), so going back and forth between bits and links is not an evolution. The reference's two-dimensional case has the same form (their `D o D = E`).

**B. The circuit along the trace is locality-preserving in both directions (Exact over F_2, levels 2 and 3; depth of the tree at levels 4 and 5).** The circuit of S2b has range 1: every output depends on inputs at distance at most 1. Its inverse has range 4, 6 forward and 3, 4 backward at levels 2, 3, bounded by the depth of the tree plus one, and the depth is 6 forward and 3 backward at levels 4 and 5 too. So with the roots of the trace the map is an ordinary invertible automaton, and its dual in the sense of the reference is its inverse, the same gates in the opposite order: dualizable. With one root at the first tile the circuit still has range 1 and its inverse has range 10, 30, 85, 243 at levels 2 to 5 (the eccentricity of the root): locality-preserving from one side only, which is the reference's example of a sequential circuit that is not dualizable (their Section 5.3, as read from a machine summary).

**C. Roots of the trace against all orders (Counted, exhaustive).** For all 40320 orders of the 8 children:

| level | trace, forward / backward | forward: min, median, max | backward: min, median, max | forward fewer | equal | backward fewer | orders with no more forward roots than the trace |
|---|---|---|---|---|---|---|---|
| 2 | 7 / 8 | 1, 11, 19 | 2, 12, 22 | 21022 | 3944 | 15354 | 4902 |
| 3 | 45 / 63 | 1, 68, 113 | 15, 74, 145 | 23662 | 568 | 16090 | 4778 |

  So forward has fewer roots for 59% of the orders at level 3, the trace is in the best 12% forward and is not extreme, and there are orders with a single forward root at level 3: for those the patch grows with every tile touching what is there. Roots of the trace by level, 2 to 6: 7, 45, 317, 2333, 17683 forward; 8, 63, 496, 3905, 30744 backward (the number of height-1 supertiles, which obeys `a(k+1) = 8 a(k) - a(k-1)`; the forward count does not). The ratio forward to backward is 0.875, 0.714, 0.639, 0.597, 0.575.

**Reading.** The three limits close as follows. The map is a duality between the gauged model and an Ising model, not a symmetry of `H_gauge`, and it cannot be iterated into an evolution. The circuit along the trace is dualizable, because with roots at a fixed density it is an ordinary local invertible map; the single-root circuit is the non-dualizable kind. And "fewer roots forward" is a majority property of hierarchical orders (59%), not a law, and not special to the construction.

## S2d: four open items of the gauging map (`t15_open.py`, 4 checks)

**1. Ground states with the matter terms stay mostly flat (Numeric; v13's `H_gauge` on K4 and the octahedron, 48 sets of couplings each).** Weight of the ground state on the flat sector (`B_f = +1` for every triangle), `Gamma = 1`:

| | `J = 0` | `J = 0.3` | `J = 1` | v13's couplings (`J = 1`, `kappa = 0.3`, `g = 0.5`) at `K` = 0.1, 0.4, 1, 3 |
|---|---|---|---|---|
| K4 | 0.960 to 1 | 0.995 to 1 | 0.958 to 0.998 | 0.965, 0.978, 0.989, 0.997 |
| octahedron | 0.997 to 1 | 0.980 to 1 | 0.820 to 0.995 | 0.820, 0.898, 0.955, 0.990 |

  So the Ising description of S2c holds for at least 0.82 of the ground state everywhere tried, and for 0.90 at v13's default couplings on the octahedron. The loss is set by `J / K`. (At `J = 0` the weight is below 1 only through `kappa`.)

**2. The registers sit on the pair-move side of the Ising crossover (Numeric).** For `-Gamma sum Z Z - h sum X`, `h = g / 2`, on the even sector, the curvature `-d2 E0 / dh2` peaks at `h` = 1.06, 1.84, 2.94 for K4, the octahedron and the icosahedron (degree 3, 4, 5), that is `g` = 2.1, 3.7, 5.9 `Gamma`. v13's default is `g = 0.5 Gamma`. These are crossovers of 4, 6 and 12 spins, not transitions; for large triangulated registers the critical field of the triangular lattice applies (near `h = 4.8 Gamma`, quoted from memory, to be checked).

**3. A hole that hops (Definition; Exact diagonalisation).** In the flux basis the model with the bit of vertex `r` missing has the same states as the closed one; the charge at `r` is simply not counted. Let the position of the hole be a variable and let it hop to a neighbour with amplitude `t`, changing no flux: this re-tiles the two cone points and nothing else, so the hop is local, unlike a planar ribbon.
  * **The hop is almost free.** The ground states for the hole at neighbouring vertices overlap by 0.952 to 0.999 (four sets of couplings, both graphs), and the lowest band of the full model is `E_0 - t x overlap x` (eigenvalues of the adjacency matrix) with an error below 0.012 `t` at `t = 0.05`; the next level is 2.8 to 3.6 above.
  * **It moves coherently and comes back.** On the octahedron, started at one vertex, the hole is at the opposite vertex with probability 0.75 after 22 units of `1 / Gamma` and back at the start with 0.73 after 60; the tight-binding curve agrees to 0.006.
  * **The hole holds charge.** Probability that the links at the hole carry odd flux, against a vertex of the closed model: 0.31 against 0.10 and 0.45 against 0.21 at `g = 4 Gamma` (K4, octahedron); 0.05 against 0.013 and 0.09 against 0.02 at `Gamma = 0.2`, `g = 2`; about one half for both at `g = 0.5 Gamma`. The energy is lower with the hole by 0.05 to 1.26.
  * This is a dynamics, and it is reversible. With S2: the strings of the erased operators end on the hole and move with it.

**4. Gauging followed by subdivision: states pass, moves do not (Exact, K4 to its midpoint subdivision, 10 vertices and 24 links).** The links of a register are the new vertices of its midpoint subdivision. The map that copies each flux onto the two halves of its link and puts none on the 12 inner links sends all 64 physical states to physical states, keeps the charge of every old vertex and leaves every new vertex uncharged. But none of the 24 pair moves of the fine register maps the image into itself; a coarse pair move is two fine ones (the two halves, all 6 links), passing through a state with a charge on the midpoint. So the refinement is an embedding of states that does not intertwine the dynamics: not an automaton in scale. A **Negative** for the hypothesis of `NONINVERTIBLE_GAUGING.md`.

![open](fig_open.png)

*S2d. (a) Weight of the ground state on the flat sector against the triangle term, octahedron, `g = 0.5`, `kappa = 0.3`. (b) Curvature of the Ising ground energy on three registers; dashed: v13's default. (c) The hole on the octahedron in time.*

**Reading.** The duality to an Ising model is a good description of the model as the paper uses it (1), and the paper's couplings are on the side where pair moves dominate (2). The first reversible dynamics of the geometry itself is the hopping hole (3): cheap, local and coherent. An evolution in scale by gauging and subdividing does not exist in the simple form tried (4).

## S2e: larger registers, the hole with the unpaired mode, and whether that is a direction (`t15_more.py`, 4 checks)

**I. The Ising crossover on registers of up to 20 bits (Numeric).** Triangulated spheres from the tetrahedron, octahedron and icosahedron (`t13_square_sphere.Surface`), even sector, Lanczos.

| register | bits | mean degree | `h` at the peak of `-d2 E0 / dh2` | `g / Gamma` | `h` / mean degree |
|---|---|---|---|---|---|
| tetrahedron (1,0) | 4 | 3.00 | 1.05 | 2.10 | 0.349 |
| octahedron (1,0) | 6 | 4.00 | 1.84 | 3.67 | 0.459 |
| tetrahedron (1,1) | 8 | 4.50 | 2.29 | 4.59 | 0.510 |
| tetrahedron (2,0) | 10 | 4.80 | 2.69 | 5.38 | 0.560 |
| icosahedron (1,0) | 12 | 5.00 | 2.94 | 5.88 | 0.588 |
| octahedron (1,1) | 14 | 5.14 | 3.17 | 6.33 | 0.616 |
| tetrahedron (2,1) | 16 | 5.25 | 3.37 | 6.73 | 0.641 |
| octahedron (2,0) | 18 | 5.33 | 3.45 | 6.91 | 0.648 |
| tetrahedron (3,0) | 20 | 5.40 | 3.60 | 7.20 | 0.667 |

  The crossover moves up with the size, one curve for the three families, and has not converged at 20 bits. `g = 0.5 Gamma` is below it by a factor of 4 to 14: the registers are further on the pair-move side the larger they are. (The triangular-lattice value, from memory near `h = 4.8`, would be 0.8 in the last column.) A search turned up a recent paper on the transverse-field Ising model on spherical lattices, arXiv:2610.12663, not read.

**II. The hole and the unpaired Majorana mode (Exact; tetrahedron, octahedron, icosahedron).** Level-2 model `H = -(i/4) sum A_pq g_p g_q`, `A` a Kasteleyn orientation with `A^2 = -z` (`z` the degree: 3, 4, 5; checked). With the hole at `r` the mode at `r` is cut off (**Definition**); the 11 (5, 3) others have one unpaired mode, all of it on the neighbours of the hole. The hole hops with amplitude `t` and changes nothing else. There are two sectors of fermion parity.

* **In the parity of the closed ground state the hole is free.** The ground state with the hole is the closed ground state itself, for every position (overlap 1, no phase), at an energy `sqrt(z) / 2` higher. The band is `-t` times the adjacency spectrum. Reason: the closed ground state is an eigenstate of every term `i g_r (A g)_r` separately.
* **In the other parity the hole carries the mode and is caged.** The hop between neighbours is `-+ i t A_(r'r) / sqrt z`: the hole inherits the orientation of the model, with phase `pi/2` round every face (`-pi/2` for the other sign of the flux). Since `A^2 = -z` the band is two flat levels `+-t`. A hole started at a vertex is found there with probability `cos^2(t tau)`, at each neighbour with `sin^2(t tau) / z`, and never further (to 1e-30), against 0.75 and 0.87 beyond the neighbours in the free sector on the octahedron and icosahedron.
* The full model (position times Fock space) has these bands to 0.05 `t` at `t = 0.02`, an error of second order.
* **On registers with vertices of two degrees the caging is not exact (Exact diagonalisation; four registers of 8 to 16 bits).** There `A^2` is not a multiple of the identity.

| register | bits | degrees | free sector: overlap of neighbours | band width / `t` | with the mode: overlap | phase per face / `pi` | band width / `t` | largest probability beyond the neighbours |
|---|---|---|---|---|---|---|---|---|
| tetrahedron (1,1) | 8 | 3, 6 | 0.95 to 0.96 | 6.38 | 0 to 0.53 | -0.88 to 0.98 | 1.85 (2 levels) | 0.00 |
| tetrahedron (2,0) | 10 | 3, 6 | 0.97 | 6.95 | 0.18 to 0.58 | 0.44 to 0.67 | 2.84 | 0.90 |
| octahedron (1,1) | 14 | 4, 6 | 0.98 to 0.99 | 8.14 | 0.19 to 0.51 | 0.50 | 2.22 | 0.84 |
| tetrahedron (2,1) | 16 | 3, 6 | 0.98 to 0.99 | 7.72 | 0.29 to 0.63 | 0.38 to 0.59 | 2.55 | 0.88 |

  The free sector stays nearly free (overlap 0.95 to 0.99, no phase). With the mode the hole still feels a flux near `pi/2` per face and its band is 2.4 to 3.7 times narrower, but it is no longer flat and the hole escapes its neighbours (0.84 to 0.90), except on the 8-bit register. The unpaired mode has 0.5 to 1 of its weight on the neighbours of the hole. So the exact cage belongs to the registers with `A^2 = -z` (tetrahedron, octahedron, icosahedron); in general the mode slows the hole and gives it a flux.

**III. Is that a direction of time? (Exact.)** In the caged sector the current round the neighbours of the starting vertex has one sign at all times (largest 1.15, 1.00, 0.89 `t` on the three graphs) and the opposite sign for the opposite flux. The probabilities are identical for the two signs. So the motion has a hand, the hand is the sign of `Phi`, which is odd under both the mirror and complex conjugation, and reversing time together with the mirror is a symmetry. This is the rim current of v14 S1 again, now for the geometry: it expresses the sign of the flux and does not select it. A **Negative** for an arrow.

![more](fig_more.png)

*S2e. (a) `g / Gamma` at the Ising crossover against the size of the register; dashed: the default coupling. (b) Icosahedron: probability that the hole is at its start, and beyond the neighbours of its start, with and without the mode. (c) Current round the neighbours of the start for the two signs of the flux.*

**Where the search for a direction stands.** Every dynamics in v14 and v15 is one of three kinds: unitary with a real Hamiltonian (S3, S7 of v14; the hopping hole) and reversible; unitary with a flux, handed and reversible with the mirror (v14 S1; this stage); or irreversible because a measurement or a discarded region is put in (v15 S1, v14 S6). The non-invertible gauging (S2) is a fourth kind, a map that forgets without randomness, but it is not an evolution (S2c). What has not been tried is a process that uses that map as a step in time: closing a hole. In the flux description closing a hole forgets nothing (S2d); in the spin description it erases the single flips. Whether a physical process is described by the second is the open question, and it is a question about which description is the model, not a computation.

## S2f: the Ising model of the register beyond 20 bits (`t15_qmc.py`, 3 checks)

Monte Carlo for `-sum Z Z - h sum X` on triangulated spheres: the Suzuki-Trotter mapping to a classical Ising model on (register) x (imaginary time), Swendsen-Wang updates, time step 0.05, inverse temperature 8 (**Definitions**). Measured: the Binder ratio `U = 1 - <m^4> / (3 <m^2>^2)` of the magnetisation of a time slice, for `h` from 3 to 6.

* **Check against exact diagonalisation (Numeric).** At 12 and 20 bits `U` from the Monte Carlo differs from the exact ground-state value by at most 0.015 and 0.022 over the whole range (statistical error 0.005); the Monte Carlo is slightly high, the cost of the time step and the temperature.
* **The curves cross near `h = 4.8` (Numeric).** Icosahedral registers of 12 (exact), 42, 92 and 162 bits: the curves of consecutive sizes cross at `h` = 4.77, 4.83, 4.88, that is `g` = 9.5 to 9.8 `Gamma`. With the systematic difference above and a grid step of 0.2 these are good to about 0.1. The crossing drifts upward slowly with the size.

  So the Ising transition of large icosahedral registers is near `g = 9.7 Gamma`, about twenty times the default `g = 0.5 Gamma`, and close to the value remembered for the flat triangular lattice (`h` near 4.8, still to be checked against a source). The curvature peak of S2e (7.2 `Gamma` at 20 bits) is a different estimator and approaches from below.

## S3: a local classical rule on the tile graph (`t15_rules.py`, 4 checks with S5)

One bit per tile, neighbours = tiles sharing an edge (4 to 7 of them). Two linear rules: `P`, the new bit is the sum of the neighbours' bits mod 2; `Q`, the same plus the tile's own bit. For these, irreversibility is exact: one step loses as many bits as the nullity over F_2 of the adjacency matrix (plus the identity for `Q`), and what survives `t` steps is the rank of its `t`-th power. Checked by exhaustion on the 9 tiles of level 1.

| level | tiles | `P`: bits lost in one step / in the end (steps) | `Q`: the same | same degrees, edges rewired (min, median, max of bits lost in one step) |
|---|---|---|---|---|
| 2 | 71 | 1 / 1 (1) | 2 / 2 (1) | `P`: 1, 1, 5; `Q`: 0, 1, 3 |
| 3 | 559 | 1 / 1 (1) | 1 / 2 (2) | `P`: 1, 1, 1; `Q`: 0, 1, 2 |
| 4 | 4401 | 1 / 7 (7) | 1 / 4 (4) | `P`: 1, 1, 3; `Q`: 0, 0.5, 1 |

  **A Negative (Exact).** The linear rules are almost reversible: of 4401 bits, one is lost in a step and at most seven ever. The loss is not a rate per tile, and graphs with the same degrees and random edges lose the same. By the stop condition of `PLAN.md`, the tiling adds nothing to a local linear rule. Rules of the Life kind (Bailey and Lindsey) are not linear and were not tried; nothing here says they would differ from a random graph of the same degrees.

## S5: competing measurements (`t15_rules.py`)

Two Majorana modes on every tile. Each step measures the parity of the two modes of one tile (probability `q`) or of one mode of each of two neighbouring tiles (probability `1 - q`), all at random. The state stays a pairing (S1); the entanglement of a disc is half a bit per pair cut. 60 sweeps to settle, 12 samples; levels 4 and 5 (4401 and 34649 tiles). (**Numeric.**)

| `q` | bits per edge cut, discs of radius 100, 220, 470, 700, 1000, 1400 (level 5) | mean distance between paired modes |
|---|---|---|
| 0 | 0.37, 0.47, 0.56, 0.61, 0.66, 0.68 | 120 |
| 0.4 | 0.31, 0.35, 0.41, 0.44, 0.47, 0.50 | 81 |
| 0.6 | 0.19, 0.20, 0.22, 0.23, 0.25, 0.26 | 41 |
| 0.64 | 0.12, 0.17, 0.19, 0.19, 0.20, 0.20 | 31 |
| 0.68 | 0.13, 0.13, 0.13, 0.14, 0.13, 0.13 | 20 |
| 0.8 | 0.06, 0.05, 0.05, 0.06, 0.06, 0.05 | 8.7 |

* **Two regimes.** For `q` of 0.68 and above the entanglement of a disc is proportional to its boundary: a boundary law, with 0.13, 0.11, 0.05, 0.02 bits per edge cut at `q` = 0.68, 0.7, 0.8, 0.9. For `q` of 0.6 and below the entanglement per edge cut grows with the radius, roughly as its logarithm (0.37 to 0.68 over a factor 14 of radius at `q = 0`): more than a boundary law, less than a volume law. The change is between 0.64 and 0.68.
* Both regimes are below one bit per edge cut at these sizes; at `q = 0` the growth has not stopped at the largest disc.
* Limits: one patch, discs about one centre, the largest disc within a factor 2 of the patch; 60 sweeps may not be enough at small `q` (the mean pair length is larger at level 5 than at level 4). The same model on a periodic lattice is in the literature on measurement-only Majorana dynamics (Nahum and Skinner, from memory, to be checked); no comparison of the threshold was made, so nothing is claimed about what the tiling adds.

![rules](fig_rules.png)

*S5 and S2f. (a) Entanglement per edge cut against the radius of the disc, level 5, for several `q`. (b) Mean distance between paired modes against `q`. (c) Binder ratio of the register's Ising model for four sizes; dotted: the crossings.*

## S6 to S9 (`t15_s6_s9.py`, 5 checks; S6 needs `spectre_overlap.py` from the `spectre` repository)

### S6: two layers, a Negative (Exact)

One Majorana mode per tile of two consecutive levels (9 and 71 tiles; 71 and 559), coupled between the layers by the area of the overlap of the two tiles (v14 S9), the bond pointing from the older level to the newer; within a layer by shared edges, with a sign rule (the order of the trace, or random signs).

* **"Which layer is the older" is a choice of gauge.** Reversing every bond between the layers is the same as changing the sign of every mode of one layer. The spectrum and the flux through every triangle that has tiles of both layers (45 and 479 of them) are unchanged, for both sign rules. Any closed path crosses between the layers an even number of times, so the direction of those bonds drops out of every flux.
* The coupling between the layers alone is real after a change of phase of one layer: it has no part that is odd under complex conjugation.
* The ten lowest modes are not on the unpaired frontier: 0.10 and 0.17 of their weight on 0.18 and 0.17 of the tiles.

  So no quantity odd under conjugation is fixed by which level came first. By the stop condition of `PLAN.md` this is the second **Negative** for a flux fixed by the tiling (the first was v14 S7).

### S7: a drive that is odd under time reversal (Exact symmetries; Numeric response)

On the Ising form of the gauged model (S2c) on the icosahedron, `H0 = -sum Z Z - (g/2) sum X`, in the sector of even charge. The hand is the paper's `chi4` (120 paths from a vertex to its antipode; a bit is `X` here): odd under the mirror, real. The circulation `J` is the sum over the faces of the triple product of the three spins: odd under the mirror and under conjugation.

* **A phase on single links is not a drive.** `D = sum_<pq> (Y_p Z_q + Z_p Y_q)` is gauge-invariant, even under the mirror and imaginary: a pair move whose phase depends on the bits at its two ends. But `H0 + lambda D` is `H0` with other couplings after a rotation of every spin about `X` (spectra equal to 1e-8), and `J` and `chi4` do not change under that rotation. The circulation is zero to 1e-7 for every field tried. A complex pair-move amplitude of this kind can be transformed away.
* **A phase that depends on a third bit is.** `D2 = sum over faces and corners X_a (Y_b Z_c + Z_b Y_c)`: the phase of the pair move on `bc` depends also on the bit at the third corner of the face. Then, with a field `mu` on the hand:

| | `mu = 0`, `lambda = 0.1` | `mu = 0.05`, `lambda = 0` | `mu = 0.05`, `lambda = 0.1` | `mu = -0.05`, `lambda = 0.1` | `mu = 0.05`, `lambda = -0.1` |
|---|---|---|---|---|---|
| circulation, `g = 2` | 0 | 0 | -1.84e-4 | +1.84e-4 | +1.84e-4 |
| circulation, `g = 8` | 0 | 0 | -1.94e-4 | +1.94e-4 | +1.94e-4 |

  The circulation is `-0.037 mu lambda` (`g = 2`) and `-0.039 mu lambda` (`g = 8`): zero unless both are present, odd in each. `chi4` itself does not respond to the drive alone (0 to 1e-7), as the symmetry argument of the paper says.

  So the hand does select the sign of a circulation, at second order: a hand and a drive that is odd under time and even under the mirror together give a quantity odd under both, as the symmetries allow. The coefficient is small. This is still not an arrow: the drive is put in, and reversing it reverses the circulation.

### S8: one state space for links and Majoranas (Exact, K4)

On the six link fluxes of K4, let `S_pq` be the pair move on `pq` times the fluxes of the links that share a vertex with `pq` and come before it in a fixed order (**Definition**; any order works).

* The `S_pq` are Hermitian, square to one, and anticommute exactly when their links share a vertex: the algebra of the bilinears `i g_p g_q`.
* For the Majoranas the product round a face is a number. Here it is an operator, `i` times the plaquette flip times one or three fluxes; the four of them are Hermitian after the factor `-i`, commute with each other and with every `S_pq`. Setting them to the Majorana value leaves 8 of the 64 states.
* On those 8 states the `S_pq` have the same traces of all 64 products as the bilinears of four Majoranas, and `-(1/2) sum A_pq S_pq` has the levels `-sqrt 3, 0, sqrt 3` of the level-2 model with the same proportions.

  So the level-2 model lives on the links: a Majorana bilinear is a pair move dressed by fluxes, and the constraint that makes this exact ties each plaquette flip to fluxes (a flux attachment). The Gauss law is untouched, since everything is written in fluxes. Not done: the same on the octahedron and icosahedron, where the order of the links has to be chosen with the faces in mind; the relation of the constraint to `K_plaq`.

### S9: two holes (Exact for the Majoranas; exact diagonalisation for the gauged model)

* **Level-2 Majoranas, icosahedral registers of 12, 42, 92, 162 bits.** One hole costs 1.07 to 1.19 (`sqrt(5)/2` = 1.118 on the icosahedron). Two holes gain energy by being close, and their two unpaired modes split by twice that:

| distance between the holes | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| energy gained (162 bits) | 0.452 | 0.062 | 0.049 | 0.013 | 0.011 | 0.0031 | 0.0026 | 0.0004 |
| splitting of the two modes | 0.853 | 0.143 | 0.100 | 0.026 | 0.023 | 0.0063 | 0.0052 | 0.0009 |

  The fall is by about 4.4 for every two links, a length of 1.4 links, the scale of the gap of v13. A pair of neighbouring holes costs 1.8 instead of 2.2. On the 12-bit icosahedron two holes at distance 2 or 3 gain nothing and keep two exact zero modes.
* **Gauged model, octahedron.** One hole lowers the energy (by 0.08, 1.26, 0.08 for three sets of couplings: the charge there is not paid for). Two holes: energy relative to two single holes -0.007 (neighbours) and +0.066 (opposite) at v13's couplings; -0.21 and -0.18 at `g = 4`; -0.24 and -0.17 at `Gamma = 0.2`, `g = 2`. They attract where `g` dominates.

  So holes come more cheaply in pairs, and at level 2 a pair is bound by its two modes over about one link. Creation of holes two at a time is what the level-2 model favours; a move of the geometry that does it was not constructed.

![s6 to s9](fig_s6_s9.png)

*(a) S7: circulation against the field on the hand, at drive 0.1, for the drive on faces and on links. (b) S9: energy gained by two holes and splitting of their modes against their distance, 162 bits.*

## S10: how hard is the trace to compute (`t15_address.py`, 3 checks)

Each tile has an address: the child chosen at each level, from the top, and a last digit for the two tiles of the Mystic. The forward word gives at each tile the pose of the next tile seen from it; the backward word the pose of the previous one (v14 S5). The measure is the number of Myhill-Nerode classes per digit, for the function from address to step: the states an automaton needs at that digit. Addresses that are no tile, and the end of the curve, get outputs of their own (**Definitions**).

* **The rotation of the step is computed by a finite automaton, both ways (Exact per level, levels 2 to 5).** Reading from the top, the classes per digit are 1, 4, 7, 8, 8, 8 forward and 1, 4, 6, 6, 6, 8 backward at level 5, the middle values repeating as the level grows. Reading from the bottom: up to 26 forward and 25 backward.
* **The full step needs a counter, the same one both ways (Exact per level).** Classes per digit 1, 4, 8, 12, 16, 20 for both words: 4 more states per level, because a step out of a supertile of height `h` has a length of its own (v14 S5).
* **Backward is slightly simpler for the order of the construction, and that is not typical (Counted, level 4).** Total states for the rotation: 28 forward, 25 backward. For 40 other orders of the children: 33 forward and 36 backward in the median; forward is smaller in 34 and backward in 6. The order of the construction is near the simplest of them (5th percentile 29 and 31).

![address](fig_address.png)

*S10. States needed per digit of the address, level 5: (a) for the rotation of the step, (b) for the full step. (c) Total states for the forward and backward words at level 4: the order of the construction and 40 other orders of the children.*

**Reading.** A **Negative** for H15.3. The trace is as easy to compute backward as forward: a finite automaton for the rotations and the same counter for the lengths. The small difference that exists goes the other way for the construction's own order and has no fixed sign over other orders. "The substitution needs something that computes" is true and symmetric: the same machine reads the record in either direction.

## L1 to L4: the four stages left over (`t15_left.py`, 7 checks; about 15 min)

`python3 t15_left.py [--tests-only] [--only L1,L1w,L2,L3,L4]` writes `results_left.json`.

### L1: rules of the Life kind on the tile graph (Exact on windows; Numeric at scale)

One bit per tile; the new bit depends on the old bit and on the number of live neighbours. The family: born on a non-empty subset of {1, 2, 3}, survives on a subset of {0, ..., 4}; 224 rules, Life's own B3/S23 among them.

* **What one step forgets (Exact, by listing all states).** On the first 18 tiles of the level-2 trace, mean over the 224 rules of 18 minus log2 of the number of images: 2.32 bits when all tiles are updated at once; 4.04 when they are updated one after the other along the trace; 4.09 against the trace; 4.54 in a random order (12 orders). For B3/S23: 3.33, 6.50, 6.19, and 5.97 to 6.98.
* **Along the trace loses a little less than against it (Exact per window; Counted).** On the 68 connected windows of 16 consecutive tiles of the level-3 trace (every third start), the mean over the rules of "along minus against" is negative in 55 windows and positive in 13; mean -0.021 bits, standard error 0.003. The windows repeat: there are 16 distinct values, 11 of them negative, and the commonest window (26 of 68) gives -0.038. Rule by rule, along loses less in 8308 cases and against in 6045 of 15232. The effect is about half a percent of what is lost and has no fixed sign for a single rule or window.
* **The reversible family (Exact).** For `x_i -> x_i + [live neighbours in B]`, tile after tile, the sweep against the trace is the inverse of the sweep along it, so nothing is lost (test). The damage from one flipped bit after 1 to 4 sweeps is the same along and against within the errors at level 4 (linear rule: 340 +- 9 and 338 tiles after 4 sweeps; B = {3}: 56 +- 2 and 54), and larger than for a random order (121 and 44).
* **At scale the tile graph behaves as a lattice of degree 6 (Numeric).** After 300 steps from a random start on the level-4 graph (4401 tiles), 4 rules are dead, 18 frozen and 202 active. A triangular torus of 4356 sites gives the same three numbers and the same class for 220 of the 224 rules. The tile graph with its edges rewired gives 11, 37, 176 and agrees for 192.

**Reading.** A rule of the Life kind forgets at a finite rate per tile, unlike the linear rules of S3. That rate depends on the order of the updates far more than on its direction (0.5 bits between the trace and a random order, 0.02 between the trace and its reverse). The small preference for the forward direction is one more form of the fact that the trace read backwards is a different word (v14 S5); it is a property of the order, and the rule itself does nothing that the triangular lattice does not do.

### L2: the threshold of S5 on periodic lattices (Numeric)

One estimator for every graph: the number of pairs joining two strips, each a quarter of the system wide and a quarter apart. Where pairs are short it falls with the size and where they are long it grows, so the curves of two sizes cross at the threshold. 40 samples per point, `q` in steps of 0.02.

| graph | sizes | crossings |
|---|---|---|
| tile patches | levels 3, 4, 5 (559 to 34649 tiles) | 0.676, 0.678 |
| triangular torus (degree 6) | L = 24, 48, 96 | 0.669, 0.677 |
| square torus (degree 4) | L = 24, 48, 96 | 0.638, 0.659 |

The statistical error of a crossing is about 0.01. The threshold on the tile graph is that of the triangular lattice; the square lattice is lower by 0.02 to 0.04 and still drifting. It agrees with the window 0.64 to 0.68 that S5 read off discs. **Negative** for anything special to the tiling.

### L3: links and Majoranas beyond K4 (Exact)

`S_pq` = (pair move on the link pq) x (fluxes of the earlier links sharing a vertex with pq). All checks are by the algebra of Pauli strings with phases, so the size of the register does not matter.

| register | bits | links | independent face constraints | states left | copies of each parity sector | fluxes in one constraint |
|---|---|---|---|---|---|---|
| K4 | 4 | 6 | 3 | 2^3 | 2 | 1 to 3 |
| octahedron | 6 | 12 | 7 | 2^5 | 4 | 1 to 3 |
| icosahedron | 12 | 30 | 19 | 2^11 | 32 | 1 to 4 |
| icosahedral, 42 | 42 | 120 | 79 | 2^41 | 2^20 | 1 to 6 |
| icosahedral, 92 | 92 | 270 | 179 | 2^91 | 2^45 | 1 to 8 |
| icosahedral, 162 | 162 | 480 | 319 | 2^161 | 2^80 | 1 to 7 |

* On every register the `S_pq` are Hermitian, square to 1, and anticommute exactly when the two links share a vertex: the algebra of `i g_p g_q`.
* The product round a face, `+i` for the Majoranas, is a plaquette flip times fluxes. These constraints commute with every `S_pq` and with each other; `F - 1` of the `F` are independent, and the dependent product is `+1`, not `-1` (the test that could fail), so `2^(n-1)` states are left for `n` bits.
* The fermion parity (the product of the `S_pq` over a perfect matching) is not fixed by the constraints: both parities occur.
* Dense check on the octahedron: 32 states, the levels -3, -1, 1, 3 of the level-2 model, each with 4 times its Majorana multiplicity.

**Limits.** The constrained space is larger than the Majorana space by `n/2 - 1` qubits that the `S_pq` do not touch. This construction is the edge-operator part of the encoding of Bravyi and Kitaev (2002) and of the two-dimensional bosonization of Chen, Kapustin and Radicevic (2018), with one Majorana per vertex in place of two; it is not new, and those papers have no idle qubits. What it adds here is the dictionary: a Majorana bilinear of the level-2 model is a pair move dressed by fluxes, and its Gauss law is a plaquette flip times fluxes.

### L4: a move that creates two holes (Exact at level 2; exact diagonalisation for the gauged model)

Level-2 model on icosahedral registers of 12 to 162 bits.

* **Cutting off one bit closes the gap; cutting off two linked bits does not.** Turn off the links at a bit by a factor `1 - s`. For one bit the gap falls to zero at `s = 1` (the bit and the rim each keep an unpaired mode). For two neighbouring bits, their own link kept, the gap falls from 1.78 to 0.95 (degrees 5 and 6) or 0.79 (degrees 6 and 6) at 162 bits and is nowhere smaller than at the end. The closed register is joined to the register with two holes and a dimer by a path without a level crossing.
* **One measurement does it.** Measure the parity `i g_a g_b` of a link in the closed ground state. The outcome that the dimer wants comes with probability 0.69 to 0.72. The rest is then the ground state of the register with the two holes with fidelity 0.995 (exactly 1 on 12 bits), 0.016 above its energy, where the gap is 0.79 to 0.95. The other outcome leaves the rest with the other parity: orthogonal to that ground state, 0.85 to 1.03 above it, one excitation.
* **Gauged model, octahedron.** Scaling the charges of two bits to zero keeps the gap open for the three sets of couplings of S9: 3.15 to 2.88, 2.58 to 2.85, 1.61 to 0.67 for neighbours; 3.15 to 3.40 for opposite bits.

**Reading.** A pair of holes on one link is what a single parity measurement of S1 makes, and what a smooth local change of couplings makes without closing the gap. A single hole can be made by neither without leaving a free mode. Separating the two holes afterwards costs the binding of S9. The move is on the couplings or by a measurement; a move of the triangulation itself (for instance one step of the substitution) that does this was not found, and the irreversibility is again that of the measurement.

![left over](fig_left.png)

*(a) L1: bits lost in one step on 18 tiles, mean of 224 rules. (b) L1: bits lost along the trace minus against it, 68 windows. (c) L2: pairs joining two far strips against q, tile patches and triangular tori. (d) L4: gap while links are turned off, 162 bits.*

## Not done

Every stage of `PLAN.md` and every item left over from it has been run. Open ends inside them: L1's direction effect on windows larger than 18 tiles and for other orders of the children; the threshold of L2 to better than 0.01; a version of L3 without idle qubits; a move of the triangulation that creates two holes.
