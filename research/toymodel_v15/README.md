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

## S10: how hard is the trace to compute (`t15_address.py`, 3 checks)

Each tile has an address: the child chosen at each level, from the top, and a last digit for the two tiles of the Mystic. The forward word gives at each tile the pose of the next tile seen from it; the backward word the pose of the previous one (v14 S5). The measure is the number of Myhill-Nerode classes per digit, for the function from address to step: the states an automaton needs at that digit. Addresses that are no tile, and the end of the curve, get outputs of their own (**Definitions**).

* **The rotation of the step is computed by a finite automaton, both ways (Exact per level, levels 2 to 5).** Reading from the top, the classes per digit are 1, 4, 7, 8, 8, 8 forward and 1, 4, 6, 6, 6, 8 backward at level 5, the middle values repeating as the level grows. Reading from the bottom: up to 26 forward and 25 backward.
* **The full step needs a counter, the same one both ways (Exact per level).** Classes per digit 1, 4, 8, 12, 16, 20 for both words: 4 more states per level, because a step out of a supertile of height `h` has a length of its own (v14 S5).
* **Backward is slightly simpler for the order of the construction, and that is not typical (Counted, level 4).** Total states for the rotation: 28 forward, 25 backward. For 40 other orders of the children: 33 forward and 36 backward in the median; forward is smaller in 34 and backward in 6. The order of the construction is near the simplest of them (5th percentile 29 and 31).

![address](fig_address.png)

*S10. States needed per digit of the address, level 5: (a) for the rotation of the step, (b) for the full step. (c) Total states for the forward and backward words at level 4: the order of the construction and 40 other orders of the children.*

**Reading.** A **Negative** for H15.3. The trace is as easy to compute backward as forward: a finite automaton for the rotations and the same counter for the lengths. The small difference that exists goes the other way for the construction's own order and has no fixed sign over other orders. "The substitution needs something that computes" is true and symmetric: the same machine reads the record in either direction.

## Not done

S3 and S5 to S9 of `PLAN.md` (S4 is done as S2d, item 3); the Ising crossover beyond 20 bits (Monte Carlo); larger registers for the hole with the mode (free-fermion methods).
