# toymodel_v13: a gauge-invariant joint model, and a surface with a seam

Plan: `PLAN.md`. Labels as in v12. No external code is needed for S1.

| script | stage | content | checks | result file |
|---|---|---|---|---|
| `t13_gauge_h.py` | S2 | which terms of the v12 joint model commute with the law; the gauge-invariant replacement; completeness; K4 by matrices | 4 | `results_gauge_h.json` |
| `t13_entropy.py` | S3 | the physical space as flux configurations; exact ground states on K4 and the octahedron; entropies of every vertex subset against the bound of Appendix D; charge-resolved bound | 7 | `results_entropy.json` |
| `t13_seam.py` | S4 | the octahedron with one vertex removed: seam flux and total charge, the two flux sectors, the energy of the string that dresses a single ring flip, mixing at `Gamma_s > 0` | 5 | `results_seam.json` |
| `t13_level2.py` | S5 | the seam as a 12th spin-1/2 puncture: fusion counts at every level, the classical Heisenberg model on 11 spins by total spin, level 2 with an unpaired Majorana | 3 | `results_level2.json` |
| `t13_register.py` | S6 | which cone angles a kite complex (hence a bit register) can have; the seam corners against them | 4 | `results_register.json`, `data_gap_by_k.json` (from `brentharts/spectre`) |
| `t13_bitkept.py` | S4B, S5B | S4 and S5 again with the replaced pentagon's bit kept and the seam attached to it by one link | 4 | `results_bitkept.json` |
| `t13_cone_cover.py` | S7 | hats around a cone point of the kite grid: exact cover on cones of 60 n, 120 n, 180 n degrees, apex covered or left as a hole; rings; lifts from quotient cones; `--figure`, `--deep` | 8 | `results_cone_cover.json`, `results_cone_cover_deep.json`, `fig_cone_480.png` |
| `t13_zero_modes.py` | S8 | zero modes of the level-2 matrix on a triangulation: `det A` is the square of the number of perfect matchings | 4 | `results_zero_modes.json` |
| `t13_square_sphere.py` | S9 | closed kite surfaces: octahedral spheres of squares and hexagons, with and without holes; the (3,0) subdivision of any triangulated surface as a register; `--figure` | 7 | `results_square_sphere.json`, `fig_square_hat_trick.png` |
| `t13_pairs_general.py` | S10 | the pair rule on the register of a general triangulation | 2 | `results_pairs_general.json` |
| `t13_majorana_gap.py` | S11 | the gap and the entropy of the uniform-flux Majorana model on families of triangulated spheres up to 4002 sites | 3 | `results_majorana_gap.json` |
| `t13_couplings.py` | S12 | exact geodesics of the flat kite metric; the dipole couplings `W` and the classical frustration on every register; comparison with v12 | 5 | `results_couplings.json` |
| `t13_gauss.py` | S1 | the Z2 Gauss law of `quantgravbits_arealaw.tex` Appendix D as a Pauli algebra on 12 + 30 qubits; the sphere and the sphere with one vertex removed | 5 | `results_gauss.json` |

Run: `python3 -I t13_gauss.py` (`--tests-only` for the checks only).

## S1 results (Exact: symplectic products of Pauli strings, no tolerance)

With `G_p = (-Z_p) prod_{e at p} tau^x_e` on the bit and edge qubits of the icosahedron:

* **The count is `2^|E|`, not `2^(|E|+1)`.** The 12 `G_p` commute and are independent (rank 12 of 42 qubits), so `dim H_phys = 2^30`. The appendix's `2^31` (and "projecting out `2^11` configurations") comes from multiplying `2^(|V|-1)` tilings by `2^(|E|-|V|+1)` links, which is `2^|E|`. Their product `prod G_p = prod Z_p` is the parity constraint, so only the 2048 even tilings occur.
* **The dressed ring flip is not gauge-invariant.** `X~_p = X_p prod_(e at p) tau^z_e` commutes with `G_p` but anticommutes with `G_q` at the 5 neighbours of `p`, for every `p`.
* **No dressing of a single flip works on the closed sphere.** `X_p S` with `S` a `tau^z` string commutes with all `G_q` only if the string has odd degree at `p` and even degree at every other vertex, impossible by the handshake lemma (solved over F2: no solution for any of the 12 `p`). This is the same fact as the parity: one flip changes `prod G_p`.
* **What is gauge-invariant is the pair move** `Y_pq = X_p X_q tau^z_pq` on an edge: it commutes with all 12 `G_p`, there are 30, and they connect all 2048 even-parity tilings.
* **A seam changes this.** Remove one vertex (a pentagon replaced by a gap, as in qwla Stage 11) and keep its 5 edges dangling. Then `prod_(p in R) G_p = (-1)^|R| prod Z_p prod_(e dangling) tau^x_e`: the seam carries the flux, `dim = 2^30` again (11 + 30 qubits, 11 independent laws), and **every** single ring flip becomes gauge-invariant when dressed by a `tau^z` string from `p` to the seam (length 1 for the 5 neighbours of the seam, 2 for 5 more, 3 for the antipode).

**Consequence for `quantgravbits_arealaw.tex`.** Eq. app-hgauge and Eq. unified-dyn do not commute with the Gauss law as written; the dimension in Eq. unified-dim and in the text after it is off by a factor 2. The geometry-matter entanglement of Appendix D (Shannon entropy) rests on the Gauss law only, so it survives, but with the pair move as the geometric operator. Whether the dipole terms `tau^z tau^z` can be made gauge-invariant is S2 (a `tau^z tau^z` on two edges anticommutes with the laws at their endpoints unless the edges close a string).



## S2 results (Exact on Pauli strings; K4 by matrices)

Term by term against the 12 laws on the icosahedron (every Pauli string of every expansion, presence projectors `n_e = (1+Z_p)(1+Z_q)/4` included):

| term | strings | anticommuting (string, law) pairs |
|---|---|---|
| pair move `X_p X_q tau^z_pq` | 30 | 0 |
| cost `g (1 - sigma_p)` | 12 | 0 |
| slot field `n_e tau^x_e` | 120 | 0 |
| plaquette `prod tau^z` on a triangle | 20 | 0 |
| dipole with `tau^x tau^x` | 6000 | 0 |
| v12 ring flip `X_p` | 12 | 12 |
| v12 dressed flip | 12 | 60 |
| **v12 dipole `n n W tau^z tau^z`** | 6000 | **22080** |

* **The v12 dipole term cannot be kept (Negative for that form).** `tau^z_e tau^z_e'` anticommutes with the law at exactly the endpoints the two edges do not share: 2 laws for the 120 adjacent pairs, 4 for the 315 disjoint pairs; never zero for `e != e'`. A gauge-invariant `tau^z` operator must be a closed string.
* **Two replacements (Definition).** The dipole sum written with `tau^x tau^x` (diagonal in the electric basis, where the law lives), and the 20 triangle strings `B_f` (19 independent, the cycle space of the icosahedron), which supply the only way `tau^z` can act in the bulk.
* **Completeness (Exact).** `Z_p`, `tau^x_e`, the 19 cycle strings and the 30 pair moves have symplectic rank 72 = 2 x 42 - 12, the full normaliser of the laws: every gauge-invariant Pauli operator is a product of them. So the model

      H_gauge = -Gamma sum_pq Y_pq + g sum_p n_p - J sum_e n_e tau^x_e - K sum_f B_f - kappa sum_{e<e'} n_e n_e' W_ee' tau^x_e tau^x_e'

  contains every move allowed by the law; any other gauge-invariant Pauli term is a product of these.
* **K4 by matrices** (4 bits, 6 links, 10 qubits, `Gamma = 1, g = 0.5, J = 1, K = 0.4, kappa = 0.3`, `W` from the tetrahedron's edge midpoints): `[H_gauge, G_p] = 0` to machine precision; physical space of dimension 64 = `2^|E|`; ground energy -6.774, gap 3.199. The v12 form has commutator norm 66.4 with the laws.

What this does to the physics: with the law, the pair move couples geometry and matter by construction (it toggles the electric flux on the edge it flips), and the `tau^z` operators appear only as closed strings. The v12 model's `kappa tau^z tau^z` frustration (`f = 0.363`, S3 of v12) is therefore not a feature of a gauged model; the dipole coupling in the gauged model is diagonal in the flux basis.


## S3 results (Exact diagonalisation; K4 with 64 and the octahedron with 4096 physical states)

**The physical space is the link fluxes (Exact).** In the basis of bit `Z_p` and link `tau^x_e` the law is diagonal, so the physical states are the `2^|E|` flux configurations `x`, and the bits follow: a cone point carries the Z2 charge `n_p = 1 - sigma_p = 1` iff an odd number of its links have flux -1. On this space the pair move is `tau^z_e` (a link flip, the two bits follow) and the triangle term flips three links; `g`, `J`, `kappa` are diagonal. So `H_gauge` is a transverse-field model on the links, `-Gamma sum tau^z_e - K sum B_f + diag(x)`. The Pauli model of S2 and this reduction give the same K4 spectrum to 2e-6.

**The geometry-matter entropy is the Shannon entropy (Exact).** Because the bits are a function of the fluxes, the entropy between all bits and all links is `-sum_sigma P(sigma) ln P(sigma)`, in all 54 ground states of the coupling grid on each graph (`Gamma` 0.2, 1, 3; `g` 0, 0.5; `K` 0, 0.4, 2; `kappa` 0, 0.3, 1) and for random states. This is Appendix D's statement; it holds because of the law, and says nothing about how spread over tilings the ground state is.

**The bound of Appendix D, `S(R) <= (|dR| - 1) ln 2`, is false as written (Exact counterexample).**
* Take `A` = the bits of `R` and the links with both ends in `R` (with or without the cut links). At `Gamma -> infinity` the ground state is the uniform superposition of all flux configurations. For `R` a single vertex `S = |dR| ln 2` exactly (3 ln 2 on K4, 4 ln 2 on the octahedron), one `ln 2` above the bound.
* In the grid it is violated in 46 of 54 ground states on K4 and 49 of 54 on the octahedron, always and only at single vertices, by up to 0.693 and 0.690.

**What does hold.** The charge of `R`, `Q_R = sum_{p in R} n_p mod 2`, is a function of `R`'s bits, so `rho_A` is block diagonal in it and `S = H(P_Q) + sum_Q P_Q S_Q` (checked to 1e-9). Then:
* `S_Q <= (|dR| - 1) ln 2` in every charge sector, for every `R`, in all 108 ground states (worst excess `-1e-7` on K4 and `-4e-6` on the octahedron, so the bound is attained);
* hence `S <= (|dR| - 1) ln 2 + H(P_Q) <= |dR| ln 2` (worst excess `-3e-4`, `-3e-3`).
The `-1` of the paper is the parity constraint on the flux through `dR`, and it applies to a state of definite charge, not to a superposition of charges.

**It is not a consequence of the law (Negative control).** A random physical state of the octahedron exceeds the sector bound by 0.58 (K4 is too small to show it: -0.016). The bound is a property of the ground states of local terms, not of gauge invariance.

**Matter alone has no bound (definition).** The entropy of only the links of `R`, with all bits traced out, includes the entanglement of the links with their own bits and is not limited by `|dR|` (excess 1.3 on the octahedron ground states). The area-law statement is therefore about regions that include their bits.

**Consequence for `quantgravbits_arealaw.tex`.** Eq. app-area-gauss and unified-boundary-flux need a fixed charge for `R` (or `+ ln 2`), and the sentence "bounding `S_matter`" needs the region to include its bits. The sum `S_total <= (C + ln 2)|dR| + 1/2 ln 2` of Eq. unified-total-area is not affected in form but depends on the clustering bound of the Majorana part, which S2 and S3 do not test.

Not done: larger graphs (the icosahedron needs symmetry blocks: `2^30` states); whether the saturation of the sector bound at large `Gamma` weakens at small `Gamma` as a function of region size.

## S4 results (exact diagonalisation: octahedron minus one vertex, 5 bits, 12 links of which 4 dangle onto the seam; 4096 physical states)

**Charge and seam flux (Exact).** With the law at the 5 retained vertices only, the physical states are again the `2^12` flux configurations, and the total charge `sum n_p` has the parity of the flux through the dangling links: `Pi_s = prod_{dangling} x_e = (-1)^(sum n_p)` (checked on all 4096). The closed sphere has only `Pi = +`; the seam adds a second sector. The dressed single ring flip `X_p tau^z(path to the seam)` commutes with all five laws for the 4 neighbours of the seam (path of 1 link) and for the antipode (2 links); the bare flip commutes with none of them.

**Setting (Definition).** Pair moves on the 8 inner links (coupling `Gamma`), the single flip of a seam-adjacent ring, which is `tau^z` on a dangling link (coupling `Gamma_s`), the 8 triangle terms `K` (4 through the seam), `g n_p`, and the `J`, `kappa` terms on inner links only. At `Gamma_s = 0` the sectors decouple (checked); at `Gamma_s > 0` they mix.

**Two flux sectors, nearly degenerate once the triangle term is on (Exact diagonalisation, 20 couplings).** At `Gamma_s = 0`, `Delta = E_0(Pi = -) - E_0(Pi = +)` is the price of one unit of charge absorbed by the seam. `bulk` is the first excitation inside the `Pi = +` sector.
* `K = 0`: `Delta` is 0.08 to 0.35, 0.2 to 0.7 of the bulk gap, and negative (-0.16) for `g = 0`, `kappa = 0.3`: the seam then prefers to hold a charge.
* `K >= 0.4` at `Gamma = 1` (12 couplings): `Delta` is 0.0004 to 0.046, and `|Delta| / bulk <= 0.04`. At `g = 0.5`, `kappa = 0`: `Delta = 0.122, 0.0032, 0.0006` for `K = 0, 0.4, 2`.
* `Gamma = 0.2` is again negative (-0.32, `Delta` larger than the bulk gap 0.10); `Gamma = 3`: 0.004.
So the seam is a two-level system (two flux sectors) split by much less than the bulk gap when the triangle term is on. This is the behaviour **H13.3** needs (the seam as a 12th puncture of spin 1/2: a doublet that the closed sphere does not have), shown on one 5-vertex example with no size dependence tested, and with the two sectors defined only at `Gamma_s = 0`. Not a result about 12 punctures or level 2.

**The string costs something, but little and nearly independent of its length (Exact for the energies; the state is a variational choice).** `S_d`, the product of `tau^z` along a shortest path of `d` links (1 for a neighbour, 2 for the antipode), maps sector `+` to `-`, so `Delta <= eps(d) = <psi_0| S_d H S_d |psi_0> - E_0` exactly (checked on 5 couplings in the tests, true in all 20). All off-diagonal terms are `tau^z`-type and commute with `S_d`; `eps(d)` is the change of the diagonal part alone.
* `eps(1)` is 0.11 to 3.2 and `eps(2)/eps(1)` is 0.94 to 1.43: the energy grows with `d` in 18 of 20 couplings, by up to 43% (it falls by 6% in the other two), and not linearly (no tension, no divergence). At large `K` it is nearly flat (0.1114, 0.1478 at `K = 2`, `g = 0`).
* `eps(1)` is 13 to 314 times `Delta` for `K >= 0.4` at `Gamma = 1`: the string state is a poor approximation of the lowest odd state. The cost of one absorbed charge is `Delta`, not `eps`.
Kill row of the plan ("strings cost nothing, so they are gauge, not physics") is not triggered: the string has an energy, the same order as a charge `g`.

**With `Gamma_s > 0` the charge is not conserved (Exact diagonalisation, `Gamma = 1`, `g = 0.5`, `J = 1`, `K = 0.4`, `kappa = 0.3`).** `<Pi_s>` is +1 at `Gamma_s = 0` and 0.028, 0.009, 0.003, 0.001 at `Gamma_s = 0.2, 0.5, 1, 2`: the ground state is almost an equal mixture of the two sectors, the mean charge goes from 2.68 to 2.51 of 5, and the first gap rises from 0.046 to 3.26. At these couplings the seam acts as a free reservoir of charge.

**What this does to the hypotheses.** H13.1 (single ring flips are gauge-invariant with a seam): confirmed at the algebra level, and the cost is finite and of order `g`. H13.3: supported only as a near-degeneracy at `Gamma_s = 0` and `K >= 0.4`; destroyed by `Gamma_s` of order 0.2 and above, so it needs the seam-adjacent flip to be weak.

Not done: a graph large enough to see a size dependence of `Delta`; the icosahedron minus a vertex (`2^30` states; needs symmetry blocks); the link to level 2 and the 11 + 1 punctures (S5); negative cones (S6).

## S5 results (icosahedron minus one vertex: 11 punctures on 25 edges; the 5 neighbours still form a 5-cycle, the rim of the gap)

**(a) Fusion counts (Exact; bookkeeping).** The number of paths of 11 spin-1/2 punctures to total spin 1/2 equals that of 12 punctures to 0, at every level (the last step of a path to 0 comes from 1/2). Both are 1, 32, 89, 122, 131, 132 for `k = 1, ..., 6` and 132 from there on, and 132 for SU(2). At level 2 the 11 punctures can only fuse to spin 1/2 (`2^5 = 32` paths). So "11 punctures with the seam as a boundary of spin 1/2" has exactly the Hilbert space of the closed sphere. This is a statement about the space, not about any Hamiltonian.

**(b) The Hamiltonian chooses spin 1/2 (Exact diagonalisation, classical limit).** Antiferromagnetic Heisenberg on the 11 spins (2048 states), lowest energy by total spin `S`: 1/2: -5.2020; 3/2: -4.1472; 5/2: -2.5459; 7/2: -0.2715; 9/2: 2.7935; 11/2: 6.25. The ground state has `S = 1/2`: the gap carries the spin of a 12th puncture without being told to. Coupling a 12th spin back to the five rim sites with strength `J_s` gives ground energy -5.202, -5.439, -5.683, -6.188 at `J_s = 0, 0.25, 0.5, 1`, a singlet for every `J_s > 0` (at `J_s = 0` the free spin makes a singlet and a triplet degenerate). At `J_s = 1` it is the closed icosahedron (-6.1879). So in the classical limit the closed sphere is the 11-spin ground doublet plus one spin bound to the rim with energy 0.986.

**(c) Level 2: the gap leaves an unpaired Majorana on the rim (Exact).** With the uniform-flux signs of the closed model (`A^2 = -5 I`, found by solving the 20 face conditions over F2) restricted to the 11 remaining sites:
* `A_11` is odd-dimensional and skew, so it has an exact zero mode. Because `A^2 = -5 I`, the removed row `a = A[keep, seam]` satisfies `A_11 a = 0`, so **the zero mode is the Majorana of the removed vertex, `sum_p s_{p,seam} gamma_p / sqrt 5` over the 5 rim sites** (weight exactly 0.2 on each rim site, 0 elsewhere; residual 3e-16).
* The other 10 singular values are all exactly `sqrt 5`: the five remaining modes keep the energy of the closed model. The lowest 32 levels are `-25/4 - (sqrt 5 / 2)(5 - 2 n)`, degeneracies 1, 5, 10, 10, 5, 1: ground energy -11.840 (closed: -14.208), first gap `sqrt 5`.
* The 11-Majorana algebra has two irreducible representations of dimension `2^5 = 32` (sign of the central element `i^5 gamma_1 ... gamma_11`) with the same spectrum: an exact two-fold degeneracy, which is the 11+1 counting of (a).

**What it says about H13.3.** The seam as a 12th spin-1/2 puncture is consistent at all three levels: the same space (a), a ground state of spin 1/2 (b), and a protected unpaired Majorana on the rim whose partner is the missing vertex (c). It is a consistency statement about these models and not a derivation: nothing here derives the seam's coupling, and the doublet of S4 (a near-degeneracy of 0.0004 to 0.05 of the gauge model, which breaks at `Gamma_s` of order 0.2) is not shown to be the same object as the exact level-2 degeneracy. The 11-site level-2 Hamiltonian is the closed one with the seam's five bonds and its mode removed; whether the gap's rim should keep the original signs is a Definition.

Not done: the link between the gauge model of S2 to S4 and the level-2 Majorana model (the gauge model has no `SU(2)_k` structure); levels other than 2 and the classical limit; a seam with more than one removed vertex.

## S6 results (Exact for the angle bookkeeping; Open for the tilings)

**The bit holds no curvature, of either sign (Exact).** A hat is a union of kites, so the angle sum at every vertex of the kite complex, and every cone angle, is a property of the complex and the same for all 4096 tilings. A flip changes `(V, E, F)` by `(-k, -k, 0)` and only ever creates flat 4-valent vertices (v12). The 12 deficits of +60 are fixed by the kite complex; the register `{0,1}^12` chooses between two tilings of a ring, and neither tiling knows the cone angle. A register cannot "hold" a negative cone; the only question is whether a kite complex can have one.

**Which cone angles the kite grid can have (revised with S7).** A cone point that is the hat's kite grid away from its apex has a holonomy that is a symmetry of the grid about the apex: `60 n` at a hexagon centre (V, `n` kites of 60 degrees), `120 n` at a hexagon corner (C), `180 n` at an edge midpoint (M). So the cone angles are exactly the multiples of 60. (The first version of this section also allowed `90 n` at M; 450 and 270 are not cone angles of the grid, because a quarter turn about an edge midpoint is not a symmetry.) The +60 cone of the Hat Trick is V with 5 wedges.

**The seam against that list (flat ball face, `beta = 120`; cone angle `600 - alpha`):**

| gap angle `alpha` | 30 | 60 | 90 | 120 | 150 | 180 | 210 | 240 | 270 | 300 | 330 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| cone angle | 570 | 540 | 510 | 480 | 450 | 420 | 390 | 360 | 330 | 300 | 270 |
| deficit | -210 | -180 | -150 | -120 | -90 | -60 | -30 | 0 | +30 | +60 | +90 |
| cone point of the grid? | no | V9, M3 | **no** | V8, C4 | no | V7 | no | flat | no | V5 | no |
| hats at the apex (S7)? | | M3 | | V8, C4 | | no (hole only) | | yes | | no (hole only) | |

* The first gap of `k = 3` (corners 120/90/120/90/120, cones 480/510/480/510/480): the three 120 corners can be cone points of the grid, and hats do tile around them (S7); the two 90 corners (510) **cannot**: 510 is not a multiple of 60. So no kite complex reproduces this seam: a **Negative** for the gap that started the project.
* Over the 24 recorded gaps (`k = 2` to 5, 120 corners) 76 corners are cone points of the grid and 74 of those allow hats at the apex. Only 2 gaps have all five corners on the grid, both with the corner set 120/180/60/120/60 (a 120/60/120/60 parallelogram with a straight point on one side: a near-rhombus sliver at `k = 4`, 362.481 degrees, and a 2 x 0.54 parallelogram at `k = 2`, 655.5 degrees); their 180 corner is a V7 cone, where hats cannot reach the apex. Every gap's deficits add to -660.
* A reflex gap corner of 300 (not recorded in the sweep, where the largest angle is 240) gives deficit +60, the cone the register does have.
The relaxed ball (`beta = 108.99`) is not a flat kite complex at all.

**A modelling note on S4 and S5.** They dropped the bit of the replaced pentagon (a Definition). The ring of 5 hats around that pentagon is still a ring on 40 kites with two tilings, so the register could stay `{0,1}^12` with the seam outside it; S4 and S5 model the other choice, 11 bits plus a seam. Which is right is not decided here; both are now computed (next section).

## v13 so far (S1 to S6)

* The Gauss law of Appendix D has `2^|E|` states, not `2^(|E|+1)`; the ring flip cannot be dressed on a closed sphere; the pair move can (S1).
* The v12 dipole term `tau^z tau^z` cannot be kept; with `tau^x tau^x`, the pair move, the triangle strings and the `n_e tau^x_e` terms the model contains every gauge-invariant move (S2).
* The physical space is the link fluxes; geometry-matter entropy is the Shannon entropy; the stated area bound is false by one `ln 2` for a single vertex and true per charge sector, for ground states and not for random states (S3).
* A seam makes single ring flips gauge-invariant; its two flux sectors are nearly degenerate for `Gamma_s = 0` and `K >= 0.4`; strings cost a finite amount that grows little with length (S4).
* The seam as a 12th spin-1/2 puncture is consistent in the path counts, in the classical Heisenberg ground state (spin 1/2) and in level 2 (an unpaired Majorana on the rim, the removed vertex's own) (S5).
* The register holds no curvature; the kite grid's cone angles are the multiples of 60, and the k = 3 gap's 510-degree corners are not among them (S6, **Negative** for that gap).
* Hats do tile around negative cone points of the grid: 480 degrees (8 kites at a hexagon centre, or 4 at a corner) and 540 (at an edge midpoint), with both hands; never around a hexagon centre with an odd number of kites (S7).
* The level-2 matrix with uniform flux has `det A = (perfect matchings)^2`; odd degrees do not prevent an even determinant (S8).

## S4B and S5B: the bit of the replaced pentagon kept (variant B)

**Definition.** Every pentagon keeps its ring and bit (the register is `{0,1}^12`, S6) and the seam is an extra site `s` attached to the replaced pentagon `p0` by one link, the hole boundary as a single flux channel. The law at `p0` gets one more factor, `G_p0 = -Z_p0 prod_(5 links) tau^x tau^x_s`; the seam link has no pair slot; the other terms are those of S2. Variant A (S4, S5) is the one with the vertex removed and its links dangling.

### S4B: gauge model on the octahedron (6 bits, 12 links + the seam link, 8192 physical states)

* **Seam flux is the total charge parity (Exact, checked on all 8192).** At `Gamma_s = 0` the seam flux is conserved, and the sector `Pi = +` is **exactly the closed model of S3** (ground energy equal to 1e-8 for three coupling sets); `Pi = -` is the same model with odd total charge.
* **The odd sector is the ground sector in 19 of 20 couplings** (`Delta = E_0(-) - E_0(+) < 0`; the 20th is +0.0000). This is the opposite of variant A, where `Delta > 0` for `K >= 0.4`. The size depends on `kappa`: at `Gamma = 1`, `g = 0.5`, `K = 0, 0.4, 2`, `Delta` is -0.029, -0.0076, -0.0005 for `kappa = 0` and -1.92, -0.148, -0.008 for `kappa = 0.3`; at `Gamma = 0.2` it is -5.39.
* **Near-degeneracy.** `|Delta| / bulk` (bulk = first excitation of the even sector, 1.5 to 7.7) is at most 0.005 in 9 of the 12 couplings with `K >= 0.4` at `Gamma = 1`; the other 3 are `K = 0.4`, `kappa = 0.3` (0.143, 0.047, 0.018 for `g = 0, 0.5, 1`). So the doublet of variant A returns for `kappa = 0` or `K = 2`, with the odd sector now below.
* **Strings (Exact energies of a variational state).** `eps(d) = <S_d H S_d> - E_0` for `d = 1` (flip the replaced pentagon itself), 2 (a neighbour of it), 3 (the antipode). `Delta <= eps(d)` in all 20 (checked in the tests for 4); `eps(1) < eps(2) < eps(3)` in 19 of 20 (the exception, `Gamma = 0.2`, has `eps(2) < eps(1)`); `eps(3) / eps(1)` is 1.34 to 2.22. A longer string costs more, again by a finite and moderate amount (+0.01 to +0.2 per link at `Gamma = 1`); there is no jump between the pentagon's own flip and the others.
* **`Gamma_s > 0`.** `<Pi_s>` goes from -1 at 0 to -0.37, -0.15, -0.07, -0.03 at `Gamma_s = 0.2, 0.5, 1, 2`, slower than variant A (+1 to 0.03 by 0.2). The mean charge stays 3.3 to 3.1 of 6.

### S5B: the seam as a 13th puncture on `p0`

* **Fusion counts (Exact).** 13 spin-1/2 insertions fuse to total spin 1/2 in **429** ways (SU(2)) and **64** at level 2, against 132 and 32 for variant A (11 + boundary). The extra seam spin doubles the level-2 space and multiplies the classical one by 3.25.
* **Classical Heisenberg (Exact diagonalisation, `S_z = 1/2` sector, 1716 states).** The 12-spin icosahedron plus a seam spin on `p0` with `J_s`: lowest energy by total spin `S`. At `J_s = 0`: S = 1/2: -6.18789 (the closed singlet times a free spin); 3/2: -5.288; 5/2: -3.920. At `J_s = 1`: -6.39481, -5.48178, -4.15563. The ground state is always `S = 1/2`; the seam bond gains 0.207 at `J_s = 1`.
* **Level 2 (Exact).** The closed uniform-flux matrix plus one pendant site with bond `t` has an exact zero mode; five singular values stay `sqrt 5` and the sixth is `sqrt(5 + t^2)` (checked for `t = 0.25, 0.5, 1, 3, 10`). The zero mode has weight `5 / (5 + t^2)` on the seam site and `t^2 / (5 + t^2)` on the five neighbours of `p0` (weight 0 on `p0`): 5/6 on the seam at `t = 1`. The ground energy at `t = 1` is -14.565 (closed model -14.208).
* **Variants A and B are one family.** As `t -> infinity` the seam site and `p0` are bound into a decoupled pair, the zero mode moves entirely onto the rim of `p0` (weight 1), and what remains is variant A: 11 punctures with an unpaired Majorana on the rim. Variant B at finite `t` is the same object with a finite bond; the unpaired Majorana sits on the seam when the bond is weak and on the rim when it is strong.

### What changes for the hypotheses

* **H13.1** (single ring flips are gauge-invariant with a seam): holds in both variants; with the bit kept the flip of the replaced pentagon itself is the 1-link string, the cheapest.
* **H13.3** (the seam as a 12th puncture): in variant B the seam is a 13th site, not a replacement; whether it counts as a puncture is a matter of the bond `t`. The 11 + 1 counting of S5 is the `t -> infinity` limit. The honest statement is a one-parameter family with a localised unpaired Majorana, not a fixed 12th puncture.
* **Sign of the sector splitting.** Variants A and B disagree on which flux sector lies lower (A: even; B: odd), so that is a property of the model chosen, not of the seam.

Not done: how the bond `t` or `J_s` follows from the geometry; a size dependence; the icosahedron in symmetry blocks for the gauge model.

## S7: hats around a cone point (`t13_cone_cover.py`; Exact searches on finite patches)

![Hats around a cone point of 480 degrees](fig_cone_480.png)

*Figure.* The cone of 480 degrees at a hexagon centre (8 kites at the apex, deficit -120), drawn with its angle scaled by 3/4 so that it closes in the plane (shapes are squeezed sideways; the combinatorics is exact). **a** A cover of radius 9 by hats of both hands: four hats share the cone point, two apex kites each. **b** The 8 apex kites left open (an octagon): a ring of 8 hats closes around it, as the ring of 5 does around a pentagon of the Hat Trick. Red dot: cone point; orange: reflected hats.

**Set-up.** The cone with `n` wedges is built from the universal cover of the punctured plane: a kite is (planar kite, sector mod `n`), and every hat of the plane, of either hand, whose interior does not contain the apex lifts to it. The search is a complete depth-first exact cover of all kites within `R` of the apex (hats may stick out), so "none" is a proof for that `R`, and "found" is a patch, not a tiling of the whole cone. Lengths: the hat's short edge is 1. Checks: the hat is 8 kites of the grid; the plane is recovered for the three apex types; the pentagon cone has exactly two rings of 5 hats per hand on the same 40 kites (v12's register); v12's "no hat has a pentagon cone point at a corner" is recovered.

**A parity rule (Exact).** A hat is 4 + 2 + 2 kites of three hexagons, so it has 2 or 4 kites at a hexagon centre, never an odd number. Hence **hats can cover a hexagon-centre cone point only if it has an even number of kites**: 300 (the pentagons of the Hat Trick), 420 (heptagons), 540 and 660 degrees are impossible, for both hands and every `R` (confirmed by exhausted searches). This is the reason behind two v12 results: no hat reaches a pentagon, and the complexes with heptagons have no tiling.

**The valence-8 vertex is tileable with both hands (Exact for the patches).** At `R = 10`, both hands (`found*`: by lifting a cover of the quotient cone; `undecided`: 3 million nodes without an answer):

| apex | wedges | cone angle | deficit | apex covered, 1 hand | apex covered, 2 hands | apex kites as a hole, 2 hands | rings of `n` hats (1 hand) |
|---|---|---|---|---|---|---|---|
| V | 2, 4 | 120, 240 | +240, +120 | none | found | found | 2 |
| V | 3, 5 | 180, 300 | +180, +60 | none | **none** | found | 2 |
| V | 6 | 360 | 0 | none | found | found | 2 |
| V | 7 | 420 | -60 | none | **none** | found | 2 |
| V | **8** | **480** | **-120** | none (exhausted, 11,170 nodes) | **found** | found | 2 |
| V | 9, 11 | 540, 660 | -180, -300 | none | **none** | found (9), undecided (11) | 2 |
| V | 10, 12 | 600, 720 | -240, -360 | none | found | found (10), undecided (12) | 2 |
| C | 1, 2, 3, 4 | 120 to 480 | +240 to -120 | none | found | none | |
| C | 5 | 600 | -240 | none | found* | none | |
| M | 1, 2 | 180, 360 | +180, 0 | none | found | found | |
| M | 3 | 540 | -180 | none | found* | found | |

* With one hand no cone is covered to radius 10 with its apex covered, the plane included: large one-handed patches of hats do not exist. All positive entries need reflected hats (4 of 44 hats in the `R = 10` cover of the 480 cone).
* **Rings.** Around a V apex left open, the orbit of one hat under the rotation of the cone closes into a ring of `n` hats on `8 n` kites for every `n` from 2 to 12, in exactly two ways per hand on the same kites. So an octagon hole carries the same two-state ring as a pentagon: the register bit of v12 exists at a negative cone point too.
* **A caveat on the small cones.** On the cones of 120 and 180 degrees (V with 2 wedges, C with 1, M with 1) a hat at the apex touches itself around the apex; these cones are quotients used for lifting, and in their lifts (V with 4 or more wedges, C with 2 or more, M with 2 or more) no hat touches itself. S9 confirms the square (V, 4 wedges) on a closed surface.
* **How far.** A cover of the 120-degree cone (2 wedges at V) lifts to a rotation-symmetric cover of every cone with an even number of wedges (checked for 4, 6, 8, 10, 12 at `R = 14` and `R = 18`: 29 hats times `n / 2`). With `--deep`: the 120-degree cones at V and at C are covered to `R = 90` (4908 and 4892 kites, 635 and 638 hats) and the 180-degree cone at M to `R = 60` (3270 kites; `R = 90` undecided at 40 million nodes). So the 480-degree cone has a 4-fold symmetric hat patch of radius 90 (about 2540 hats), and the plane has 3-fold symmetric patches about a hexagon centre and about a hexagon corner of that radius. Whether these extend to tilings of the whole cone is not decided here.

**What this changes.**
* S6's open point is answered: a negative cone point of the kite grid can carry hats, at 480 degrees (V8 or C4, deficit -120) and 540 (M3, deficit -180), with reflected hats present. The seam corners of angle 120 are of this kind; those of angle 90 (510 degrees) are still excluded.
* For open question 3 of `quantgravbits_arealaw.tex` (a closed substrate with other cone points): at hexagon centres only even valences can be covered, so candidates are spheres with square tiles (cone 240, deficit +120; six of them close a sphere), not pentagons; pentagons and heptagons can only be holes. Cone points of 120 and 180 degrees alone cannot close a surface with a hat tiling (**Argument**): such a surface is a quotient of the plane by a wallpaper group, and its tiling would lift to a periodic hat tiling, which the hat forbids. The hypothesis that an octahedral sphere of squares and hexagons carries a hat tiling with no holes is tested in S9: it does not, up to `T = 37`.

Not done: one-handed covers with holes at larger radius (undecided at 9 or more wedges); a proof that the patches extend.

## S8: zero modes of the level-2 matrix (`t13_zero_modes.py`; Exact, integer arithmetic)

Appendix F of `quantgravbits_arealaw.tex` argued that odd vertex degrees make `det A` odd and so exclude zero modes. That step is wrong; the correct statement is Kasteleyn's theorem. A sign pattern with the same flux on every face of a triangulated sphere is a Kasteleyn orientation or its reverse, so `det A = (number of perfect matchings)^2`.
* Icosahedron: 125 perfect matchings, `det A = 125^2 = 5^6`, as `A^2 = -5 I` says.
* A triangulation with 8 vertices, all of odd degree (3, 3, 5, 5, 5, 5, 5, 5): 18 perfect matchings, `det A = 324`, even. Odd degrees do not make the determinant odd (here it is still non-zero).
* The octahedron with a vertex stacked on every face (14 vertices): no perfect matching, `det A = 0`.
* `det A = (matchings)^2` on 40 random triangulations with 8 to 14 vertices.
So the level-2 model on a triangulation has no zero mode iff the triangulation has a perfect matching. Nothing here gives a gap that stays open as the number of cone points grows, which the area bound of the appendix needs.

## S9: closed surfaces (`t13_square_sphere.py`; Exact, every search exhausted)

![The octahedral Hat Trick](fig_square_hat_trick.png)

*Figure.* The octahedron cut (3, 0): 6 square tiles left open and 32 hexagons covered by 24 hats of one hand (tints: the six rings of 4 hats). **a** All rings in state 0. **b** One ring flipped (dark): its outline is unchanged and its four hats are cut the other way. Outlines are hat boundaries; the holes are the squares (8 kite edges each).

**Set-up.** A triangulated surface gives a kite complex with one tile per vertex: a kite is a pair (vertex, triangle at it). A hat is placed by walking a fixed labelled tree of 8 kites (one per hand, taken from the planar hat), so the code needs no coordinates and works on any oriented triangulation. Checks: tile counts and degrees of the `(a, b)` subdivisions of the tetrahedron, octahedron and icosahedron; the icosahedral (3, 0) with its pentagons open has exactly 4096 tilings per hand (v12), and (1, 1), (2, 1) none.

**The hypothesis fails: no sphere of six squares and hexagons has a hat tiling without holes (Negative; exhausted for all 16 octahedral `(a, b)` with `T <= 37`, both hands).**

| | `T` = 1 | 3 | 4 | 9 | all others to 37 |
|---|---|---|---|---|---|
| no holes, one or both hands | 0 | 0 | 0 | 0 | 0 |
| 2 opposite squares open (1 hand / 2 hands) | 0 | **4 / 8** | 0 | 0 | 0 |
| 2 adjacent, or 4, squares open | 0 | 0 | 0 | 0 | 0 |
| all 6 squares open (1 hand / 2 hands) | (empty) | 0 | 0 | **64 / 128** | 0 |
| no holes, a hat may wrap a whole square and touch itself (2 hands) | 16 | 0 | 16 | 0 | 0 |

* **Hats at cone points on a closed surface exist, with two holes.** On the truncated octahedron (`(1, 1)`, 14 tiles) with two opposite squares open, 8 hats of one hand cover the other 4 squares and the 8 hexagons, in 4 ways per hand; each covered square carries two hats with two kites each. So v12's "no hat ever has a cone point at a corner" is a fact about pentagons (parity, S7), not about cone points.
* **An octahedral Hat Trick.** `(3, 0)` with the six squares open has exactly `64 = 2^6` tilings of one hand (the two hands never mix: 128).

**The Hat Trick on any triangulated surface (Exact on eight surfaces; the general statement is an Argument).** Take a closed oriented triangulated surface `G`, cut every triangle into 9 (the (3, 0) subdivision) and leave the tiles at the vertices of `G` open. One hand, all tilings enumerated:

| `G` | vertices | Euler characteristic | degrees (hole = polygon of that many kites) | hats | tilings |
|---|---|---|---|---|---|
| tetrahedron | 4 | 2 | 3 x 4 | 12 | 16 |
| triangular bipyramid | 5 | 2 | 3, 3, 4, 4, 4 | 18 | 32 |
| octahedron | 6 | 2 | 4 x 6 | 24 | 64 |
| torus, 7 vertices | 7 | 0 | 6 x 7 | 42 | 128 |
| a random sphere | 10 | 2 | 3, 3, 4, 4, 5, 5, 5, 5, 7, 7 | 48 | 1024 |
| genus 2 (two tori glued) | 11 | -2 | 6 x 8, 10, 10, 10 | 78 | 2048 |
| icosahedron (the Hat Trick) | 12 | 2 | 5 x 12 | 60 | 4096 |
| octahedron with a vertex on every face | 14 | 2 | 3 x 8, 8 x 6 | 72 | 16384 |

In all eight:
* the number of tilings is exactly `2^|V(G)|`: one bit per vertex of `G`, a ring of `deg(v)` hats on `8 deg(v)` kites with two states;
* there are `3 |F(G)|` hats (two per edge of `G`);
* the number of vertices of the hat complex is `7 |F(G)| - sum over the edges pq of G of sigma_p sigma_q` for every tiling (140 - n11 on the icosahedron, as in v12).

Why at least `2^|V|` holds for every `G` (Argument): each (face, corner) of `G` contributes the same 8 kites to the ring of that corner, and S7 found the ring of `n` hats in two states for every `n` from 2 to 12; that there is nothing else is the exhaustive count above. The holes have cone angle `60 deg(v)`: positive, zero or negative curvature, on a surface of any genus. So the 12-bit register of v12 is one member of a family with as many bits as wanted, with the same nearest-neighbour vertex count on `G`. This is a family of the kind Appendices C and F of `quantgravbits_arealaw.tex` assume, with one difference from what they say: the cone points are holes, and for odd degree they must be (S7).

**What stays as it was.** The curvature is still not dynamical: the bits never move a hole. For `n` other than 3 no `(n, 0)` or `(a, b)` subdivision of the octahedron has a tiling with the squares open (to `T = 37`), as for the icosahedron.

Not done: the pair qubits and the couplings `W` on a general `G` (by locality the pair rule of v12, a pair on the edge `pq` iff both bits are 0, should carry over; not computed); the level-2 model on these `G`; surfaces where the holes are not at the vertices of a (3, 0) subdivision.

## S10: the pair rule on any register (`t13_pairs_general.py`; Exact, every tiling of the eight surfaces of S9)

The flat vertex of a hat is the one point of its outline where the outline goes straight on; on the kite complex it is a fixed corner of a fixed kite of the hat's walk. For every tiling of every surface (16 to 16,384 tilings):
* a point carries at most two flat vertices;
* **two flat vertices meet exactly on the edges `pq` of `G` with `sigma_p = sigma_q = 0`**, one point per such edge, so the number of pairs is `n_00(sigma)`, at most `|E(G)|`;
* the hats of a ring in state 1 have their flat vertices on the hole, those of a ring in state 0 never;
* in the all-0 tiling every one of the `3|F| = 2|E|` hats is in a pair.
So the slot rule `n_e = (1 - sigma_p)(1 - sigma_q)` of v12 and the Gauss law of S1 carry over to any triangulation, with `G` in place of the icosahedron. The couplings `W` need distances and were not computed (an abstract triangulation has no embedding; the flat kite metric would give one: a **Definition** still to be made).

## S11: the gap assumption of the level-2 bound (`t13_majorana_gap.py`; Numeric, three families, up to 4002 sites)

The model is `H_2(G) = -|E|/4 - (i/2) sum s_pq gamma_p gamma_q` with uniform flux (a Kasteleyn orientation, built in linear time and checked on every face). It is the level-2 skein Hamiltonian on the icosahedron; on other `G` it is a **Definition**. `G` runs over the `(n, 0)` and `(n, n)` subdivisions of the icosahedron, octahedron and tetrahedron: 12, 6 or 4 cone points among hexagonal vertices, each the graph of a hat register by S9. Checks: `A^2 = -5 I` on the icosahedron; `|det A|` equals the squared number of perfect matchings on four small cases; the covariance is a pure state.

| family | sites `N` | gap (smallest single-particle energy) | modes below 1 |
|---|---|---|---|
| icosahedral `(n, 0)`, `n` = 1 to 20 | 12 to 4002 | 2.236, 1.663, 1.751, 1.781, ..., 1.7336, **1.7315** | 0 |
| icosahedral `(n, n)`, `n` = 1 to 10 | 32 to 3002 | 1.791, 1.625, 1.697, 1.733, **1.7244** | 0 |
| octahedral `(n, 0)`, `n` = 1 to 30 | 6 to 3602 | 2.000, 1.414, 1.608, 1.659, 1.678, 1.6828, **1.6827** | 0 |
| tetrahedral `(n, 0)`, `n` = 1 to 40 | 4 to 3202 | 1.732, 1.414, 1.514, 1.520, 1.5221, 1.5222, **1.5222** | 0 |

* **The gap stays open.** It converges within each family (to about `sqrt 3` = 1.732 on the icosahedral spheres, lower where the cone points are sharper), and no mode falls below 1 at any size. The largest energy tends to `2 sqrt 3` = 3.464.
* **The volume term vanishes.** Entropies of graph balls around a cone point and around the vertex farthest from the cone points (Peschel's formula), fitted to `alpha |dR| + beta |R| + c`: at the largest sizes `alpha` = 0.0716 (icosahedral, 56 regions up to half the sphere), 0.0727 (octahedral), 0.0743 (tetrahedral) nats per cut edge, `|beta| <= 0.0003` per site, `R^2 >= 0.998`; `|R|` alone gives `R^2` of 0.82 to 0.87. On the 12-site icosahedron the fit of the paper was `alpha` = 0.068, `beta` = 0.028.

So on these families the hypothesis of the conditional theorem holds and its conclusion is seen directly: a boundary law with about 0.073 nats per cut edge. What stays an assumption: that the skein Hamiltonian of a general `G` is this quadratic model (only the icosahedron is derived), and families with cone points of negative curvature or growing genus, which were not run.

## S12: the couplings `W` on any register, in the flat kite metric (`t13_couplings.py`; the metric is a Definition, the distances are exact)

**Definition.** `W_ee' = 1/r_AA' - 1/r_AB' - 1/r_BA' + 1/r_BB'` for pairs `e = (A, B)`, `e' = (A', B')` (v12's formula), with `r` the geodesic distance between hat centroids in the flat kite metric: every triangle of the subdivided surface is equilateral with side `2 sqrt 3` (the hat's short edge is 1) and the open tiles are filled in, so the surface is flat except at the vertices of `G`. A hat centroid is the centroid of the planar hat, which lies inside the hat. **This is not the metric of v12**: v12 used the chord and the great-circle distance between hat centroids on the round sphere of the hexasphere model, which needs an embedding. On the icosahedron the three are compared below.

**Geodesics.** Straight paths are found by unfolding triangle strips from the source and carrying the visible window across each edge; bends at cone points of negative curvature are added by a shortest-path closure over the vertices of degree above 6. Checks: on the regular icosahedron the distances from a vertex are 1, `sqrt 3` and `sqrt 7` (neighbours, second neighbours, antipode), on the octahedron 1 and `sqrt 3`, unchanged by subdivision; symmetry and the triangle inequality on a surface with six vertices of degree 8.

| `G` | pairs | cone points of negative curvature | classical `f` (unsatisfied share of the bond weight) | ground states (up to the global flip) |
|---|---|---|---|---|
| tetrahedron | 6 | 0 | 0.215 | 4 |
| triangular bipyramid | 9 | 0 | 0.251 | 1 |
| octahedron | 12 | 0 | 0.280 | 3 |
| torus, 7 vertices | 21 | 0 | 0.341 | 21 |
| random sphere, 10 vertices | 24 | 2 | 0.283 | 1 |
| icosahedron | 30 | 0 | **0.363** | 30 |
| genus 2, 11 vertices | 39 | 3 | not computed (more than 30 pairs) | |
| octahedron with a vertex on every face | 36 | 6 | not computed | |

* The two hats of a pair are `sqrt 21` = 4.583 apart on every surface (a local fact).
* **Icosahedron against v12.** In the flat metric `f = 0.3632` with 30 ground states; v12 has 0.3635 with the chord (60 ground states) and 0.3685 with the great circle (30). The sorted `|W|` of the flat metric correlate 0.984 and 0.989 with the two v12 matrices (largest difference of sorted entries 0.13 and 0.11 on a scale of 1). So the frustration of the closed sphere does not depend on which of the three metrics is used; the degeneracy does.
* **Every register is frustrated**: `f` from 0.22 to 0.36. `f` does not depend on which hat of a pair is called A.
* A fall-off exponent is not quoted: the surfaces are only a few pair sizes across (a fit over the icosahedron's 435 entries gives 2.6, against 3 for dipoles in the plane).

With S9, S10 and this, every term of `H_joint` of v12 and of the gauged `H_gauge` of S2 is defined on the register of any triangulated surface. Not done: any quantum computation on a register other than the icosahedron; `f` beyond 30 pairs; the couplings with the round metric where an embedding exists.
