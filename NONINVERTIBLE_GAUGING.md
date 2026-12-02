# The gauging map of the monotile register as a non-invertible cellular automaton

Status: computed (`research/toymodel_v15/t15_gauging.py`, 5 checks, and `t15_sequential.py`, 3 checks, and `t15_limits.py` and `t15_open.py`, 4 checks each; results in `research/toymodel_v15/results_gauging.json` and `results_sequential.json`). Labels follow `QUANTGRAV_PLAN.md` and the toy models: **Exact** = an identity checked on every case by a self test, **Counted** = an exhaustive count, **Definition** = a choice made here, **Argument** = a deduction with the unproved step named, **Hypothesis** = a reading that nothing here tests. Nothing here is a derivation of gravity or of an arrow of time.

In the paper: the abstract, Figure `fig:gauging` in the Introduction and Result `res:gauging-map` at the end of the section on the vertex Gauss law of `quantgravbits_arealaw.tex`.

## 1. Summary

The paper `quantgravbits_arealaw.tex` describes hat tilings of a closed surface by one bit per cone point, and makes the model gauge-invariant with a Gauss law on links between cone points. A single ring flip is then not allowed; the allowed move is the pair move on a link. This note looks at the step from the bits to the links as a map of operators, and tests it against the definition of a non-invertible quantum cellular automaton given by Seifnashri and Shao [1].

* On a **closed** register the map is one isometry: completely positive, unital, pure, local on connected regions, and **not invertible**: it erases every operator that reads a single bit, and it sends the flip of all bits to the identity. It fails the reference's second condition by exactly that one operator.
* With **one bit removed** (a puncture, the seam of `toymodel_v13`) the same map is **invertible** and **not local**: the operator it used to erase becomes a string of links from the bit to the puncture, as long as the distance between them.
* The three facts about the seam found in `toymodel_v13` (single flips dressed by strings to the seam, of length 1, 2, 3 on the icosahedron; a second flux sector; the seam flux equal to the parity of the charge) are this second case.

So the register has a trade: a closed surface gives a local map that forgets, a punctured one a map that remembers by reaching to the puncture, and holes at a fixed density (section 5a) a map that remembers locally. The map relates two descriptions of one model: it carries the gauged Hamiltonian, without its matter terms, to the transverse-field Ising model of the register graph (section 6). It is not a time evolution; section 6a adds one, a hole that hops, which is reversible.

![the gauging map](research/toymodel_v15/fig_gauging.png)

*Figure 1. The map on the octahedron register, in the spin language of section 2. (a) Closed: flipping a bit goes to the links at that bit, comparing two bits goes to the link between them; reading one bit alone goes to zero and flipping all bits to the identity. (b) One bit removed: reading one bit alone goes to a string of links ending on the hole, and flipping all bits to the links at the hole. (c) Icosahedron, closed: the image of a comparison of two bits can be kept on the links at those two bits for every pair at distance 1 and 2 and for no antipodal pair.*

## 2. The map

A graph with a spin `s_p = +-1` on every vertex and a link variable on every edge. (**Definition.**)

```
D |s> = |d s>,     (d s)_pq = s_p s_q            a spin configuration goes to its domain walls
D X_p = A_p D,     D Z_p Z_q = tau^z_pq D        A_p = product of tau^x on the links at p
phi(a) = D a D^+ / 2                             on the flat link states: every closed loop of tau^z is +1
```

This is the Kramers-Wannier map of a chain [1, 2], written on a graph; in two dimensions the same construction is the passage to a Z2 gauge theory (Wegner [3]).

**Dictionary to the paper.** The paper's Gauss law is `G_p = -Z_p A_p = 1`, its bit is `Z_p`, its ring flip `X_p`, its pair move `Y_pq = X_p X_q tau^z_pq`. On physical states `-Z_p = A_p`. So with `X` and `Z` exchanged on the vertices:

| spin language (this note) | paper | image under `phi` |
|---|---|---|
| flip a spin, `X_p` | read the bit, `-Z_p` | the star `A_p` |
| compare two spins, `Z_p Z_q` | pair move `Y_pq` | the link `tau^z_pq` |
| read one spin, `Z_p` | single ring flip `X_p` | zero (closed); a string to the hole (punctured) |
| flip all spins, `eta` | parity of the charge, `prod (-Z_p)` | the identity (closed); the star of the hole (punctured) |

**Exact (K4).** On the 8 states of the paper's model on K4 that obey the Gauss law and are flat, the bits `-Z_p` and the pair moves `Y_pq` have the same traces of all 1024 products of generators as `phi(X_p)` and `phi(Z_p Z_q)`. The two are the same representation: the gauged model on flat states is the image of a plain spin model under `phi`.

## 3. The three conditions of the reference, on a closed register

Seifnashri and Shao [1] call a map of local operators a non-invertible QCA when it is (1) a locality-preserving quantum channel, the locality asked on connected regions only; (2) dualizable: its dual for the trace is again locality-preserving, which they show is the same as trace-preserving; (3) pure: not a sum of other completely positive maps. Automorphisms are the invertible case. (As read from the abstract and the first half of the paper; see section 7.)

All **Exact**, by matrices over all Pauli strings, on K4 (16 spin states, 8 flat states) and the octahedron (64 and 32):

| property | result |
|---|---|
| image of `D` | exactly the flat link states |
| completely positive, unital | yes: `phi(a) = V^+ a V` with the isometry `V = D^+ / sqrt 2` from the flat states onto the even spin states |
| pure | yes: one Kraus operator; Choi rank 1 (K4) |
| invertible | no: `phi` is zero exactly on the strings with an odd number of `Z`, multiplicative on the others, and onto all operators of the flat sector |
| locality | `X_p` goes to the star of `p`, `Z_p Z_q` to a string of links. On the icosahedron (over F_2; **Counted**) the string can be brought, by closed loops, onto the links at `p` and `q` for 30 of 30 pairs at distance 1, 30 of 30 at distance 2 and 0 of 6 at distance 3 |
| trace-preserving | for every Pauli string but one: the flip of all spins has trace 0 and image 1 |
| dual | `phi*(b) = D^+ b D`, and `phi*(1) = 1 + eta`: not unital |
| fusion | `D^+ D = 1 + eta`; `D D^+ = 2` on the flat sector; `phi* phi (a) = (1 + eta) a (1 + eta) / 2`; `phi phi* (b) = 2 b` |

So conditions (1) and (3) hold, and (2) fails by one operator. That operator is global: on the infinite chain of the reference it is not a local operator at all, and the condition holds. On a closed finite surface it is there, and its image is the statement that the charge is even, which is the paper's "only the 2048 even tilings are connected by pair moves".

Locality on connected regions only, and its failure for a disconnected pair, is the behaviour the reference describes for Kramers-Wannier.

## 4. One bit removed

Remove the bit of one vertex and keep its links (the seam of `toymodel_v13`, S4: a cone point replaced by a gap). Its spin is then fixed. **Exact** on K4 and the octahedron:

| property | result |
|---|---|
| `D` | one-to-one from all spin states onto the flat link states; unitary |
| invertible | yes: no Pauli string is erased, every trace is preserved, `phi* phi` is the identity |
| `X_p`, `Z_p Z_q` | the star of `p`, the link `pq`, as before |
| `Z_p` | the string of `tau^z` from `p` to the hole |
| flip of all spins | the star of the hole: the product of `tau^x` on its links |

**Locality is lost (Exact on the icosahedron; Argument in general).** A link operator equivalent to the image of `Z_p` is a chain whose boundary is `p` plus the hole, and such a chain contains a path between them. The least number of links is therefore the distance to the hole: on the icosahedron 1 for 5 bits, 2 for 5 and 3 for the antipode (checked by exhaustion over the loop space).

**This is what `toymodel_v13` found at the seam.** There, with the law imposed at the retained vertices only: every single ring flip becomes gauge-invariant when dressed by a `tau^z` string to the seam, of length 1, 2, 3 on the icosahedron; the seam adds a second flux sector; and the seam flux `prod_(dangling) tau^x` equals the parity of the charge. In the dictionary of section 2 these are the third and fourth rows of the table, punctured column. The seam is where the erased operators go.

| | closed register | one bit removed |
|---|---|---|
| the map | isometry, not invertible | unitary |
| reading one spin (single ring flip) | erased | a string to the hole |
| flip of all spins (charge parity) | the identity | the star of the hole |
| local | on connected regions | no: range = distance to the hole |
| reference's conditions | (1) and (3); (2) up to one operator | an automorphism that is not locality-preserving |

## 5. What it has to do with the rest of v14 and v15

* **Against the measurement sweeps (v15 S1).** A sweep of parity measurements along the trace is also not invertible, and it is not pure: a measurement with its outcome forgotten has Choi rank 2 (**Exact**). The gauging map forgets without randomness. Figure 2.
* **Against the unitary circuits (v14 S7).** A circuit of rotations along the trace is reversed exactly by the circuit read backward. The reference conjectures that every non-invertible QCA is realised by a dualizable sequential circuit or defect [1]; a sequential circuit along the trace that does the map is given in section 5a.
* **Against the computability of the trace (v15 S10).** The trace is computed by the same finite automaton forward and backward (Figure 3), so no asymmetry enters there.

![measurement sweeps](research/toymodel_v15/fig_measure.png)

*Figure 2 (v15 S1). Parity measurements along the trace on a Spectre patch: (a) pairs that no longer depend on the starting state after 12 sweeps, level 3; (b) share of modes forgotten; (c) entanglement of a disc against the edges it cuts, level 4.*

![address automaton](research/toymodel_v15/fig_address.png)

*Figure 3 (v15 S10). States an automaton needs to compute the step of the trace from the address of a tile, forward and backward.*

## 5a. The map as a sequential circuit along the trace

Put the spins on the tiles of a Spectre patch and the links between tiles that share an edge. Two layers of reversible gates: every link takes up the wall between its two spins; then every tile, the last visited first, empties its spin into a neighbour visited before it. A tile with no earlier neighbour is a root.

* **Exact** (a linear map over F_2; the octahedron and the tile graphs of levels 2 and 3, both directions): after the circuit the links hold the domain walls and only the roots hold a spin. With one root this is the unitary map of section 4 with the root as the hole, and the non-invertible map of section 3 is the circuit followed by forgetting the root.
* **Exact:** the second layer has to run against the order of visit, and its inverse along it.
* **Exact per level:** the trace has 7, 45, 317, 2333 roots read forward at levels 2 to 5 and 8, 63, 496, 3905 read backward, the latter being exactly the number of height-1 supertiles. Every tile is within 6 steps of a root forward and 3 backward.

So along the trace the map is the many-hole case: invertible and local, at the price of one spin kept in about 15. This fills in the table of section 4 with a third column: no hole, forgets; one hole, remembers non-locally; holes at a fixed density, remembers locally. Section 6 shows that this circuit is dualizable in the sense of [1] and the one-root circuit is not.

## 6. The limits, checked

(`research/toymodel_v15/t15_limits.py`, 4 checks.)

**The map is a duality, not a symmetry (Exact, K4 and the octahedron).** With `J = kappa = 0` the paper's `H_gauge` commutes with every `B_f`, and on the flat sector its spectrum equals, to 1e-14, that of the transverse-field Ising model of the register graph on its even sector:

```
H_gauge (J = kappa = 0, flat)   <->   -Gamma sum_<pq> Z_p Z_q  -  (g/2) sum_p X_p  +  g V/2  -  K F
```

The pair move is the Ising coupling; the cost `g` of a pair-bearing cone point is the transverse field. `phi` does not send `H_gauge` to a Hamiltonian of the same form. The matter terms (`J`, `kappa`) contain single `tau^x_e`, which change `B_f` on the two triangles at `e`, so they leave the flat sector and have no image. **Argument:** the competition of `Gamma` against `g` on flat states is then the Ising transition of the register graph; not computed.

**It cannot be iterated into an evolution (Exact).** `phi* phi` applied twice is twice `phi* phi`: a projection up to the factor. The two-dimensional example of [1] has the same form (`D o D = E` on their constrained algebra, as read). On a chain the square is a translation; on a triangulated surface there is none.

**The circuit along the trace is dualizable; the one-root circuit is not (Exact over F_2).** In [1] a sequential circuit is dualizable when a second circuit of local gates, applied in the opposite order, gives the dual map, and both maps are then locality-preserving (as read). The circuit of section 5a has range 1. Its inverse, the same gates in the opposite order, has range 4 and 6 at levels 2 and 3 forward (3 and 4 backward), bounded by the depth of the tree plus one; the depth stays 6 (3) at levels 4 and 5. With one root at the first tile the inverse has range 10, 30, 85, 243 at levels 2 to 5: locality-preserving from one side only, the situation of their non-dualizable example.

**Fewer roots forward is a majority, not a law (Counted, all 40320 orders of the children).** At level 3 forward has fewer roots for 23662 orders, backward for 16090, and 568 are equal. The trace (45 and 63) is in the best 12% forward; some orders have a single forward root. By level, 2 to 6: 7, 45, 317, 2333, 17683 forward and 8, 63, 496, 3905, 30744 backward.

| | closed | one hole | holes at fixed density (the trace) |
|---|---|---|---|
| invertible | no | yes | yes |
| local | yes (connected regions) | no: range = distance to the hole | yes: range 1, inverse at most 7 |
| in the terms of [1] | non-invertible QCA up to one global operator | automorphism, not locality-preserving | an invertible QCA |
| spins kept | none | one | about 1 in 15 |

## 6a. Four open items, taken up

(`research/toymodel_v15/t15_open.py`, 4 checks; Figure 4.)

* **Ground states with the matter terms stay mostly flat (Numeric).** With `J` and `kappa` on, the ground state of `H_gauge` keeps 0.958 to 1 of its weight on the flat sector on K4 and 0.820 to 1 on the octahedron (48 sets of couplings each); 0.978 and 0.898 at the default couplings of `toymodel_v13`. The loss grows with `J / K`. So the Ising model of section 6 describes most of the state the paper uses.
* **The registers are on the pair-move side of the Ising crossover (Numeric).** The curvature of the Ising ground energy peaks at `g` = 2.1, 3.7, 5.9 `Gamma` on K4, the octahedron and the icosahedron; the default is `g = 0.5 Gamma`. These are crossovers of 4, 6, 12 spins. For large registers the critical field of the triangular lattice applies (near `g = 9.5 Gamma`, from memory, to be checked).
* **A hole that hops (Definition; Exact diagonalisation).** In the flux basis the punctured model has the same states as the closed one; the charge at the hole is not counted. Letting the hole hop to a neighbour without changing any flux re-tiles two cone points only. The ground states for neighbouring positions overlap by 0.95 to 1, the lowest band is `t x overlap x` the adjacency spectrum to 1% of `t`, and on the octahedron the hole reaches the opposite vertex with probability 0.75 and returns. Where `g` dominates the hole holds 2 to 4 times the charge of a vertex of the closed model. This is a reversible dynamics of the geometry, and the strings of section 4 move with the hole.
* **Gauging followed by subdivision is not an automaton (Exact, K4).** The links of a register are the new vertices of its midpoint subdivision. Copying each flux onto the two halves of its link maps physical states to physical states and keeps every charge, but none of the 24 pair moves of the fine register preserves the image; a coarse pair move is two fine ones through a charged midpoint. The hypothesis that subdivision plays the part of the half step of a chain is a **Negative** in this form.

![open items](research/toymodel_v15/fig_open.png)

*Figure 4. (a) Weight of the ground state on the flat sector, octahedron, matter terms on. (b) Curvature of the Ising ground energy on three registers; dashed: the default coupling. (c) The hopping hole on the octahedron.*

## 6b. Larger registers, the hole with the unpaired mode, and a direction

(`research/toymodel_v15/t15_more.py`, 4 checks; Figure 5.)

* **Larger registers (Numeric).** On nine triangulated spheres of 4 to 20 bits the Ising crossover of section 6 moves from `g = 2.1 Gamma` to `g = 7.2 Gamma`, one curve for the tetrahedral, octahedral and icosahedral families, not converged at 20 bits. The default `g = 0.5 Gamma` is further on the pair-move side the larger the register. By Monte Carlo (`t15_qmc.py`, checked against exact diagonalisation at 12 and 20 bits to 0.02 in the Binder ratio) the Binder curves of icosahedral registers of 12, 42, 92 and 162 bits cross at `h` = 4.77, 4.83, 4.88: the transition of large registers is near `g = 9.7 Gamma`, about twenty times the default.
* **The hole with the unpaired Majorana mode (Exact; tetrahedron, octahedron, icosahedron).** In the level-2 model `H = -(i/4) sum A_pq g_p g_q`, with `A^2 = -z`, cut off the mode at the hole. In the fermion parity of the closed ground state the hole is free: the ground state is the closed one for every position, the hop is `t`. In the other parity the hole carries the unpaired mode, which sits on its neighbours; the hop is `-+ i t A / sqrt z`, the phase round every face is `pi/2`, the band is two flat levels `+-t`, and a hole started at a vertex is found there with probability `cos^2(t tau)`, at each neighbour with `sin^2(t tau) / z`, and never further. The mode cages the hole.
  On four registers with vertices of two degrees (8 to 16 bits), where `A^2` is not a multiple of the identity, the cage is not exact: the hole with the mode still feels a flux near `pi/2` per face and has a band 2.4 to 3.7 times narrower than the free one, but it escapes its neighbours (probability 0.84 to 0.90 on three of the four). The exact cage belongs to the tetrahedron, octahedron and icosahedron.
* **A hand, not an arrow (Exact).** In the caged sector the current round the neighbours of the start has one sign at all times and the opposite sign for the opposite flux, while the probabilities are the same for both. The hand is the sign of `Phi`; time reversal together with the mirror is a symmetry.

![larger registers and the caged hole](research/toymodel_v15/fig_more.png)

*Figure 5. (a) `g / Gamma` at the Ising crossover against the size of the register. (b) Icosahedron: the hole at its start and beyond the neighbours of its start, with and without the mode. (c) The current round the neighbours of the start, for the two signs of the flux.*

**Four further stages (`research/toymodel_v15/t15_s6_s9.py`, 5 checks).** Two layers of consecutive levels: which is the older is a gauge choice, and no flux depends on it (Exact; a Negative). A phase on single pair moves can be rotated away; a phase that depends on a third bit, together with a field on the hand `chi4`, gives a circulation `-0.04 mu lambda` on the icosahedron, zero unless both are present (Numeric): the hand selects a sign at second order. On K4 the pair moves dressed by fluxes carry the algebra of the Majorana bilinears on the 8 states fixed by four commuting constraints, each a plaquette flip times fluxes (Exact): links and level-2 modes are one state space. Two holes at level 2 gain 0.45 at distance 1, falling by 4.4 per two links, and their modes split by twice that (Exact).

**The four items left over (`research/toymodel_v15/t15_left.py`, 7 checks).** Rules of the Life kind on the tile graph forget a finite share of the bits in one step (2.3 of 18 when all tiles are updated at once, 4.0 tile after tile along the trace, 4.5 in a random order; mean of 224 rules, Exact), and along the trace 0.02 bits less than against it (55 of 68 windows); at scale they give the classes of the triangular lattice for 220 of the 224 rules. The threshold of the competing measurements is 0.68 on the tile patches and on a triangular torus, 0.64 to 0.66 on a square one (Numeric; a Negative for the tiling). The dressed pair moves carry the algebra of the Majorana bilinears on every triangulated sphere tried, 4 to 162 bits, with `F - 1` independent and consistent face constraints, each a plaquette flip times fluxes (Exact); this is the edge-operator part of the encodings of [8] and [9], and `n/2 - 1` qubits stay idle. Two holes on one link are made from the closed level-2 ground state by one parity measurement (probability 0.7, fidelity 0.995 with the ground state of the register with the two holes) or by turning off the other links at the two bits, without closing the gap; a single hole closes it (Exact).

![left over](research/toymodel_v15/fig_left.png)

**Where the search for a direction stands.** The dynamics found so far are of three kinds: unitary with a real Hamiltonian, reversible; unitary with a flux, handed, reversible together with the mirror; and irreversible because a measurement or a discarded region is put in. The gauging map of this note is a fourth thing, a map that forgets without randomness, and it is not an evolution (section 6). A process that would use it as a step in time is the closing of a hole: in the spin description that erases the single flips, in the flux description it erases nothing (section 6a). Which description is the model is a choice, not a computation. **Not claimed:** that the index theory of the reference applies; that any of this selects a direction of time.

## 7. References

Read from the arXiv abstract pages; [1] also through a machine summary of about the first half of the PDF. None was read in full: check before quoting. [2] and [3] are quoted from memory and are not in `quantgrav.bib`.

1. S. Seifnashri and S.-H. Shao, *Non-Invertible Quantum Cellular Automata I: Microscopic Definition of Non-Invertible Symmetries*, [arXiv:2611.22928](https://arxiv.org/abs/2611.22928) (2026). `seifnashri2026`.
2. H. A. Kramers and G. H. Wannier, *Statistics of the two-dimensional ferromagnet*, Phys. Rev. 60, 252 (1941).
3. F. J. Wegner, *Duality in generalized Ising models and phase transitions without local order parameters*, J. Math. Phys. 12, 2259 (1971).
4. W. Holdhusen, B. M. McAmis and A. Rahmani, *Classical Cellular Automaton for Measurement-Only Entanglement Transitions*, [arXiv:2609.28743](https://arxiv.org/abs/2609.28743) (2026). `holdhusen2026`. Used in v15 S1.
5. D. A. Bailey and K. A. Lindsey, *A Game of Life on Penrose tilings*, [arXiv:1708.09301](https://arxiv.org/abs/1708.09301) (2017). `bailey2017`. Rules of this kind on the Spectre tile graph: v15 L1.
6. E. Grandjean and T. Grente, *Descriptive complexity for minimal time of cellular automata*, [arXiv:1902.05720](https://arxiv.org/abs/1902.05720) (2019). `grandjean2019`. Background for v15 S10.
7. T. Grente, *Conjunctive grammars, cellular automata and logic*, [slides](https://cana.lis-lab.fr/slides/20211207-Grente.pdf), 7 December 2021. `grente2021`.
8. S. B. Bravyi and A. Yu. Kitaev, *Fermionic quantum computation*, Ann. Phys. 298, 210 (2002), [arXiv:quant-ph/0003137](https://arxiv.org/abs/quant-ph/0003137). `bravyi2002`. Bibliographic data checked by search; the comparison with v15 L3 is from memory of the construction.
9. Y.-A. Chen, A. Kapustin and D. Radicevic, *Exact bosonization in two spatial dimensions and a new class of lattice gauge theories*, Ann. Phys. 393, 234 (2018), [arXiv:1711.00515](https://arxiv.org/abs/1711.00515). `chen2018`. Abstract read; volume and page from memory.

## 8. Reproduce

```
python3 research/toymodel_v15/t15_gauging.py      # 5 checks, then the tables above; about 10 s
python3 research/toymodel_v15/t15_sequential.py   # 3 checks, the circuit and the roots of the trace (needs SPECTRE_DIR)
python3 research/toymodel_v15/t15_limits.py       # 4 checks; the Ising duality, ranges, all 40320 orders; about 2 min
python3 research/toymodel_v15/t15_open.py         # 4 checks; flat weight, Ising crossover, hopping hole, refinement; about 5 min
python3 research/toymodel_v15/t15_more.py         # 4 checks; registers to 20 bits (about 7 min), the hole with the Majorana mode
python3 research/toymodel_v15/t15_qmc.py          # 3 checks; Monte Carlo for registers of 42 to 162 bits; about 6 min
python3 research/toymodel_v15/t15_s6_s9.py       # 5 checks; two layers, a drive, links and Majoranas, two holes; about 3 min
python3 research/toymodel_v15/t15_left.py        # 7 checks; Life-like rules, threshold on lattices, links beyond K4, creating two holes; about 15 min
python3 research/toymodel_v15/t15_figures.py      # the three figures (needs SPECTRE_DIR for figures 2 and 3)
```
