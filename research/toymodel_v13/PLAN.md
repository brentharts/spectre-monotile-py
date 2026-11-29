# toymodel_v13: a gauge-invariant joint model, and a surface with a seam (plan, revision 0, draft)

Status: S1 done (see `README.md`). Labels as in v12: **Exact**, **Numeric**, **Definition**, **Hypothesis**, **Negative**. Nothing here is a derivation of gravity.

## 0. Why v13

v12 ends with a closed substrate: 12 bits at the cone points, 30 pair-qubit slots, the joint Hamiltonian `H_joint` (`quantgravbits_arealaw.tex`, Eq. joint). Appendix D of that file proposes to promote the slots to Z2 links with a vertex law `G_p = (-1)^(1-sigma_p) prod tau^x`, which would make matter and geometry entangled by construction. S1 tested it as a Pauli algebra and found two errors in the appendix (dimension `2^|E|`, not `2^(|E|+1)`; the dressed ring flip is not gauge-invariant). So the first question of v13 is what a correct gauge-invariant model on this substrate is.

The second thread is the `spectre` / `qwla` Stage 11 result: gluing a Hat Trick pentagon into a gap of a wrapped Spectre patch gives a surface with a seam whose deficits add to -660 (an annulus). S1 shows the seam has a role in the gauge law: it absorbs the flux, which makes single ring flips allowed.

## 1. Stages

| stage | content | progress means | stop if |
|---|---|---|---|
| S1 | **Gauss law as a Pauli algebra** on the closed sphere and on the sphere with one vertex removed (`t13_gauss.py`) | the count, the failure of the dressed flip, the pair move, the seam flux identity, all exact | done |
| S2 (done) | **The corrected model.** Replace the ring flip by the pair move `Y_pq = X_p X_q tau^z_pq` (30 moves, they connect the 2048 even tilings), keep `g`, `J`, `kappa`; write `H_gauge` on the physical space of `2^30` states in the `tau^x` basis; check `[H, G_p] = 0` as a Pauli identity term by term | an `H_gauge` whose terms all commute with the 12 `G_p`; the term list | a term of v12 (`n_e tau^x`, dipole `tau^z tau^z`) cannot be made gauge-invariant (`tau^z tau^z` anticommutes with `G` at the two ends unless it is a closed string): then the dipole coupling is dropped or reinterpreted |
| S3 (done) | **Entanglement of the physical space**, exact on a small graph (K4, the octahedron, then the icosahedron in symmetry blocks): geometry-matter entropy and boundary entropy against `|dR|`, with the paper's bounds `(|dR|-1) ln 2` and the Shannon entropy as checks | the bounds hold or are broken, on K4 and the octahedron exactly | the bound `S_matter <= (|dR|-1) ln 2` fails on K4 |
| S4 (done) | **The seam as a charge.** The 11-vertex model with dangling edges: spectrum of `H_gauge` by sector of seam flux; the single flip with its string | the ring flip as a nonlocal operator ending on the seam; the energy cost of a string of length 1, 2, 3 | strings cost nothing (then they are gauge, not physics) |
| S5 (done) | **Level 2 and the seam.** 11 spin-1/2 punctures have no singlet; the seam as a 12th spin-1/2 (**Hypothesis**) restores one: check with `hat_spin_sphere` / qwla `qdeform_punctures.py` that the level-2 model on 11 punctures plus a boundary has dimension `2^5`, as Ising anyons | a dimension count with a stated boundary condition | no consistent boundary condition |
| S6 (done) | **Seam deficits as geometry data.** Replace the fixed cone point by a seam with `-660` total; can the bits carry a negative cone? (the register of v12 has only +60) | a statement of which cone data a bit register can hold | none |

Cheapest first. S2 and S3 are small exact computations; S4 and S5 reuse them.

## 2. Hypotheses kept apart

* H13.1. With a seam, single ring flips are gauge-invariant (S1, **Exact** at the algebra level); whether they are dynamically cheap is S4.
* H13.2. The Gauss-law model has geometry-matter entanglement equal to the Shannon entropy of the tiling distribution (Appendix D); this is a kinematic consequence of the law, not a dynamical result, and says nothing about whether the physical ground state spreads over tilings.
* H13.3. The seam acts as the 12th puncture (S5).

## 3. Rules (as v2 to v12)

Define then compute; every stage has a test that can fail; a Negative is a deliverable; single-file modules with `--tests-only`; no compiled code; earlier toymodels stay as they are; paths to other repos by environment variable; no commits unless asked; hold files until told to present.

```
research/toymodel_v13/
  PLAN.md  README.md
  t13_gauss.py        S1   (5 checks)   results_gauss.json
  t13_gauge_h.py      S2
  t13_small_graphs.py S3
  t13_seam.py         S4, S5, S6
```

## 4. Revision 1: S1 to S6 done

Results in `README.md`. Open: hats around a vertex of angle 480 (valence 8 of 60-degree kites, or 4 of 120); a graph large enough to see a size dependence of the seam splitting; the icosahedron minus a vertex in symmetry blocks; the link between the gauge model and the `SU(2)_k` model; whether the replaced pentagon keeps its bit.

## 5. Revision 2: S4B and S5B

The bit of the replaced pentagon is kept in `t13_bitkept.py` (variant B). Results in `README.md`: the odd flux sector lies below the even one in 19 of 20 couplings, strings grow mildly with length, the seam is a 13th puncture with an unpaired Majorana that moves from the seam to the rim as the bond grows, and variant A is the infinite-bond limit.

## 6. Revision 3: S7 and S8

`t13_cone_cover.py` (S7): hats tile around cone points of 480 and 540 degrees with both hands, never around a hexagon centre with an odd number of kites; S6 is corrected (cone angles of the grid are the multiples of 60). `t13_zero_modes.py` (S8): `det A = (perfect matchings)^2`. Open: closed surfaces with square or octagon tiles (an octahedral sphere of squares and hexagons is the first candidate); extension of the patches.

## 7. Revision 4: S9

`t13_square_sphere.py`: no octahedral sphere of squares and hexagons has a hat tiling without holes (`T <= 37`); the truncated octahedron with two opposite squares open has one (8 hats, squares covered); and the (3, 0) subdivision of any triangulated surface with its vertices open carries exactly `2^V` tilings with the vertex count `7F - n11` (eight surfaces, genus 0 to 2, hole degrees 3 to 10). Open: pairs and couplings on a general triangulation; the level-2 and gauge models on these registers; whether any other subdivision works.

## 8. Revision 5: S10 and S11

`t13_pairs_general.py`: the pair rule (a pair on `pq` iff both bits are 0) holds in every tiling of the eight registers. `t13_majorana_gap.py`: the uniform-flux Majorana model keeps a gap (1.52 to 1.73) on icosahedral, octahedral and tetrahedral families up to 4002 sites, and the entropy of balls is a boundary law (0.073 nats per cut edge, volume term below 0.0003). Open: couplings `W` on a general register (needs a metric); the skein derivation of `H_2` beyond the icosahedron; families with negative cone points; the gauged model at larger size.

## 9. Revision 6: S12

`t13_couplings.py`: exact geodesics of the flat kite metric (a Definition; v12 used the round sphere) and the dipole couplings on all eight registers. The icosahedron gives `f = 0.363`, as v12's chord metric; every register is frustrated (0.22 to 0.36). The joint model is now defined on any triangulated surface. Open: quantum ground states on other registers; larger registers.
