# toymodel_v21, way (f): the same graph, other matter (plan, revision 0)

Status: F0 (`t21_cone.py`) and F1 (`t21_even.py`) done, the test of F4 made for M1 and failed; outcomes in Section 7. F2 and F3 are not started, and whether they are worth running is decision D10. The facts marked *checked* were computed on 30 December (graphs of 160 to 2016 sites) and are about whether each model is well defined; no response of a price to energy was computed for any of them. D6 and D8 were taken at their defaults; D7 and D10 (Section 6) are open.

## 0. What v21 leaves, and what (f) has to change

`t21_torus.py`: for H = - adjacency at half filling, the charge of an excitation chooses between a five-sided and a seven-sided face, and its energy does not. Two causes are possible, and they need different matter to tell apart.

1. **The charge is in the way.** An odd face ends the symmetry between empty and filled levels. If energy has a preference of its own, it is covered by a larger one that belongs to charge. The mean of a particle and a hole hints at one, of the wrong sign (-0.014 to -0.020 in the limit of narrow traps), but it is a mean of unequal things and was not planned.
2. **There is nothing underneath.** Energy has no preference for any matter, and the route is closed whatever is put on the graph.

So (f) asks one question: **with charge removed by a symmetry and not by averaging, does energy prefer one sign of curvature?**

## 1. Three ways to remove the charge

| | matter | graph | why charge cannot choose | what is new |
|---|---|---|---|---|
| **M1** | as before, H = - adjacency | faces of four and eight sides only | the sites keep their two sublattices, so every level e has a partner -e: a particle and a hole are the same measurement | nothing in the matter; the curvature comes in steps of 2 pi / 3 |
| **M2** | one Majorana mode on each site, H = (i/4) sum u_ij c_i c_j with u = +1 or -1 on each bond | five and seven, as before | there is no charge; the levels are in pairs e, -e on any graph | a sign on each bond: the flux through each face |
| **M3** | a scalar field, energy (1/2) sum (p_i^2) + (1/2) sum over bonds (f_i - f_j)^2 | five and seven, as before | there is no charge and there are no filled levels | bosons; a uniform mode without energy |

*Checked.*
- **M1.** Turn the lozenge of `slit_torus` so that its 120-degree corners sit at the ends of the cut: the ends become corners of eight triangles and the midpoints corners of four. The torus has faces 4, 4, 8, 8, k apart, a flat face at k from all, 10 k^2 sites. It is divisible into two sublattices for k = 6, 8, 9, 12; the levels are symmetric to 4e-14; there are no zero modes. The four faces cost 0.725, 0.749, 0.741, 0.749 together for k = 6, 8, 9, 12, so the price does not grow. This is the control with even faces that S3 planned and did not run.
- **M2.** On the 5-7 torus the signs u can be chosen so that every six-sided face is as on the honeycomb. Each odd face then carries a flux of +i or -i, a free choice up to one constraint: eight choices, in four pairs related by time reversal. The levels are symmetric to 1e-14. Of the choices, the two in which both fives have one flux and both sevens the opposite one are the lowest at k = 4 and 6 (0.197 and 0.223 for the four faces). This is the choice reported for five-seven defects in the Kitaev honeycomb model (arXiv:2511.19409, abstract and search extract only; to be read).
- **M3.** Every site has three neighbours, so the scalar's levels are sqrt(3 + e) with e the levels of - adjacency: no new diagonalisation is needed.

Not taken: filling away from half (it keeps the charge, and brings a Fermi surface, for which the area law fails by a logarithm); a mass for the fermions (not available with odd faces without breaking time reversal, and a gapped state does not answer at a distance, v20 Result 4); interactions (no exact method at these sizes).

## 2. What can be known before the lattice (F0)

- **The trap.** The measurement minimises the energy at a given strength of the trap. To first order the change at given strength equals the change at given spread, because one is the Legendre transform of the other. So s(x) says how much energy is saved at a fixed mean square distance from the centre, and the trap adds nothing of its own at this order. *Checked* on `results_torus.json` at the odd faces, k = 42: in the window the change of energy at fixed strength and at fixed spread agree to 0.0033 or better (for example -0.0163 and -0.0162, -0.0257 and -0.0234), and no sign differs.
- **The continuum.** A cone and the flux at its tip change only the angular momenta that a wave can have. For each kind of matter the level at the tip (x = 0) in a trap can be computed on the ideal cone, for faces of 4, 5, 7, 8 sides, with no lattice and no fit. *Do this first.* If it gives a preference, F1 to F3 test it. If it gives none for M1 to M3, the lattice can only show effects that vanish with the width of the trap.
- **M3 at the tip needs no computation.** The lowest state of a scalar in a trap centred on the tip does not depend on the angle, so it does not feel the opening of the cone: D(0) = 0. Only the ring can carry a sign.
- **M3 is partly foreseen.** The control of `t21_torus.py` (a particle at the bottom of the band) is the slow limit of a scalar, and it has D = 0 at the centre and D > 0 around it (ring +0.005 to +0.029), the sign the target needs. So M3 may well pass on the ring, and passing would be weaker evidence than for M1 or M2. Its condition below is stricter for that reason.

## 3. Stages, each with its kill condition (set here, before any run)

Graphs, traps, window (width from 5 to k/3), resolution r, centre and ring as in `PLAN.md`, Section 9, "the part with a sign". D is the share at the face of positive curvature less that at the face of negative curvature. The ring is the mean over x = 4, 6, 8.

- **F0. The ideal cone.** As in Section 2. *Kill:* none; it gives the numbers that F1 to F3 are held against. They are written into this file before F1 is run.
- **F1. M1, faces of four and eight.** k = 30, 32, 42. First the gate: a particle and a hole give the same levels to 1e-9, or the code is wrong. *The sign is real* if D, at the centre or on the ring, has one sign in every trap of the window at all three sizes and is at least 2 r there. *Kill:* neither is real. *A source of the wrong sign* if D < 0 where it is real: reported as such, and M1 is then closed for the target.
- **F2. M2, Majorana, five and seven.** Gates: the flat case has the area law and the reach of S0 (its levels are those of `t21_flat.py`, so this is a check of the code); the four faces have a price that does not grow with k. The flux is the lowest of the four choices, fixed before the traps are run. *Real, kill, wrong sign:* as in F1, and in addition the sign must be the same for the other choices of flux with the same faces. If it changes with the flux, the flux chooses and not the energy, and that is a kill.
- **F3. M3, the scalar.** Gates, not known: an area law and the first-law value at a distance on the honeycomb (S0 repeated); a price for the faces that does not grow; a treatment of the uniform mode that changes no share by more than r. *Real:* as in F1, for the ring, and in addition the share D of the ring, against the width of the trap, does not vanish as the trap widens at fixed width / k. *Kill:* the gates fail, or the ring is not real, or it vanishes.
- **F4. Together.** Only if at least one of F1, F2 is real with D > 0. The net response R of `PLAN.md` must be positive there, and D must be proportional to the energy to within r over the window. Then S5 (flips at a temperature) is open for that matter.

**When (f) ends.** If F1 and F2 are both killed or both of the wrong sign, energy does not source curvature of the right sign for free fermions on a graph of this kind, with charge or without, and v21 closes for good. F3 is then run only as a statement about bosons. One matter that passes while another fails is a result against the target too: the Einstein equations do not ask what the energy is made of.

## 4. What it costs

| stage | new code | time on this machine (one core for each run) |
|---|---|---|
| F0 | a radial problem | minutes |
| F1 | the turned lozenge; the rest is `t21_torus.py` | at k = 42 about an hour and a half, with one charge measured in full and the other at a few centres |
| F2 | signs on bonds (a linear problem over two elements); complex matrices | about four times F1 at equal size; k = 42 does not fit in 16 GB. k = 24, 30, 36, with a window up to 12 faces |
| F3 | levels sqrt(3 + e); the uniform mode; S0 again | as F1 |

## 5. Known risks

- **Steps of 2 pi / 3 (F1).** A face of four or eight sides is twice the curvature of a five or a seven. A sign found there may not hold for a small curvature.
- **The flux is a second variable (F2).** Curvature and flux come together at an odd face. A preference for one flux can look like a preference for one curvature; the test over the choices of flux is what separates them.
- **Three shapes of evidence, one target.** Three kinds of matter, a centre and a ring: six chances for a sign. The conditions ask for one sign in every trap and at every size, and F4 for the net response. Any single pass is to be reported with this count.
- **The size.** v21's own lesson: the half-difference by charge changed sign with the width of the trap at two sizes and not at a third. Three sizes, one of them not a multiple of three, are the minimum.

## 6. Decisions for the author

- **D6. Order.** F0, F1, F2, F3 (default). F1 changes nothing in the matter and is the cleanest test of cause 1.
- **D7. Is F3 wanted at all?** Bosons are a larger change to the ontology than M2. Default: decide after F1 and F2.
- **D8. Modules.** `t21_cone.py` (F0), `t21_even.py` (F1), `t21_majorana.py` (F2), `t21_scalar.py` (F3), in this directory (default); or a new `toymodel_v22`.
- **D9. The paper.** *Decided 30 December:* the section on v21 is in `quantgrav_lapse.tex` ("Bonds that are relations"). (f) is added to its last paragraph if it changes anything.
- **D10. What next, after F1 and F4.** (a) Stop here: v21 has the sign and not the law, and the reason is one of scale that M2 and M3 share (default). (b) Run F2 or F3 all the same, as checks that the sign does not depend on the matter. (c) Matter with a length of its own, a mass: the argument from scale does not hold for it. It needs a mass that odd or even faces allow (on M1 a staggered energy on the two kinds of site does) and its own kill condition. (d) A law that is not the least energy at given spread: in the Einstein equations curvature equals energy by a constraint at each place, and not because the matter saves energy by it.

## 7. Outcomes, in order

- **F0, the ideal cone (30 December, before F1).** `t21_cone.py`. On a tip of n sides the allowed angular momenta are j = (6/n)(m - n/4), m whole, and their negatives, one set for each of the two pairs of waves. A trap at the tip gives, in momentum, p w - w'' + (j^2/p^2) w = E w, so the level depends on the least |j| alone: 0.5 on the plane, 0.3 for five sides, 3/14 for seven, and **0 for four and for eight**. In units of v and kappa the levels are 2.5658, 2.4307, 2.3873, 2.3381, 2.3381 (the last two the first zero of the Airy function). Off the tip the levels are found in a basis of waves; at the tip the two computations agree to 0.1 per cent.

  *All shares are pure numbers and depend only on x / w.* The lattice adds what the size of its faces and of the graph add.

  *Against v21, afterwards.* For five and seven the cone has D(0) = -0.0169, the same for a particle and a hole. The part that a particle and a hole share, continued to narrow traps, was -0.014, -0.017, -0.020 (k = 30, 32, 42). The part by charge is **zero on the ideal cone**, exactly, by the sublattice sign. So the charge part of v21 (-0.13 to -0.16) is made at the tip by the lattice. A term made at the tip falls with the width of the trap as a power, w^(-2|j|), and here the powers are small: w^(-0.6) for five sides and w^(-0.43) for seven. It is large at the widths that a lattice can hold and it is not a property of the continuum.

  *Predictions for F1, four and eight sides (written before the run).*
  1. The centre: D(0) = 0 for a trap that is wide beside a face and narrow beside the graph. Both faces have the share 0.089. A sign found at the centre is the lattice's and should shrink with the width.
  2. The ring: D > 0, the sign of the target. For widths 5.3, 7.3, 8.5, 11.0: +0.053, +0.064, +0.068, +0.069. For five and seven the same formula gives +0.025, +0.029, +0.029, +0.028, and v21's mean of a particle and a hole at k = 42 was +0.015, +0.013, +0.009, -0.002: the sign, about half the size, and less in wide traps, where the graph is felt.
  3. The profile: D(x) is zero at the centre and largest near x = 0.5 w to 0.75 w. The energy is densest at the centre. So a pass on the ring would give the right sign and **not** the local law of the target, curvature where the energy is; and the test of F4 (D proportional to the energy) would be expected to fail.

  *What this changes.* For M2 (Majorana) the flux at an odd face shifts j; with fluxes i and -i the least |j| would be 0 for five and for seven too. That is an inference from the same formula and has to be checked in F2. For M3 the centre is 0 as said. If so, no matter of the three has a preference at the centre, and what is left of the question is the ring and its profile.

- **F1, faces of four and eight sides (30 December).** `t21_even.py`, k = 30, 32, 42; the condition of Section 3 applied as written.

  Gate: a particle and a hole have the same levels to 3e-14. **The ring is real, and D > 0: the sign of the target**, in all ten traps of the windows, by at least 11 r. **The centre is not real**: one sign (negative) throughout, but at k = 32 no larger than its resolution.

  | width | 5.3 | 7.3 | 8.5 | 11.0 |
  |---|---|---|---|---|
  | ring, cone (predicted) | +0.052 | +0.064 | +0.068 | +0.069 |
  | ring, k = 42 | +0.056 | +0.066 | +0.067 | +0.059 |
  | ring, k = 30 | +0.055 | +0.062 | +0.059 | |
  | ring, k = 32 | +0.083 | +0.110 | +0.120 | |

  Against the predictions of F0. (1) The centre goes to +0.008, +0.004, +0.003 at width / k = 0: zero, as predicted; but the negative values shrink with width / k and not, as was written, with the width. (2) The ring: met to 8 per cent at k = 42 in the first three traps, 15 per cent low in the widest; not met in size at k = 32, which is up to 1.8 times the cone. (3) The profile is that of the cone.

- **F4 for M1 (30 December).** R > 0 in every trap (17 to 63). D is **not** proportional to the energy at the same place: the best multiple misses at the centre by 20 to 150 r. **The test fails, and S5 is not opened for M1.**

  *Why, and for which matter.* On the ideal cone the share is a function of x / w alone, since massless matter has no length. A source that is the density of the energy needs a share that falls as 1 / w^2. So the test of F4 fails for M2 and M3 too, whatever sign they show. This was not seen when Section 3 was written.

- **What this does to v21's result.** "Charge chooses and not energy" is right for five and seven sides at the widths measured, and it is not the last word: the part by charge is absent on the ideal cone, and with charge removed energy does choose, and chooses the right sign. What fails is the law and not the sign.

  *Checked and not settled:* whether v21's charge part falls with the width as the cone says. A slow fall fits the stored values as well as a constant or better (rms 0.004 against 0.007 at k = 30 and 42, with one more constant fitted), but the widths span a factor of three only.
