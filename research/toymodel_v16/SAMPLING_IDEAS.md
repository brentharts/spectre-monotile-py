# New ideas for the equilibration problem, from `qwla`, `hexasphere` and `ballgen`

- https://github.com/brentharts/qwla.git
- https://github.com/brentharts/ballgen.git
- https://github.com/brentharts/hexasphere.git 

**Status: suggestions, plus one small finding.** Written on 25 December 2026, after README S39 and the plan's v6, against the note "Why a new idea is needed" (Phases 0 to 3). Section 1 reports three short runs of `causal.c` (one seed, N4 = 1000; not at the standard of the README). Everything else is **Argument** or **Hypothesis** and has not been run.

## 1. A finding that bears on Phase 1: the stalk has no empty steps

The note's stalk shuffle assumes that two neighbouring stalk slices are joined by an empty step and are identical. I checked this on the engine as it is (`CAUSAL_MU=4 CAUSAL_THIN=1 CAUSAL_DELTA=-1.5 ./causal 40 1000 1.0 0.5 - 0.004 …`, update mix 5, seed 7), with a copy of `causal.c` that also prints the number of moves in each step and the types of the moves in short steps.

- **Every stalk step holds exactly two moves, a 1-move and a 7-move (Numeric, one seed).** Of the 65 steps with three moves or fewer printed in three snapshots, 59 are `[1,7]`, 3 are `[1,1,1]`, 2 are `[7,7,7]`, 1 is `[1,1]`, and none is empty; every step between two minimal slices is a `[1,7]`. A `[1,7]` step replaces one cube of the minimal slice by seven and the other seven by one: it glues a new 4-cube onto the slice and the slice becomes the rest of that 4-cube's boundary, again 8 cubes, on new vertices.
- **Why (Exact, from `move_cost`).** move_cost(1) + move_cost(7) = 2 k4 − 18 k2s = −4.6 at k4 = 6.66 to 6.71 (the tuned values of these runs), k2s = 1, against 0 for an empty step, and there are 8 choices of the cube. An empty stalk step is suppressed by about e^{−4.6}/8.
- **So the relocation update is dead once a stalk exists.** `reloc` needs an empty step. In a flat start it is accepted in 18 % of tries (16 382 of 89 640 in the first 4500 sweeps); the total is about 29 000 whether a run lasts 11 000 or 26 000 sweeps, so it stops once the stalk has formed. This is the "18 in a million" of the note: it is the stalk shuffle, and it has nothing to act on.
- **The lumps do not move at all.** In a run of 14 000 measured sweeps the main lump occupied exactly slices 0 to 4 at every one of 70 measurements. Two satellites sat at slices 22 and 34 for about 9000 sweeps; then a new one appeared at slices 8 and 9 and both old ones died. Satellites are born and die in place; none slid by a slice. This supports the note's second cause (lump geography) directly: the positions are frozen, not slow.

**The stalk shuffle, corrected (Hypothesis).** The unit to move is a `[1,7]` step together with its minimal slice. Deleting a unit merges two minimal slices that differ by a renaming of 8 vertices (the 7-move kills 8 and the 1-move creates 8), so those 8 names have to be rewritten in the later slices for as long as the vertices live; inserting a unit elsewhere does the reverse with one of 8 cubes chosen at random. Delete uniformly among the U units, insert at a uniform stalk position: the proposal is symmetric and the action is unchanged, so it is always accepted. The segment reversal of the note needs the same renaming at its two ends (the two minimal slices are isomorphic, not equal). Cost: the renaming touches every slice in which the 8 vertices are alive, so it is cheap in the stalk and proportional to a lump's volume when a lump is carried.

**A hidden coupling (Argument).** Each stalk unit has a weight of its own: the slice action of 8 cubes, the −4.6 of its step, 8 choices, and 2μ₀ from the hand-put term. This is a fugacity per unit of stalk, and it acts on the blob's duration as a term linear in the extent, next to the N^{1/3} term (S37 already saw it once: the variant free at the minimal slice froze the blob's edges). It can be had exactly: a history of T minimal slices is a small transfer-matrix problem. The predicted widths of `BOOK_INSIGHTS.md` ignore it.

## 2. Ideas

Each names the repository it comes from, what would be built, and a test.

### A. The one-lump ensemble (from `qwla`: ribbons as words of blocks, chains as finite trees)

`qwla` Stages 9u to 10h found that a ribbon is a word in a few blocks and that the chains are finite trees that begin and end inside the tiling. A history with a stalk is the same kind of object: a cyclic word of excursions away from the minimal slice. Whether the volume sits in one blob or in a chain of lumps is then a condensation question about one function, the weight W(v) of a single excursion of volume v.

- **Build.** A restricted ensemble with exactly one excursion: reject any update that raises a stalk slice not adjacent to the lump, or that brings an interior slice down to 8 cubes. Rejection keeps detailed balance. Measure k4c(v) on a ladder of volumes as in S34.
- **Why.** Lump geography is absent by construction, so what is measured is the property the de Sitter test needs. Put φ(v) = −ln W(v) with the linear part removed. One blob is favoured when φ is subadditive, φ(v₁ + v₂) < φ(v₁) + φ(v₂); a chain when it is not. For the minisuperspace solution the action is 4 times the kinetic part, φ(v) = (9/Γ)(2Γμ/9)^{3/4}(4/3)^{1/2} v^{1/2}, that is 1.7 √v for Γ = 15.3, μ = 1 and 2.6 √v for Γ = 3. In the ladder this is k4c = λ + c′ v^{−1/2} with c′ ≈ 0.85 to 1.3: a shift of 0.03 to 0.05 at v = 800, several times the errors of S34.
- **Pass.** A v^{−1/2} term of that size at μ₀ = 1 to 4, and the duration of the excursion growing as v^{1/4}. **Kill.** No such term with the hand-put potential present.
- **Remaining slowness.** The width of one wide blob still relaxes slowly (S37 at N4 = 8000). Ideas B and C address that.

### B. Pin the whole profile and relax it by its mean force (from `hexasphere`: `HatBall.relax`; and `BOOK_INSIGHTS` 4C)

`hexasphere` does not search for the low-strain ball; it moves every corner down the gradient of the strain. S38 biased one collective variable and found hysteresis of tens of units, because the number of lumps was left free. Pin every slice instead.

- **Build.** A target n*_t per slice and a term κ Σ_t (n_t − n*_t)² in `slice_action` (the slice has to carry its target; relocation off). A run then gives all forces at once: g_t = 2κ (n*_t − ⟨n_t⟩) is the derivative of the unbiased free energy with respect to n_t at the pinned profile. At fixed total volume the equilibrium profile is where g_t is the same for every t. Iterate n*_t ← n*_t − η (g_t − ḡ).
- **Why.** Single insertions change each slice by itself (the note's first paragraph), so every slice follows its pin through its own window and the ±20 window on the total no longer matters. The answer to "is cos³ of width w stationary" becomes a flat or tilted set of 40 numbers, from both sides, with no profile left free to be slow. Free-energy differences between one blob and a chain follow by integrating g along a path of profiles.
- **Caveat, and one more observable.** With volumes pinned, what can still be slow is how much of a slice is shared with its neighbours: a slice can reach its target with bumps of its own or with cubes carried through several steps. Record the overlap q_t (the share of the cubes of slice t that persist to t + 1) and require it to agree from two starts. It is worth adding to Phase 0 in any case, since S38 names coherent volume as the slow variable and nothing measures it.
- **Pass.** At N4 = 2000, μ₀ = 4 the iteration converges from a flat and from a peaked target to the profile S37 found (5 to 6 occupied slices). Then N4 = 8000.

### C. Approach the equilibrium from below (a quench in μ₀)

In S37 both starts at N4 = 4000 were still contracting, so nothing bounds the width from below. A start narrower than equilibrium does: run at μ₀ = 16, then switch to μ₀ = 4 (`CAUSAL_MU0`, on the pattern of `CAUSAL_DELTA0`). The blob should widen until it meets the contracting runs. This costs one environment variable and one run per size, and it turns "still falling" into a bracket. If the condensed start does not widen, the width is stuck from both sides and only B or D will read it.

### D. Measure the kernel in the core variable and solve the chain exactly (from `qwla`: `joint_dmrg.py`; S25's transfer matrix; S37's noise)

S37 found why the two-slice kernel does not compose: about two thirds of the moves are a move and its inverse in the next step, a bump of one slice that the neighbours do not share, and the slice volume is a smooth part plus that noise. `qwla` reached 2^42 states of the joint model by putting them on a line and solving; S25 solved the 1+1 histories by transfer matrix where Monte Carlo was slow.

- **Build.** Let the engine print, per slice, the cubes that are created in the step before and consumed in the step after (the bumps), and define the core c_t = n_t − bumps. Repeat S37's composition test on c_t at T = 2, 3, 6.
- **If it composes:** fit the kernel K(c, c′) with its potential from small systems, where equilibration is not the problem, and compute the ring of T slices by multiplying matrices on a grid of c. That gives the profile, the width against N4 up to 10^5 and the free energy of the width with no hysteresis at all.
- **Kill.** The core does not compose either. Then the effective theory needs a second variable per slice, and the staggered mode of S37 says what it is.

### E. A tube grown with configurational bias, in place of the tower (from `qwla`: `qmc_pairs.py` segment and world-line flips; the polymer method of Rosenbluth)

The note gives the tower's failure exactly: the same move at the same position in L slices gives up the positional entropy of L − 1 of them, so the insertion pays e^{−cL} before any entropy returns. Polymer simulations meet the same wall when a chain of L monomers is inserted, and the standard cure is to grow it one unit at a time, choosing each unit among k trials with their Boltzmann weights and accepting on the ratio of the Rosenbluth factors. Here the unit is one more slice of the tube, and the trials are small moves that change its cross-section at that level (add a cube, drop one, shift, or none). The entropy is then collected during the proposal. Detailed balance needs the reverse factor, from k − 1 dummy trials along the existing tube. This is real engine work, and it is the only idea here that attacks coherent volume directly; do it after A to D say that coherent volume is still the limit.

### F. Tempering in μ₀, not in δ (from `qwla`: `run_qmc_pt`; S38's leverage)

The δ ladder crosses a first-order line and followed one branch. A ladder in μ₀ has no known transition on it, and S38 measured why its swaps should be cheap: the conjugate Σ_t N_t^{1/3} moves by only about 6 over the whole range of widths at N4 = 1000. Rungs a unit apart in μ₀ should exchange often. The top rungs (μ₀ = 8 to 16) hold compact single blobs that form quickly and hand them down. Cost: one replica per rung, so this is for a machine with more than two cores.

### G. Exchange of lumps between replicas (from the same block picture as A)

Two independent runs at the same couplings can swap a lump: cut each at two stalk slices and exchange the segments, with the renaming of Section 1. The proposal is symmetric and only the volume terms enter the acceptance, so lumps of nearly equal volume swap freely. Alone it does not merge lumps; with the corrected stalk shuffle it mixes their sizes across runs, and it uses the second core for something better than an independent seed.

### H. An inflated start (from `qwla`: `nested_tiers.py`, the tiers nest exactly)

Subdividing every cube in two along every direction multiplies N4 by 16, the slices by 8 and the duration by 2: exactly the scaling of a four-sphere. An equilibrated history at N4 = 500, inflated, is a start at 8000 whose long modes are already in place if the de Sitter scaling holds, and whose drift says in which direction it fails if not. The difficulty is that a subdivided 4-cube is 16 moves in several layers, so thin layers are not preserved without a shelling of each cell. A cheap stand-in: double every slice in time, then ramp N̄4 up slowly.

### I. A symmetric sector (from `hexasphere`: exact cover over the orbits of the icosahedral group)

`hexasphere` found the Hat Trick by searching only tilings invariant under the rotation group. The analogue is histories invariant under reflection of the time circle: half the profile is free and lumps come in mirror pairs or sit on the axis. This changes the ensemble and its entropy, so it would be a model of its own and not a shortcut to the full one. Listed for completeness.

### Looked at and not proposed

- **A worm in time.** Opening a defect and walking it along the circle reduces to the shift updates the engine has.
- **Hindsight (`qwla` Stage 14).** Using the record on both sides helps an estimate of a past outcome; for sampling it has no counterpart beyond the two-sided bracket of C.
- **A matter determinant on each slice.** In `qwla` Stage 13 the fermions' energy reduces to local counts of the tiling, which here would only shift λ, as the hinge term did in S39.

## 3. On Phase 0 of the note

1. **Relaxation per Fourier mode.** S37's spectrum is a white floor from k = 3 upward: those modes are single-slice noise and will relax at one rate whatever the dynamics conserve. Only k = 1 and 2 carry the smooth part, which is two points for a 1/k² law. Use the core variable of D, or T = 80, or the lump positions and volumes themselves as the slow coordinates.
2. **The volume window.** No comment; the rerun at a constraint four times weaker is the right test.
3. **Where the CPU goes.** From one run through the formation of a blob (tries, accepted): insert 5.20 M, 12 057; delete 5.20 M, 11 961; shifts 2.60 M each way, 3313 and 2890; hop 2.60 M, 1196; slides 3.64 M each way, 43 862 and 37 733; relocation 0.52 M, 28 802, nearly all before the stalk formed.

## 4. Suggested order

1. Confirm Section 1 on the long runs (print the step sizes of the stalk in an N4 = 4000 history). Minutes.
2. C, the quench from below. One variable, one run per size.
3. The corrected stalk shuffle, as Phase 1 of the note, with its pass and kill conditions unchanged.
4. A, the one-lump ladder, at μ₀ = 0, 1, 4.
5. D, the composition test on the core variable. If it composes, the chain is solved and E to H are not needed for the scaling question.
6. B, if D fails.
7. E, only if coherent volume is still the limit after all of the above.
