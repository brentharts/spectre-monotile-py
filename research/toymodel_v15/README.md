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

## Not done

S2 to S10 of `PLAN.md`.
