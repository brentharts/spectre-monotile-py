# A candidate answer to Problem 9.1 of arXiv:2610.00916

A note for Dmitry Kamenetsky, on his paper *Towards Strongly Aperiodic Monotiles in Higher Dimensions* and its code, https://github.com/dimkadimon/Monotile-RN (we used commit `b174f72`).

From Brent Hartshorn, James Lockwood and Tristan Romanov. Code and data: this repository, folder `research/toymodel_v17`. Written 26 December 2026.

## In one paragraph

We ran the coarsening closure for every homochiral N = 4 frame assignment that is invariant under one transposition of the axes (1 327 104 assignments with the corner child's permutation fixed to the identity). All fail by an offset supertile at the third step, except 72, which close after one or two steps. For these 72 your own `cert6.closure` and `cert6.tightness_H` give C1 and C2. C3 we could not get from `cert6.py`, because a tile has more than 10^5 complete enclosures in four dimensions; we ported your certificate to C and it reports no failure of (U) or (Pr) over 7.9 million enclosures, with liveness as plain extendability (`use_prop=False`). For one assignment we then went back and evaluated every enclosure with your own functions; they agree. If our list of enclosures is complete and we have read Proposition 7.1 correctly, this is a positive answer to Problem 9.1. We have not had it checked by anyone and would be grateful if you looked.

## 1. One assignment, in your format

```python
frames = {'0': (0,1,2,3),
  (0,0,0,0): (0,1,2,3), (0,0,0,1): (0,1,3,2), (0,0,1,0): (1,0,2,3), (0,0,1,1): (0,1,2,3),
  (0,1,0,0): (3,2,0,1), (0,1,0,1): (0,3,1,2), (0,1,1,0): (0,2,3,1), (0,1,1,1): (2,0,3,1),
  (1,0,0,0): (2,3,1,0), (1,0,0,1): (3,1,0,2), (1,0,1,0): (2,1,3,0), (1,0,1,1): (1,2,3,0),
  (1,1,0,0): (0,1,2,3), (1,1,0,1): (1,0,2,3), (1,1,1,0): (0,1,3,2)}
```

It is homochiral (the sign of π_v is (−1)^|v|), π_0 = id for the central child, and it is invariant under the transposition σ = (0 1) of the axes in the sense π_{σv} = σ π_v σ⁻¹.

C1 and C2 with your code, unchanged (about a minute):

```python
import sys; sys.path.insert(0, "path/to/Monotile-RN")
import cert6, cert3
from chairN import Chair, vscale
ch = Chair(4, frames); H = cert6.subgroup(4, 'trivial')
Pstar, hist, status, cand = cert6.closure(ch, H)
print(status, hist, cand == set((g, vscale(2, t)) for g, t in Pstar))
F = cert3.facet_rules(ch, Pstar); ntouch, PF = cert6.tightness_H(ch, Pstar, F)
print(len(Pstar), len(F), ntouch, len(PF), PF == Pstar)
```

Output here:

```
closed [88, 88, 220, 228] True
228 1484 80496 228 True
```

So |P0| = 88, the closure goes 88 → 220 → 228 and stops with Σ(P\*) = 2P\* and no offset pose; |F\*| = 1484, 80 496 touching poses, |P_F\*| = 228: tight.

`python3 cert6.py 4 trivial TAG "<frames>" noprop` prints the same two lines and then does not return from `claim1` (Section 3).

## 2. The 72 assignments

Up to conjugation by the transposition (2 3) they are 36 classes. Nine children are the same in all of them (child v: π_v, written as a string of the four images):

| v | 0000 | 0001 | 0010 | 0100 | 0110 | 1000 | 1010 | 1101 | 1110 |
|---|---|---|---|---|---|---|---|---|---|
| π_v | 0123 | 0132 | 1023 | 3201 | 0231 | 2310 | 2130 | 1023 | 0132 |

The others are free, independently:

| children | options |
|---|---|
| 0011 | 0123 or 1032 |
| 1100 | 0123 or 1032 |
| (0101, 1001) | (0312, 3102), (1203, 2013) or (3021, 1320) |
| (0111, 1011) | (2031, 1230), (2103, 0213) or (2310, 3201) |

2 × 2 × 3 × 3 = 36. The assignment of Section 1 takes the first option each time. |P0| is 84 or 88 and |P\*| is between 215 and 288. `t17_closed4.classes()` returns the 36 as lines; `t17_kamenetsky_check.frames_of(line, 4)` turns a line into your dictionary.

All 36 pass C1 and C2 by your functions (`python3 t17_kamenetsky_check.py CLONE c1c2`, 45 minutes).

## 3. C3

**Why `cert6.py` does not finish.** `HCert.enclosures_given(T, [])` takes the first uncovered panel each time. For N = 3 it returns 33 enclosures at once. For the assignment above we stopped it after half an hour; in four minutes it had found 9555 enclosures. There are 156 131.

**What we did.** `t17_c3.c` is a port of `cert6.py` for the trivial subgroup: `compat`, `enclosed`, `propagate`, `live`, `_dfs`, `enclosures_given`, `claim1`, on top of our own closure. Two things differ from your program, and we believe neither changes a verdict:

1. The enclosures are found by an exact-cover search that branches on the uncovered panel with the fewest candidates. Two tiles that cover the same panel both contain the cube behind it and overlap, so every complete enclosure contains exactly one tile per panel and is found once whatever the order.
2. Liveness is tested only where the verdict depends on it. `claim1` first asks whether an enclosure is live and then checks (U) and (Pr). An enclosure for which exactly one supertile is compatible, and for which every enclosure of the central child already contains the missing children, passes whether it is live or dead. So we check that first and run a liveness search only when (U) or (Pr) is violated as it stands; the enclosure then has to be dead. With the argument `strict` the program follows your order.

**Result, with `use_prop = False`.** For the assignment of Section 1:

| | enclosures |
|---|---|
| complete enclosures of the origin tile | 156 131 |
| one compatible supertile, all children present (type A) | 1 |
| one compatible supertile, central child present, every one of its enclosures brings the missing children (36 030 joint patches, none incomplete) | 36 030 |
| one compatible supertile, central child present, and the central child has no enclosure given the patch (so the patch is dead, and (Pr) is empty) | 115 296 |
| (U) or (Pr) violated as it stands, and the enclosure dead by an exhausted search | 4804 |
| (U) fails on an enclosure not proved dead; (Pr) fails; searches cut off | 0; 0; 0 |

For all 36 classes together: 7 889 250 enclosures (111 196 to 426 531 a class), 162 894 of them violating and dead, no failure, no search cut off at 2 000 000 nodes (`python3 t17_cert4.py classes`, 25 minutes on two cores).

**The port against your code.**

- N = 3, the assignment of your Figure 2, all 33 enclosures in your order with `noprop`: 18 dead, 1 type A, 14 type B, 14 joint patches live. Identical to `cert6.claim1`. The C2 numbers are yours too (135, 2388, 44).
- N = 4, the assignment of Section 1, every enclosure, with your functions:
  - all 4804 violating enclosures are dead by `HCert.live` with `use_prop=False`, none hitting the node limit (7 minutes);
  - all 151 327 others get the same result from `HCert.compat` and `HCert.enclosures_given(U, patch)` as from the port;
  - 40 enclosures through the whole loop of `claim1` and through `t17_c3 strict`: the same line each time.
- The 9555 enclosures that `HCert.enclosures_given` found before we stopped it are all in the port's list. A second exact-cover search, in Python, also finds 156 131.

So for this one assignment the only things that are ours are the list of 156 131 enclosures and the order in which (U), (Pr) and liveness are tested. For the other 35 classes C3 rests on the port.

## 4. A question about `use_prop`

We ask because we first got this wrong. `HCert` has `use_prop=True` by default: an extension must also give every enclosed tile a compatible supertile. Your README's command for Theorem A passes `noprop`. We ran a control: the N = 3 assignment of Figure 2, with the rule taken to be the union of its P\* and the P\* of one of its two conjugates (59 poses), and the supertiles of the first. Patches of the second hierarchy are then legal.

| liveness | enclosures | dead | (U) fails | (Pr) fails |
|---|---|---|---|---|
| `use_prop=True` (in our port) | 2112 | 1855 | 0 | 0 |
| `use_prop=False` | 2112 | 1008 | 847 | 112 |

With propagation the control passes, because a tile without a compatible supertile makes the patch dead by definition. So we take `use_prop=False` to be the test that Proposition 7.1 needs, and everything in Section 3 uses it. Is that right? (The control was run with our port and a node limit of 20 000; 98 of its searches were cut off, which count as live.)

## 5. What we are not sure of

1. **Completeness of the enclosure list.** It is argued in Section 3 and supported by two programs and by your partial output, but it is ours.
2. **The reordering of the tests.** In particular the 115 296 enclosures whose central child has no enclosure: `claim1` would call them dead, or, if live, type B with an empty (Pr) loop; either way it does not fail them. We read that as intended.
3. **The theorem.** We rely on Proposition 7.1 and on the sentence of Problem 9.1 that a positive answer gives a marked strongly aperiodic monotile in R⁴. We have not checked the proof for N = 4, and lattice registration is assumed as in your Section 10.
4. **The corner child.** Our scans fix π_{0000} = id as well as π_0 = id. This restricts the families but not the validity of what was found.
5. **Many assignments pass.** Around the assignment of Section 1, taking one child at a time through its 12 permutations leaves 50 of 168 coarsening-closed; of 3000 random members of the product of those options (44 789 760 assignments) 1393 are coarsening-closed; and 60 of those, none with any symmetry, all pass C1, C2 and C3 in our port. In three dimensions exactly three assignments close. We do not know whether these markings give the same tilings with the marks renamed or different ones, and so many passing made us look twice at everything above.

## 6. Other results on your Table 2

All with the whole closure, in C (`t17_frames.c`), where an assignment "fails" only when an offset supertile is admissible at some step. That is rigorous at any step, since Σ(P) grows with P.

| family | assignments | result |
|---|---|---|
| D_4 | 32 | all fail, offset at step 3 (confirms yours) |
| ⟨(0 1), (2 3)⟩, your ⟨(0 3), (1 2)⟩ up to relabelling | 768 | all fail, offset at step 3 (confirms yours) |
| Z_4 | 6912 | 398 sampled, all fail at step 3 |
| the normal Klein group | 9216 | all fail, offset at step 3 (new) |
| one transposition | 1 327 104 | 1 327 032 fail at step 3; **72 close** (new) |
| one double transposition | 47 775 744 | not run |

- **No three-fold symmetry.** A homochiral N = 4 assignment cannot be invariant under a three-cycle σ of the axes: the child v with its single 1 on the axis that σ fixes has π_v commuting with σ, the centraliser of a three-cycle in S_4 is its own cyclic group, all even, and |v| = 1 needs π_v odd. So the symmetry group of any homochiral assignment is a 2-group, and the table above lists every conjugacy class of such groups in S_4.
- **N = 3 with the same criterion.** Of the 729 homochiral assignments with π_{000} = id, 726 fail by an offset supertile and exactly 3 close: your Theorem B for these, with a rigorous failure for each of the others.
- **A faster failure test.** r ∈ P_{k+1} iff r ∈ P_k or the supertile pose 2r is admissible under P_k. So an offset pose that failed one assignment can be tested on the next without building any set. 56 such poses fail the whole transposition family; the scan took 95 minutes on two cores.
- **Tsiokos' own children.** The eight child poses of Chair44 as Tsiokos gives them are, as a frame assignment, the conjugate of your Figure 2 by the cyclic permutation (x, y, z) → (z, x, y).

Our closure was written from your paper and reproduces your numbers: N = 3, 30 → 44, |Σ| = 44; N = 4 canonical, 46 → 158 → 3354 with |Σ| = 158, 3354, 43 326, then offset.

## 7. To reproduce

```
cd research/toymodel_v17
python3 t17_cert4.py --tests          # C1, C2, C3 in C for N = 3 and for the assignment of Section 1; 25 s; needs cc
python3 t17_cert4.py classes          # the 36 classes; 25 minutes on two cores
python3 t17_closed4.py check          # C1 again: a Python closure, and Sigma(P*) by exhaustion over all poses; 15 minutes
python3 t17_frames_c.py scan T        # the transposition family; 95 minutes on two cores

# with a clone of Monotile-RN at CLONE (nothing is downloaded by these scripts)
python3 t17_kamenetsky_check.py CLONE n3            # claim1 against the port, N = 3
python3 t17_kamenetsky_check.py CLONE c1c2          # your closure and tightness on the 36 classes; 45 minutes
python3 t17_kamenetsky_check.py CLONE c3 40         # claim1's loop against the port on 40 enclosures; 6 minutes
python3 t17_kamenetsky_check.py CLONE dead          # the 4804 violating enclosures by HCert.live; 7 minutes
python3 t17_kamenetsky_check.py CLONE pass 151327   # the others by HCert.compat and enclosures_given; 12 minutes

# the control of Section 4 (3 minutes; add T17_C3_PROP=1 to see it pass)
echo "012 021 210 120 102 012 201" | T17_C3_UNION="012 102 021 201 210 120 012" work/t17_c3 3 0 100000 20000 | tail -1
```

An assignment line lists π_v for v in the order of `itertools.product((0,1), repeat=N)` without (1,…,1). `work/t17_c3` is built by `t17_cert4.py`.

| file | content |
|---|---|
| `t17_frames.py` | closure in Python, written from the paper (B. Hartshorn) |
| `t17_frames.c`, `t17_frames_c.py` | the closure in C, the witness test, family scans |
| `t17_closed4.py` | the 36 classes; C1 by a second program and by exhaustion |
| `t17_c3.c`, `t17_cert4.py` | C2 and C3 in C; the port of `cert6.py` |
| `t17_kamenetsky_check.py` | everything that calls your code |
| `results_frames_c.json`, `results_closed4.json`, `results_cert4.json` | the numbers quoted here |
| `README.md`, sections S12, S14, S16, S17 | the account in order, with the mistakes we made on the way |
| `../../beyond_chair44.tex`, Section 4 | the same in a draft paper |

## Addendum, 26 December 2026, after this note was sent

Three things were added the same day (README S18). None changes anything above.

- **The enclosure list in your order.** `t17_c3` can search in the order of `HCert.enclosures_given` (the first uncovered panel, no look-ahead; `T17_C3_ORDER_FIRST=1`). For the assignment of Section 1 that is 78 040 470 nodes, 5 s in C, and it gives the same 156 131 enclosures as the fail-first search (identical fingerprint of the set). So item 1 of Section 5 now rests on a port of your search and not on a different one. Your Python `enclosures_given`, which we then let run, had not returned after 105 minutes of processor time.
- **Three more classes with your functions, every enclosure** (as in Section 3 for the first): classes 1, 5 and 18 of `t17_closed4.classes()`, with 111 196, 266 306 and 331 761 enclosures. All violating enclosures are dead by `HCert.live` with `use_prop=False` (none, 8194 and 10 208), none cut off, and all the others get the same result from `HCert.compat` and `HCert.enclosures_given(U, patch)` as from the port. With the first class that is 865 394 enclosures.
- **The double-transposition family.** 60 000 assignments drawn at random from its 47 775 744: all fail by an offset supertile.

A remark we should have made: the cells of the children do not depend on the frames, so every certified marking forces the same unmarked tilings, those of the bare chair hierarchy. The many assignments of Section 5, item 5, are then many matching rules for one family of tilings.

## 8. Credit

The marking formalism, the conditions C1 to C3, the theorem and the problem are yours, and so is the code that `t17_c3.c` ports (MIT licence, credited in the file). What is ours is the scan of the transposition family, the port, and any mistake in them.
