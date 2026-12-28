# Figures of the two toymodel_v20 papers

Written by `../t20_figures.py` from the `results_*.json` files; no number is computed in that script. Rebuild with `make initial-figures` (or `python3 t20_figures.py` in the folder above). Each is 6.2 inches wide, the text width of the papers, at 400 dpi.

| file | paper | shows | source |
|---|---|---|---|
| `event_rates.png` | `quantgrav_initial_state.tex` | bits still free at the end of a run, and the shares of the three kinds of event, against the rate of events | `results_events.json` (S1) |
| `unseen.png` | `quantgrav_initial_state.tex` | the departure from Born's rule at each of fifteen events under a hidden condition; free bits per site of blocks while a scrambled ring is unscrambled | `results_unseen.json` (S14), `results_choices.json` (S15) |
| `area_law.png` | `quantgrav_lapse.tex` | free bits of Spectre discs against the pairs cut, with the bound and the fit; three toric-code blocks passing from volume law to area law | `results_area.json` (S6) |
| `first_law.png` | `quantgrav_lapse.tex` | the share of the first-law value that the free bits reach, critical and gapped; the share that the relative entropy misses on 56 and 72 sites | `results_critical.json`, `results_relative.json` (S7) |
| `fall.png` | `quantgrav_lapse.tex` | the force between two excitations against their distance; the acceleration of wide and narrow packets in a lapse against the rest value -4h | `results_fall.json` (S7) |
| `supply.png` | `quantgrav_lapse.tex` | availability around matter for swap and scrambling gates; clock and colour rates against availability; the drift of tagged fixed bits away from the matter | `results_supply.json`, `results_exchange.json` (S7) |
| `tiling.png` | `quantgrav_initial_state.tex` | a patch of the Spectre tiling (71 tiles) with the 152 pairs of tiles that share an edge; the bits of a tile's address against log2 of the tiles fixed | `../../spectre_patch.py` (the drawing), `results_tiling.json` (S10) |
| `backreaction.png` | `quantgrav_lapse.tex` | the classical link against its predicted value, for the lapse coupling and for the agreement coupling | `results_backreaction.json` (S7) |
| `lapse_events.png` | `quantgrav_lapse.tex` | events by chance: acceleration and energy lost against the duration of an event; a slow place slows every place | `results_rate.json` (S7) |
| `plane.png` | `quantgrav_lapse.tex` | two dimensions: the area law of half a cylinder, critical and gapped; the share of the first-law value against distance | `results_plane.json` (S7) |
| `rows.png` | `quantgrav_lapse.tex` | where the gain of free bits is: along the cut against the weighted energy and a spread profile, and in depth against the energy | `results_rows.json` (S7) |
| `cross.png` | `quantgrav_lapse.tex` | a packet moving through the cut: what the two sides share (pure), and the gains of the two sides with their first-law values (mixed) | `results_cross.json` (S7) |

Figure numbers in the papers follow the order of the text: in `quantgrav_initial_state.tex` 1 `event_rates`, 2 `tiling`, 3 `unseen`; in `quantgrav_lapse.tex` 1 `area_law`, 2 `first_law`, 3 `plane`, 4 `rows`, 5 `cross`, 6 `backreaction`, 7 `fall`, 8 `lapse_events`, 9 `supply`.
