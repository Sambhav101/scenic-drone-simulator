# reach: reachability of the mode switch

This folder asks one question about the tracking drone: after the controller switches from Follow
to Reacquire, can the drone come closer than 0.5 m to a building? Falsification answers this for one
flight at a time. Reachability answers it for a whole set of starting states at once, using a model
of the drone.

## Method

**Model.** The controller is our own code, so its law is kept exactly, including its cap and its rate
limit on the tilt command. Only the drone's body is fitted to the flight logs: acceleration per unit
of tilt command about 0.32, drag 0.68 per second. What the fit cannot explain is kept as a bounded
unknown acceleration of at most 0.12 m/s². The model is fitted on the 40 baseline flights and is not
refitted for any other set of scenes.

**Sets.** A zonotope (Girard, HSCC 2005) starts 2 s before each switch as a small box around the real
state. It is moved forward one 8 ms controller step at a time until 4 s after the switch. The cap and
the rate limit are not linear, so the set is enlarged there to stay safe. The switch may happen up to
0.29 s earlier or later than logged, in 7 branches. A switch is *proven* if the whole set keeps at
least 0.5 m from every building in every branch.

**Splitting.** One set grows too fast, so the starting box is cut into k pieces along the velocity
and the model error, in x and y, which gives k⁴ cells (up to 256). Each cell is followed alone, and
the switch is proven only if every cell stays clear. The cells cover the box, so the proof is still
valid.

**Error tube.** A simpler check: a band around the model's single predicted path, as wide as the
largest model error seen in the flights plus 20%. It is used to test the model against the real
flights. It is not a proof.

## Results

Baseline, 40 design scenes: 53 switches can be analysed. In 7 of them the real drone came within
0.5 m of a wall; the other 46 are safe.

| Method | Safe switches cleared (of 46) | Violations caught (of 7) |
|---|---|---|
| Zonotope, one set | 4 (proven) | 7 |
| Zonotope, split start set | 38 (proven) | 7 |
| Error tube (not a proof) | 43 | 7 |

- No real violation is ever proven safe.
- Starting 1 s before the switch proves 42 of 53; starting 3 s before proves 28.
- With the pursuit lead (3.0 s) there are 28 switches, none a real violation. Splitting proves 17 of
  them, and the tube flags none.
- The distance rule G(d_h ≤ 15 m) is proven for 23% of the lead's 8 s Follow windows (49 of 216),
  against 3% for the baseline (6 of 181).
- Five other kinds of scenes (U-turn, zigzag, curved, low buildings, narrow roads): 278 switches,
  37 of them within 0.5 m of a wall (30 baseline, 7 lead). The tube flags all 37, with 6 false alarms.

The numbers are in `results/reach/`: `greybox_table.txt`, `split_table.txt`, `lead_table.txt` and
`lead_family_table.txt`.

## Limits

- The proofs hold for the fitted model, not for Webots.
- The setpoints are replayed from the flight logs. The route planner is not inside the analysis.
- The bound on the model error is measured from flights. It is not a guaranteed maximum.
- Only the wall-distance rule is analysed at the switch; the distance rule only in Follow.

## Files

| File | What it does |
|---|---|
| `greybox.py` | The model: the known controller law plus the fitted drone body and the error bound |
| `greybox_reach.py` | Zonotope analysis and error tube for every baseline switch |
| `split.py` | The same analysis with the starting set cut into cells |
| `lead.py` | The pursuit lead: the distance rule in Follow, and the switch analysis for any batch of flights |
| `zonotope.py` | The zonotope class and exact distance tests against building footprints |
| `fig_sets.py` | The figure of the reachable sets after one switch |
| `model_fit.py`, `switches.py` | An earlier model fitted only to the logs. It was too inaccurate and is kept for comparison; `switches.py` also loads the switches for the other files |

## Running

From the project root. These read the raw flight logs (`trace.csv`), which are not in git.

```bash
./venv/bin/python -m reach.greybox            # fit the model
./venv/bin/python -m reach.greybox_reach      # baseline switches: zonotope and tube
./venv/bin/python -m reach.split run baseline # split analysis (then: reach.split table)
./venv/bin/python -m reach.lead table         # pursuit lead tables
./venv/bin/python -m reach.fig_sets           # figure
```
