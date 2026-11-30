# Midterm report (draft): Scenic falsification, from a robot vacuum to a delivery drone

CSE 510 Hybrid Systems. Draft for me to edit. The result numbers come from `results/summary.md`
(which `analysis/write_summary.py` computes from the logs) and, for the comparison with the paper,
from `results/vacuum/paper_comparison.md` (written by `analysis/compare_paper.py`); versions are
from `SETUP.md`, and the autopilot test numbers from `drone/AUTOPILOT.md`.

## Recap

The paper I am reproducing is "3D Environment Modeling for Falsification and Beyond with
Scenic 3.0" (Vin et al., CAV 2023). Scenic is a language for describing random scenes: I write
"a room with a table and some toys" and Scenic samples many different rooms. Falsification means
running the system in many sampled scenes and looking for the ones where a rule is broken.

The paper's case study is a robot vacuum in a room. The rule is `F[0,300](coverage > 1/3)`. Read
as a sentence: "at some moment in the first 300 seconds, the vacuum has covered more than 1/3 of
the room." The paper's result is that the average robustness score (explained below) falls as more
clutter (toys on the floor) is added, with up to 44% of runs failing at 16 toys.

My project has four stages:

1. Reproduce the vacuum study in Webots and confirm that my pipeline works.
2. Build a delivery drone scenario: a DJI Mavic 2 Pro flies through a random city block to a
   balcony. The rule is `G(dist_to_buildings >= 1/2 m) and F(at_balcony)`. Read as a sentence:
   "the drone always stays at least 1/2 m from every building, and at some moment it is within
   1 m of the delivery point."
3. Search for failures guided by a robustness score, group the failures, fix the controller,
   and test again.
4. Zonotope reachability on a simplified linear drone model, with wind as a bounded input.

Stages 1 and 2 are done. Stages 3 and 4 are the plan for the final.

I am not claiming anything new beyond this: the Scenic repository (tag v3.1.1) has Webots
examples for a vacuum, a Mars rover, roads and a city intersection, but no drone example.

## What's set up

**Software.** macOS 26.5 on an Apple M1 Pro, Python 3.11.17 in a virtual environment,
Scenic 3.1.1 (exact versions of all packages in `requirements.lock.txt`), Webots R2025a.
Batch runs go through `tools/run_webots.sh` with no clicks and rendering off (the video runs
have rendering on).

**Robustness score.** Pass/fail throws information away, so each run also gets one number,
its robustness. Positive means the rule held with that much room to spare; negative means it
was broken by that much. The code is `stl_robustness.py` (the project's 44 tests pass,
counting the geometry and analysis tests). It uses four rules:

- `x > c` becomes `x - c`: how far above the threshold.
- "always" becomes the minimum over time: the worst moment.
- "eventually" becomes the maximum over time: the best moment.
- "and" becomes the smaller of the two parts: the weaker part.

For the vacuum this gives: robustness = (best coverage in the first 300 s) minus 1/3. For the
drone there are two parts. The safety part is the closest the drone ever got to an obstacle,
minus 1/2 m. The reach part is 1 m minus the closest the drone ever got to the goal. The
robustness is the smaller of the two. Worked examples by hand are in
`docs/robustness_worked_examples.md`.

**Vacuum sweep.** I ran the paper's settings: 0, 1, 2, 4, 8 and 16 toys, 25 runs each, so 150
runs, with seeds 44 to 68 (the same 25 seeds at every toy count). The Scenic scenario, the
world and the vacuum's C controller are the unchanged example files. My edits (mesh file paths
in `vacuum_lib.scenic`, and the supervisor script) are listed in `vacuum/EDITS.md`. The comparison
with the paper's numbers is in the vacuum results below.

**Drone scenario.** `city_drone.scenic` samples a 100 m by 100 m block with 6 box buildings
(8 to 16 m on a side, 10 to 40 m tall), puts a balcony on the first building, and puts the
drone on the ground at least 20 m from the balcony. The goal point is 1 m above the balcony.
A checkpoint compared what Scenic sampled with what Webots reported back for one city scene:
positions and angles of the boxes matched. (The box sizes were read from the mesh files, not measured on the solid.)
Every 8 ms the supervisor logs the drone's true position, its distance to the nearest obstacle
and its distance to the goal.

**Autopilot.** The baseline controller is told the goal point and nothing else. It does not
know where the buildings are. It climbs straight up to 3 m above the goal height, flies level
toward the goal, and comes down onto it. I call this the "direct" route. It is the stock Webots
Mavic stabilisation plus a position-hold law that I added.

**Analysis.** `analysis/` has one small script per table or figure, and all figures go through
one helper (`analysis/plotting.py`). The commands are listed at the end of `results/summary.md`.

## Preliminary results

### Vacuum

A run fails when its robustness is 0 or less, which means coverage at 300 s was not above 1/3.

| toys | runs | failures | mean coverage at 300 s | mean robustness |
|---|---|---|---|---|
| 0 | 25 | 3 | 0.445 | +0.112 |
| 1 | 25 | 3 | 0.428 | +0.095 |
| 2 | 25 | 6 | 0.412 | +0.079 |
| 4 | 25 | 7 | 0.383 | +0.050 |
| 8 | 25 | 5 | 0.386 | +0.053 |
| 16 | 25 | 11 | 0.361 | +0.028 |

In total 35 of 150 runs failed. Figures: `results/figures/vacuum_failure_rate.png` and
`results/figures/vacuum_robustness.png`. Video: `results/media/vacuum_run_brightened.mp4`
(the original recording is dark; this copy is brightened with ffmpeg, and the unedited one is
`results/media/vacuum_run.mp4`).

How clear is the trend? The direction matches the paper: 3 of 25 runs fail with no toys and
11 of 25 fail with 16 toys, and the mean robustness goes from +0.112 down to +0.028. But it is
noisy. 8 toys has fewer failures than 4 toys (5 against 7), and its mean robustness is slightly
higher too. With only 25 runs per level the uncertainty is large: the 95% Wilson interval
(a standard range for a rate from few runs) is 0.04 to 0.30 for 0 toys and 0.27 to 0.63 for
16 toys. These two ranges still overlap a little, and so do the ranges of every other pair of
levels. The standard error of each mean robustness is about 0.03, which is about the size of
the steps between neighbouring levels.

Those ranges treat the levels as unrelated, but every level used the same seeds, so I can also
compare 0 and 16 toys seed by seed. The mean drop in robustness is 0.084 (95% interval 0.010 to
0.159). The chance of a difference this large if clutter had no effect (the p-value) is 0.029 by
a paired t-test, 0.029 by a sign-flip permutation test and 0.008 by a Wilcoxon signed-rank test;
I give all three because the t-test assumes a bell-shaped spread, which these runs do not have.
For pass/fail, 10 seeds failed only with 16 toys and 2 failed only with no toys (exact McNemar
test, p = 0.039). I chose this comparison after seeing the data, so I treat it as exploratory.
So I can say that 16 toys did worse than no toys, and not much about the levels in between.

One more thing the figure shows: the runs fall into two clumps. Most runs pass with room to
spare, and 16 of the 35 failures are runs where the vacuum covered less than 1/6 of the room.
About 10 of those stopped moving within 75 s; a few kept driving but stayed trapped in a small
area. These few runs move the means a lot. They are also not all caused by clutter: seed 46
never left its start pose with 0 toys and with 1 toy. Because every level uses the same 25
seeds, a bad seed like this shows up at several levels, so the six levels are not independent
samples of rooms.

#### Comparison with the paper

The paper plots the mean robustness at each toy count (its Fig. 5) but prints no values, so I
measured them from the positions of the dots in the figure in the arXiv version (2307.03325v1).

| toys | paper mean robustness | my mean robustness | mine minus paper | my standard error |
|---|---|---|---|---|
| 0 | 0.121 | 0.112 | -0.009 | 0.027 |
| 1 | 0.126 | 0.095 | -0.031 | 0.031 |
| 2 | 0.069 | 0.079 | +0.010 | 0.033 |
| 4 | 0.060 | 0.050 | -0.010 | 0.028 |
| 8 | 0.032 | 0.053 | +0.021 | 0.027 |
| 16 | 0.006 | 0.028 | +0.022 | 0.024 |

Figure: `results/figures/vacuum_vs_paper.png`.

- **Overall shape.** Both fall from no toys to 16 toys. Neither falls at every step: the paper
  rises from 0 to 1 toy, and mine rises from 4 to 8.
- **Size of the effect.** The drop from 0 to 16 toys is 0.115 in the paper and 0.084 in mine, so
  my clutter effect is weaker.
- **Gaps per level.** Each is about one of my standard errors or less. This is not a formal test:
  the paper gives no spread or single runs, so I do not know how noisy its points are.
- **Failure rate.** The one rate the paper states is "up to 44% with 16 toys". I also got 44%
  (11 of 25). With a 95% range of 27% to 63% on my side, matching it exactly is partly luck.
- **Scoring does not explain the gaps.** I tried scoring the first 300 s or the whole 312 s run,
  against 1/3 or the 0.33 that the example's `summary.py` uses. The largest gap to the paper
  stays between 0.028 and 0.033 in all four cases.

What I cannot match or check: the paper does not state its Webots version or seeds, I used
R2025a on an example world written for R2023a, and I compared with the arXiv version, not the
published one. My runs are also not repeatable (see "Problems so far"). I have not found which,
if any, of these causes the weaker effect.

### Drone

I flew the same 30 random cities (seeds 1000 to 1029) with two routes.

| route | flights | rule satisfied | safety part failed | reach part failed | robustness range |
|---|---|---|---|---|---|
| direct (baseline) | 30 | 13 | 17 | 17 | -64.56 m to +0.29 m |
| fly over at 45 m (comparison) | 30 | 30 | 0 | 0 | +0.26 m to +0.30 m |

With the direct route, 13 of 30 flights delivered and 17 of 30 hit a building and crashed.
All 17 failed both parts of the rule: they came within 1/2 m of a building (closest approaches
0.02 m to 0.21 m, measured from the drone's centre) and they never reached the goal. The 13
delivered flights kept at least 0.58 m from everything. No flight was in between.

This result is not a surprise and I do not want to oversell it: a controller that flies
straight at the goal without looking will hit a building whenever one is in the way. The point
of the baseline is to have something that fails, so that stage 3 has failures to search for
and a fix to test.

Figures: three sample cities, each top-down and in 3D with the flown path
(`drone_city_seed_1007.png` delivered, `drone_city_seed_1000.png` crashed into the delivery
building, `drone_city_seed_1003.png` crashed into another building); distance to the nearest
obstacle and to the goal over time for one delivered and one crashed flight
(`drone_flight_traces.png`); and histograms of the robustness scores for both routes
(`drone_robustness_hist.png`). Videos: `results/media/drone_delivered_seed_1007.mp4` and
`results/media/drone_crash_seed_1000.mp4`, with GIF versions next to them.

Two things about the scores that I only saw after plotting them:

- For every crashed flight, the robustness is the reach part (the drone stayed 3.6 m to 64.6 m
  outside the 1 m arrival radius), because that is always the smaller of the two parts. The
  safety part is hidden behind it. This matters for stage 3 (see the plan).
- 10 of the 13 delivered flights have the same score, +0.29 m. That number is the gap to the
  balcony slab while the drone hovers at the goal, so it says nothing about the route.

## Problems so far

**Installing Webots.** Homebrew could not install it: the `webots` cask is disabled because it
fails the macOS Gatekeeper check. I installed Webots R2025a from the official release on the
Cyberbotics GitHub page instead. The example world file is from R2023a; it loaded in R2025a
without a warning.

**An episode is 312 s, not 300 s.** Scenic asks Webots for steps of 0.25 s, but the measured
step is 0.26 s, so the 1200 steps of an episode take 312 simulated seconds. (My explanation is
that Webots rounds 250 ms up to a multiple of its 20 ms basic step; I did not test that
directly, and I do not know whether the paper's runs had the same thing.) I score only the
first 300 s: the last sample used is at 299.78 s, and everything after it is ignored.

**Coverage is the paper's rough measure.** I kept the formula of the example's `summary.py`:
draw the vacuum's path, widen it by the vacuum's radius, and divide the area by the 25 m² floor.
The area is not clipped to the room and not reduced for furniture, so it is not a true
"fraction of free floor". I made one change: path points closer than 1 mm to the previous
kept point are dropped, because one jammed, jittering vacuum made the area calculation run for
hours. I measured the effect of this filter on all 150 runs: the largest change in coverage
is 0.000008, and no run changes between pass and fail.

**The vacuum simulation is not repeatable.** The same seed gives the same room every time, but
not the same drive. Repeating one episode gave one of two different trajectories (a third one
appeared when rendering was switched on). For seed 44 with no toys, the coverage over the full 312 s was 0.5651
in two launches and 0.4722 in a third: a difference of 0.09 (0.074 if cut at 300 s). The difference between the best and
worst toy level in my table is 0.084 in mean coverage. So the effect of this non-determinism on
a single run is about as large as the whole clutter effect. I tried two possible causes and
neither removed it; the cause is not found. What it means for reading the table: each run is
one draw from at least two possible outcomes, a re-run of the sweep would not give the same
numbers digit for digit, and small differences between neighbouring toy levels (like 4 against
8) should not be read as real.

**The first drone baseline never failed.** My first route climbed to 45 m, above every possible
building, and flew over the city. All 30 of 30 flights delivered, so there was nothing to
falsify. I changed the baseline to the direct route described above. The 45 m flights are kept
as the comparison row in the table.

**The "straight" leg is a curve.** The level leg strays up to 6 m sideways from the
start-to-goal line (0.7 m to 6.0 m in the 13 delivered flights). The main cause, from one test in an
empty world, is that the stock controller's roll gain is larger than its pitch gain, so the drone
leans less sideways than forwards (correcting for it cut the stray from 4.0 m to 0.6 m). It matters for the results: before flying, a geometric check
said the straight line passes within 1/2 m of a building in 20 of the 30 scenes. 17 of those
crashed, and 3 (seeds 1001, 1014, 1021) were delivered anyway; the logs are consistent with the curved path
missing the building (the flown paths cleared it by 0.9 m to 1.8 m), but I did not test that directly. A correction exists but all flights were flown without it.

**Scoring details to be honest about.**

- A robustness of exactly 0 is counted as a failure. For the vacuum rule (strictly "more than
  1/3") that is exact. For the drone's "at least 1/2 m" it is slightly strict.
- Distances are measured from the drone's centre. The airframe is about 1/3 m across, so the
  real gap to a wall is smaller than the logged number by up to about 1/6 m.
- Time is discrete. Only the recorded samples are checked (every 0.26 s for the vacuum, with coverage
  updated every second sample; every 8 ms for the drone). Something that happens between two samples is not seen.
- A crashed flight is scored on its whole log, including the fall after the impact. In 10 of
  the 17 crashes the closest logged distance to a building is from after the first touch. The
  pass/fail result is not affected, but the size of the number partly describes the tumble.

**Smaller run problems.** 12 of the 0-toy runs come from a first start where a path bug made
the supervisor fall back to its default settings; those defaults are the same paper settings, so
I kept the runs. One Webots launch hung and was retried. The vacuum sweep and the first drone
batch shared the machine, so their run times are rough. The drone always hovers about 0.11 m
off the goal; I have not looked into why.

**Not checked.** Nobody has watched the videos from start to end; only single frames were
looked at. Two of the rules that end a flight (staying below 1 m height for 10 s, and the 240 s
time limit) never triggered, and no flight touched a building and still arrived, so those
paths are untested in flight. The autopilot was only flown in
still air with perfect sensors. The "same seed gives the same flight" check for the drone was
done on two flights only.

## Plan to final

**Stage 3: guided falsification, grouping, fix, retest.**

- Replace random sampling with a search that uses the robustness score to pick the next scene,
  and compare how fast it finds failures against random sampling. Random sampling already finds
  17 failures in 30 with the direct route, so the comparison will only mean something on a
  controller that is harder to break (for example the fixed one from the last bullet).
- First decide which number guides the search. Right now a failed flight's score is "how far
  from the goal", not "how close to a wall". I plan to try the safety part alone, or to score a
  flight only up to the first touch.
- Group the failures. The 17 crashes already fall into two visible groups, checked in the
  data: 10 hit the delivery building itself (their closest distance to the goal is 4.6 m to
  11.0 m), and 7 hit another building on the way (15.1 m to 65.6 m from the goal). This split
  is my starting point; I will check whether a simple clustering on features like "which
  building" and "where along the route" finds the same groups or more.
- Fix the controller for one group at a time (for example: approach the balcony from its open
  side; climb over a building on the line), fix the sideways-curve flaw, and fly the same seeds
  again to see which failures go away and whether new ones appear.

**Stage 4: reachability.**

- Write a simplified linear model of the drone's position and velocity under the position-hold
  law, with wind as an input bounded in a box.
- Compute zonotope reachable sets along the route and check them against the 1/2 m margin for
  one or two scenes.
- Compare the reachable set with simulated flights. Wind is not in the Webots runs yet, so I
  will need to add it or state clearly that the two are not directly comparable.

**Also for the final.** More vacuum runs per level, or repeated launches per seed, if time
allows, because 25 runs per level with a non-repeatable simulator is too few to show the trend
clearly.
