# Experiments and results

What was run, where the data is, and what each experiment showed. Every number here comes from a file
in `results/`. The report is [`finalreport/final_report.pdf`](finalreport/final_report.pdf).

## Where things are

| What | Where |
|---|---|
| Score table of each batch of flights | `results/tracking/<batch>/robustness.csv` |
| Scene and summary of each flight | `results/tracking/<batch>/runs/run_NNN/scene.json`, `summary.json` |
| List of every batch | `results/tracking/INDEX.md` (rebuilt by `python -m analysis.experiment_index`) |
| Reachability tables | `results/reach/` |
| Figures and videos | `results/figures/`, `results/media/` |
| Job file of each batch | `drone/jobs/tracking_<batch>.json` |

The raw per-step logs (`trace.csv`, `controller.csv`) are several gigabytes and are not in git.
Flying a job again recreates them.

## Setup shared by the tracking experiments

- Scene: `tracking_city.scenic` with the Webots world `drone/worlds/city.wbt`.
- Drone: `drone/controllers/follow_controller`, planner `drone/follow_planner.py`.
- Rule: `G(d_o >= 0.5) & G(d_h <= 15) & G(s <= 0 -> F[0,5] s > 0)`: stay 0.5 m from buildings
  (safety), stay within 15 m of the target (near), and see the target again within 5 s (seen).
- A scene *fails* if any part is broken. A *wall hit* is a scene that breaks the safety part.
- Flying: `tools/run_webots.sh`, about 33 s per scene. Scoring: `python -m analysis.score_tracking BATCH`.
- Unless stated, a scene is kept only if a perfect follower would lose sight of the target at least once.

## 1. Baseline

| Batch | Scenes | Failing | Wall hits |
|---|---|---|---|
| `baseline` (design seeds 3000, 5000) | 40 | 14 | 6 |
| `baseline_new` (unseen seeds 6000, 7000) | 40 | 13 | 6 |

## 2. Repairs that did not work

All are planner settings that are off by default.

- Speed limit before the switch (`s15 s20 s25 s30`): 21 / 14 / 14 / 16 failing on the design scenes,
  and 13 on the unseen scenes (`s20_new`). At 2 m/s and below it removes the wall hits but loses the
  target on road scenes, so the total does not improve.
- Other tries, screened on 15 scenes each (7 to 14 failing): speed and radius variants (`r29 r37 r44`),
  braking (`v1c_brake_only`), a filter (`v1b_filter`), a speed limit after the switch (`v3a v3b v3c`),
  a guard-aware speed limit (`g1_n1p5_r4`) and a predicted search goal (`v2_predict`).
- Finding: only a speed limit before the switch removes wall hits, and it trades one failure for another.

## 3. Pursuit lead (`lead_s`)

- Cause: the position hold lags a moving target by (kd + drag/gain)/kp × v = 2.9 s × v. Fitted over
  181 baseline Follow windows: 3.06 s × v + 0.43 m. The baseline flies 9.2 m behind a 6 m setpoint.
- Lead times tried (batches `L10 L15 L20 L25 L30 L40` and `L15_new L20_new L25_new L30_new`):

| Lead (s) | 0 | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 | 4.0 |
|---|---|---|---|---|---|---|---|
| Design scenes failing (of 40) | 14 | 9 | 7 | 6 | 5 | 3 | 1 |
| Unseen scenes failing (of 40) | 13 | – | 8 | 6 | 4 | 3 | – |

- Lead 3.0 s: 3 of 40 on both sets, wall hits from 6 to 0, following distance 6.1 m.
- Lead 4.0 s holds 5.3 m, closer than planned, so it is not used.
- The lead time was chosen on the design scenes.

## 4. Other kinds of scenes (`analysis/family_table.py`)

Failing scenes, with wall hits in brackets. 30 scenes each unless noted.

| Kind of scene | Baseline | Lead 3.0 | Lead + corner advance |
|---|---|---|---|
| Original design (40) | 14 (6) | 3 (0) | 1 (0) |
| Original unseen (40) | 13 (6) | 3 (0) | 1 (0) |
| U-turn walks | 16 (9) | 2 (1) | – |
| Zigzag walks | 18 (9) | 5 (5) | 4 (3) |
| Curved walks | 18 (10) | 4 (3) | – |
| Low buildings (3 of 6 are 3–7 m) | 14 (4) | 2 (0) | – |
| Unselected walks (target need not be hidden) | 11 (6) | 3 (2) | – |
| 10 buildings | 19 (7) | 4 (2) | 3 (2) |
| Narrow road 3.5 / 3.0 / 2.5 m (10 each) | 0 / 10 / 10 | 0 / 7 / 9 | – |

- The lead helps on every kind of scene without retuning. Over the 120 U-turn, zigzag, curved and
  low-building scenes the baseline fails 55% (95% interval 46–64) and the lead 11% (6–18).
- Zigzag walks are the weak case (5 wall hits in 30). Roads under 3 m cannot be entered, because the
  drone keeps 1.5 m from walls.
- Choosing scenes where the target gets hidden is not what makes the baseline fail: on unselected
  walks the baseline fails 11 of 30 (37%, interval 22–54) and the lead 3 of 30 (10%, 3–26).

## 5. Reachability (`reach/`, results in `results/reach/`)

Method and limits are in [`reach/README.md`](reach/README.md). The proofs hold for the model, not for Webots.

- Model: the known controller law with a fitted drone body (gain about 0.32, drag 0.68/s).
- Baseline: 53 switches, 7 of them real violations. One set proves 4. The error tube flags 10,
  including all 7 violations (`greybox_table.txt`).
- Split start set (`reach/split.py`, `split_table.txt`): up to 256 cells. Proven: 38 of 53 baseline
  switches and 17 of 28 lead switches, no real violation among them. Starting 1 / 2 / 3 s before the
  switch proves 42 / 38 / 28 of 53 (lead: 27 / 17 / 11 of 28).
- Lead (`lead_table.txt`): the model matches the logged distance to 0.01 m. G(d_h <= 15) is proven
  in 23% of lead windows against 3% of baseline windows. No lead switch on the original scenes is a
  real violation.
- Other kinds of scenes (`lead_family_table.txt`): 7% of 671 baseline windows and 24% of 792 lead
  windows proven. The tube never misses a real violation. The drone comes within 0.5 m of a wall at
  30 of 184 baseline switches and 7 of 94 lead switches (zigzag 3, narrow 2, U-turn 1, curved 1).
- Not covered: the unselected and 10-building sets, and the corner-advance flights.

## 6. The six failures that remain with the lead

Diagnosed from the logs with `analysis/scratch_2026-12-12/diag*.py`, `ideal.py` and `infer.py`
(scratch scripts, each written to answer one question). None of the six is a wall hit.

| Seed | Parts broken | Farthest from target | Longest hidden | What happened |
|---|---|---|---|---|
| 3025 | near, seen | 36.8 m | 22.3 s | Target uses a 2.4 m gap the drone cannot enter; route 51 m instead of 16 m |
| 5001 | near, seen | 15.6 m | 5.8 s | Drone almost stopped at a corner of its route |
| 5006 | seen | – | 5.7 s | Drone almost stopped at a corner of its route |
| 6012 | near | 21.4 m | 3.8 s | Route flips between a near and a far point for 13 s |
| 7005 | near | 15.6 m | 4.7 s | Drone almost stopped at a corner of its route |
| 7009 | seen | – | 5.6 s | Drone almost stopped at a corner of its route |

- Slow corners: in 5001, 5006 and 7009 the drone was at 0.4 m/s with the next route point 10–12 m
  away when the target was lost. It stayed hidden 5.6–5.8 s, against 1.5–2 s for a perfect follower.
- Over 61 lead switches: when the drone was slower than 0.6 m/s half a second before losing sight,
  the median hidden time was 2.6 s; above 1.2 m/s it was 1.3 s.
- The route flip of 6012 is reproduced by replaying the planner on the logged positions.
- Five of the six have a target at 1.5 m/s or faster (5 of 23 fast scenes against 1 of 57 slower,
  Fisher p = 0.007). The 1.5 m/s cut was chosen after seeing the failures, so this is exploratory.
- On the 80 baseline scenes, failure does not follow the perfect follower's hidden time
  (Spearman 0.05) but rises with speed (19% under 1 m/s, 48% at 1.5 m/s or more).

## 7. Corner advance (`advance_radius_m`, `advance_margin_m`)

- Rule: within 2 m of a route point, aim at the point after it, if that straight leg keeps 1.0 m from
  buildings. The setting was fixed before flying.
- First try, with a 1.5 m margin: the rule never fired (`L30_adv2`, `L30_adv2_new` are identical to
  `L30`, `L30_new`). Over 451 logged states near a route point the leg's clearance had a median of 1.1 m.
- With 1.0 m (`L30_adv`, `L30_adv_new`): failing 3 to 1 on both sets, no wall hit, closest approach
  above 0.7 m. The two that remain are 3025 and 6012.
- New scenes: zigzag 5 to 4 (wall hits 5 to 3), 10 buildings 4 to 3. This is within noise.

## 8. Searching for failures of the lead (`analysis/adversary.py`, `results/adversary/lead/`)

- Cross-entropy search over walking speed, walking style (mixed, U-turn, zigzag, curved) and number of
  buildings (4–10). 3 rounds of 24 flights; the worst third of each round steers the next.
- Failing per round: 3, 3, 1 of 24. No gain over the uniform first round (12%, interval 4–31%).
- In total 7 of 72 fail, 6 by a wall hit. 5 of the 7 had 9–10 buildings (5 of 18 against 2 of 54,
  p = 0.009, noticed after the fact). A planned test on 30 new 10-building scenes did not confirm
  it: the lead fails 4 of 30 (baseline 19 of 30).
- The search state and every scene are in git (`state.json`, `r*_*` folders).

## 9. Grid city (`tracking_city_grid.scenic`, `drone/city_grid.py`, jobs `tracking_city_{base,L30,adv}.json`)

**Scene.** A new random 160 m × 160 m city for every scene:

- 3 × 3 blocks, each high-rise (22–45 m), mid-rise (10–22 m) or low-rise (3–7 m); 36 buildings.
- Streets 3.5–10 m wide, and an alley 3–6 m wide through about 60% of the blocks.
- 40% of neighbouring buildings share a wall (with a 5 cm seam, because Scenic rejects touching faces).
- Sidewalks and ground colours are drawn only; they do not collide.
- Target: 0.8–1.8 m/s for 60 s, in one of four walking styles. 10 scenes per style (seeds 9100, 9200,
  9300, 9400), kept only if a perfect follower loses sight at least once. Each controller flies the
  same 40 scenes once.

**Results** (`results/tracking/city_*/robustness.csv`):

| Controller | Failing | Safety | Near | Seen | Wall contact | Any hidden time | Median robustness |
|---|---|---|---|---|---|---|---|
| Baseline (`city_base`) | 20 of 40 (50%, interval 35–65%) | 10 | 13 | 12 | 9 | 37 | 0.04 |
| Lead 3.0 (`city_L30`) | 2 of 40 (5%, 1.4–16.5%) | 2 | 0 | 0 | 2 | 17 | 1.17 |
| Lead 3.0 + corner advance (`city_adv`) | 2 of 40 | 2 | 0 | 0 | 2 | 17 | 1.08 |

- On the same 40 scenes the lead fixes 18 baseline failures and breaks none; 2 scenes fail under both
  (exact McNemar p = 8e-6).
- Failing per walking style (baseline / lead): mixed 6 / 0, U-turn 6 / 2, zigzag 4 / 0, curved 4 / 0.
- Longest hidden stretch: baseline 28.5 s, lead 3.9 s.
- Corner advance changes the flights (robustness differs in 25 of 40 scenes) but not the count: the
  same two scenes fail. This says nothing for or against the rule.

**The two lead failures** (runs 11 and 14, seeds 9201 and 9204, both U-turn walks):

- Real contact with a building: closest approach 0.152 m and 0.215 m.
- The target walks along a building face (1.2 m and 2.1 m from the wall) and turns back. The lead
  point jumps to its other side while the drone is closing at 2.1–3.0 m/s (run 11) and 1.3–2.2 m/s
  (run 14). The drone cannot stop in time and overshoots by about 2.4 m and 1.8 m into the wall.
- The 1.5 m building margin applies to goal points and straight paths, not to stopping distance.
- Re-flying both scenes with the existing brake rule on (`city_L30_brake_diag`): both still touch
  (0.153 m, 0.216 m). In run 11 the brake engaged about 0.8 s before contact and cut the speed from
  2.3 to 1.6 m/s, too late. This is a check on two known failures, not a result.

**Not covered.** The baseline's 10 safety failures here were not diagnosed. This is one sample of 40
scenes per controller. The baseline's 20 of 40 cannot be compared with the 14 of 40 of experiment 1,
because the scenes are different. A two-scene test flight (`city_test`) and the walk check
`analysis/scratch_2026-12-12/city_walk_probe.py` were run before flying.

## Figures and videos

| File | Content |
|---|---|
| `results/figures/tracking_runs.png` | Four baseline flights from above (report Fig. 2) |
| `results/figures/before_after.png` (`python -m analysis.fig_before_after`) | Run 15 flown by the baseline (0.15 m from a wall) and by the 3 s lead (1.52 m, target never hidden) |
| `results/figures/reach_zonotope_sets.png` (`python -m reach.fig_sets`) | The model's reachable positions 0–3 s after one baseline switch (run 6 at 52.8 s), against the building and the real drone |
| `results/reach/greybox_bounds.png`, `switch_bounds.png`, `lead_follow.png` | Reachability bounds; model against logged distance |
| `results/figures/city_maps.png`, `tracking_moment_3d.png`, `tracking_moment_webots.png` | Scene maps and one tracking moment in 3D and in Webots |
| `results/figures/city_grid_maps.png`, `city_grid_3d.png` | Four sampled grid cities and one in 3D |
| `results/figures/route_cases.png`, `results/media/route_corner_stop_L30_run_031.mp4`, `route_route_flip_L30_new_run_012.mp4` | The slow corner (seed 5001) and the route flip (seed 6012) |
| `results/figures/vacuum_*.png` | Vacuum replication |
| `docs/media/tracking_3d_run_015.gif`, `results/media/tracking_3d_baseline_*.mp4` | 3D animations of baseline flights, drawn from the logs |
| `results/media/render_city_L30_run_017.mp4`, `render_city_L30_run_011.mp4` (`python -m analysis.render_shot`, needs Blender 4.2+) | Rendered replays of two grid-city flights with the lead. Run 17 passes through a U-turn and a 2.5 s occlusion; run 11 comes 0.15 m from a wall at 54.4 s. Drawn from the logs, not recorded in Webots; the drone is drawn 3× and the target 1.5× larger |
| `results/tracking/videos/tracking_run_*.mp4` | Webots videos |

## Known weaknesses

- Buildings are boxes only.
- No repair yet for narrow gaps, zigzag walks beside walls, or the route that flips between points.
- The failure search was small (72 flights) and did not beat uniform sampling.
- Every set has 30–40 scenes from one set of seeds. The grid city has no separate design and unseen sets.
- The lead time was chosen on the design scenes.
- The reachability error bound is measured from flights, and the analysis replays logged setpoints.
- Of the grid-city failures, only the two lead failures were diagnosed.
