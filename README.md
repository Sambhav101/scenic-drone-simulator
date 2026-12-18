# Falsification and Hybrid Reachability with Scenic

CSE 510 (Hybrid Systems) course project: finding the situations in which an autonomous
system breaks its safety rules, by sampling scenes with the
[Scenic](https://github.com/BerkeleyLearnVerify/Scenic) scenario language, simulating them in
Webots, and scoring every run with signal temporal logic (STL) robustness. The failures found are
then explained, repaired in the controller, and analysed with zonotope reachability.

<p align="center">
  <img src="docs/media/tracking_3d_run_015.gif" width="560"
       alt="3D animation of baseline run 15: the drone tracks a moving target, loses sight at a corner and hits a wall">
</p>

*Baseline run 15, drawn from the logs. The drone (purple) tracks the moving target (green). The text shows
the controller's mode, the hidden-time clock c and the three rule signals. The sight line turns dashed
orange when a building blocks it. After the target turns a corner the drone switches to Reacquire, its
setpoint jumps sideways, and it slides into the wall: the building and the drone turn red, the video
slows to real time, and an X marks the closest point (0.15 m; Webots reports contact).*

## The project

1. **Replication.** The robot-vacuum falsification study of Vin et al. (*3D environment modeling for
   falsification and beyond with Scenic 3.0*, CAV 2023), re-run with Scenic 3.1.1 and Webots R2025a.
2. **Extension: a drone that tracks a moving ground target between buildings.** A DJI Mavic 2 Pro must
   - stay at least 0.5 m from buildings,
   - stay within 15 m of the target, and
   - never lose sight of it for more than 5 s:

   φ = G(d_o ≥ 0.5) ∧ G(d_h ≤ 15) ∧ G(s ≤ 0 → F[0,5] (s > 0)).

   Visibility is a real-valued signal *s*: each building casts a "shadow" (the region from which
   it hides the target), and *s* is the distance from the drone to the nearest shadow, negative
   inside one. The controller is a **hybrid automaton**: modes Follow (6 m behind the target) and
   Reacquire (fly to the last-seen point), switched by the guards s ≤ 0 / s > 0, with a clock
   counting the time the target has been hidden.

### Built on others' work vs. built in this project

| Built on (others' work) | This project |
|---|---|
| Scenic 3 and its Webots interface; the Vin et al. vacuum scenario | The replication runs, scoring and statistical comparison with the paper |
| Scenic's `examples/webots/vacuum` (copied into `vacuum/`) | Sweep driver, trace analysis, scoring; the supervisor rewritten to read its settings from a file (same steps per episode) |
| Webots R2025a, its Mavic 2 Pro model and stock stabilisation, its pedestrian model (used to draw the target) | City and narrow-road scenarios, target path generator, tracking controller (planner + position hold) |
| STL robustness (Maler & Nickovic; Fainekos & Pappas; Donzé & Maler) | Visibility as a signed distance to building shadows, so occlusion is an STL signal |
| Falsification tools S-TaLiRo and VerifAI (ideas) | Unattended Webots pipeline: Scenic scene → flight → logs → robustness |
| Zonotope reachability (Girard) | The hybrid automaton of the follow controller, the pursuit-lead repair, the fitted drone model and the reachability analysis of the mode switch |
| AeroBench `anim3d` style (S. Bak) | 3D log animation with mode, clock and rule signals |

## Results (final report: [`finalreport/final_report.pdf`](finalreport/final_report.pdf))

**Vacuum replication (150 runs).** Mean robustness falls from 0.112 with no toys to 0.028 with 16,
and 44% of runs fail with 16 toys, as in the paper; the overall decline here is smaller (0.084 against
0.115).

**Baseline drone (40 scenes).** 30 random cities (seeds 3000–3029) and 10 narrow roads between two
parallel buildings (seeds 5000–5009). 26 of 40 runs satisfy φ; flying all 40 again reproduced every
robustness value.

| Part of φ | Runs violating it | Worst run |
|---|---|---|
| Safety (d_o ≥ 0.5 m) | 6 | 0.15 m from a wall |
| Near (d_h ≤ 15 m) | 9 | 44.2 m away |
| Seen (hidden ≤ 5 s) | 10 | hidden 39.0 s |

- **Failures happen at mode switches.** Every safety violation came 0.3–3.6 s after a switch from
  Follow to Reacquire, when the setpoint jumped 5.7–6.1 m and the drone, still carrying its Follow
  velocity, drifted into the wall. The planned path was clear; the drone did not follow it.
- **The baseline flies too far behind.** While it sees the target it is on average 9.2 m away, not the
  planned 6 m, so a switch often starts close to the limits.

<p align="center">
  <img src="results/figures/tracking_runs.png" width="820" alt="Four baseline runs from above">
</p>

**Repair: pursuit lead.** The Follow setpoint is moved forward along the target's heading,
u = b + T·v̂·ĥ, with T = 3.0 s. The mean distance falls to 6.1 m.

| Scenes | Baseline fails (wall hits) | Lead 3.0 s fails (wall hits) |
|---|---|---|
| 40 design scenes | 14 (6) | 3 (0) |
| 40 unseen scenes | 13 (6) | 3 (0) |
| All 300 scenes, nine kinds | 143 (67) | 28 (15) |

The lead was chosen on the design scenes only. Zigzag walks, U-turns and gaps narrower than 3 m still
fail; the report traces some of these.

<p align="center">
  <img src="docs/media/render_city_L30_run_011.gif" width="520"
       alt="Rendered replay of a grid-city flight with the lead: the target turns back beside a building and the drone touches the wall">
</p>

*One of the failures that remain with the lead (grid city, seed 9201), drawn in Blender from the logs.
The target makes a U-turn beside a building, the drone switches to Reacquire and comes within 0.15 m
of the wall. Full replay: `results/media/render_city_L30_run_011.mp4`.*

<p align="center">
  <img src="results/figures/before_after.png" width="520"
       alt="The scene of run 15 flown by the baseline, which hits the wall, and by the lead, which passes">
</p>

**Hybrid reachability.** The switch is modelled as a hybrid automaton: our controller's law kept
exactly, with a drone body fitted to the flight logs and a bounded model error. Zonotopes are moved
through each Follow → Reacquire switch.

- Of 53 baseline switches, 46 are safe and 7 are real violations. One zonotope proves 4 safe; cutting
  the start set into up to 256 cells proves 38. No real violation is ever proven safe.
- A simpler error tube around the model's predicted path flags all 7 violations with 3 false alarms.
  It is a check, not a proof.
- With the lead, none of the 28 switches is a violation, and 17 are proven.

The proofs hold for the fitted model, not for Webots or the route planner. Every experiment, its
files and its numbers are listed in [`EXPERIMENTS.md`](EXPERIMENTS.md).

More videos: Webots footage from a distant camera, `results/tracking/videos/tracking_run_{015,027,009}.mp4`;
3D animations, `results/media/tracking_3d_baseline_contacts_run_{015,027,009}.mp4` and
`results/media/tracking_3d_baseline_run_031.mp4` (a narrow road).

## Layout

| Path | What it holds |
|---|---|
| `tracking_city.scenic` | The tracking scenario (layouts `city` and `road`) |
| `drone/` | Batch runner, tracking planner and controller, flight core, target path generator, visibility margin, logger, video camera, Webots worlds, job files (`drone/jobs/`) |
| `vacuum/` | The vacuum replication: Scenic scenario, Webots world, controllers, sweep driver |
| `stl_robustness.py` | STL robustness for the vacuum and tracking rules |
| `analysis/` | Scoring, statistics, figures, 3D animations |
| `reach/` | Reachability: fitted drone model, zonotopes, set splitting, error tube (see `reach/README.md`) |
| `tests/` | Unit tests |
| `tools/` | Unattended Webots runner, frames-to-video |
| `results/` | Scenes, scores, figures and videos (raw per-step traces are not committed) |
| `finalreport/` | Final report (PDF and LaTeX source) |
| `midreport/` | Midterm report (PDF) |

In the code and logs the moving target is called `person` (for example the trace columns
`person_x`, `person_y`) and its path a `walk` (`drone/walk.py`), after the Webots pedestrian model
that draws it.

`vacuum/` is a copy of Scenic v3.1.1's `examples/webots/vacuum`. Changed: the mesh paths in
`vacuum_lib.scenic` (the copy sits elsewhere) and `controllers/scenic_supervisor/scenic_supervisor.py`
(settings read from `vacuum/sweep_config.json`, resumable, per-episode metadata; each episode runs
the same steps as the stock file). Added: `run_sweep.py`, `analyze_traces.py`, `sweep_config.json`.
The scenario, world, protos and C controller source are unchanged. Scenic is distributed under the
BSD 3-Clause License; its license text is in `vacuum/LICENSE-Scenic`. The Webots-derived files
(`protos/Create.proto`, the C controller and its Makefiles) keep their own license headers.

## License

The code written for this project is under the MIT License (`LICENSE`). The files copied from Scenic
and Webots in `vacuum/` keep their own licenses, as described above.

## Running

Requirements: macOS or Linux, Python 3.11, Webots R2025a, ffmpeg (videos only).

```bash
python3.11 -m venv venv
./venv/bin/pip install -r requirements.lock.txt pytest==9.2.0
./venv/bin/python -m pytest tests -q
```

Tracking baseline (Webots runs unattended, one scene per world load; finished runs are skipped):

```bash
DRONE_JOB_FILE=drone/jobs/tracking_baseline.json tools/run_webots.sh drone/worlds/city.wbt 3000 results/tracking/baseline/logs/baseline
./venv/bin/python -m analysis.score_tracking results/tracking/baseline
./venv/bin/python -m analysis.anim_tracking_3d baseline 15      # 3D animation of run 15
./venv/bin/python -m analysis.render_shot city_L30 17 11        # rendered replays (needs Blender 4.2+ and ffmpeg)
```

Vacuum replication (build the C controller once with `make` in
`vacuum/controllers/create_avoid_obstacles`, and set the Python path in
`vacuum/controllers/scenic_supervisor/runtime.ini` to your venv):

```bash
./venv/bin/python vacuum/run_sweep.py vacuum/sweep_config.json vacuum/logs
./venv/bin/python vacuum/analyze_traces.py results/vacuum
./venv/bin/python -m analysis.score_vacuum && ./venv/bin/python -m analysis.compare_paper
```
