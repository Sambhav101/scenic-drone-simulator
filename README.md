# Falsification and Hybrid Reachability with Scenic

CSE 510 (Hybrid Systems) course project: finding the situations in which an autonomous
system breaks its safety rules, by sampling scenes with the
[Scenic](https://github.com/BerkeleyLearnVerify/Scenic) scenario language, simulating them in
Webots, and scoring every run with signal temporal logic (STL) robustness.

<p align="center">
  <img src="docs/media/tracking_3d_run_015.gif" width="560"
       alt="3D animation of baseline run 15: the drone follows a walking person, loses sight at a corner and hits a wall">
</p>

*Baseline run 15, drawn from the logs. The drone (purple) follows the person (green). The text shows
the controller's mode, the hidden-time clock c and the three rule signals. The sight line turns dashed
orange when a building blocks it. After the person turns a corner the drone switches to Reacquire, its
target jumps sideways, and it slides into the wall: the building and the drone turn red, the video
slows to real time, and an X marks the closest point (0.15 m; Webots reports contact).*

## The project

1. **Replication.** The robot-vacuum falsification study of Vin et al. (*3D environment modeling for
   falsification and beyond with Scenic 3.0*, CAV 2023), re-run with Scenic 3.1.1 and Webots R2025a.
2. **Extension: a drone that follows a walking person between buildings.** A DJI Mavic 2 Pro must
   - stay at least 0.5 m from buildings,
   - stay within 15 m of the person, and
   - never lose sight of them for more than 5 s:

   φ = G(d_o ≥ 0.5) ∧ G(d_h ≤ 15) ∧ G(s ≤ 0 → F[0,5] (s > 0)).

   Visibility is a real-valued signal *s*: each building casts a "shadow" (the region from which
   it hides the person), and *s* is the distance from the drone to the nearest shadow, negative
   inside one. The controller is a **hybrid automaton**: modes Follow (6 m behind the person) and
   Reacquire (fly to the last-seen point), switched by the guards s ≤ 0 / s > 0, with a clock
   counting the time the person has been hidden.

### What we build on, and what is ours

| Built on (others' work) | Ours |
|---|---|
| Scenic 3 and its Webots interface; the Vin et al. vacuum scenario | The replication runs, scoring and statistical comparison with the paper |
| Webots R2025a, its Mavic 2 Pro model and stock stabilisation, its Pedestrian model | City and narrow-road scenarios, walk generator, follow controller (planner + position hold) |
| STL robustness (Maler & Nickovic; Fainekos & Pappas; Donzé & Maler) | Visibility as a signed distance to building shadows, so occlusion is an STL signal |
| Falsification tools S-TaLiRo and VerifAI (ideas) | Unattended Webots pipeline: Scenic scene → flight → logs → robustness |
| Zonotope reachability (Girard) (planned) | The hybrid automaton of the follow controller and its reachability plan |
| AeroBench `anim3d` style (S. Bak) | 3D log animation with mode, clock and rule signals |

## Results so far (midterm, `progress_update/progress_update.pdf`)

**Vacuum replication (150 runs).** Mean robustness falls from 0.112 with no toys to 0.028 with 16,
and 44% of runs fail with 16 toys, as in the paper; our overall decline is smaller (0.084 against
0.115).

**Drone baseline (40 scenes, one Scenic program with two layouts).** 30 random cities
(seeds 3000–3029) and 10 narrow roads between two parallel buildings (seeds 5000–5009).
26 of 40 runs satisfy φ.

| Part of φ | Runs violating it | Worst run |
|---|---|---|
| Safety (d_o ≥ 0.5 m) | 6 (5 hit the wall) | 0.15 m from a wall |
| Near (d_h ≤ 15 m) | 9 | 44.2 m away |
| Seen (hidden ≤ 5 s) | 10 | hidden 39.0 s |

- **Failures happen at mode switches.** Every safety violation came 0.3–3.6 s after a switch from
  Follow to Reacquire, when the target jumped 5.7–6.1 m and the drone, still carrying its speed,
  drifted into the wall. The planned path was clear; the vehicle did not follow it.
- **The turn at the switch decides it.** The narrow-road scenes never fail: there the new target is
  almost straight ahead (median turn 15°, at most 33°), while 32% of the random-city switches need
  more than 90° (median 84° in the runs that broke the safety rule).
- **Waiting at the last sighting** loses the person for good (run 9: hidden 39 s).
- Flying the first 30 scenes again reproduced every robustness value exactly.

<p align="center">
  <img src="results/figures/tracking_runs.png" width="820" alt="Three baseline runs from above">
</p>

More videos: Webots footage from a distant camera, `results/tracking/videos/tracking_run_{015,027,009}.mp4`;
3D animations, `results/media/tracking_3d_baseline_contacts_run_{015,027,009}.mp4` and
`results/media/tracking_3d_baseline_run_031.mp4` (a narrow road).

## Planned for the final report (due 2026-12-15)

1. **Hybrid reachability** for one building corner, then whole walks: fit a linear model with a
   disturbance set from flights, propagate zonotopes per mode with the hidden-time clock, split sets
   at shadow edges, and check the result against the runs that hit a wall.
2. **Improved controller** aimed at the measured causes: limit the turn and target jump at a mode
   switch, predict where the person went, close the distance faster. Re-fly the 40 scenes plus 40 new
   ones.
3. **Guided search vs random sampling** (flights to the first failure), steering toward sharp turns at
   a switch.

## Layout

| Path | What it holds |
|---|---|
| `vacuum/` | Vacuum scenarios, Webots world and controllers, sweep runner (`run_sweep.py`) |
| `tracking_city.scenic` | The tracking scenario (layouts `city` and `road`) |
| `city_drone.scenic` | The earlier delivery scenario (same city generator) |
| `drone/` | Batch runner, flight core, follow planner, walk generator, visibility margin, loggers, video, Webots worlds, controllers, job files (`drone/jobs/`) |
| `stl_robustness.py` | STL robustness for the vacuum, delivery and tracking rules |
| `analysis/` | Scoring, statistics, figures, 3D animations |
| `tests/` | Unit tests (116) |
| `tools/` | Unattended Webots runner, frames-to-video |
| `checkpoints/` | Evidence that each piece works in Webots |
| `results/` | Score tables, figures, summaries, videos (raw per-step traces are not committed) |
| `progress_update/` | Midterm report (LaTeX source, figures, PDF) |
| `DESIGN.md`, `DECISIONS.md`, `PROBLEMS.md` | Design, decisions taken, problems met |
| `SETUP.md`, `PROGRESS.md`, `HISTORY.md` | Install steps; current state; dated log |

## Running

Requirements: macOS or Linux, Python 3.11, Webots R2025a, ffmpeg (videos only).

```bash
python3.11 -m venv venv
./venv/bin/pip install -r requirements.lock.txt pytest==9.2.0
./venv/bin/python -m pytest tests -q
```

The tracking baseline (Webots runs unattended, one scene per world load; finished runs are skipped):

```bash
DRONE_JOB_FILE=drone/jobs/tracking_baseline.json tools/run_webots.sh drone/worlds/city.wbt 3000 results/tracking/baseline/logs/baseline
./venv/bin/python -m analysis.score_tracking results/tracking/baseline
./venv/bin/python -m analysis.anim_tracking_3d baseline 15      # 3D animation of run 15
```

The vacuum sweep and the delivery batches are described in `SETUP.md` and `results/summary.md`.
