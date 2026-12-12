"""Adversarial search for scenes the follow controller fails: cross-entropy method over the target's walk.

The target is the adversary. A scene is described by theta = (walk speed, walk style, number of buildings)
plus a random scene seed. Each round flies `per_round` scenes drawn from the current distribution, scores
them with the specification's robustness (analysis.score_tracking; negative = the spec is violated),
and refits the distribution to the worst `elite_fraction` of the scenes (smoothed). Round 0 draws
uniformly from the whole space, so its failure rate is the random-sampling baseline against which later
rounds are compared.

Pure logic (sampling, refit, job files) is tested in tests/test_adversary.py; flights run through
tools/run_webots.sh, one job per walk style because the style is a job-level walk setting.

Run:  python -m analysis.adversary run [--rounds 3] [--per-round 24] [--follow lead] [--out results/adversary/lead]
      python -m analysis.adversary show --out results/adversary/lead
"""

import argparse
import csv
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SPEED_RANGE = (0.8, 1.8)            # tracking_city.scenic: walkSpeed = Range(0.8, 1.8)
STYLES = ("mixed", "uturn", "zigzag", "curved")
BUILDINGS = tuple(range(4, 11))     # numBuildings 4..10 (the default scenes use 6)
FOLLOW_SETTINGS = {"baseline": {}, "lead": {"lead_s": 3.0}, "lead_adv": {"lead_s": 3.0, "advance_radius_m": 2.0}}


@dataclass
class Distribution:
    speed_mean: float = sum(SPEED_RANGE) / 2
    speed_std: float = (SPEED_RANGE[1] - SPEED_RANGE[0]) / math.sqrt(12)     # std of the uniform range
    style_p: tuple = (0.25,) * 4
    buildings_p: tuple = (1 / 7,) * 7
    uniform: bool = True            # round 0: speed uniform over the range, not normal


@dataclass
class Theta:
    speed: float
    style: str
    buildings: int
    seed: int


def sample(dist, n, rng, first_seed):
    """n scenes drawn from dist; scene seeds first_seed, first_seed + 1, ..."""
    out = []
    for i in range(n):
        if dist.uniform:
            speed = rng.uniform(*SPEED_RANGE)
        else:
            speed = float(np.clip(rng.normal(dist.speed_mean, dist.speed_std), *SPEED_RANGE))
        out.append(Theta(round(float(speed), 3), STYLES[rng.choice(len(STYLES), p=dist.style_p)],
                         int(BUILDINGS[rng.choice(len(BUILDINGS), p=dist.buildings_p)]), first_seed + i))
    return out


def refit(dist, elites, smoothing=0.3, floor=0.05):
    """Distribution fitted to the elite scenes, mixed with the old one (smoothing = weight of the new fit).

    Category probabilities keep at least `floor` of mass each (renormalised), so no style or building
    count is ever ruled out; the speed std keeps at least 0.05 m/s."""
    speeds = np.array([t.speed for t in elites])
    mean = smoothing * speeds.mean() + (1 - smoothing) * dist.speed_mean
    std = max(0.05, smoothing * (speeds.std() if len(speeds) > 1 else 0.0)
              + (1 - smoothing) * (dist.speed_std if not dist.uniform else 0.15))

    def mix(old, values, universe):
        new = np.array([sum(v == u for v in values) for u in universe], float)
        new = (new + floor) / (new + floor).sum()
        p = smoothing * new + (1 - smoothing) * np.asarray(old)
        return tuple((p / p.sum()).tolist())
    return Distribution(float(mean), float(std), mix(dist.style_p, [t.style for t in elites], STYLES),
                        mix(dist.buildings_p, [t.buildings for t in elites], BUILDINGS), uniform=False)


def jobs_for(thetas, follow, out_prefix):
    """{style: job dict}: one job per walk style present, one group (one scene) per theta."""
    jobs = {}
    for style in sorted({t.style for t in thetas}):
        groups = [{"num_runs": 1, "base_seed": t.seed,
                   "params": {"layout": "city", "numBuildings": t.buildings, "walkSpeed": t.speed,
                              "droneController": "follow_controller"}}
                  for t in thetas if t.style == style]
        jobs[style] = {"mode": "tracking", "scenario": "tracking_city.scenic", "groups": groups,
                       "out_dir": f"{out_prefix}_{style}", "walk": {"style": style}, "follow": dict(follow)}
    return jobs


def elites_of(thetas, robustness, fraction):
    """The worst ceil(fraction * n) scenes (lowest robustness)."""
    k = max(1, math.ceil(fraction * len(thetas)))
    return [thetas[i] for i in np.argsort(robustness)[:k]]


# ---------------------------------------------------------------- flights

def fly(job_path, out_dir):
    """Run one job in Webots and score it; returns the rows of its robustness.csv."""
    log = ROOT / out_dir / "logs"
    log.mkdir(parents=True, exist_ok=True)
    env = {"DRONE_JOB_FILE": str(job_path)}
    subprocess.run([str(ROOT / "tools/run_webots.sh"), "drone/worlds/city.wbt", "4000", str(log / "run")],
                   cwd=ROOT, env={**os.environ, **env}, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    with open(ROOT / out_dir / "score.txt", "w") as f:
        subprocess.run([sys.executable, "-m", "analysis.score_tracking", out_dir], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT)
    with open(ROOT / out_dir / "robustness.csv") as f:
        return list(csv.DictReader(f))


def fly_round(thetas, follow, out_prefix, workers=2):
    """Fly all thetas; returns {seed: (robustness, satisfied, failed_parts)}."""
    jobs = jobs_for(thetas, follow, out_prefix)
    paths = {}
    for style, job in jobs.items():
        path = ROOT / "drone" / "jobs" / f"adv_{Path(out_prefix).parent.name}_{Path(out_prefix).name}_{style}.json"
        path.write_text(json.dumps(job, indent=2))
        paths[style] = path
    with ThreadPoolExecutor(workers) as pool:
        results = list(pool.map(lambda s: fly(paths[s], jobs[s]["out_dir"]), jobs))
    out = {}
    for rows in results:
        for r in rows:
            out[int(r["seed"])] = (float(r["robustness"]), r["satisfied"] == "True", r["failed_parts"])
    return out


def run(args):
    out = ROOT / args.out
    out.mkdir(parents=True, exist_ok=True)
    state_file = out / "state.json"
    state = json.loads(state_file.read_text()) if state_file.exists() else {"rounds": []}
    dist = Distribution()
    for rnd in state["rounds"]:                               # replay finished rounds (resume)
        dist = refit(dist, [Theta(**t) for t in rnd["elites"]])
    for k in range(len(state["rounds"]), args.rounds):
        thetas = sample(dist, args.per_round, np.random.default_rng([args.seed, k]), args.seed_base + 1000 * k)
        res = fly_round(thetas, FOLLOW_SETTINGS[args.follow], f"{args.out}/r{k}", workers=args.workers)
        rob = [res[t.seed][0] for t in thetas]
        elites = elites_of(thetas, rob, args.elite_fraction)
        state["rounds"].append({"round": k, "dist": asdict(dist), "thetas": [asdict(t) for t in thetas],
                                "robustness": rob, "satisfied": [res[t.seed][1] for t in thetas],
                                "failed_parts": [res[t.seed][2] for t in thetas], "elites": [asdict(t) for t in elites]})
        state_file.write_text(json.dumps(state, indent=1))
        print(f"round {k}: {sum(not res[t.seed][1] for t in thetas)}/{len(thetas)} failing", flush=True)
        dist = refit(dist, elites)


def show(args):
    state = json.loads((ROOT / args.out / "state.json").read_text())
    for rnd in state["rounds"]:
        n = len(rnd["thetas"])
        fails = [t for t, ok in zip(rnd["thetas"], rnd["satisfied"]) if not ok]
        speeds = [t["speed"] for t in rnd["thetas"]]
        styles = {s: sum(t["style"] == s for t in rnd["thetas"]) for s in STYLES}
        print(f"round {rnd['round']}: {len(fails)}/{n} failing, wall hits {sum('safety' in p for p in rnd['failed_parts'])}, "
              f"mean speed {np.mean(speeds):.2f}, styles {styles}, min robustness {min(rnd['robustness']):.2f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["run", "show"])
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--per-round", type=int, default=24)
    ap.add_argument("--follow", choices=list(FOLLOW_SETTINGS), default="lead")
    ap.add_argument("--out", default="results/adversary/lead")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--elite-fraction", type=float, default=0.33)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--seed-base", type=int, default=20000)
    a = ap.parse_args()
    run(a) if a.cmd == "run" else show(a)
