"""Scenic supervisor for the vacuum clutter sweep (edited copy of the Scenic 3.1.1 example).

Same episode logic as the stock example controller (same seeds, same Scenic calls, same
trace JSON layout). What was added is listed in vacuum/EDITS.md: settings come from a JSON
config file instead of constants, each episode also writes a "meta" JSON (wall-clock, the
simulated time after every step, a fingerprint of the sampled room), and an optional movie.
"""

from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import random
import sys
import time

from controller import Supervisor
import numpy

import scenic
from scenic.simulators.webots import WebotsSimulator


def get_filename(duration: int, num_toys: int, iteration: int) -> str:
    """Trace file name, identical to the stock example's getFilename()."""
    return f"vacuum_d{str(duration).zfill(2)}_t{str(num_toys).zfill(3)}_i{str(iteration).zfill(2)}.json"


def load_config(vacuum_dir: Path) -> dict:
    """Read the sweep settings; defaults are the stock example's constants (CAV23 values)."""
    config = {
        "seed": 44,
        "iterations": 25,
        "duration_min": 5,
        "num_toys_list": [0, 1, 2, 4, 8, 16],
        "timestep_s": 0.25,
        "output_dir": "logs",
        "meta_dir": "logs_meta",
        "skip": [],
        "movie": None,
        "sleep_before_reload_s": 1,
        # test knobs for the repeatability investigation (PROBLEMS.md); 0 = stock behaviour
        "sleep_before_setup_s": 0,
        "basic_steps_before_setup": 0,
    }
    # DESIGN CHOICE: the config path comes from an environment variable (inherited from the
    # shell that starts Webots) so the sweep, the repeatability tests and the movie run can
    # use different settings without editing this file between launches.
    config_path = os.environ.get("VACUUM_SWEEP_CONFIG", str(vacuum_dir / "sweep_config.json"))
    if Path(config_path).is_file():
        config.update(json.loads(Path(config_path).read_text()))
    elif "VACUUM_SWEEP_CONFIG" in os.environ:
        # DESIGN CHOICE: a config that was asked for but cannot be found is an error, not a
        # reason to fall back to defaults silently (that sent 11 episodes to the wrong folder).
        raise FileNotFoundError(f"VACUUM_SWEEP_CONFIG={config_path} not found (cwd={os.getcwd()})")
    config["config_path"] = config_path
    return config


def resolve_dir(vacuum_dir: Path, name: str) -> Path:
    """Relative directory names are taken relative to the vacuum/ folder."""
    path = Path(name)
    if not path.is_absolute():
        path = vacuum_dir / path
    path.mkdir(parents=True, exist_ok=True)
    return path


def wrap_step_to_log_time(supervisor, sim_times: list):
    """Make supervisor.step() also append the simulated time reached after the step."""
    original_step = supervisor.step

    def step_and_log(*args, **kwargs):
        result = original_step(*args, **kwargs)
        if result == -1:
            # DESIGN CHOICE: -1 means Webots is ending this controller (reload/quit). Stop
            # here so a cut-short episode can never be written out as if it were complete.
            sys.exit(0)
        sim_times.append(supervisor.getTime())
        return result

    # DESIGN CHOICE: wrap the bound method on this one instance instead of editing Scenic,
    # so the installed Scenic stays stock and the real step length is measured, not assumed.
    supervisor.step = step_and_log


def scene_fingerprint(scene) -> dict:
    """Positions/orientations of every sampled object, plus a hash, to compare rooms across runs."""
    objects = []
    for obj in scene.objects:
        objects.append(
            {
                "class": type(obj).__name__,
                "position": [float(v) for v in obj.position],
                "yaw_pitch_roll": [float(obj.yaw), float(obj.pitch), float(obj.roll)],
                "size": [float(obj.width), float(obj.length), float(obj.height)],
                "shape": type(obj.shape).__name__,
                "customData": getattr(obj, "customData", None),
            }
        )
    digest = hashlib.sha256(json.dumps(objects, sort_keys=True).encode()).hexdigest()
    return {"sha256": digest, "objects": objects}


def write_atomically(path: Path, text: str):
    """Write to a temporary name, then rename."""
    # DESIGN CHOICE: an existing trace file means "episode done, skip it". If Webots is
    # killed by a timeout while writing, a half-written file must not count as done.
    tmp = path.with_suffix(path.suffix + ".part")
    tmp.write_text(text)
    os.replace(tmp, path)


def start_movie(supervisor, movie: dict):
    supervisor.movieStartRecording(
        movie["file"],
        movie.get("width", 800),
        movie.get("height", 600),
        movie.get("codec", 0),
        movie.get("quality", 90),
        movie.get("acceleration", 15),
        movie.get("caption", False),
    )


def stop_movie(supervisor, movie: dict, meta: dict):
    supervisor.movieStopRecording()
    t0 = time.time()
    # DESIGN CHOICE: movie encoding finishes in the background; keep stepping (which lets
    # Webots process events) until it reports ready/failed, with a wall-clock limit.
    while not supervisor.movieIsReady() and time.time() - t0 < movie.get("wait_s", 180):
        supervisor.step(int(supervisor.getBasicTimeStep()))
    meta["movie_ready"] = bool(supervisor.movieIsReady())
    meta["movie_failed"] = bool(supervisor.movieFailed())
    meta["movie_wait_wall_s"] = time.time() - t0


def wait_for_termination(supervisor, limit_wall_s: float):
    """After worldReload(): step until Webots ends this controller (step returns -1)."""
    # DESIGN CHOICE: the stock controller simply carries on into the next episode and gets
    # killed by the reload part-way; stepping here until told to stop does the same thing
    # without starting work that will be thrown away.
    t0 = time.time()
    while time.time() - t0 < limit_wall_s:
        if supervisor.step(int(supervisor.getBasicTimeStep())) == -1:
            return


def run_episode(supervisor, scenario, config: dict, num_toys: int, iteration: int, paths: dict):
    """Generate one room, simulate it, write the trace and the meta file."""
    filename = get_filename(config["duration_min"], num_toys, iteration)
    iter_seed = config["seed"] + iteration - 1
    params = {"numToys": num_toys, "duration": config["duration_min"]}
    print("Calculate", filename)

    sim_times = []
    meta = {
        "file": filename,
        "num_toys": num_toys,
        "iteration": iteration,
        "seed": iter_seed,
        "python": sys.executable,
        "started": datetime.now().isoformat(timespec="seconds"),
        "sim_time_before_s": supervisor.getTime(),
        "basic_time_step_ms": supervisor.getBasicTimeStep(),
        "requested_timestep_s": config["timestep_s"],
    }

    simulator = WebotsSimulator(supervisor)
    random.seed(iter_seed)
    numpy.random.seed(iter_seed)

    t0 = time.time()
    scene, generate_iterations = scenario.generate(maxIterations=float("inf"))
    t1 = time.time()
    meta["scene"] = scene_fingerprint(scene)
    if config["movie"]:
        start_movie(supervisor, config["movie"])
    time.sleep(config["sleep_before_setup_s"])
    for _ in range(config["basic_steps_before_setup"]):
        supervisor.step(int(supervisor.getBasicTimeStep()))
    wrap_step_to_log_time(supervisor, sim_times)
    sim_results = simulator.simulate(
        scene, timestep=config["timestep_s"], verbosity=2
    ).result
    t2 = time.time()

    records = sim_results.records
    meta.update(
        {
            "generate_iterations": generate_iterations,
            "generate_wall_s": t1 - t0,
            "simulate_wall_s": t2 - t1,
            "sim_time_end_s": supervisor.getTime(),
            "records": len(records["VacuumPosition"]),
            "termination": str(sim_results.terminationReason),
            # simulated time after each supervisor.step() call made during simulate()
            "sim_time_after_each_step_s": sim_times,
        }
    )
    if config["movie"]:
        stop_movie(supervisor, config["movie"], meta)

    write_atomically(paths["meta"] / (filename[:-5] + ".meta.json"), json.dumps(meta))
    # Same content and layout as the stock example's log file.
    s = json.dumps({"params": params, "results": records}, indent=4)
    write_atomically(paths["out"] / filename, s)


def main():
    vacuum_dir = Path(__file__).resolve().parent.parent.parent
    config = load_config(vacuum_dir)
    paths = {
        "out": resolve_dir(vacuum_dir, config["output_dir"]),
        "meta": resolve_dir(vacuum_dir, config["meta_dir"]),
    }

    supervisor = Supervisor()
    path = supervisor.getCustomData()

    # NOTE (same as stock): worldReload() restarts this controller, so each process runs at
    # most one episode: the first one whose trace file does not exist yet.
    for num_toys in config["num_toys_list"]:
        pending = [
            i + 1
            for i in range(config["iterations"])
            if not (paths["out"] / get_filename(config["duration_min"], num_toys, i + 1)).is_file()
            and get_filename(config["duration_min"], num_toys, i + 1) not in config["skip"]
        ]
        if not pending:
            continue
        print(f"Loading Scenic scenario {path}")
        params = {"numToys": num_toys, "duration": config["duration_min"]}
        scenario = scenic.scenarioFromFile(path, params=params)
        for iteration in pending:
            run_episode(supervisor, scenario, config, num_toys, iteration, paths)
            time.sleep(config["sleep_before_reload_s"])
            supervisor.worldReload()
            wait_for_termination(supervisor, 30)
            return

    supervisor.simulationQuit(0)


main()
