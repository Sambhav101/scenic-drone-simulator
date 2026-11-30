"""Shared machinery for Webots batch jobs: one scene per world load, resumable.

Each time the supervisor starts it runs the first numbered folder without a
summary.json, then reloads the world (which restarts the controllers for the
next run). When every run is done it quits Webots. Used by flight_batch.py
(deliveries) and tracking_batch.py (person following).
"""

import scenic
from scenic.simulators.webots import WebotsSimulator

from drone.scene_io import sample_scene


class CallbackSlot:
    """A stand-in function handed to Scenic before the real per-step object exists.

    The scenario has to be compiled (with its stepCallback parameter) before a
    scene is sampled, and the Webots nodes exist only once the simulation has
    started. So Scenic gets this slot; the supervisor then gives it a "factory"
    (a function that builds the real per-step object, e.g. a FlightRecorder),
    and the slot builds that object on the first simulation step.
    """

    def __init__(self):
        self.factory = None
        self.stepper = None

    def __call__(self, simulation):
        if self.stepper is None:
            if self.factory is None:
                return False
            self.stepper = self.factory()
        return self.stepper.step(simulation)


def numbered_folder(out_root, kind, index):
    """<out_root>/<kind>s/<kind>_NNN, e.g. flights/flight_007."""
    return out_root / f"{kind}s" / f"{kind}_{index:03d}"


def sample_job_scene(job, project_root, index, slot):
    """Compile the job's scenario with the step slot and sample scene number `index`.

    seed = base_seed + index, so every run can be reproduced on its own.
    Returns (scene, seed, scene_params, iterations, sampling_seconds); scene_params
    are the job's parameters without the slot, ready for scene.json.
    """
    seed = job["base_seed"] + index
    scene_params = dict(job.get("params", {}))
    scenario = scenic.scenarioFromFile(str(project_root / job["scenario"]),
                                       params={**scene_params, "stepCallback": slot})
    scene, iterations, sampling_seconds = sample_scene(scenario, seed, job.get("max_iterations", 20000))
    return scene, seed, scene_params, iterations, sampling_seconds


def simulate(supervisor, scene):
    """Run the scene until the step callback ends it. One Scenic step = one Webots physics step."""
    WebotsSimulator(supervisor).simulate(scene, timestep=supervisor.getBasicTimeStep() / 1000, verbosity=0)


def run_next(supervisor, out_root, kind, indices, run_one, after_each=lambda: None):
    """Run the first unfinished index and reload the world; quit Webots when none is left."""
    for index in indices:
        if (numbered_folder(out_root, kind, index) / "summary.json").is_file():
            continue
        run_one(index)
        after_each()
        supervisor.worldReload()    # fresh world (and fresh controllers) for the next run
        return
    after_each()
    supervisor.simulationQuit(0)
