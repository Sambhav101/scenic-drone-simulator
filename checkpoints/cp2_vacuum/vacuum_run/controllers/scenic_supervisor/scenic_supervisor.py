from datetime import datetime
import json
from pathlib import Path
import random
import sys
import time

from controller import Supervisor
import numpy

import scenic
from scenic.simulators.webots import WebotsSimulator

# HELPER DATA STRUCTURES & FUNCTIONS


def getFilename(duration: int, numToys: int, iteration: int) -> str:
    return f"vacuum_d{str(duration).zfill(2)}_t{str(numToys).zfill(3)}_i{str(iteration).zfill(2)}.json"


# CONSTANTS

SEED = 44
# how many times perform simulations?
ITERATION = 1  # CP2 EDIT: was 25 (value used in CAV23 paper)
# how long to run simulation for (minutes)
DURATION = 5  # Value used in CAV23 paper is 5
# number of toys to simulate
NUM_TOYS_LIST = [0, 4]  # CP2 EDIT: was [0, 1, 2, 4, 8, 16]

# save logs to `logs`
output_dir = Path(__file__).resolve().parent.parent.parent / "logs"
output_dir.mkdir(parents=True, exist_ok=True)

supervisor = Supervisor()
print(f"CP2 python={sys.executable} scenic={scenic.__file__}")  # CP2 EDIT
path = supervisor.getCustomData()

for numToys in NUM_TOYS_LIST:
    print(f"Loading Scenic scenario {path}")
    params = {
        "numToys": numToys,  # how many toys to place
        "duration": DURATION,  # how long to run simulation for (minute)
    }
    scenario = scenic.scenarioFromFile(path, params=params)
    for i in range(ITERATION):
        simulator = WebotsSimulator(supervisor)

        iter_seed = SEED + i
        filename = getFilename(duration=DURATION, numToys=numToys, iteration=i + 1)
        if (output_dir / filename).is_file():
            # print(f"Skipping simulation for {numToys} toys, #{i + 1} iteration because the file already exists")
            continue
        print("Calculate", filename)

        ts = datetime.now().strftime("%m-%d-%Y-%H-%M-%S")

        random.seed(iter_seed)
        numpy.random.seed(iter_seed)

        cp2_t0 = time.time()  # CP2 EDIT: wall-clock timing
        scene, _ = scenario.generate(maxIterations=float("inf"))
        cp2_t1 = time.time()  # CP2 EDIT
        sim_results = simulator.simulate(scene, timestep=0.25, verbosity=2).result
        cp2_t2 = time.time()  # CP2 EDIT
        # CP2 EDIT: timing goes to a file because Webots dropped this controller's stdout
        # after "Starting simulation" (see PROBLEMS.md P6).
        with open(output_dir.parent / "cp2_timing.jsonl", "a") as cp2_f:
            cp2_f.write(json.dumps({
                "file": filename, "seed": iter_seed, "python": sys.executable,
                "generate_wall_s": cp2_t1 - cp2_t0, "simulate_wall_s": cp2_t2 - cp2_t1,
                "sim_time_end_s": supervisor.getTime(),
                "records": len(sim_results.records["VacuumPosition"]),
            }) + "\n")
        s = json.dumps({"params": params, "results": sim_results.records}, indent=4)
        with open(output_dir / filename, "x") as f:
            f.write(s)

        time.sleep(1)

        supervisor.worldReload()

supervisor.simulationQuit(0)
