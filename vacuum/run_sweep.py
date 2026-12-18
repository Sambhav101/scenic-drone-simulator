"""Run the vacuum sweep unattended, in resumable chunks, with timeouts.

Usage (from anywhere):
    venv/bin/python vacuum/run_sweep.py vacuum/sweep_config.json LOG_DIR [--render] [--mode fast]

One Webots launch per toy count ("chunk"). Episodes whose trace file exists are skipped by the
supervisor, so re-running this script resumes. A launch is stopped (only the PID started here,
plus its own child controllers) when it exceeds the launch timeout or when no new trace file
has appeared for the stall timeout; the event is appended to LOG_DIR/launches.jsonl.
"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def trace_name(duration: int, num_toys: int, iteration: int) -> str:
    """Same naming as the supervisor / stock example."""
    return f"vacuum_d{str(duration).zfill(2)}_t{str(num_toys).zfill(3)}_i{str(iteration).zfill(2)}.json"


def missing_traces(config: dict, out_dir: Path, num_toys: int) -> list:
    names = [
        trace_name(config["duration_min"], num_toys, i + 1) for i in range(config["iterations"])
    ]
    return [n for n in names if not (out_dir / n).is_file() and n not in config["skip"]]


def child_pids(pid: int) -> list:
    out = subprocess.run(["pgrep", "-P", str(pid)], capture_output=True, text=True).stdout
    return [int(x) for x in out.split()]


def stop_process(proc: subprocess.Popen) -> list:
    """SIGTERM (then SIGKILL) the Webots process started here and its own leftover children."""
    children = child_pids(proc.pid)
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    leftovers = []
    for child in children:
        try:
            os.kill(child, signal.SIGTERM)
            leftovers.append(child)
        except ProcessLookupError:
            pass
    return leftovers


def launch_chunk(settings: dict, chunk_config_path: Path, log_prefix: Path, out_dir: Path) -> dict:
    """Start Webots once and wait until it exits, stalls, or times out."""
    env = dict(os.environ)
    env["WEBOTS_HOME"] = settings["webots_home"]
    env["VIRTUAL_ENV"] = str(settings["project_dir"] / "venv")
    env["PATH"] = f"{settings['project_dir'] / 'venv' / 'bin'}:{env['PATH']}"
    env["VACUUM_SWEEP_CONFIG"] = str(chunk_config_path)
    command = [f"{settings['webots_home']}/Contents/MacOS/webots", "--batch", f"--mode={settings['mode']}"]
    command += settings["extra_flags"] + ["--stdout", "--stderr", str(settings["world"])]

    start = time.time()
    with open(f"{log_prefix}.stdout.log", "w") as out, open(f"{log_prefix}.stderr.log", "w") as err:
        proc = subprocess.Popen(command, stdout=out, stderr=err, env=env)
        Path(f"{log_prefix}.pid").write_text(f"{proc.pid}\n")
        count = len(list(out_dir.glob("vacuum_*.json")))
        last_progress = time.time()
        reason = "exited"
        while proc.poll() is None:
            time.sleep(1)
            new_count = len(list(out_dir.glob("vacuum_*.json")))
            if new_count != count:
                count, last_progress = new_count, time.time()
            if time.time() - start > settings["launch_timeout_s"]:
                reason = "launch_timeout"
                break
            if time.time() - last_progress > settings["stall_timeout_s"]:
                reason = "stall_timeout"
                break
        leftovers = [] if reason == "exited" else stop_process(proc)
    return {
        "pid": proc.pid,
        "reason": reason,
        "returncode": proc.returncode,
        "wall_s": round(time.time() - start, 1),
        "killed_children": leftovers,
        "log_prefix": str(log_prefix),
    }


def absolute_dirs(config: dict, project_dir: Path):
    """Relative output_dir / meta_dir in the config are taken relative to the project folder."""
    for key in ("output_dir", "meta_dir"):
        if key in config:
            config[key] = str(project_dir / config[key])    # an absolute value stays as it is


def run_sweep(settings: dict, config: dict, log_dir: Path):
    out_dir = Path(config["output_dir"]).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    launches_file = log_dir / "launches.jsonl"
    launch_no = len(list(log_dir.glob("launch_*.pid")))

    for num_toys in config["num_toys_list"]:
        failures = {}
        while True:
            missing = missing_traces(config, out_dir, num_toys)
            if not missing:
                break
            launch_no += 1
            chunk_config = dict(config, num_toys_list=[num_toys])
            chunk_path = log_dir / f"launch_{launch_no:03d}.config.json"
            chunk_path.write_text(json.dumps(chunk_config, indent=1))
            info = launch_chunk(settings, chunk_path, log_dir / f"launch_{launch_no:03d}", out_dir)
            still_missing = missing_traces(config, out_dir, num_toys)
            info.update(
                {
                    "launch": launch_no,
                    "num_toys": num_toys,
                    "missing_before": len(missing),
                    "missing_after": len(still_missing),
                    "pending_episode_when_stopped": still_missing[0] if still_missing else None,
                }
            )
            print(json.dumps(info), flush=True)
            if still_missing:
                # The supervisor always works on the first missing episode, so that is the
                # one that hung or failed.
                first = still_missing[0]
                failures[first] = failures.get(first, 0) + 1
                info["failures_of_pending_episode"] = failures[first]
                if failures[first] >= settings["max_failures_per_episode"]:
                    # DESIGN CHOICE: after repeated failures of the same episode, put it on
                    # the skip list (recorded in launches.jsonl) so one bad room cannot
                    # block the rest of the sweep. The scenario itself is never changed.
                    config["skip"].append(first)
                    info["skipped"] = first
            with launches_file.open("a") as f:
                f.write(json.dumps(info) + "\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("config")
    parser.add_argument("log_dir")
    parser.add_argument("--mode", default="fast")
    parser.add_argument("--render", action="store_true", help="leave rendering on (for the movie)")
    parser.add_argument("--launch-timeout", type=float, default=1800)
    parser.add_argument("--stall-timeout", type=float, default=240)
    parser.add_argument("--max-failures", type=int, default=2)
    parser.add_argument("--world", default="vacuum/worlds/create.wbt",
                        help="world file, relative to the project (create_video.wbt = wooden floor, for videos only)")
    args = parser.parse_args()

    project_dir = Path(__file__).resolve().parent.parent
    settings = {
        "project_dir": project_dir,
        "webots_home": os.environ.get("WEBOTS_HOME", "/Applications/Webots.app"),
        "world": project_dir / args.world,
        "mode": args.mode,
        # Same flags as tools/run_webots.sh; rendering stays on only for the movie run.
        "extra_flags": [] if args.render else ["--no-rendering", "--minimize"],
        "launch_timeout_s": args.launch_timeout,
        "stall_timeout_s": args.stall_timeout,
        "max_failures_per_episode": args.max_failures,
    }
    config = json.loads(Path(args.config).read_text())
    config.setdefault("skip", [])
    # DESIGN CHOICE: make paths absolute. Webots starts each controller in its own folder, so
    # a relative config path handed over in the environment would not be found there.
    absolute_dirs(config, project_dir)
    run_sweep(settings, config, Path(args.log_dir).resolve())


if __name__ == "__main__":
    main()
