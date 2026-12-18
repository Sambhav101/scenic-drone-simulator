"""The vacuum sweep driver turns relative folders in its config into project paths."""

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location("run_sweep", ROOT / "vacuum" / "run_sweep.py")
run_sweep = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run_sweep)


def test_relative_dirs_become_project_paths():
    config = {"output_dir": "results/vacuum/traces", "meta_dir": "/somewhere/else"}
    run_sweep.absolute_dirs(config, Path("/project"))
    assert config == {"output_dir": "/project/results/vacuum/traces", "meta_dir": "/somewhere/else"}


def test_committed_config_has_no_absolute_paths():
    text = (ROOT / "vacuum" / "sweep_config.json").read_text()
    assert '"/' not in text
