"""Set splitting for the sound Follow->Reacquire switch analysis of reach/greybox_reach.py.

Why: one zonotope per switch is padded at the push clamp and at the tilt rate limiter whenever it
straddles them, the padding compounds, and only 4 of 53 baseline switches are proven. A small set
straddles those limits less often. So the start set is cut into cells, each cell is pushed through
the same sound steps (greybox_reach.zono_bound), and the smallest clearance bound over the cells is
taken. The cells cover the start set exactly (grid_cells), so that minimum is a sound bound for the
whole start set: nothing else about the analysis changes (same model, W, start box, routed setpoint
schedule, 7 switch-time branches).

Cells: k pieces along each of the SPLIT_COLUMNS generators of the start set (velocity x, y and model
error x, y), k^4 cells. k = 1, 2, ... K_MAX is tried in turn and the search stops at the first k
that proves the switch; within one k it stops at the first cell that fails.

Run:  python -m reach.split run BATCH [BEFORE_S] [K_MAX] [PROCESSES]
          writes results/reach/split_switches_BATCH.json (BEFORE_S = 2, the default: the report's start time),
          or split_switches_BATCH_before<BEFORE_S>.json for another start time (5 to 13 min with 6 processes)
      python -m reach.split table      (results/reach/split_table.txt, after the runs)
BATCH: a name of reach.lead.ALL_BATCHES, e.g. baseline or L30.
"""

import itertools
import json
import sys
import time
from multiprocessing import Pool

import numpy as np

from reach import greybox as gb
from reach import greybox_reach as gr
from reach import lead
from reach.zonotope import Zonotope

SPLIT_COLUMNS = (2, 3, 8, 9)            # generators of the start box cut: velocity x, y and model error x, y
K_MAX = 4                               # up to 4^4 = 256 cells
REPORT_BEFORE_S = gr.BEFORE_ROWS * gr.DT    # 2.0 s: the start time before the switch used everywhere else
BEFORE_S = (1.0, REPORT_BEFORE_S, 3.0)  # start times reported by table()
RESULTS = gb.RESULTS


def grid_cells(c, G, columns, k):
    """Cut the zonotope (c, G) into k pieces along each generator in `columns` (Zonotope.split, exact);
    yields (c, G) per cell. The cells cover the zonotope."""
    for index in itertools.product(range(k), repeat=len(columns)):
        cell = Zonotope(c, G)
        for column, j in zip(columns, index):
            cell = cell.split(column, k)[j]
        yield cell.c, cell.G


def split_bound(model, case, w, k, shifts=gr.SHIFTS, routed=True, stop_below=gr.CLEAR_MIN_M):
    """Sound clearance bound (m) of the switch with the start set cut into k^4 cells: the minimum over
    the cells. Stops at the first cell whose bound is below stop_below (the value is then only an
    upper estimate of the true minimum, still below stop_below)."""
    first = case.j_sw + min(shifts)
    schedules = gr.schedules(case, shifts, routed=routed)
    lb = np.inf
    for c, G in grid_cells(*gr.initial_set(case, w), SPLIT_COLUMNS, k):
        lb = min(lb, gr.zono_bound(model, case, c, G, schedules, first, stop_below))
        if lb < stop_below:
            break
    return lb


def prove(model, case, w, k_max=K_MAX, **options):
    """Raise k until the switch is proven or k_max is reached: ({k: bound}, proving k or None)."""
    by_k = {}
    for k in range(1, k_max + 1):
        bound = by_k[k] = float(split_bound(model, case, w, k, **options))
        if bound >= gr.CLEAR_MIN_M:
            return by_k, k
    return by_k, None


def before_rows(before_s):
    return int(round(before_s / gr.DT))


# ---------------------------------------------------------------- batch run (one process per switch)

_WORKER = {}


def _load_model():
    _WORKER["model"] = gb.load()


def _one(args):
    case, k_max = args
    model = _WORKER["model"]
    t0 = time.time()
    by_k, proven_k = prove(model, case, model.w_corr, k_max)
    return {"run": case.run, "t": case.walk_time, "real": case.real_min, "by_k": by_k, "proven_k": proven_k,
            "seconds": time.time() - t0}


def result_file(batch, before_s):
    tag = "" if before_s == REPORT_BEFORE_S else f"_before{before_s:g}"
    return RESULTS / f"split_switches_{batch}{tag}.json"


def run(batch, before_s=REPORT_BEFORE_S, k_max=K_MAX, processes=4):
    cases, skipped = lead.switch_cases(gb.load(), batch, before_rows(before_s))
    rows = []
    with Pool(processes, initializer=_load_model) as pool:
        for row in pool.imap_unordered(_one, [(case, k_max) for case in cases]):
            rows.append(row)
            print(batch, row["run"], round(row["t"], 1), round(row["real"], 2), row["by_k"], row["proven_k"], flush=True)
    rows.sort(key=lambda row: (row["run"], row["t"]))
    out = {"batch": batch, "before_s": before_s, "k_max": k_max, "split_columns": list(SPLIT_COLUMNS),
           "cases": rows, "skipped": [list(s) for s in skipped]}
    result_file(batch, before_s).write_text(json.dumps(out, indent=1))
    return out


# ---------------------------------------------------------------- table

def proven_counts(cases, k_max):
    """Switches proven with at most k^4 cells, for k = 1 .. k_max."""
    return [sum(c["proven_k"] is not None and c["proven_k"] <= k for c in cases) for k in range(1, k_max + 1)]


def contradicted(cases, stored=()):
    """Proven switches whose bound is above the real closest approach or above the closest stored
    sampled model trajectory of the unsplit analysis, where one is given (must be empty)."""
    wit = {(c["run"], round(c["t"], 2)): c["routed"]["wit"] for c in stored}
    bad = []
    for c in (c for c in cases if c["proven_k"] is not None):
        lb = c["by_k"][str(c["proven_k"])]
        if min(c["real"], wit.get((c["run"], round(c["t"], 2)), np.inf)) < lb - 1e-6:
            bad.append((c["run"], c["t"]))
    return bad


def table():
    lines = ["Sound switch analysis with the start set split into k^4 cells (k per split direction: velocity x, y and "
             "model error x, y). Proven = clearance bound >= 0.5 m on every step of every one of the 7 switch-time "
             "branches, for every cell. Counts are cumulative in k.", "",
             f"{'batch':<9}{'start':>7}{'switches':>10}" + "".join(f"{k ** 4:>6}" for k in range(1, K_MAX + 1))
             + "   real violations (proven safe)   contradicted"]
    for batch in ("baseline", "L30"):
        for before_s in BEFORE_S:
            f = result_file(batch, before_s)
            if not f.exists():
                continue
            out = json.loads(f.read_text())
            cases = out["cases"]
            violations = [c for c in cases if c["real"] < gr.CLEAR_MIN_M]
            wrongly = sum(c["proven_k"] is not None for c in violations)
            unsplit = RESULTS / f"lead_switches_{batch}.json"            # same switches only at the report's start time
            bad = contradicted(cases, json.loads(unsplit.read_text())["cases"] if before_s == REPORT_BEFORE_S else ())
            lines.append(f"{batch:<9}{before_s:>5.1f} s{len(cases):>10}"
                         + "".join(f"{n:>6}" for n in proven_counts(cases, out["k_max"]))
                         + f"{len(violations):>10} ({wrongly}){len(bad):>27}")
    lines += ["", "contradicted = proven switches whose bound exceeds the real closest approach (all start times) or the "
              "closest sampled model trajectory of the unsplit analysis (2.0 s only); must be 0.",
              "The 1-cell column at 2.0 s is the unsplit analysis of lead_switches_<batch>.json (routed, lb_w)."]
    text = "\n".join(lines)
    print(text)
    (RESULTS / "split_table.txt").write_text(text + "\n")


def main(argv):
    if argv and argv[0] == "run":
        t0 = time.time()
        batch = argv[1]
        before_s = float(argv[2]) if len(argv) > 2 else REPORT_BEFORE_S
        run(batch, before_s, *(int(a) for a in argv[3:5]))
        print(f"Runtime {time.time() - t0:.0f} s")
    elif argv and argv[0] == "table":
        table()
    else:
        raise SystemExit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
