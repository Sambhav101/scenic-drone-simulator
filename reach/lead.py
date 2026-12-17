"""Pursuit lead (lead_s): reachability of the Follow-phase lag and of the Follow->Reacquire switches.

A) Follow lag, property G(d_h <= 15 m) over a window inside a Follow stretch. Grey-box model of
   reach/greybox.py (fitted on the baseline runs only; same plant, same W). Inputs are the REAL
   logged setpoint schedule (waypoint) and the REAL target path (a known time function, not a
   modelled agent). Per window (FOLLOW_EVERY_S apart inside each Follow stretch, FOLLOW_LEN_S long,
   rows before the first wall contact, at follow height):
     * model:  nominal grey-box path (e = 0) from the real state -> predicted d_h vs logged d_h;
     * sound:  zonotope from the real state +- HALF0 with e in the W box (greybox_reach.step_set);
               d_h upper bound per 8 ms step = max over the position-set vertices of |p - target|
               + dt max|v| (drone straight move) + |target step| (target moves at most that far
               between samples, linear interpolation assumed): sound for the model in continuous
               time, given W and the target path;
     * tube:   nominal d_h + empirical tube radius (max x 1.2 of the grey-box prediction error on
               the 40 baseline runs; not a proof).
   Also the steady lag: the model's standing error behind the setpoint at speed v is
   (kd + c/G_f)/kp x v (PD position hold + drag), measured against the logs.
B) Switch analysis: greybox_reach.analyse / analyse_tube on every Follow->Reacquire switch of a
   run batch (switches found from the logged mode, which reproduces the 60 rows of the baseline's
   switches.csv).

Run:  python -m reach.lead follow BATCH      (writes results/reach/lead_follow_BATCH.json)
      python -m reach.lead switches BATCH    (writes results/reach/lead_switches_BATCH.json)
      python -m reach.lead table             (results/reach/lead_table.txt, lead_follow.png)
      python -m reach.lead predcheck [BATCH ...]   (model validity per batch; results/reach/lead_predcheck.json)
      python -m reach.lead families          (results/reach/lead_family_table.txt, after the above for every fam_ batch)
BATCH in baseline, L30, baseline_new, L30_new, or fam_{uturn,zigzag,curved,low,narrow}_{base,L30}.
"""

import csv
import json
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from reach import greybox as gb
from reach import greybox_reach as gr
from reach import model_fit as mf
from reach import switches as sw
from reach.zonotope import Zonotope

ROOT = Path(__file__).resolve().parent.parent
TRACKING = ROOT / "results" / "tracking"
BATCHES = {
    "baseline": TRACKING / "baseline" / "runs",
    "L30": TRACKING / "L30" / "runs",
    "baseline_new": ROOT.parent / "scenic-run-v1" / "results" / "tracking" / "baseline_new" / "runs",
    "L30_new": TRACKING / "L30_new" / "runs",
}
# Scene families (analysis/family_table.py): baseline and lead 3.0, 30 scenes each (narrow roads pooled).
FAMILIES = {"uturn": "U-turn walks", "zigzag": "zigzag walks", "curved": "curved walks",
            "low": "low buildings", "narrow": "narrow roads"}
FAMILY_BATCHES = {f"fam_{f}_{c}": TRACKING / f"fam_{f}_{c}" / "runs" for f in FAMILIES for c in ("base", "L30")}
ALL_BATCHES = {**BATCHES, **FAMILY_BATCHES}
DT = gb.DT
FOLLOW_LEN_S, FOLLOW_EVERY_S = 8.0, 10.0
DH_MAX_M = 15.0
RESULTS = gb.RESULTS


@contextmanager
def runs_dir(path):
    """Point model_fit (and so greybox's loaders) at another run batch."""
    old = mf.RUNS_DIR
    mf.RUNS_DIR = Path(path)
    try:
        yield
    finally:
        mf.RUNS_DIR = old


def run_ids():
    """Run numbers of the batch model_fit currently points at (inside runs_dir)."""
    return range(sum(1 for p in mf.RUNS_DIR.glob("run_*") if p.is_dir()))


# ---------------------------------------------------------------- pure functions

def stretch_starts(ok, every, length):
    """Window starts inside each maximal True stretch of ok: a, a + every, ... with start + length
    rows (inclusive end row start + length) still inside the stretch."""
    ok = np.asarray(ok, dtype=bool)
    edges = np.diff(np.concatenate([[0], ok.astype(int), [0]]))
    out = []
    for a, b in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        out.extend(range(a, b - length, every))
    return np.array(out, dtype=int)


def dh_upper(c, G, target):
    """Largest |p - target| over the 2D zonotope (c, G) of positions (attained at a vertex)."""
    V = Zonotope(c, G).vertices_2d()
    return float(np.linalg.norm(V - target, axis=1).max())


def proven_horizon_s(ub, limit=DH_MAX_M, dt=DT):
    """Time (s) from the window start for which the bound stays <= limit (whole window if always)."""
    bad = np.flatnonzero(np.asarray(ub) > limit)
    return float((bad[0] if len(bad) else len(ub) - 1) * dt)


def steady_lag_s(kp, kd, drag, gain):
    """Seconds of setpoint travel the PD hold lags at constant speed: kp e = kd v + tau,
    with tilt tau = drag v / gain needed to hold v against drag -> e / v = (kd + drag/gain) / kp."""
    return (kd + drag / gain) / kp


# ---------------------------------------------------------------- A: Follow-phase lag

def load_dh(run):
    with open(mf.run_dir(run) / "trace.csv") as f:
        return np.array([float(x["dist_horizontal_to_person"] or "nan") for x in csv.DictReader(f)])


def follow_mask(r):
    ok = gb.usable_rows(r) & (r["mode"] == "follow")
    return ok & ~np.isnan(r["u"]).any(axis=1) & ~np.isnan(r["target"]).any(axis=1)


def window_reach(model, R, x0, U, target, w):
    """Sound d_h upper bound per row (n+1,) for the model from x0 +- HALF0 with e in the box w,
    setpoints U (n, 2), target path (n+1, 2); also the position zonotopes (c, G) per row."""
    c, G = np.concatenate([x0, np.zeros(2)]), np.diag(np.concatenate([gr.HALF0, w]))
    out, sets = [], []
    for k in range(len(U) + 1):
        if k:
            c, G = gr.step_set(model, R, c, G, U[k - 1])
        vmax = np.abs(c[2:4]) + np.abs(G[2:4]).sum(axis=1)
        tgt = np.linalg.norm(target[min(k + 1, len(target) - 1)] - target[k])
        out.append(dh_upper(c[:2], G[:2], target[k]) + DT * float(np.linalg.norm(vmax)) + tgt)
        sets.append((c[:2].copy(), G[:2].copy()))
    return np.array(out), sets


def follow_tube(model, n):
    """Empirical tube radius (n+1,) on the 40 baseline runs (max x 1.2, greybox_reach.tube_fit)."""
    with runs_dir(BATCHES["baseline"]):
        loaded, taus = gb.load_all()
        return gr.tube_fit(model, loaded, taus, n)[0]


def follow_batch(model, batch, tube, n):
    every = int(round(FOLLOW_EVERY_S / DT))
    out = []
    with runs_dir(ALL_BATCHES[batch]):
        for run in run_ids():
            r = mf.load_run(run)
            tau = gb.replay(r)
            dh = load_dh(run)[:len(r["p"])]
            R = gb.rot(gb.start_yaw(run))
            for k in stretch_starts(follow_mask(r), every, n):
                if k < 1 or k + n + 2 >= len(r["p"]):
                    continue
                x0 = gb.state_from_log(r, tau, model, k)
                U, T = r["u"][k:k + n], r["target"][k:k + n + 1]
                P = model.simulate(x0, U, R)[:, 0]
                d_model = np.linalg.norm(P - T, axis=1)
                d_real = dh[k:k + n + 1]
                ub, sets = window_reach(model, R, x0, U, T, model.w_corr)
                ub0, _ = window_reach(model, R, x0, U, T, np.zeros(2))
                inside = np.mean([sw.point_in(Zonotope(c, G).vertices_2d(), r["p"][k + i], tol=1e-7)
                                  for i, (c, G) in enumerate(sets)])
                # steady lag: distance drone -> setpoint vs drone speed (real and model), this window
                v_real = np.linalg.norm(gb.velocities(r["p"][k:k + n + 2])[:n + 1], axis=1)
                out.append({
                    "run": run, "k": int(k), "t": float(r["walk"][k]),
                    "real_max": float(np.nanmax(d_real)), "real_mean": float(np.nanmean(d_real)),
                    "model_max": float(d_model.max()), "model_mean": float(d_model.mean()),
                    "err_mean": float(np.nanmean(np.abs(d_model - d_real))),
                    "err_max": float(np.nanmax(np.abs(d_model - d_real))),
                    "zono_max": float(ub.max()), "zono0_max": float(ub0.max()),
                    "zono_h": proven_horizon_s(ub), "tube_max": float((d_model + tube).max()),
                    "inside": float(inside),
                    "speed_mean": float(v_real.mean()),
                    "lag_real": float(np.linalg.norm(r["u"][k:k + n] - r["p"][k:k + n], axis=1).mean()),
                    "lag_model": float(np.linalg.norm(r["u"][k:k + n] - P[:n], axis=1).mean()),
                    "trace": [d_real[::25].tolist(), d_model[::25].tolist(), ub[::25].tolist()],
                })
            print(batch, run, len(out), flush=True)
    return out


# ---------------------------------------------------------------- B: switches

def switch_cases(model, batch, before_rows=gr.BEFORE_ROWS):
    cases, skipped = [], []
    with runs_dir(ALL_BATCHES[batch]):
        for run in run_ids():
            r = mf.load_run(run)
            tau = gb.replay(r)
            for k in mf.switch_indices(r["mode"]):
                c, why = gr.load_case(r, tau, model, k, float(r["walk"][k]), before_rows)
                (cases.append(c) if c is not None else skipped.append((run, float(r["walk"][k]), why)))
    return cases, skipped


def switch_batch(model, batch):
    cases, skipped = switch_cases(model, batch)
    with runs_dir(BATCHES["baseline"]):
        loaded, taus = gb.load_all()
        tube, _, _ = gr.tube_fit(model, loaded, taus, gr.AFTER_ROWS - min(gr.SHIFTS))
    out = []
    for c in cases:
        row = {"run": c.run, "t": c.walk_time, "real": c.real_min}
        for kind in ("goal", "routed"):
            routed = kind == "routed"
            rw = gr.analyse(model, c, model.w_corr, routed=routed)
            r0 = gr.analyse(model, c, np.zeros(2), n_samples=8, routed=routed)
            row[kind] = {"lb_w": rw.lb, "wit": rw.wit, "lb_0": r0.lb,
                         "tube": gr.analyse_tube(model, c, tube, routed=routed)}
        print(batch, c.run, round(c.walk_time, 1), row["real"], row["routed"], flush=True)
        out.append(row)
    return {"cases": out, "skipped": [list(s) for s in skipped], "n_switches": len(cases) + len(skipped)}


def prediction_check(model, batch, tube, horizons=gb.HORIZONS_S):
    """Grey-box (baseline fit) closed-loop prediction error on this batch: max and q95 per horizon,
    and the fraction of 8 s starts whose position error leaves the Follow tube (baseline max x 1.2)."""
    n = len(tube) - 1
    with runs_dir(ALL_BATCHES[batch]):                  # run_yaw reads scene.json: stay inside
        loaded, taus = gb.load_all(run_ids())
        e = np.vstack([gb.prediction_errors(model, loaded[r], taus[r], horizons) for r in loaded])
        e8 = np.vstack([gb.prediction_errors(model, loaded[r], taus[r], rows=range(n + 1)) for r in loaded])
    return {"n": len(e), "max": e.max(axis=0).tolist(), "q95": np.quantile(e, 0.95, axis=0).tolist(),
            "n8": len(e8), "out_tube8": float(np.mean(np.any(e8 > tube, axis=1)))}


# ---------------------------------------------------------------- table + figure

def summarise_follow(ws):
    a = lambda key: np.array([w[key] for w in ws])  # noqa: E731
    return {
        "n": len(ws), "runs": len({w["run"] for w in ws}),
        "real_viol": int(np.sum(a("real_max") > DH_MAX_M)),
        "real_mean": float(a("real_mean").mean()), "model_mean": float(a("model_mean").mean()),
        "err_mean": float(a("err_mean").mean()), "err_q95": float(np.quantile(a("err_max"), 0.95)),
        "err_max": float(a("err_max").max()),
        "zono_proven": float(np.mean(a("zono_max") <= DH_MAX_M)),
        "zono0_proven": float(np.mean(a("zono0_max") <= DH_MAX_M)),
        "zono_h": float(np.median(a("zono_h"))),
        "tube_ok": float(np.mean(a("tube_max") <= DH_MAX_M)),
        "slack_zono": float(np.median(a("zono_max") - a("real_max"))),
        "slack_tube": float(np.median(a("tube_max") - a("real_max"))),
        "inside": float(a("inside").min()) if ws else np.nan,
        "lag_fit": np.polyfit(a("speed_mean"), a("lag_real"), 1).tolist() if len(ws) > 2 else [np.nan, np.nan],
    }


def table():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    model = gb.load()
    L = []
    say = L.append
    say("Pursuit lead (lead_s = 3.0) vs baseline: grey-box reachability (model fitted on the 40 baseline runs; "
        f"W = |e| <= {np.round(model.w_corr, 4).tolist()} m/s^2, empirical).")
    say(f"Model steady lag (kd + c/G_f)/kp = ({gb.KD} + {model.c:.3f}/{model.G[0, 0]:.3f})/{gb.KP} = "
        f"{steady_lag_s(gb.KP, gb.KD, model.c, model.G[0, 0]):.2f} s of setpoint travel "
        f"(kd/kp alone = {gb.KD / gb.KP:.2f} s).")
    preds = json.loads((RESULTS / "lead_predcheck.json").read_text()) if (RESULTS / "lead_predcheck.json").exists() else {}
    if preds:
        say("Closed-loop prediction error per batch (from the real state, logged setpoints, e = 0), "
            "at 1 / 2 / 3 / 4.3 s:")
        for b, p in preds.items():
            say(f"  {b:<13} {p['n']:>5} starts: max {' / '.join(f'{x:.2f}' for x in p['max'])} m, "
                f"q95 {' / '.join(f'{x:.2f}' for x in p['q95'])} m; 8 s starts leaving the Follow tube: "
                f"{100 * p['out_tube8']:.2f}% of {p['n8']}")
    say("")
    say(f"A) Follow windows: {FOLLOW_LEN_S:g} s every {FOLLOW_EVERY_S:g} s inside Follow stretches; target path = "
        "logged (known time function); property G(d_h <= 15 m).")
    say(f"{'batch':<13} {'win':>4} {'real>15':>7} {'real d_h':>8} {'model d_h':>9} {'|err| mean/q95/max':>18} | "
        f"{'G(d_h<=15) proven: zono W':>25} {'zono e=0':>8} {'tube':>8} {'tube miss':>9} | {'W horizon':>9} | "
        f"{'in W set':>8} | lag/v real")
    follow = {}
    for b in BATCHES:
        f = RESULTS / f"lead_follow_{b}.json"
        if not f.exists():
            continue
        ws = json.loads(f.read_text())
        follow[b] = ws
        s = summarise_follow(ws)
        n = s["n"]
        miss = sum(w["real_max"] > DH_MAX_M and w["tube_max"] <= DH_MAX_M for w in ws)
        frac = lambda x: f"{round(x * n)}/{n}"  # noqa: E731
        say(f"{b:<13} {n:>4} {s['real_viol']:>7} {s['real_mean']:>8.2f} {s['model_mean']:>9.2f} "
            f"{s['err_mean']:>6.2f}/{s['err_q95']:.2f}/{s['err_max']:.2f} | {frac(s['zono_proven']):>25} "
            f"{frac(s['zono0_proven']):>8} {frac(s['tube_ok']):>8} {miss:>9} | {s['zono_h']:>7.1f} s | "
            f"{100 * s['inside']:>7.0f}% | {s['lag_fit'][0]:.2f} s x v + {s['lag_fit'][1]:.2f} m")
    say("  real / model d_h: mean of window means. |err| = |model d_h - logged d_h|: mean of window means, q95 and "
        "max of window maxima. tube miss = real max > 15 but tube bound <= 15. W horizon = median time the sound "
        "W bound stays <= 15 m. in W set = min over windows of the fraction of rows with the real position inside "
        "the W zonotope. lag/v = least-squares line of window-mean |setpoint - drone| vs window-mean drone speed.")
    say("")
    say("B) Follow->Reacquire switches (greybox_reach.analyse, same settings as greybox_table.txt). Flagged = bound "
        "< 0.5 m. TP/FP vs real closest approach < 0.5 m.")
    say(f"{'batch':<13} {'sw':>3} {'ana':>3} {'viol':>4} {'min real':>8} | {'sched':<6} {'zono W':>12} "
        f"{'zono e=0':>12} {'wit<0.5':>12} {'tube':>12}")
    for b in BATCHES:
        f = RESULTS / f"lead_switches_{b}.json"
        if not f.exists():
            continue
        d = json.loads(f.read_text())
        cs = d["cases"]
        real = np.array([c["real"] for c in cs])
        viol = real < gr.CLEAR_MIN_M
        for kind in ("goal", "routed"):
            cells = []
            for key in ("lb_w", "lb_0", "wit", "tube"):
                fl = np.array([c[kind][key] < gr.CLEAR_MIN_M for c in cs])
                cells.append(f"{fl.sum()}:{(fl & viol).sum()}TP/{(fl & ~viol).sum()}FP")
            head = (f"{b:<13} {d['n_switches']:>3} {len(cs):>3} {viol.sum():>4} {real.min():>8.2f}"
                    if kind == "goal" else " " * 36)
            say(f"{head} | {kind:<6} " + " ".join(f"{x:>12}" for x in cells))
    say("  baseline row reproduces the baseline results in reach/README.md if the code is unchanged (53 cases, 7 violations).")
    (RESULTS / "lead_table.txt").write_text("\n".join(L) + "\n")
    print("\n".join(L))

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.4))
    colors = {"baseline": "#c0504d", "L30": "#1f6fb2", "baseline_new": "#e8a09e", "L30_new": "#8fb8de"}
    ax = axes[0]
    for b, ws in follow.items():
        ax.scatter([w["real_mean"] for w in ws], [w["model_mean"] for w in ws], s=10, c=colors[b], label=b, alpha=0.8)
    ax.plot([0, 16], [0, 16], color="0.5", lw=0.8)
    ax.set_xlabel("logged d_h, window mean (m)")
    ax.set_ylabel("grey-box predicted d_h, window mean (m)")
    ax.set_title("Model explains the lag: baseline ~9 m, lead ~6 m", fontsize=9)
    ax.legend(fontsize=7)
    ax = axes[1]
    kinds = [("real_max", "real\n(logged d_h)"), ("tube_max", "empirical tube\n(not a proof)"),
             ("zono0_max", "zonotope e = 0\n(sound, model)"), ("zono_max", "zonotope W\n(sound, model)")]
    width = 0.8 / len(follow)
    for i, (b, ws) in enumerate(follow.items()):
        fr = [100 * np.mean([w[key] <= DH_MAX_M for w in ws]) for key, _ in kinds]
        ax.bar(np.arange(len(kinds)) + (i - (len(follow) - 1) / 2) * width, fr, width, color=colors[b],
               label=f"{b} ({len(ws)} windows)")
    ax.set_xticks(range(len(kinds)), [name for _, name in kinds], fontsize=7)
    ax.set_ylabel(f"% of {FOLLOW_LEN_S:g} s Follow windows with G(d_h <= 15 m)")
    ax.set_ylim(0, 105)
    ax.set_title("Satisfied (real) / shown (tube) / proven for the model (zonotopes)", fontsize=9)
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(RESULTS / "lead_follow.png", dpi=150)


def families():
    """results/reach/lead_family_table.txt: per scene family, baseline vs lead 3.0 (needs `follow` and
    `switches` run for every fam_* batch, and `predcheck` for the model-validity columns)."""
    preds = json.loads((RESULTS / "lead_predcheck.json").read_text())
    L = []
    say = L.append
    say("Reachability on the scene families: baseline vs lead 3.0 (grey-box model fitted on the 40 baseline "
        "runs of the first scene set, not refitted).")
    say(f"{'family':<15}{'ctrl':<9}{'runs':>4} | {'win':>4} {'real>15':>7} {'d_h real':>8} {'|err| mean/max':>14} "
        f"{'predict 4.3 s max':>17} | {'proven W':>9} {'tube':>7} {'tube miss':>9} | {'sw ana':>6} {'viol':>4} "
        f"{'min real':>8} | {'routed: zono W':>14} {'tube':>10}")
    for fam, label in FAMILIES.items():
        for ctrl, name in (("base", "baseline"), ("L30", "lead 3.0")):
            b = f"fam_{fam}_{ctrl}"
            ws = json.loads((RESULTS / f"lead_follow_{b}.json").read_text())
            sd = json.loads((RESULTS / f"lead_switches_{b}.json").read_text())
            s, cs = summarise_follow(ws), sd["cases"]
            real = np.array([c["real"] for c in cs])
            viol = real < gr.CLEAR_MIN_M
            fl = lambda key: np.array([c["routed"][key] < gr.CLEAR_MIN_M for c in cs])  # noqa: E731
            miss = sum(w["real_max"] > DH_MAX_M and w["tube_max"] <= DH_MAX_M for w in ws)
            n = s["n"]
            say(f"{label if ctrl == 'base' else '':<15}{name:<9}{s['runs']:>4} | {n:>4} {s['real_viol']:>7} "
                f"{s['real_mean']:>8.2f} {s['err_mean']:>6.2f}/{s['err_max']:.2f} {preds[b]['max'][-1]:>17.2f} | "
                f"{round(s['zono_proven'] * n):>4}/{n:<4} {round(s['tube_ok'] * n):>3}/{n:<3} {miss:>9} | "
                f"{len(cs):>6} {viol.sum():>4} {real.min():>8.2f} | "
                f"{fl('lb_w').sum():>2}:{(fl('lb_w') & viol).sum()}TP/{(fl('lb_w') & ~viol).sum()}FP "
                f"{fl('tube').sum():>2}:{(fl('tube') & viol).sum()}TP/{(fl('tube') & ~viol).sum()}FP")
    say("  win = 8 s Follow windows; real>15 = windows whose logged d_h exceeds 15 m; proven W = windows where the sound "
        "zonotope bound stays <= 15 m; tube miss = real d_h > 15 m but the empirical tube bound <= 15 m. "
        "sw ana / viol = analysed Follow->Reacquire switches / real closest approach < 0.5 m; TP/FP = flagged "
        "(bound < 0.5 m) switches that were / were not real violations. predict 4.3 s max = largest closed-loop "
        "prediction error at 4.3 s (m).")
    (RESULTS / "lead_family_table.txt").write_text("\n".join(L) + "\n")
    print("\n".join(L))


def main(argv):
    t0 = time.time()
    cmd = argv[0] if argv else "table"
    if cmd == "table":
        return table()
    model = gb.load()
    if cmd == "predcheck":
        tube = follow_tube(model, int(round(FOLLOW_LEN_S / DT)))
        f = RESULTS / "lead_predcheck.json"
        out = json.loads(f.read_text()) if f.exists() else {}
        out.update({b: prediction_check(model, b, tube) for b in (argv[1:] or BATCHES)})
        f.write_text(json.dumps(out, indent=1))
    elif cmd == "follow":
        n = int(round(FOLLOW_LEN_S / DT))
        out = follow_batch(model, argv[1], follow_tube(model, n), n)
        (RESULTS / f"lead_follow_{argv[1]}.json").write_text(json.dumps(out))
    elif cmd == "families":
        return families()
    elif cmd == "switches":
        out = switch_batch(model, argv[1])
        (RESULTS / f"lead_switches_{argv[1]}.json").write_text(json.dumps(out, indent=0))
    else:
        raise SystemExit(__doc__)
    print(f"Runtime {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main(sys.argv[1:])
