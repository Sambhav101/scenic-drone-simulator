"""STL robustness for the project properties (plain Python + numpy).

Robustness is one number that says HOW WELL a trace satisfies a formula:
positive = satisfied with that much room to spare, negative = violated by
that much.

    predicate  x > c      ->  x - c            (how far above the threshold)
    always     G phi      ->  min over time    (the worst moment)
    eventually F phi      ->  max over time    (the best moment)
    and        phi ^ psi  ->  min of the two   (the weaker part)

DESIGN CHOICE: discrete-time semantics. Min and max are taken over the
recorded samples only, so a violation that happens BETWEEN two samples is
missed. The answer is only as good as the sampling rate of the trace.

DESIGN CHOICE: the boundary case robustness == 0 is reported as NOT
satisfied (satisfied means robustness > 0). See is_satisfied().
"""

import collections

import numpy as np


def predicate_gt(values, threshold):
    """Signal for "values > threshold": how far each value is above the threshold.

    Positive where the value is above the threshold, negative where it is below.
    """
    return np.asarray(values, dtype=float) - threshold


def predicate_lt(values, threshold):
    """Signal for "values < threshold": how far each value is below the threshold.

    Positive where the value is below the threshold, negative where it is above.
    """
    return threshold - np.asarray(values, dtype=float)


def select_interval(signal, times=None, interval=None):
    """Keep only the samples whose time t satisfies t0 <= t <= t1.

    With interval=None the whole signal is kept. Raises ValueError if the
    signal is empty, contains NaN, does not match times, or if no sample
    falls inside the interval.
    """
    signal = np.asarray(signal, dtype=float)
    if signal.size == 0:
        raise ValueError("signal is empty: robustness needs at least one sample")
    if np.isnan(signal).any():
        raise ValueError("signal contains NaN: fix the trace before scoring it")
    if times is not None and len(times) != len(signal):
        raise ValueError(
            f"times has {len(times)} samples but signal has {len(signal)}"
        )
    if interval is None:
        return signal
    if times is None:
        raise ValueError("an interval was given, so times must be given too")
    times = np.asarray(times, dtype=float)
    t0, t1 = interval
    inside = (times >= t0) & (times <= t1)
    if not inside.any():
        raise ValueError(
            f"no samples inside the interval [{t0}, {t1}]: "
            f"the trace covers t = {times.min()} to {times.max()}"
        )
    return signal[inside]


def always(signal, times=None, interval=None):
    """Always (G) = the worst moment: the smallest value of the signal over time.

    With interval=(t0, t1) only the samples with t0 <= t <= t1 are looked at.
    """
    return float(np.min(select_interval(signal, times, interval)))


def eventually(signal, times=None, interval=None):
    """Eventually (F) = the best moment: the largest value of the signal over time.

    With interval=(t0, t1) only the samples with t0 <= t <= t1 are looked at.
    """
    return float(np.max(select_interval(signal, times, interval)))


def conjunction(a, b):
    """And = the weaker part: the smaller of the two robustness values.

    Both parts must hold, so the formula is only as good as its worst part.
    """
    return min(a, b)


def is_satisfied(robustness):
    """A trace counts as satisfied only when its robustness is strictly positive.

    DESIGN CHOICE: robustness == 0 counts as NOT satisfied. This is exact for
    strict rules like F(coverage > 1/3). It is conservative for non-strict
    rules like G(dist >= 1/2 m), which are technically still true at exactly 0
    (see drone_robustness for that mixed case).
    """
    return robustness > 0


def vacuum_robustness(times, coverage, threshold=1 / 3, horizon=300):
    """F[0,300](coverage > 1/3): the best coverage reached in the first 300 s, minus 1/3.

    robustness = max over t in [0, horizon] of (coverage(t) - threshold).
    Positive means the vacuum covered more than 1/3 of the room in time;
    use is_satisfied(robustness) for the pass/fail answer.
    """
    above_threshold = predicate_gt(coverage, threshold)
    return eventually(above_threshold, times, interval=(0, horizon))


def drone_robustness(
    times,
    dist_to_buildings,
    dist_to_goal,
    safe_margin=1 / 2,
    # DESIGN CHOICE: arrival radius 1 m. "At goal" means within 1 m of the goal.
    arrival_radius=1,
):
    """G(dist_to_buildings >= 1/2) and F(at_goal): the weaker of "stayed safe" and "arrived".

    safety     = min over time of (dist_to_buildings - safe_margin)
                 = the closest the drone ever got to a building, minus 1/2 m.
    reach      = max over time of (arrival_radius - dist_to_goal)
                 = 1 m minus the closest the drone ever got to the goal.
    robustness = min(safety, reach).

    Returns a dict with safety, reach, robustness and satisfied, so failure
    analysis can tell which part failed. times is only used to check that
    the two signals have one sample per time step (both parts are unbounded).

    DESIGN CHOICE (mixed boundary case): the safety rule uses >=, so a flight
    whose closest approach is EXACTLY 1/2 m (safety == 0) does satisfy the
    formula, but satisfied = robustness > 0 reports it as failed. We accept
    this: it is conservative, and an exact 0 almost never occurs with floats.
    """
    safety_signal = predicate_gt(dist_to_buildings, safe_margin)
    reach_signal = predicate_lt(dist_to_goal, arrival_radius)
    safety = always(safety_signal, times)
    reach = eventually(reach_signal, times)
    robustness = conjunction(safety, reach)
    return {
        "safety": safety,
        "reach": reach,
        "robustness": robustness,
        "satisfied": is_satisfied(robustness),
    }


def eventually_within(signal, times, window):
    """F[0,window] at every sample: for each t, the largest value of the signal in [t, t + window].

    Samples past the end of the trace do not exist, so a window that runs past the
    end only looks at the samples up to the end (the stricter choice).
    Returns an array with one value per sample.
    """
    values = select_interval(signal, times)
    times = np.asarray(times, dtype=float)
    result = np.empty(len(values))
    window_indices = collections.deque()   # later samples on the left; values decrease left to right
    for i in range(len(values) - 1, -1, -1):
        while window_indices and values[window_indices[-1]] <= values[i]:
            window_indices.pop()
        window_indices.append(i)
        while times[window_indices[0]] > times[i] + window:
            window_indices.popleft()
        result[i] = values[window_indices[0]]
    return result


# The person-following rule's limits (report Section 4); other code reads them from here.
TRACKING_SAFE_MARGIN_M = 1 / 2
TRACKING_MAX_DISTANCE_M = 15
TRACKING_MAX_HIDDEN_S = 5


def tracking_robustness(
    times,
    dist_to_buildings,
    dist_to_person,
    visibility_margin,
    safe_margin=TRACKING_SAFE_MARGIN_M,
    max_distance=TRACKING_MAX_DISTANCE_M,
    max_hidden_s=TRACKING_MAX_HIDDEN_S,
):
    """G(d_o >= 1/2) and G(d_h <= 15) and G(s <= 0 -> F[0,5] (s > 0)): the person-following rule.

    safety = min over t of (d_o - 1/2)       stayed clear of buildings
    near   = min over t of (15 - d_h)        stayed within 15 m (horizontally)
    seen   = min over t in [0, T - 5] of max over [t, t+5] of s
             The implication "s <= 0 -> F[0,5] s > 0" equals "s > 0 or F[0,5] s > 0",
             whose robustness is max(s(t), max over [t, t+5] of s) = max over [t, t+5] of s.
             So seen is the best visibility reached in the worst 5-second window.
             DESIGN CHOICE: only windows that end inside the run (t <= T - 5) are judged.
             A window cut off by the end of the run cannot show whether the person was
             seen again within 5 s; judging it would fail every run whose walk happens
             to end with the person briefly out of sight (3 of the first 3 trial runs
             would have been affected).
    robustness = min of the three, in metres.

    Returns a dict with the three parts, the robustness and satisfied.
    """
    times = np.asarray(times, dtype=float)
    safety = always(predicate_gt(dist_to_buildings, safe_margin), times)
    near = always(predicate_lt(dist_to_person, max_distance), times)
    complete = times <= times[-1] - max_hidden_s
    if not complete.any():
        raise ValueError(f"run shorter than {max_hidden_s} s: the visibility rule cannot be judged")
    seen = always(eventually_within(visibility_margin, times, max_hidden_s)[complete])
    robustness = min(safety, near, seen)
    return {
        "safety": safety,
        "near": near,
        "seen": seen,
        "robustness": robustness,
        "satisfied": is_satisfied(robustness),
    }
