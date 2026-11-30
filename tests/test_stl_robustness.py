"""Hand-checkable tests for stl_robustness.py.

Every trace is written out in full and the expected answer is worked in a
comment, like a homework problem. Run from the project root:

    ./venv/bin/python -m pytest tests/test_stl_robustness.py -v
"""

import pytest

from stl_robustness import (
    always,
    conjunction,
    drone_robustness,
    eventually,
    eventually_within,
    is_satisfied,
    predicate_gt,
    predicate_lt,
    tracking_robustness,
    vacuum_robustness,
)


# ---------- the building blocks on tiny signals ----------


def test_always_is_the_smallest_value():
    # signal = [3, -1, 2]  ->  worst moment = min = -1
    assert always([3, -1, 2]) == -1


def test_eventually_is_the_largest_value():
    # signal = [3, -1, 2]  ->  best moment = max = 3
    assert eventually([3, -1, 2]) == 3


def test_conjunction_is_the_smaller_part():
    # min(2, -3) = -3 : the failing part decides
    assert conjunction(2, -3) == -3
    assert conjunction(-3, 2) == -3


def test_predicates_measure_distance_to_the_threshold():
    # values = [1, 4], threshold 3
    #   "values > 3":  [1 - 3, 4 - 3] = [-2,  1]
    #   "values < 3":  [3 - 1, 3 - 4] = [ 2, -1]
    assert list(predicate_gt([1, 4], 3)) == [-2, 1]
    assert list(predicate_lt([1, 4], 3)) == [2, -1]


def test_time_bound_keeps_only_samples_inside_the_interval():
    # t      = [0, 1, 2, 3]
    # signal = [5, 1, 4, 9]
    # inside [1, 2] (both ends included) the samples are [1, 4]:
    #   always = min = 1,  eventually = max = 4
    # (without the bound the answers would be 1 and 9)
    times = [0, 1, 2, 3]
    signal = [5, 1, 4, 9]
    assert always(signal, times, interval=(1, 2)) == 1
    assert eventually(signal, times, interval=(1, 2)) == 4
    assert eventually(signal) == 9


def test_interval_with_no_samples_is_an_error():
    # samples at t = 0, 1, 2 ; the interval [10, 20] contains none of them
    with pytest.raises(ValueError, match="no samples inside the interval"):
        always([1, 2, 3], times=[0, 1, 2], interval=(10, 20))
    with pytest.raises(ValueError, match="no samples inside the interval"):
        eventually([1, 2, 3], times=[0, 1, 2], interval=(10, 20))


def test_bad_inputs_are_errors():
    with pytest.raises(ValueError, match="empty"):
        always([])
    with pytest.raises(ValueError, match="times must be given"):
        always([1, 2, 3], interval=(0, 1))
    with pytest.raises(ValueError, match="times has 2 samples"):
        eventually([1, 2, 3], times=[0, 1])
    with pytest.raises(ValueError, match="NaN"):
        always([1, float("nan"), 3])


def test_zero_robustness_counts_as_not_satisfied():
    # DESIGN CHOICE: satisfied means strictly positive
    assert is_satisfied(1 / 15)
    assert not is_satisfied(0)
    assert not is_satisfied(-1 / 30)


# ---------- vacuum: F[0,300](coverage > 1/3) ----------


def test_vacuum_reaches_coverage_in_time():
    # t        = [0,  100,  200,  300]
    # coverage = [0, 1/10,  1/4,  2/5]
    # coverage - 1/3 = [-1/3, -7/30, -1/12, 1/15]
    # max over t in [0, 300] = 2/5 - 1/3 = 6/15 - 5/15 = 1/15  -> pass
    times = [0, 100, 200, 300]
    coverage = [0, 1 / 10, 1 / 4, 2 / 5]
    robustness = vacuum_robustness(times, coverage)
    assert robustness == pytest.approx(1 / 15)
    assert is_satisfied(robustness)


def test_vacuum_crossing_one_third_after_300_seconds_fails():
    # t        = [0,  100,  200,  300,  400]
    # coverage = [0, 1/10,  1/5, 3/10,  2/5]
    # Only t <= 300 counts, so the 2/5 at t = 400 is ignored.
    # max over t in [0, 300] = 3/10 - 1/3 = 9/30 - 10/30 = -1/30  -> fail
    # (without the time bound it would be 2/5 - 1/3 = +1/15: the bound matters)
    times = [0, 100, 200, 300, 400]
    coverage = [0, 1 / 10, 1 / 5, 3 / 10, 2 / 5]
    robustness = vacuum_robustness(times, coverage)
    assert robustness == pytest.approx(-1 / 30)
    assert not is_satisfied(robustness)
    assert eventually(predicate_gt(coverage, 1 / 3)) == pytest.approx(1 / 15)


def test_vacuum_at_exactly_one_third_is_not_a_pass():
    # coverage tops out at exactly 1/3: robustness = 1/3 - 1/3 = 0.
    # The rule is "coverage > 1/3" (strict), so 0 is NOT satisfied.
    robustness = vacuum_robustness([0, 150, 300], [0, 1 / 5, 1 / 3])
    assert robustness == 0
    assert not is_satisfied(robustness)


# ---------- drone: G(dist_to_buildings >= 1/2) and F(at_goal) ----------


def test_drone_safe_delivery():
    # t                 = [0,  1,  2,   3]
    # dist_to_buildings = [3,  2,  1,   2]   closest = 1
    # dist_to_goal      = [10, 6,  3, 1/2]   closest = 1/2
    # safety = 1 - 1/2   = 1/2
    # reach  = 1 - 1/2   = 1/2
    # robustness = min(1/2, 1/2) = 1/2  -> pass
    result = drone_robustness(
        times=[0, 1, 2, 3],
        dist_to_buildings=[3, 2, 1, 2],
        dist_to_goal=[10, 6, 3, 1 / 2],
    )
    assert result["safety"] == pytest.approx(1 / 2)
    assert result["reach"] == pytest.approx(1 / 2)
    assert result["robustness"] == pytest.approx(1 / 2)
    assert result["satisfied"]


def test_drone_arrives_but_passes_too_close_to_a_wall():
    # t                 = [0,    1,  2,   3]
    # dist_to_buildings = [3, 3/10,  2,   2]   closest = 3/10 (0.3 m)
    # dist_to_goal      = [10,   6,  3, 1/2]   closest = 1/2
    # safety = 3/10 - 1/2 = 3/10 - 5/10 = -1/5
    # reach  = 1 - 1/2    = 1/2
    # robustness = min(-1/5, 1/2) = -1/5  -> fail, safety part dominates
    result = drone_robustness(
        times=[0, 1, 2, 3],
        dist_to_buildings=[3, 3 / 10, 2, 2],
        dist_to_goal=[10, 6, 3, 1 / 2],
    )
    assert result["safety"] == pytest.approx(-1 / 5)
    assert result["reach"] == pytest.approx(1 / 2)
    assert result["robustness"] == pytest.approx(-1 / 5)
    assert not result["satisfied"]


def test_drone_safe_but_never_reaches_the_goal():
    # t                 = [0,  1,  2,  3]
    # dist_to_buildings = [3,  2,  2,  3]   closest = 2
    # dist_to_goal      = [10, 7,  4,  5]   closest = 4
    # safety = 2 - 1/2 = 3/2
    # reach  = 1 - 4   = -3
    # robustness = min(3/2, -3) = -3  -> fail, reach part dominates
    result = drone_robustness(
        times=[0, 1, 2, 3],
        dist_to_buildings=[3, 2, 2, 3],
        dist_to_goal=[10, 7, 4, 5],
    )
    assert result["safety"] == pytest.approx(3 / 2)
    assert result["reach"] == pytest.approx(-3)
    assert result["robustness"] == pytest.approx(-3)
    assert not result["satisfied"]


def test_drone_fails_both_parts():
    # t                 = [0,    1,  2]
    # dist_to_buildings = [3, 3/10,  1]   closest = 3/10
    # dist_to_goal      = [10,   7,  4]   closest = 4
    # safety = 3/10 - 1/2 = -1/5
    # reach  = 1 - 4      = -3
    # robustness = min(-1/5, -3) = -3  -> fail; both parts are negative
    result = drone_robustness(
        times=[0, 1, 2],
        dist_to_buildings=[3, 3 / 10, 1],
        dist_to_goal=[10, 7, 4],
    )
    assert result["safety"] == pytest.approx(-1 / 5)
    assert result["reach"] == pytest.approx(-3)
    assert result["robustness"] == pytest.approx(-3)
    assert not result["satisfied"]


def test_drone_at_exactly_half_a_metre_is_reported_as_failed():
    # Mixed boundary case (DESIGN CHOICE): closest approach is exactly 1/2 m.
    # safety = 1/2 - 1/2 = 0 ; reach = 1 - 1/2 = 1/2 ; robustness = 0.
    # G(dist >= 1/2) is technically true here, but satisfied = robustness > 0
    # reports it as failed (conservative).
    result = drone_robustness(
        times=[0, 1, 2],
        dist_to_buildings=[2, 1 / 2, 2],
        dist_to_goal=[5, 3, 1 / 2],
    )
    assert result["safety"] == 0
    assert result["robustness"] == 0
    assert not result["satisfied"]


# ---------- person-following rule ----------


def test_eventually_within_looks_forward_and_stops_at_the_end():
    # samples 1 s apart, window 2 s: at t=0 look at t=0..2 -> max(1, -3, 5) = 5;
    # at t=3 only t=3..4 exist -> max(-2, 0) = 0; at t=4 -> 0.
    result = eventually_within([1, -3, 5, -2, 0], [0, 1, 2, 3, 4], 2)
    assert list(result) == [5, 5, 5, 0, 0]


def test_tracking_hidden_for_four_seconds_passes():
    # 1 s samples; hidden (s = -1) from t=2 to t=5, visible (s = 2) otherwise.
    # Worst window starts at t=2: [2, 7] contains t=6 with s = 2, so seen = 2.
    times = list(range(10))
    s = [2, 2, -1, -1, -1, -1, 2, 2, 2, 2]
    result = tracking_robustness(times, [3] * 10, [6] * 10, s)
    assert result["seen"] == 2
    assert result["safety"] == pytest.approx(2.5)     # 3 - 1/2
    assert result["near"] == 9                          # 15 - 6
    assert result["robustness"] == 2 and result["satisfied"]


def test_tracking_hidden_for_six_seconds_fails():
    # Hidden t=2..7 (six samples). The window from t=2 covers t=2..7: all -1, so seen = -1.
    times = list(range(10))
    s = [2, 2, -1, -1, -1, -1, -1, -1, 2, 2]
    result = tracking_robustness(times, [3] * 10, [6] * 10, s)
    assert result["seen"] == -1
    assert not result["satisfied"]


def test_tracking_too_far_or_too_close_fails():
    # A 1 s visibility window, so this 3-sample trace has complete windows to judge.
    times = [0, 1, 2]
    far = tracking_robustness(times, [3, 3, 3], [6, 16, 6], [1, 1, 1], max_hidden_s=1)
    assert far["near"] == -1 and not far["satisfied"]
    close = tracking_robustness(times, [3, 0.2, 3], [6, 6, 6], [1, 1, 1], max_hidden_s=1)
    assert close["safety"] == pytest.approx(-0.3) and not close["satisfied"]


def test_tracking_hidden_at_the_very_end_is_not_judged():
    # 1 s samples over 0..9 s; hidden only for the last 2 s (t = 8, 9). Windows are judged
    # only from t = 0 to t = 4 (they must end by t = 9); each sees s = 1 somewhere, so seen = 1.
    times = list(range(10))
    s = [1] * 8 + [-1, -1]
    assert tracking_robustness(times, [3] * 10, [6] * 10, s)["seen"] == 1


def test_tracking_run_shorter_than_the_window_is_an_error():
    with pytest.raises(ValueError):
        tracking_robustness([0, 1, 2], [3] * 3, [6] * 3, [1] * 3)
