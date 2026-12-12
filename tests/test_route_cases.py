from analysis.route_cases import hidden_spans, node_index, waypoint_changes

NODES = [(0.0, 0.0), (10.0, 5.0)]


def test_waypoint_is_a_corner_point_only_when_it_sits_on_one():
    assert node_index((10.02, 5.0), NODES) == 1
    assert node_index((5.0, 2.5), NODES) is None          # the goal, or any other point
    assert node_index((1.0, 1.0), []) is None


def test_hidden_spans_cover_each_stretch_without_sight():
    times = [0, 1, 2, 3, 4, 5, 6]
    seen = [True, False, False, True, True, False, False]
    assert hidden_spans(times, seen) == [(1, 3), (5, 6)]
    assert hidden_spans(times, [True] * 7) == []


def test_waypoint_changes_are_the_times_the_corner_point_changes():
    times = [0, 1, 2, 3, 4]
    assert waypoint_changes(times, [16, 16, 19, None, None]) == [2, 3]
    assert waypoint_changes(times, [16] * 5) == []
