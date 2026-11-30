"""drone/looks.py: the picture-only obstacle boxes."""

from drone.looks import edge_bars, obstacle_colour, obstacle_look


def test_twelve_edges_on_the_box_outline():
    size = [10.0, 12.0, 30.0]
    bars = edge_bars(size)
    assert len(bars) == 12
    for centre, bar in bars:
        along = [axis for axis in range(3) if bar[axis] > 0.15 + 1e-9]
        assert len(along) == 1                      # each bar runs along one axis
        axis = along[0]
        assert centre[axis] == 0
        for other in range(3):
            if other != axis:
                assert abs(abs(centre[other]) - size[other] / 2) < 1e-12   # sits on the edge


def test_thin_slab_gets_thinner_edges():
    bars = edge_bars([2.0, 3.0, 0.2])
    assert all(min(bar) <= 0.2 / 4 + 1e-12 for _, bar in bars)


def test_node_text_uses_scene_numbers():
    text = obstacle_look({"name": "building_0", "centre": [1, 2, 15], "size": [10, 12, 30], "yaw": 0.5})
    assert text.startswith("DEF LOOK_BUILDING_0 Pose")
    assert "translation 1.0000 2.0000 15.0000" in text
    assert "rotation 0 0 1 0.500000" in text
    assert text.count("Box {") == 13
    assert "Solid" not in text                       # picture only: nothing that collides
    assert obstacle_colour("balcony_0") != obstacle_colour("building_3")
