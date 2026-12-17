import json

import pytest

from analysis.fig_before_after import check_same_scene


def write_scene(folder, walk):
    folder.mkdir()
    (folder / "scene.json").write_text(json.dumps({"obstacles": [1], "walk": walk}))
    return folder


def test_same_scene_passes_and_a_different_walk_is_refused(tmp_path):
    first, same, other = (write_scene(tmp_path / n, w) for n, w in (("a", [1]), ("b", [1]), ("c", [2])))
    check_same_scene([first, same])
    with pytest.raises(ValueError, match="walk"):
        check_same_scene([first, other])
