"""Small helpers shared by the test files."""


def make_box(name="box", centre=(0, 0, 0), size=(2, 2, 2), yaw=0.0):
    """A box in the format of drone/geometry.py (default: the cube [-1, 1]^3)."""
    return {"name": name, "centre": list(centre), "size": list(size), "yaw": yaw}
