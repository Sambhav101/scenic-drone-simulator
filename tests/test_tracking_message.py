"""Round trip of the supervisor-to-drone message (drone/tracking_message.py)."""

from drone import tracking_message


def test_position_is_sent_only_while_visible():
    seen = tracking_message.decode(tracking_message.encode(12.3456, 1.0, True, (3.14159, -2.5), "/runs/run_000"))
    hidden = tracking_message.decode(tracking_message.encode(12.352, 1.008, False, (3.14159, -2.5), "/runs/run_000"))
    assert seen == {"sent": 12.346, "t": 1.0, "seen": True, "p": [3.1416, -2.5], "run_dir": "/runs/run_000"}
    assert hidden["seen"] is False and hidden["p"] is None


def test_anything_else_is_not_a_message():
    assert tracking_message.decode("{}") is None
    assert tracking_message.decode("") is None
    assert tracking_message.decode("[1, 2]") is None
