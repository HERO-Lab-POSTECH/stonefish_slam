"""Stored detections are found by the image's own stamp, and only by it."""
import json

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("vision_msgs")

from stored_detections import Stored, polar_boxes  # noqa: E402

# Nanosecond stamps as a recording carries them; the index holds them as float64 seconds.
STAMPS = [(1797844403, 491824123), (1797844403, 519416571), (1797844403, 569513798), (1797844404, 7)]


@pytest.fixture
def stored(tmp_path):
    index, dets = tmp_path / "index.csv", tmp_path / "dets.jsonl"
    index.write_text("i,header_stamp,src_k\n" + "".join(
        f"{i},{sec + nsec * 1e-9:.9f},{i}\n" for i, (sec, nsec) in enumerate(STAMPS)))
    dets.write_text("".join(json.dumps({"i": i, "dets": [{"cls": i % 2, "score": 0.9, "xy": [[275.0, 150.0]]}] * i}) + "\n"
                            for i in range(len(STAMPS))))
    return Stored(index, dets)


def test_every_recorded_stamp_finds_its_own_record(stored):
    for i, (sec, nsec) in enumerate(STAMPS):
        assert len(stored.at(sec, nsec)) == i


def test_an_image_the_model_never_saw_has_no_record(stored):
    assert stored.at(1797844403, 505000000) is None     # between two images
    assert stored.at(1797844403, 491824123 + 2000) is None   # 2 us off: not the float64 rounding of that image
    assert stored.at(1797844500, 0) is None


def test_outline_on_the_sonar_axis_lands_on_the_centre_beam():
    rows = polar_boxes([{"cls": 1, "score": 0.8, "xy": [[275.0, 100.0], [275.0, 120.0]]}], 500, 512, 0.5, 40.0, 130.0)
    cls, score, x1, y1, x2, y2 = rows[0]
    assert (cls, score) == (1, 0.8)
    assert x1 == pytest.approx(255.5) and x2 == pytest.approx(255.5)
    assert y1 < y2          # the farther vertex (smaller fan row) is the smaller polar row
