"""Unit tests untuk LineExtractor (tanpa ROS 2 / kamera fisik)."""

import numpy as np

from agv_perception.core.line_extractor import LineExtractor


def test_detects_centered_black_line():
    frame = np.full((240, 320, 3), 255, dtype=np.uint8)
    frame[:, 145:175] = 0  # Garis hitam tepat di tengah X=160

    extractor = LineExtractor()
    res = extractor.detect(frame)
    assert res.detected is True
    assert abs(res.normalized_error) < 0.05


def test_detects_right_offset_line():
    frame = np.full((240, 320, 3), 255, dtype=np.uint8)
    frame[:, 220:245] = 0  # Garis di sisi kanan ROI

    extractor = LineExtractor()
    res = extractor.detect(frame)
    assert res.detected is True
    assert res.normalized_error > 0.5


def test_blank_white_frame_reports_no_line():
    frame = np.full((240, 320, 3), 255, dtype=np.uint8)
    extractor = LineExtractor()
    res = extractor.detect(frame)
    assert res.detected is False
