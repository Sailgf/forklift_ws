import pytest
from camera_pkg.frame_rate import FrameRate


@pytest.mark.parametrize('fps,expected', [(0, 300), (10, 100), (30, 300)])
def test_jitter(fps, expected):
    gate = FrameRate(fps)
    assert sum(gate.ready(i / 30 + (i % 2) * 0.002) for i in range(300)) == expected


def test_pause():
    gate = FrameRate(10)
    assert gate.ready(0)
    assert gate.ready(10)
    assert not gate.ready(10.001)
