"""验证雷达坐标方向以及无效点和多回波处理。"""
import math
from builtin_interfaces.msg import Time
from lidar_pkg.ld06_node import make_scan


def test_direction():
    msg = make_scan([(90, 2, 1), (90, 1, 7), (270, 3, 4), (0, 0, 0)], Time(), 0.1)
    assert msg.header.frame_id == 'base_laser'
    assert math.isnan(msg.ranges[0])
    assert msg.ranges[125] == 3
    assert msg.ranges[375] == 1
    assert msg.intensities[375] == 7
