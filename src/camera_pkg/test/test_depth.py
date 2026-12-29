"""不连接相机也可以验证 ROS 图像转换、无效深度与单位换算。"""
import numpy as np
from std_msgs.msg import Header
from camera_pkg.hp60c import measure
from camera_pkg.image_utils import to_image, from_image


def test_depth_roundtrip():
    # 将已知毫米值发布为同样格式的消息，再按订阅端的方式还原。
    a = np.full((12, 12), 1250, dtype=np.uint16)
    msg = to_image(a, '16UC1', Header(frame_id='camera_color_optical_frame'))
    assert msg.step == 24
    restored = from_image(msg, '16UC1')
    assert measure(restored, 6, 6) == 1.25


def test_missing_depth():
    assert measure(np.zeros((12, 12)), 6, 6) is None
