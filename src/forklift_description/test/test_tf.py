"""用简单的已知坐标验证 TF 的方向、旋转顺序和距离单位。"""
import pytest
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer
from forklift_description.static_tf_node import make_transform


def convert(buffer, target, source, xyz):
    p = PointStamped()
    p.header.frame_id = source
    p.point.x, p.point.y, p.point.z = map(float, xyz)
    q = do_transform_point(p, buffer.lookup_transform(target, source, Time())).point
    return q.x, q.y, q.z


def test_chain_and_inverse():
    # 不开硬件，直接往缓存放入三条静态边。正向和反向查询都应成立。
    buf = Buffer()
    for parent, child, pose in [
        ('base', 'laser', [.45, 0, .25, 0, 0, 0]),
        ('base', 'camera', [.25, .15, .90, 0, 0, 0]),
        ('camera', 'optical', [.10, 0, 0, -90, 0, -90]),
    ]:
        buf.set_transform_static(make_transform(parent, child, pose, Time().to_msg()), 'test')
    assert convert(buf, 'base', 'optical', [0, 0, 1.5]) == pytest.approx((1.85, .15, .90))
    assert convert(buf, 'laser', 'optical', [.2, .1, 1.5]) == pytest.approx((1.4, -.05, .55))
    assert convert(buf, 'optical', 'laser', [1.4, -.05, .55]) == pytest.approx((.2, .1, 1.5))


def test_bad_pose():
    with pytest.raises(ValueError):
        make_transform('base', 'laser', [0, 0, 0], Time().to_msg())
