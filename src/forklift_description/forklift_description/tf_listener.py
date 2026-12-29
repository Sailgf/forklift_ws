"""第二课：从 TF 树查询坐标变换，把一个模拟目标点转到车体坐标系。"""
import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


class PointListener(Node):
    def __init__(self):
        super().__init__('tf_listener')
        self.declare_parameter('source_frame', 'camera_color_optical_frame')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('point_xyz', [0., 0., 1.5])

        # Listener 订阅 /tf 和 /tf_static，把变换存进 Buffer。
        # 保存这两个对象，节点运行期间需要持续接收变换。
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PointStamped, '/tf_demo/point', 5)
        # 不在构造函数中等待数据。先让 spin 处理订阅，再每秒演示一次查询。
        self.timer = self.create_timer(1.0, self.convert_point)

    def convert_point(self):
        # 每次重新读参数，方便用 ros2 param set 在线修改测试点和目标坐标系。
        source = self.get_parameter('source_frame').value
        target = self.get_parameter('target_frame').value
        xyz = self.get_parameter('point_xyz').value
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            self.get_logger().error('point_xyz 应包含三个有限浮点数', throttle_duration_sec=5)
            return
        try:
            # 顺序很重要：先写要转到哪里，再写点原来在哪里。
            # Time() 表示使用最新可用变换。对有时间戳的真实观测应查询采集时刻。
            # TF2 会自动沿树组合多段变换，也能反向查询，不用手动求逆矩阵。
            transform = self.buffer.lookup_transform(target, source, Time())
        except TransformException as error:
            self.get_logger().warning(f'等待 {source} 到 {target} 的变换：{error}',
                                      throttle_duration_sec=5)
            return

        point = PointStamped()
        point.header.frame_id = source
        point.point.x, point.point.y, point.point.z = xyz
        # 对空间点同时应用旋转和平移：p_target = R * p_source + t。
        result = do_transform_point(point, transform)
        result.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(result)
        p = result.point
        self.get_logger().info(
            f'{source} {list(xyz)} → {target} ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m',
            throttle_duration_sec=3)


def main():
    rclpy.init()
    node = PointListener()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
