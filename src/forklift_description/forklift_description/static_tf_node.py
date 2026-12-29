"""第一课：把固定安装的雷达、相机相对车体的位置发布到 /tf_static。"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


def make_transform(parent, child, pose, stamp):
    """描述子坐标系在父坐标系中的位姿。它能把子系中的点变换到父系。"""
    if len(pose) != 6 or not all(math.isfinite(v) for v in pose):
        raise ValueError(f'{child} 需要 6 个有限数值：x y z roll pitch yaw')
    msg = TransformStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = parent
    msg.child_frame_id = child

    # 平移是子坐标系原点在父系中的坐标，按父系的轴量取，单位为米。
    t = msg.transform.translation
    t.x, t.y, t.z = map(float, pose[:3])

    # 用户读写角度更方便，三角函数使用弧度。四元数公式用到半角。
    # 绕固定轴依次滚转 X、俯仰 Y、偏航 Z，对应 R = Rz * Ry * Rx。
    roll, pitch, yaw = [math.radians(v) / 2 for v in pose[3:]]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    q = msg.transform.rotation
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    q.w = cr * cp * cy + sr * sp * sy
    return msg


class StaticTFNode(Node):
    def __init__(self):
        super().__init__('static_tf_node')
        # 每个子坐标系只有一个父坐标系。以下默认值让 ros2 run 也可独立使用。
        # 用 launch 启动时，config/demo.yaml 会覆盖同名参数。
        edges = [
            ('base_link', 'base_laser', 'laser_pose', [0.45, 0., 0.25, 0., 0., 0.]),
            ('base_link', 'camera_link', 'camera_pose', [0.25, 0.15, 0.90, 0., 0., 0.]),
            ('camera_link', 'camera_color_optical_frame', 'optical_pose',
             [0.10, 0., 0., -90., 0., -90.]),
        ]
        transforms = []
        stamp = self.get_clock().now().to_msg()
        self.get_logger().warning('当前为 TF2 教学示例，安装位置未经实车标定。')
        for parent, child, name, default in edges:
            pose = self.declare_parameter(name, default).value
            transforms.append(make_transform(parent, child, pose, stamp))
            self.get_logger().info(f'{parent} → {child}  {list(pose)}')

        # 固定安装关系只需发送一次。静态广播器使用 transient local，
        # 节点保持运行时，后启动的监听者也能拿到之前发布的静态变换。
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(transforms)


def main():
    rclpy.init()
    node = StaticTFNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
