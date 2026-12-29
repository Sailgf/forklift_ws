"""等到 YOLO 真的发出图像后再启动 RViz2，避免启动时图像话题尚未出现。"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_path
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_yolo_image')
    ready = False

    def received(msg):
        nonlocal ready
        ready = bool(msg.width and msg.height and msg.data)

    node.create_subscription(Image, '/yolo/image', received, 1)
    node.get_logger().info('正在等待第一帧 /yolo/image，模型加载需要几秒钟')
    start = time.monotonic()
    try:
        while rclpy.ok() and not ready:
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.monotonic() - start > 45 and not ready:
                node.get_logger().error('45 秒未收到检测图，请检查相机和 YOLO 节点日志')
                return 1
        if not rclpy.ok():
            return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    # 替换当前进程，launch 仍能在关闭窗口时一起停止各传感器。
    # VMware 的虚拟显卡驱动可能在绘制图像时崩溃，仅为本窗口启用软件渲染。
    vendor = Path("/sys/class/dmi/id/sys_vendor")
    if vendor.is_file() and "VMware" in vendor.read_text():
        os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
        os.environ.setdefault("LP_NUM_THREADS", "2")
    config = get_package_share_path('fusion_pkg') / 'rviz/combined.rviz'
    os.execlp('rviz2', 'rviz2', '-d', str(config), '--ros-args', '-r', '__node:=combined_rviz')


if __name__ == '__main__':
    raise SystemExit(main())
