"""第一课：采集 HP60C 复合帧，向 ROS 2 发布同步的彩色图和深度图。"""
import time
import site
site.addsitedir("/usr/lib/python3/dist-packages")  # 补充系统安装的 ROS 依赖
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from camera_pkg.white_balance import WhiteBalance
from camera_pkg.frame_rate import FrameRate
from camera_pkg.hp60c import DEPTH_BYTES, DepthRegistration
from camera_pkg.image_utils import to_image


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        # 参数可以从命令行覆盖，不需要修改代码。0 对应 /dev/video0。
        self.index = self.declare_parameter('device', 0).value
        # 保持 USB 连续读取。原工程默认不限速，板端可限制无线传图频率。
        fps = self.declare_parameter('publish_fps', 0.0).value
        # 传感器固定以 30 Hz 请求采集。目标为 30 或更高时不做二次限流。
        self.rate = FrameRate(0.0 if 30 <= fps < float('inf') else fps)
        # create_publisher 的三个参数是消息类型、话题名、队列深度。
        # 图像很大，只保留最近两帧，避免处理变慢时积压大量旧数据。
        self.color_pub = self.create_publisher(Image, '/camera/color', 2)
        # 白平衡只在启动时选择。关闭时不创建额外发布者，也不增加校正开销。
        enabled = self.declare_parameter('white_balance', False).value
        self.wb = WhiteBalance() if enabled else None
        if enabled:
            self.corrected_pub = self.create_publisher(Image, '/camera/color_corrected', 2)
        self.get_logger().info(f'软件白平衡 {"开启" if enabled else "关闭"}，原图保留在 /camera/color')
        self.depth_pub = self.create_publisher(Image, '/camera/depth', 2)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 2)
        self.registration = None
        self.bad_frames = 0
        self.cap = None

    def start(self):
        self.cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'无法打开 /dev/video{self.index}，请检查 USB 和设备占用')
        # 640×642 是 USB 传输规格。关闭自动转色，才能拿到 JPEG 后面的深度数据。
        settings = [(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')),
                    (cv2.CAP_PROP_FRAME_WIDTH, 640), (cv2.CAP_PROP_FRAME_HEIGHT, 642),
                    (cv2.CAP_PROP_CONVERT_RGB, 0)]
        for key, value in settings:
            if not self.cap.set(key, value):
                raise RuntimeError('相机不支持 HP60C 复合帧模式')
        # spin 会调度定时器回调。这里是请求频率，实际频率受相机和 CPU 限制。
        self.timer = self.create_timer(1 / 30, self.publish_frame)

    def decode(self, packet):
        # 跳过设备头。从尾部按固定长度定位深度区，避免误认 JPEG 内部的结束标志。
        offset = len(packet) - DEPTH_BYTES - 512
        if (offset <= 2560 or not packet.startswith(b'\xff\xd8\xff', 2560)
                or packet[offset-2:offset] != b'\xff\xd9'):
            return None
        jpeg = np.frombuffer(packet, np.uint8, count=offset-2560, offset=2560)
        color = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
        if color is None or color.shape[:2] != (480, 640):
            return None
        if self.registration is None:
            # 仅第一帧读取标定参数。复用独立版算法，将深度投影到彩色像素坐标。
            self.registration = DepthRegistration(packet[:128])
            self.info = self.camera_info()
        depth = self.registration.align(packet, offset)
        # 16UC1 每个像素存一个无符号 16 位整数，单位毫米，无有效回波记为 0。
        valid = np.isfinite(depth) & (depth > 0) & (depth <= 65535)
        depth_mm = np.where(valid, np.rint(depth), 0).astype('<u2')
        return cv2.flip(color, 0), depth_mm

    def camera_info(self):
        # K 是彩色相机内参，P 是投影矩阵。帧头解析未提供经验证的畸变系数。
        fx, fy, cx, cy = map(float, (self.registration.fx, self.registration.fy,
                                     self.registration.cx, self.registration.cy))
        info = CameraInfo(width=640, height=480)
        info.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]
        return info

    def publish_frame(self):
        ok, raw = self.cap.read()
        # 这是主机收到帧的时刻。所有图像共用同一时间戳，方便订阅端精确配对。
        stamp = self.get_clock().now().to_msg()
        # 仅跳过解码和发布，避免停读相机后在缓冲区积压旧帧。
        now = time.monotonic()
        if ok and not self.rate.ready(now):
            return
        pair = self.decode(raw.tobytes()) if ok else None
        if pair is None:
            self.bad_frames += 1
            if self.bad_frames >= 30:
                raise RuntimeError('连续 30 帧无法解码，请检查 HP60C 连接与设备编号')
            return
        self.bad_frames = 0
        color, depth = pair
        header = Header(stamp=stamp, frame_id='camera_color_optical_frame')
        self.info.header = header
        self.color_pub.publish(to_image(color, 'bgr8', header))
        # 两路彩色图共享采集时间戳与光学坐标系，均可与同一张深度图配对。
        if self.wb is not None:
            corrected = self.wb.apply(color)
            self.corrected_pub.publish(to_image(corrected, 'bgr8', header))
        self.depth_pub.publish(to_image(depth, '16UC1', header))
        self.info_pub.publish(self.info)


def main():
    rclpy.init()
    node = CameraNode()
    try:
        node.start()
        rclpy.spin(node)  # 持续处理回调，直到 Ctrl+C 或 launch 请求关闭
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
