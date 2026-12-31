"""香橙派 YOLO26n 节点。同步订阅 HP60C 的彩色、配准深度图，使用 NPU 检测。"""
import json
from queue import Empty, Queue
import signal
import threading
import time

from ament_index_python.packages import get_package_share_path
import cv2
import message_filters
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from camera_pkg.frame_rate import FrameRate
from camera_pkg.hp60c import measure
from camera_pkg.image_utils import from_image, to_image
from yolo_pkg.rknn_detector import Detector


def draw_distance(canvas, x, y, z):
    """十字标出采样中心，旁边显示与 /yolo/detections 一致的光轴深度。"""
    # 深度无效时保留十字，用双横线提示，避免把缺测误读为 0 米。
    value = '--' if z is None else f'{z:.2f} m'
    color = (110, 255, 145)
    font = cv2.FONT_HERSHEY_SIMPLEX
    (w, h), baseline = cv2.getTextSize(value, font, 0.55, 1)
    height, width = canvas.shape[:2]
    # 靠近右边缘时把文字放在十字左侧，避免遮住采样点。
    left = x + 9 if x + 9 + w + 4 < width else x - 9 - w
    bottom = max(h + 5, min(y + h // 2, height - baseline - 4))
    cv2.rectangle(canvas, (left - 4, bottom - h - 4),
                  (left + w + 4, bottom + baseline + 3), (24, 24, 24), -1)
    cv2.putText(canvas, value, (left, bottom), font, 0.55, color, 1, cv2.LINE_AA)
    cv2.drawMarker(canvas, (x, y), color, cv2.MARKER_CROSS, 13, 2)


class NpuYolo(Node):
    def __init__(self):
        super().__init__('yolo_node')
        # 只在启动时选模型。通过参数切换，不替换原来的通用模型文件。
        self.model_name = self.declare_parameter('model', 'yolo26n').value
        self.conf = self.declare_parameter('conf', 0.25).value
        if not 0 < self.conf < 1:
            raise ValueError('conf 必须在 0 和 1 之间')
        fps = self.declare_parameter('preview_fps', 10.0).value
        self.rate = FrameRate(fps)
        self.preview_enabled = fps > 0
        self.boxes = self.create_publisher(String, '/yolo/detections', 5)
        self.image = self.create_publisher(Image, '/yolo/image', 2)
        self.jpeg = self.create_publisher(CompressedImage, '/preview/yolo/compressed', 2)

        # 两张图由同一台相机采集，必须有完全相同的时间戳，不能给新目标配上旧深度。
        self.pending = Queue(maxsize=1)
        inputs = [message_filters.Subscriber(self, Image, '/camera/' + name, qos_profile=3)
                  for name in ('color', 'depth')]
        self.sync = message_filters.TimeSynchronizer(inputs, 5)
        self.sync.registerCallback(self.receive)

    def receive(self, color, depth):
        # 回调只配对。单独的推理线程忙时，用最新的一对替换等待中的旧帧。
        if color.header.frame_id != depth.header.frame_id:
            self.get_logger().warning('图像坐标系不同，跳过', throttle_duration_sec=5)
            return
        try:
            self.pending.get_nowait()
        except Empty:
            pass
        self.pending.put_nowait((color, depth))

    def process(self, model, color_msg, depth_msg):
        color = from_image(color_msg, 'bgr8')
        depth = from_image(depth_msg, '16UC1')
        if color.shape[:2] != depth.shape:
            raise ValueError('彩色与深度图尺寸不匹配')
        start = time.perf_counter()
        boxes = model.predict(color, self.conf)
        elapsed = (time.perf_counter() - start) * 1000
        # 只有订阅者需要图像时才画框。预览限速不会改变检测结果发布频率。
        preview = self.preview_enabled and self.jpeg.get_subscription_count() and self.rate.ready(start)
        canvas = color.copy() if preview or self.image.get_subscription_count() else None
        objects = []
        marks = []
        for x1, y1, x2, y2, score, cls in boxes:
            x, y, w, h = (x1+x2)/2, (y1+y2)/2, x2-x1, y2-y1
            z = measure(depth, int(x), int(y), min(5, int(min(w, h)/2)))
            label = model.labels[cls]
            objects.append({'label': label, 'confidence': round(score, 4),
                            'xywh_px': [round(v, 1) for v in (x, y, w, h)], 'z_m': z})
            if canvas is not None:
                marks.append((int(x), int(y), z))
                text = f'{label} {score:.2f}'
                cv2.rectangle(canvas, (int(x1), int(y1)), (int(x2), int(y2)), (40, 230, 100), 2)
                cv2.putText(canvas, text, (int(x1), max(18, int(y1)-5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 240, 255), 2)

        # 与 CPU 版本保持字段兼容，空画面也发送空列表。z_m 为光轴深度，单位米。
        header = color_msg.header
        data = {'stamp': {'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
                'frame_id': header.frame_id, 'center_z_m': measure(depth, 320, 240),
                'objects': objects, 'backend': 'rknn', 'model': self.model_name,
                'predict_ms': round(elapsed, 2)}
        self.boxes.publish(String(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))
        if canvas is None:
            return
        cv2.putText(canvas, f'RKNN {self.model_name}  {elapsed:.0f} ms  objects: {len(objects)}', (10, 465),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 240, 255), 2)
        # 最后统一绘制距离，防止后画的检测框覆盖前面目标的读数。
        for x, y, z in marks:
            draw_distance(canvas, x, y, z)
        if self.image.get_subscription_count():
            self.image.publish(to_image(canvas, 'bgr8', header))
        if preview:
            ok, buf = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                self.jpeg.publish(CompressedImage(header=header, format='bgr8; jpeg compressed bgr8',
                                                  data=buf.tobytes()))


def main():
    # RKNN Lite 可能将被 Ctrl+C 打断的推理报告为无输出。
    # 信号处理器只设置停止标志，等当前帧处理完成再销毁上下文。
    stop = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    node = NpuYolo()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    model = None

    def subscribe():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=subscribe, daemon=True)
    try:
        # 在主线程创建、调用、释放 RKNN 上下文。后台线程只接收消息。
        model = Detector(get_package_share_path('yolo_pkg') / 'models', name=node.model_name)
        thread.start()
        node.get_logger().info(f'RKNN {node.model_name} 已就绪，等待 HP60C 配对图像')
        while rclpy.ok() and not stop.is_set() and thread.is_alive():
            try:
                pair = node.pending.get(timeout=0.5)
            except Empty:
                continue
            node.process(model, *pair)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if thread.is_alive():
            thread.join()
        if model is not None:
            model.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
