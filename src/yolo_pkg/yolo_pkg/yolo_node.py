"""第二课：订阅配对图像，运行 YOLO，再发布带框图和检测数据。"""
import site
site.addsitedir('/usr/lib/python3/dist-packages')  # 在虚拟环境后补充系统 ROS 依赖
import json
from ament_index_python.packages import get_package_share_path

import message_filters
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

from camera_pkg.hp60c import annotate, measure
from camera_pkg.image_utils import from_image, to_image


class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_node')
        # 通过 ROS 包索引定位已安装的模型。YOLO 节点只读取话题，不会再次打开摄像头。
        weights = get_package_share_path('yolo_pkg') / 'models' / 'yolo26n.pt'
        self.model = YOLO(str(weights))
        self.conf = self.declare_parameter('conf', 0.25).value
        self.image_pub = self.create_publisher(Image, '/yolo/image', 2)
        self.data_pub = self.create_publisher(String, '/yolo/detections', 5)

        # Subscriber 封装了 ROS 订阅者。两条消息的到达顺序可能不同。
        # TimeSynchronizer 只匹配 header.stamp 完全相同的消息，避免给目标配上旧深度。
        self.color_sub = message_filters.Subscriber(self, Image, '/camera/color', qos_profile=2)
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/depth', qos_profile=2)
        self.sync = message_filters.TimeSynchronizer([self.color_sub, self.depth_sub], 5)
        self.sync.registerCallback(self.on_pair)
        self.get_logger().info('模型已加载，等待 /camera/color 和 /camera/depth 同步帧')

    def on_pair(self, color_msg, depth_msg):
        # 参数顺序和上面的订阅者列表一致。复制彩图，因为后面要在图上绘制标记。
        try:
            color = from_image(color_msg, 'bgr8').copy()
            depth = from_image(depth_msg, '16UC1')
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5)
            return
        if color.shape[:2] != depth.shape or color_msg.header.frame_id != depth_msg.header.frame_id:
            self.get_logger().warning('彩图和深度图的尺寸或坐标系不同，跳过本帧', throttle_duration_sec=5)
            return

        # 一次只推理一张图，所以取结果列表中的第 0 项。CPU 比相机慢时允许丢弃旧帧。
        result = self.model.predict(color, device='cpu', conf=self.conf, verbose=False)[0]
        objects = []
        for box in result.boxes:
            # xywh 给出框中心、宽、高，单位为像素。类别编号通过 names 转成文字。
            x, y, w, h = box.xywh[0].tolist()
            radius = min(5, int(min(w, h) / 2))
            # 在框中心附近取有效深度中位数。没有足够有效点时返回 None，JSON 中为 null。
            z = measure(depth, int(x), int(y), radius)
            objects.append({
                'label': result.names[int(box.cls.item())],
                'confidence': round(box.conf.item(), 4),
                'xywh_px': [round(v, 1) for v in (x, y, w, h)],
                'z_m': z,
            })


        # 没有检测到物体时也发空列表，这样订阅者能区分“画面为空”和“节点停止”。
        header = color_msg.header
        data = {
            'stamp': {'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
            'frame_id': header.frame_id,
            'center_z_m': measure(depth, color_msg.width // 2, color_msg.height // 2),
            'objects': objects,
        }
        self.data_pub.publish(String(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))

        # 先画距离十字，再由 YOLO 画框和类别。沿用输入时间戳，便于回溯原始帧。
        annotate(result, depth)
        self.image_pub.publish(to_image(result.plot(), 'bgr8', header))


def main():
    rclpy.init()
    node = YoloNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
