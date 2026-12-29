"""HP60C MJPG 640×642 composite frames. Geometry and units:
https://github.com/jcfurey/hp60c_driver/blob/main/docs/FRAME_FORMAT.md
"""

import cv2
import numpy as np


WIDTH, HEIGHT = 640, 480
DEPTH_BYTES = WIDTH * HEIGHT * 2


class DepthRegistration:
    """将深度采样点对齐到正向彩色图，单位为毫米。"""

    def __init__(self, header):
        params = np.frombuffer(header, dtype="<f4", count=32)
        fx, fy, cx, cy = params[2:6]
        self.fx, self.fy, self.cx, self.cy = params[11:15]
        rotation = params[20:29].reshape(3, 3)
        self.translation = params[29:32]
        if (not np.isfinite(params[2:]).all()
                or min(fx, fy, self.fx, self.fy) <= 0
                or not np.allclose(rotation @ rotation.T, np.eye(3), atol=0.001)):
            raise ValueError("HP60C 相机标定参数无效")
        # 每个深度像素先反投影到单位深度平面，再用旋转矩阵转到彩色相机方向。
        v, u = np.indices((HEIGHT, WIDTH), dtype=np.float32)
        x, y = (u - cx) / fx, (v - cy) / fy
        self.rays = [a*x + b*y + c for a, b, c in rotation]

    def align(self, packet, offset):
        raw = np.frombuffer(packet, "<u2", WIDTH * HEIGHT, offset)
        z = cv2.rotate(raw.reshape(WIDTH, HEIGHT), cv2.ROTATE_90_CLOCKWISE)
        z = z.astype(np.float32) / 16  # 1/16 mm per count, zero means missing
        x, y, z_rgb = (ray * z + t for ray, t in zip(self.rays, self.translation))
        valid = (z > 0) & (z_rgb > 0)
        scale = np.divide(1, z_rgb, where=valid, out=np.zeros_like(z_rgb))
        u = np.rint(self.fx * x * scale + self.cx).astype(np.int32)
        v = np.rint(self.fy * y * scale + self.cy).astype(np.int32)
        valid &= (u >= 0) & (u < WIDTH) & (v >= 0) & (v < HEIGHT)
        # 多个深度点投到同一个彩色像素时，取离相机最近的表面。
        image = np.full((HEIGHT, WIDTH), np.inf, dtype=np.float32)
        np.minimum.at(image.ravel(), (v * WIDTH + u)[valid], z_rgb[valid])
        return image


def measure(image, x, y, radius=5):
    """计算目标中心邻域沿光轴的深度中位数，单位为米。有效点太少时返回 None。"""
    roi = image[max(0, y-radius):y+radius+1, max(0, x-radius):x+radius+1]
    values = roi[np.isfinite(roi) & (roi > 0)]
    if values.size < max(3, roi.size // 5):
        return None
    return float(np.median(values)) / 1000


def annotate(result, depth):
    """推理完成后标注深度，再由 YOLO 绘制类别与检测框。"""
    image = result.orig_img
    center = (WIDTH // 2, HEIGHT // 2)
    readings = []

    def mark(name, x, y, radius, color):
        metres = measure(depth, x, y, radius)
        value = "--" if metres is None else f"{metres:.2f} m"
        readings.append(f"{name} {value}")
        cv2.drawMarker(image, (x, y), color, cv2.MARKER_CROSS, 13, 2)
        label = f"Center Z: {value}" if name == "center" else value
        w, h = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)[0]
        left, bottom = (9, HEIGHT-12) if name == "center" else (
            min(x+9, WIDTH-w-6), max(h+6, min(y+6, HEIGHT-8)))
        cv2.rectangle(image, (left-4, bottom-h-5), (left+w+4, bottom+5), (24, 24, 24), -1)
        cv2.putText(image, label, (left, bottom), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, color, 1, cv2.LINE_AA)

    mark("center", *center, 5, (0, 235, 255))
    for box in result.boxes:
        x, y, w, h = box.xywh[0].tolist()
        radius = min(5, int(min(w, h) / 2))
        mark(result.names[int(box.cls.item())], int(x), int(y), radius, (110, 255, 145))
    return ", ".join(readings)
