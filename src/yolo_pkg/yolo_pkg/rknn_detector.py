"""YOLO26n 的 RKNN 推理和网格解码。板端无需安装 torch 或 ultralytics。"""
import json
import cv2
import numpy as np


def decode(outputs, classes, conf, iou=0.7):
    """本工程的模型使用一对多检测头，输出三个尺度，每个尺度有距离和分类两组张量。"""
    if not 0 < conf < 1:
        raise ValueError('conf 必须在 0 和 1 之间')
    if outputs is None or len(outputs) != 6:
        raise RuntimeError('RKNN 输出异常，建议核对转换脚本和模型版本')
    # 用形状区分输出，避免依赖转换工具给出的顺序。
    shapes = {(1, c, 480//s, 640//s) for s in (8, 16, 32) for c in (4, classes)}
    # 四类模型的分类张量与距离张量同形，不能靠形状区分，拒绝静默覆盖。
    if len(shapes) != 6 or {a.shape for a in outputs} != shapes:
        raise ValueError(f'六个输出与类别数不匹配或形状有歧义：{[a.shape for a in outputs]}')
    maps = {a.shape: a[0] for a in outputs}
    candidates = []
    for stride in (8, 16, 32):
        h, w = 480 // stride, 640 // stride
        distances = maps[1, 4, h, w]
        logits = maps[1, classes, h, w]
        # 先在未归一化分数上筛选，再对少量候选框计算 sigmoid。
        best = logits.max(axis=0)
        rows, cols = np.where(best >= np.log(conf / (1 - conf)))
        if not len(rows):
            continue
        ids = logits[:, rows, cols].argmax(axis=0)
        scores = 1 / (1 + np.exp(-best[rows, cols]))
        # 每个网格中心到左、上、右、下边界的距离，单位为该层网格。
        left, top, right, bottom = distances[:, rows, cols]
        x, y = cols + 0.5, rows + 0.5
        corners = np.column_stack((x-left, y-top, x+right, y+bottom)) * stride
        candidates.append(np.column_stack((corners, scores, ids)))
    if not candidates:
        return []
    boxes = np.concatenate(candidates)
    keep = []
    # 同类间做非极大值抑制，保留不同类别重叠的检测结果。
    for label in np.unique(boxes[:, 5]):
        group = boxes[boxes[:, 5] == label]
        rect = group[:, :4].copy()
        rect[:, 2:] -= rect[:, :2]
        indices = cv2.dnn.NMSBoxes(rect.tolist(), group[:, 4].tolist(), 0., iou)
        for i in np.asarray(indices).flatten():
            x1, y1, x2, y2, score, cls = group[i]
            x1, x2 = np.clip([x1, x2], 0, 640)
            y1, y2 = np.clip([y1, y2], 0, 480)
            if x2 > x1 and y2 > y1:
                keep.append((float(x1), float(y1), float(x2), float(y2), float(score), int(cls)))
    return sorted(keep, key=lambda b: b[4], reverse=True)[:300]


class Detector:
    def __init__(self, models, mask=None, name='yolo26n'):
        # 同名权重与标签成对加载，不能在选错模型时静默回退到另一个模型。
        if name not in ('yolo26n', 'rack_frame_v1'):
            raise ValueError(f'未知模型 {name}')
        self.labels = json.loads((models / f'{name}.json').read_text())
        if not isinstance(self.labels, list) or (
                self.labels != ['rack_frame'] if name == 'rack_frame_v1' else len(self.labels) != 80):
            raise ValueError(f'{name} 的类别文件不匹配')
        from rknnlite.api import RKNNLite
        self.runtime = RKNNLite()
        if self.runtime.load_rknn(str(models / f'{name}.rknn')) != 0:
            self.close()
            raise RuntimeError('加载 RKNN 模型失败')
        if mask is None:
            mask = RKNNLite.NPU_CORE_0_1_2
        if self.runtime.init_runtime(core_mask=mask) != 0:
            self.close()
            raise RuntimeError('RK3588S NPU 初始化失败，请检查驱动和运行库')

    def infer_raw(self, color):
        """保留原始六张量供离线核验，实时检测也走相同的颜色转换。"""
        if color.shape != (480, 640, 3) or color.dtype != np.uint8:
            raise ValueError('模型需要 HP60C 640×480 BGR8 图像')
        # 尺寸与 HP60C 完全一致，无需缩放或补边。模型已内置除以 255。
        rgb = cv2.cvtColor(color, cv2.COLOR_BGR2RGB)
        return self.runtime.inference(inputs=[rgb[None]], data_format=['nhwc'])

    def predict(self, color, conf):
        outputs = self.infer_raw(color)
        return decode(outputs, len(self.labels), conf)

    def close(self):
        self.runtime.release()
