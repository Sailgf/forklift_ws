"""不依赖 NPU 的解码测试。构造一个已知网格，验证坐标、类别和去重。"""
import numpy as np
from yolo_pkg.rknn_detector import decode


def test_heads():
    outputs = []
    for s in (8, 16, 32):
        outputs.append(np.ones((1, 4, 480//s, 640//s), np.float32))
        outputs.append(np.full((1, 80, 480//s, 640//s), -20, np.float32))
    assert decode(outputs, 80, 0.25) == []
    # 步长 8，第 2 列、第 3 行（从零计），中心为 (20,28)。
    outputs[1][0, 5, 3, 2] = 4
    outputs[1][0, 5, 3, 3] = 3
    outputs[0][0, :, 3, 3] = [2, 1, 0, 1]
    boxes = decode(outputs[::-1], 80, 0.25)
    assert len(boxes) == 1
    assert boxes[0][:4] == (12., 20., 28., 36.)
    assert boxes[0][-1] == 5
    assert decode(outputs, 80, 0.99) == []
