"""板端仅安装 RKNN 权重，电脑端同时保留 PyTorch 权重。"""
from ament_index_python.packages import get_package_share_path
import json


def test_installed_weights():
    models = get_package_share_path('yolo_pkg') / 'models'
    assert (models / 'yolo26n.rknn').stat().st_size > 1000000
    assert len(json.loads((models / 'yolo26n.json').read_text())) == 80
    weights = models / 'yolo26n.pt'
    if weights.exists():
        assert weights.stat().st_size > 1000000


def test_rack_weights():
    """从 ROS 安装目录核对实际可用的立架模型和单类标签。"""
    models = get_package_share_path('yolo_pkg') / 'models'
    assert (models / 'rack_frame_v1.rknn').stat().st_size > 1000000
    assert json.loads((models / 'rack_frame_v1.json').read_text()) == ['rack_frame']
