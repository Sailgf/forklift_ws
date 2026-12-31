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
