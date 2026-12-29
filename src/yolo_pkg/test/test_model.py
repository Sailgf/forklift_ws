"""确认构建后可以通过包索引找到模型，防止在运行时意外下载。"""
from ament_index_python.packages import get_package_share_path


def test_installed_weights():
    weights = get_package_share_path('yolo_pkg') / 'models/yolo26n.pt'
    assert weights.is_file() and weights.stat().st_size > 1000000
