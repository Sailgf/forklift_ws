"""联合窗口必须默认打开两个显示项。"""
from ament_index_python.packages import get_package_share_path
import yaml


def test_display_topics():
    path = get_package_share_path('fusion_pkg') / 'rviz/combined.rviz'
    displays = yaml.safe_load(path.read_text())['Visualization Manager']['Displays']
    topics = {d['Topic']['Value'] for d in displays if d['Enabled'] and 'Topic' in d}
    assert topics == {'/scan', '/yolo/image'}
