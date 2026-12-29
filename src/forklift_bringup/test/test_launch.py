"""只解析启动文件，不打开真实硬件。"""
from ament_index_python.packages import get_package_share_path
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchContext


def test_launch_files():
    root = get_package_share_path('forklift_bringup') / 'launch'
    for name in ['camera', 'fusion']:
        source = PythonLaunchDescriptionSource(str(root / (name + '.launch.py')))
        assert source.get_launch_description(LaunchContext()).entities
