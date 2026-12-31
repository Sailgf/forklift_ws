"""YOLO 节点使用和相机相同的 Python 虚拟环境。"""
from camera_pkg.runtime import run_vision


def yolo_main():
    run_vision('yolo_pkg.yolo_node')


def rknn_main():
    """只在板端使用独立的 RKNN Lite 环境，保留 ROS 的模块查找路径。"""
    import os
    from pathlib import Path
    import sys
    python = Path.home() / 'venvs/ros_rknn/bin/python'
    if not python.is_file():
        raise SystemExit(f'找不到 RKNN 环境：{python}')
    os.execv(python, [str(python), '-m', 'yolo_pkg.rknn_node', *sys.argv[1:]])
