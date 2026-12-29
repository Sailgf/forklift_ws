"""YOLO 节点使用和相机相同的 Python 虚拟环境。"""
from camera_pkg.runtime import run_vision


def yolo_main():
    run_vision('yolo_pkg.yolo_node')
