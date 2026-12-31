"""让 ROS 2 的命令行入口使用已有的视觉环境，避免给系统 Python 安装 torch。"""
import os
from pathlib import Path
import sys


def run_vision(module):
    # console_scripts 的解释器由构建工具决定。用 exec 替换当前进程，
    # 保留 ROS 的 PYTHONPATH、话题重映射参数和进程号，Ctrl+C 仍能正常退出。
    python = Path.home() / 'venvs/ros_learn/bin/python'
    if not python.is_file():
        raise SystemExit(f'找不到视觉环境：{python}')
    os.execv(python, [str(python), '-m', module, *sys.argv[1:]])


def camera_main():
    # 电脑沿用原来的视觉环境。香橙派单独采集时只需系统 OpenCV 和 NumPy。
    if (Path.home() / 'venvs/ros_learn/bin/python').is_file():
        run_vision('camera_pkg.camera_node')
    else:
        from camera_pkg.camera_node import main
        main()
