#!/usr/bin/env bash
# 从任意目录启动。先加载 Jazzy，再加载本工作空间，ROS 才能找到自己的包。
set -eo pipefail
ws="$(dirname "$(readlink -f "$0")")"
source /opt/ros/jazzy/setup.bash
if [[ ! -f "$ws/install/local_setup.bash" ]]; then
    echo "首次运行，正在构建工作空间…"
    (cd "$ws" && PATH="$HOME/.local/bin:$PATH" colcon build --symlink-install --executor sequential)
fi
source "$ws/install/local_setup.bash"
# exec 让 Ctrl+C 直接送到 ros2，避免留下占用串口或摄像头的进程。
mode=${1:-fusion}
if [[ "$mode" == *:=* ]]; then mode=fusion; elif (($#)); then shift; fi
case "$mode" in
    tf) exec ros2 launch forklift_description tf_demo.launch.py "$@" ;;
    fusion) exec ros2 launch forklift_bringup fusion.launch.py "$@" ;;
    camera) exec ros2 launch forklift_bringup camera.launch.py "$@" ;;
    lidar)  exec ros2 launch lidar_pkg lidar.launch.py "$@" ;;
    camera_node) exec ros2 run camera_pkg camera_node "$@" ;;
    yolo_node) exec ros2 run yolo_pkg yolo_node "$@" ;;
    ld06_node) exec ros2 run lidar_pkg ld06_node "$@" ;;
    *) echo "用法：$0 [tf|fusion|camera|lidar|camera_node|yolo_node|ld06_node] [参数]" >&2; exit 2 ;;
esac
