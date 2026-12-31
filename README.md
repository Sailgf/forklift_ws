# 物流叉车感知 · ROS 2 Jazzy Python 工作空间

本项目能读取 HP60C 和 LD06，在一个 RViz2 窗口显示检测图与激光扫描。联合显示不做相机与雷达的空间配准，尚未计算货架位姿或控制底盘。YOLO 使用通用模型。

[香橙派 LD06 与 HP60C 部署指南](../deploy/orangepi/README.md) 包含板端启动、远程显示和话题检查。

[TF2 专题实验](src/forklift_description/README.md) 可执行 `./run.sh tf`，无需连接硬件。

## 第一课：运行和观察

在 Ubuntu 中连接相机与 CP2102。先关闭占用相同设备的独立版程序。

```bash
cd ~/ros_learn/forklift_ws
./run.sh                       # 相机 + YOLO + 雷达 + 一个 RViz2
```

关闭窗口或按 Ctrl+C 结束。相机未连接时可单独运行雷达。串口暂未连接时，联合启动会等待串口，并先显示图像。可在启动命令末尾追加 `device:=0 port:=/dev/ttyUSB0 conf:=0.4`。联合窗口等待 YOLO 首帧，超时 45 秒后退出。VMware 下联合窗口默认使用软件渲染，可能增加 CPU 占用。

| 启动范围 | 在工作空间根目录执行 |
|---|---|
| 相机、YOLO 和相机窗口 | `./run.sh camera` |
| 相机与 YOLO，不开窗口 | `./run.sh camera rviz:=false` |
| 雷达和雷达窗口 | `./run.sh lidar` |
| 只发布相机数据 | `./run.sh camera_node` |
| 只启动 YOLO 订阅者 | `./run.sh yolo_node` |
| 只发布雷达数据 | `./run.sh ld06_node` |

原有 sensors 下的 run.sh 保留作兼容入口。独立版在 [standalone](../standalone)，不需要 ROS 2。修改 ROS 代码请打开 src，独立版的相机算法和模型是独立副本。

## 第二课：工作空间与功能包

只在 src 中编辑功能包。build 是构建中间文件，install 放安装入口、资源和环境脚本，log 保存构建和测试日志。它们由 colcon 生成。每个 Python 包的外层目录有 package.xml、setup.py、setup.cfg、resource，内层同名目录是 Python 模块。

| 包 | 阅读入口 | 作用 |
|---|---|---|
| forklift_description | [静态广播与监听](src/forklift_description/README.md) | 教学模式下发布三条静态变换和 /tf_demo/point |
| camera_pkg | [camera_node.py](src/camera_pkg/camera_pkg/camera_node.py) | 采集复合帧，发布 /camera/color、/camera/depth 和 /camera/color/camera_info |
| yolo_pkg | [yolo_node.py](src/yolo_pkg/yolo_pkg/yolo_node.py) | 按时间戳同步两张图，发布 /yolo/image 和 /yolo/detections |
| lidar_pkg | [ld06_node.py](src/lidar_pkg/lidar_pkg/ld06_node.py) | 将串口数据整理成 LaserScan，发布到 /scan |
| fusion_pkg | [rviz_ready.py](src/fusion_pkg/fusion_pkg/rviz_ready.py) | 等待第一帧检测图，打开 [联合显示配置](src/fusion_pkg/rviz/combined.rviz) |
| forklift_bringup | [fusion.launch.py](src/forklift_bringup/launch/fusion.launch.py) | 复用相机 launch 并调度雷达和显示进程，本包没有常驻节点 |

以 [lidar_pkg/setup.py](src/lidar_pkg/setup.py) 为例，console_scripts 中的 `ld06_node = lidar_pkg.ld06_node:main` 表示运行 ld06_node 命令时调用 Python 模块的 main 函数。setup.cfg 决定脚本安装位置，resource 中的同名空文件让 ament 索引发现包；package.xml 声明 ROS 依赖。运行时的节点名是 /ld06，和命令名可以不同。

## 第三课：自己构建和启动

从新终端构建。若终端此前已经打开，先执行 `export PATH="$HOME/.local/bin:$PATH"`。不必激活虚拟环境。

```bash
cd ~/ros_learn/forklift_ws
source /opt/ros/jazzy/setup.bash
colcon list
colcon build --symlink-install --executor sequential
colcon test --executor sequential
colcon test-result --verbose
```

在另一个终端，加载工作空间再启动。每个新终端都要加载一次，run.sh 已自动处理。

```bash
source ~/ros_learn/forklift_ws/install/setup.bash
ros2 pkg executables lidar_pkg
ros2 run lidar_pkg ld06_node
```

在第三个终端运行以下命令。观察 /scan 是否有稳定的扫描频率，用 Ctrl+C 停止测频。

```bash
source ~/ros_learn/forklift_ws/install/setup.bash
ros2 node info /ld06
ros2 topic info /scan -v
ros2 topic hz /scan
```

停掉上面的雷达节点，再从以下命令中选择一条运行。不要让多个节点争用同一串口或相机。

```bash
ros2 launch lidar_pkg lidar.launch.py
ros2 launch forklift_bringup camera.launch.py
ros2 launch forklift_bringup fusion.launch.py
```

相机与 YOLO 也能在两个已加载工作空间的终端中分别运行 `ros2 run camera_pkg camera_node` 和 `ros2 run yolo_pkg yolo_node`。观察 `ros2 topic echo /yolo/detections --once --full-length`，目标深度无效时返回 null。查看 [同步订阅实验](../sensors/camera/ros2/README.md)。

## 第四课：修改代码后怎么验证

使用 --symlink-install 后，编辑已有 Python 节点通常只需重启节点。新增入口、资源、依赖或修改 setup.py 后需要重新构建并加载 install/setup.bash。只改雷达包时，可以在工作空间执行 `colcon build --symlink-install --packages-select lidar_pkg`。移动整个工作空间后应重新构建，避免沿用旧绝对路径。

本机使用 ~/venvs/ros_colcon 安装 colcon，命令链接在 ~/.local/bin/colcon。视觉入口 [runtime.py](src/camera_pkg/camera_pkg/runtime.py) 使用 ~/venvs/ros_learn 的 Python 3.12，再加载系统 ROS 依赖。模型在 src/yolo_pkg/models。移植到其他机器时需另行准备 ROS 2 Jazzy Desktop、pyserial 和视觉环境。功能包维护者邮箱和许可证为模板占位，公开发布前需自行确认。
