# TF2 实验：从相机看见的点到叉车坐标

在终端执行 `~/ros_learn/run.sh tf`。无需接硬件。通过 RViz2 关闭窗口或 Ctrl+C 停止。
此实验与实机启动分开，但沿用了相同的坐标系名称。参数是教学假设，实车运行前应停止实验，避免和真实外参冲突。

## 1. 看懂坐标树

```text
base_link                       车体参考原点
├── base_laser                  雷达
└── camera_link                 相机外壳参考点
    └── camera_color_optical_frame   彩色相机光心
```

每个子系的位姿相对于它的直接父系。红、绿、蓝分别代表 X、Y、Z。车体的三轴朝前、左、上；光学系的三轴朝右、下、前。网格每格 0.25 米。黄色球是模拟空间点，不是 YOLO 实测结果。

展开左侧 TF → Tree → base_link 可逐层查看。按住左键旋转，中键平移，滚轮缩放。两个相机坐标系只相距 10 厘米，名称可能重叠，可放大或关闭 Show Names 并在 Frames 中查看。尝试把 Global Options → Fixed Frame 改成 base_laser，此时整幅场景都会改用雷达原点表示。

## 2. 读代码，手算一遍

[static_tf_node.py](forklift_description/static_tf_node.py) 先生成 TransformStamped，再批量发送给 StaticTransformBroadcaster。/tf_static 只需发送一次，广播器保持在线。[tf_listener.py](forklift_description/tf_listener.py) 调用 lookup_transform(目标系, 源系, 时间)，再用 do_transform_point 把模拟点转过去，按 1 Hz 发布 /tf_demo/point。

默认光学系下的点为 (0, 0, 1.50) 米。转到外壳坐标系，光轴向前，算上光心前移的 0.10 米，得到 (1.60, 0, 0)。再加外壳相对车体的位置 (0.25, 0.15, 0.90)，得到 (1.85, 0.15, 0.90)。雷达轴和车体平行，减去雷达位置 (0.45, 0, 0.25)，得到 (1.40, 0.15, 0.65)。

## 3. 另开终端做实验

```bash
source ~/ros_learn/forklift_ws/install/setup.bash
ros2 topic echo /tf_static --qos-durability transient_local --once
ros2 topic echo /tf_demo/point --once
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
```

tf2_echo 输出的是光心的位姿，不是黄球的位置。按 Ctrl+C 停止查询。若刚启动时节点还没被发现，等几秒再试。

```bash
# 只改变输出坐标系：黄球在世界中的位置不变，消息的坐标数值改变。
ros2 param set /tf_listener target_frame base_laser
ros2 topic echo /tf_demo/point --once
# 切回车体坐标系，在相机光学系中把点向右移动 20 厘米。
ros2 param set /tf_listener target_frame base_link
ros2 param set /tf_listener point_xyz "[0.2, 0.0, 1.5]"
ros2 topic echo /tf_demo/point --once
```

预期车体系 Y 从 +0.15 变成 -0.05 米。监听节点每秒更新，改参数后等一秒再观察。重启恢复默认值。修改固定安装关系请编辑 [demo.yaml](config/demo.yaml)，再重新启动。姿态顺序为 roll、pitch、yaw，输入单位为度。

## 4. 单独运行

先停止一键启动。每个终端先执行 `source ~/ros_learn/forklift_ws/install/setup.bash`。分别运行下列三条命令，先启动监听器可以看到等待变换的提示。

```bash
ros2 run forklift_description tf_listener
ros2 run forklift_description static_tf_node
rviz2 -d "$(ros2 pkg prefix --share forklift_description)/rviz/tf_demo.rviz"
```

单独运行使用代码中的默认值。使用 YAML 和两个节点、不开窗口时执行 `ros2 launch forklift_description tf_demo.launch.py rviz:=false`。

## 5. 构建与测试

```bash
cd ~/ros_learn/forklift_ws
colcon build --symlink-install --packages-select forklift_description
colcon test --packages-select forklift_description --return-code-on-test-failure
colcon test-result --verbose
```
