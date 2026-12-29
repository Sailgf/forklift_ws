"""相机、YOLO 和 LD06 共用一个 RViz2 窗口。可从下方的主入口开始阅读。"""

import os
from pathlib import Path

import launch
import launch_ros
from ament_index_python.packages import get_package_share_path


def start_lidar(context, previous=None):
    """在启动过程中检查串口，返回当前要执行的动作列表。"""
    # context 保存本次启动的参数。这里要把串口名交给操作系统检查，
    # 所以用 perform 立即取出实际路径，例如 /dev/ttyUSB0。
    port = launch.substitutions.LaunchConfiguration('port').perform(context)

    # 第一步，检查串口是否存在，以及当前用户能否读写它。
    if not Path(port).is_char_device():
        status = f'等待雷达串口 {port}，请连接 CP2102'
    elif not os.access(port, os.R_OK | os.W_OK):
        status = f'等待串口权限，请在终端执行 sudo setfacl -m u:$USER:rw {port}'
    else:
        # 串口就绪后只启动驱动。联合窗口由 rviz_ready 负责打开，
        # 若在这里引用整个 lidar.launch.py，就会多出一个雷达窗口。
        action_node_ld06 = launch_ros.actions.Node(
            package='lidar_pkg',
            executable='ld06_node',
            name='ld06',
            parameters=[{'port': port}],
            output='screen',
            on_exit=launch.actions.Shutdown(),
        )
        return [action_node_ld06]

    # 第二步，串口未就绪时安排两秒后重试。定时器只触发一次，
    # 如果下次仍未就绪，函数会再创建一个定时器。等待不阻塞相机启动。
    action_retry = launch.actions.OpaqueFunction(
        function=start_lidar,
        kwargs={'previous': status},
    )
    action_timer = launch.actions.TimerAction(
        period=2.0,
        actions=[action_retry],
    )

    # 记录上次的提示，只在等待原因变化时输出，避免终端每两秒重复刷屏。
    if status != previous:
        action_log = launch.actions.LogInfo(msg=status)
        return [action_log, action_timer]
    return [action_timer]


def generate_launch_description():
    """主入口。./run.sh 和 ./run.sh fusion 都会使用这个启动文件。"""
    # 第一步，声明雷达串口。相机编号和置信度参数由下面的子启动文件声明。
    action_declare_arg_port = launch.actions.DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
    )

    # 第二步，复用相机启动文件，启动 HP60C 和 YOLO。
    # 传入 rviz:=false，只关闭子启动文件中的相机专用窗口。
    camera_file = get_package_share_path('forklift_bringup') / 'launch/camera.launch.py'
    camera_source = launch.launch_description_sources.PythonLaunchDescriptionSource(
        str(camera_file)
    )
    action_include_camera = launch.actions.IncludeLaunchDescription(
        camera_source,
        launch_arguments={'rviz': 'false'}.items(),
    )

    # 第三步，传入函数本身，让 launch 在运行时提供 context 并调用它。
    # 这样才能读取命令行覆盖的 port，并根据当时的串口状态决定是否启动。
    action_check_lidar = launch.actions.OpaqueFunction(
        function=start_lidar,
    )

    # 第四步，进程启动不代表已经有图像。rviz_ready 收到第一帧有效的
    # /yolo/image 后会用 RViz2 替换自身。这里保留它自己设置的节点名。
    # 等待超时或关闭联合窗口时，Shutdown 会通知其他进程一起退出。
    action_node_rviz_ready = launch_ros.actions.Node(
        package='fusion_pkg',
        executable='rviz_ready',
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # 第五步，汇总启动动作。雷达是否连接不影响相机和 YOLO 先运行。
    launch_description = launch.LaunchDescription([
        action_declare_arg_port,
        action_include_camera,
        action_check_lidar,
        action_node_rviz_ready,
    ])
    return launch_description
