"""启动 LD06 雷达和 RViz2。示例：./run.sh lidar port:=/dev/ttyUSB0"""

import launch
import launch_ros
from ament_index_python.packages import get_package_share_path


def generate_launch_description():
    """ros2 launch 调用这个函数，读取要执行的动作。"""
    # 第一步，声明命令行参数。没有传入 port 时使用默认串口。
    # 这里只声明参数。等 launch 运行时，LaunchConfiguration 才会取得实际值。
    action_declare_arg_port = launch.actions.DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
    )

    # 第二步，创建雷达节点的启动动作。此时还没有打开串口。
    # package 指定功能包，executable 对应 setup.py 中注册的可执行入口。
    # name 是启动后用 ros2 node list 看到的节点名，和入口名可以不同。
    action_node_ld06 = launch_ros.actions.Node(
        package='lidar_pkg',
        executable='ld06_node',
        name='ld06',
        # 字典的键是驱动节点的参数名，值取自上面声明的启动参数。
        parameters=[{'port': launch.substitutions.LaunchConfiguration('port')}],
        output='screen',  # 将节点日志输出到当前终端。
        on_exit=launch.actions.Shutdown(),  # 雷达进程退出时一起关闭 RViz2。
    )

    # 第三步，从安装目录查找显示配置，避免依赖运行命令时所在的目录。
    # arguments 传递程序命令行选项，等效于执行 rviz2 -d 配置文件路径。
    rviz_config = get_package_share_path('lidar_pkg') / 'rviz/ld06.rviz'
    action_node_rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', str(rviz_config)],
        output='screen',
        on_exit=launch.actions.Shutdown(),  # 关闭窗口时也让驱动退出，释放串口。
    )

    # 第四步，先声明参数，再使用参数。列表顺序不保证雷达先发出第一帧。
    launch_description = launch.LaunchDescription([
        action_declare_arg_port,
        action_node_ld06,
        action_node_rviz,
    ])
    return launch_description
