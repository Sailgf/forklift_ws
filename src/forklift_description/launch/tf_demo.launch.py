"""启动 TF2 教学示例。运行 ./run.sh tf 即可，无需连接真实传感器。"""

from pathlib import Path

import launch
import launch_ros
from ament_index_python.packages import get_package_share_path


def generate_launch_description():
    # 第一步，声明窗口开关。使用 ./run.sh tf rviz:=false 可只观察终端输出。
    action_declare_arg_rviz = launch.actions.DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='是否打开教学窗口',
    )

    # 第二步，定位安装目录下的参数文件和显示配置。
    # 两个节点共用一份 YAML，各自读取与自己节点名对应的 ros__parameters。
    share = get_package_share_path('forklift_description')
    config = str(share / 'config/demo.yaml')
    rviz_config = str(share / 'rviz/tf_demo.rviz')

    # 第三步，广播车体、雷达和相机之间的固定变换。
    # 安装位置来自教学参数。连接实车前需要测量和验证这些数值。
    action_node_static_tf = launch_ros.actions.Node(
        package='forklift_description',
        executable='static_tf_node',
        parameters=[config],
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # 第四步，监听 TF，查询坐标关系并将模拟点转换到目标坐标系。
    # 监听节点用定时器重复查询，刚启动时尚未收到变换也可以继续等待。
    action_node_tf_listener = launch_ros.actions.Node(
        package='forklift_description',
        executable='tf_listener',
        parameters=[config],
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # 第五步，准备教学窗口。VMware 中只为 RViz2 启用软件渲染，
    # 减少虚拟显卡引起的显示问题。其他环境沿用原来的图形设置。
    vendor = Path('/sys/class/dmi/id/sys_vendor')
    env = {}
    if vendor.is_file() and 'VMware' in vendor.read_text():
        env = {'LIBGL_ALWAYS_SOFTWARE': '1', 'LP_NUM_THREADS': '2'}

    action_node_rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='tf_demo_rviz',
        arguments=['-d', rviz_config],
        additional_env=env,
        condition=launch.conditions.IfCondition(
            launch.substitutions.LaunchConfiguration('rviz')
        ),
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # 第六步，组合并返回启动描述。任一已启动的进程退出时，
    # 它的 on_exit 会通知 launch 关闭本次启动的其余进程。
    launch_description = launch.LaunchDescription([
        action_declare_arg_rviz,
        action_node_static_tf,
        action_node_tf_listener,
        action_node_rviz,
    ])
    return launch_description
