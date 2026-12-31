"""启动 HP60C 和 YOLO，可选打开 RViz2。示例：./run.sh camera conf:=0.4"""

import launch
import launch_ros
from ament_index_python.packages import get_package_share_path


def generate_launch_description():
    # 第一步，分别声明相机编号、检测置信度阈值和窗口开关。
    # 例如 ./run.sh camera rviz:=false 会保留相机和检测节点，只关闭显示功能。
    action_declare_arg_device = launch.actions.DeclareLaunchArgument(
        'device',
        default_value='0',
    )
    action_declare_arg_conf = launch.actions.DeclareLaunchArgument(
        'conf',
        default_value='0.25',
    )
    action_declare_arg_rviz = launch.actions.DeclareLaunchArgument(
        'rviz',
        default_value='true',
    )

    # 第二步，启动参数从命令行读入时是文本。显式指定转换类型，
    # 使相机节点收到整数编号，YOLO 节点收到浮点数阈值。
    device = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.LaunchConfiguration('device'),
        value_type=int,
    )
    conf = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.LaunchConfiguration('conf'),
        value_type=float,
    )

    # 只重映射订阅端。相机始终保留原图，开启校正时额外发布一张同时间戳的图。
    wb_arg = launch.actions.DeclareLaunchArgument(
        'white_balance', default_value='false', choices=['true', 'false'])
    wb = launch.substitutions.LaunchConfiguration('white_balance')
    wb_enabled = launch_ros.parameter_descriptions.ParameterValue(wb, value_type=bool)
    color_input = launch.substitutions.IfElseSubstitution(
        wb, if_value='/camera/color_corrected', else_value='/camera/color')

    # 第三步，分别创建发布图像和处理图像的节点启动动作。
    # parameters 将取到的值交给节点中同名的 ROS 参数。
    action_node_camera = launch_ros.actions.Node(
        package='camera_pkg',
        executable='camera_node',
        name='camera_node',
        parameters=[{'device': device, 'white_balance': wb_enabled}],
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # YOLO 订阅 /camera/color 和 /camera/depth，等收到配对的图像才做推理。
    # 两个进程可以同时启动，不需要在这里等待模型加载完成。
    action_node_yolo = launch_ros.actions.Node(
        package='yolo_pkg',
        executable='yolo_node',
        name='yolo_node',
        remappings=[('/camera/color', color_input)],
        parameters=[{'conf': conf}],
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # 第四步，只有 rviz 为真才打开相机窗口。联合启动时由外层文件传入 false，
    # 这样相机和雷达可以共用一个窗口。关闭本窗口时会一起停止两个节点。
    rviz_config = get_package_share_path('forklift_bringup') / 'rviz/camera.rviz'
    action_node_rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='camera_rviz',
        arguments=['-d', str(rviz_config)],
        condition=launch.conditions.IfCondition(
            launch.substitutions.LaunchConfiguration('rviz')
        ),
        output='screen',
        on_exit=launch.actions.Shutdown(),
    )

    # 第五步，汇总启动动作。只有列入启动描述的动作才会交给 launch 执行。
    launch_description = launch.LaunchDescription([
        action_declare_arg_device,
        wb_arg,
        action_declare_arg_conf,
        action_declare_arg_rviz,
        action_node_camera,
        action_node_yolo,
        action_node_rviz,
    ])
    return launch_description
