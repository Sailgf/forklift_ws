"""colcon 构建时读取此文件，注册 Python 模块、资源和命令行入口。"""
from glob import glob
from setuptools import setup

package_name = 'yolo_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # ament 索引用标记文件查找本包。运行时通过包名查找资源，不依赖当前目录。
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*.pt') + glob('models/*.rknn') + glob('models/*.json')),
    ],
    install_requires=['setuptools'],
    tests_require=["pytest"],  # colcon test 使用 pytest 发现 test/ 下的测试函数
    zip_safe=False,
    maintainer='liusir',
    maintainer_email='liusir@localhost.local',
    description='YOLO 目标检测与深度测距',
    license='TODO: License declaration',
    # 左侧是 ros2 run 使用的命令，右侧为 包.模块:函数。纯启动包不注册节点。
    entry_points={'console_scripts': ['yolo_node = yolo_pkg.runtime:yolo_main', 'rknn_node = yolo_pkg.runtime:rknn_main']},
)
