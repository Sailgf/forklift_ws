"""colcon 构建时读取此文件，注册 Python 模块、资源和命令行入口。"""
from glob import glob
from setuptools import setup

package_name = 'forklift_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # ament 索引用标记文件查找本包。运行时通过包名查找资源，不依赖当前目录。
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=["pytest"],  # colcon test 使用 pytest 发现 test/ 下的测试函数
    zip_safe=False,
    maintainer='liusir',
    maintainer_email='liusir@localhost.local',
    description='叉车 TF2 静态变换与坐标查询教学',
    license='TODO: License declaration',
    # 左侧是 ros2 run 使用的命令，右侧为 包.模块:函数。纯启动包不注册节点。
    entry_points={'console_scripts': [
        'static_tf_node = forklift_description.static_tf_node:main',
        'tf_listener = forklift_description.tf_listener:main',
    ]},
)
