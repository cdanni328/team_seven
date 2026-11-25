from glob import glob

from setuptools import setup

package_name = 'lane_scan_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team_seven',
    maintainer_email='todo@todo.todo',
    description='카메라 차선을 LiDAR 스캔의 가상 벽으로 합침 (SLAM 입력용)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['lane_scan_fusion_node = lane_scan_fusion.node:main']},
)
