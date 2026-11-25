from glob import glob

from setuptools import setup

package_name = 'lap_planner'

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
    description='1바퀴 학습 → 2·3바퀴 반복 주행 (경로 기록, SLSQP 최적화, Pure Pursuit)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['lap_planner_node = lap_planner.node:main']},
)
