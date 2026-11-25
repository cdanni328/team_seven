from glob import glob

from setuptools import setup

package_name = 'lane_follower'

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
    description='차선 구간 Pure Pursuit',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['lane_follower_node = lane_follower.node:main']},
)
