from glob import glob

from setuptools import setup

package_name = 'course_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team_seven',
    maintainer_email='todo@todo.todo',
    description='간이 시뮬레이터 (공지 트랙 모양)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['course_sim_node = course_sim.sim_node:main']},
)
