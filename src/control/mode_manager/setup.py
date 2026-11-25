from glob import glob

from setuptools import setup

package_name = 'mode_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team_seven',
    maintainer_email='todo@todo.todo',
    description='구간 판단과 명령 선택',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['mode_manager_node = mode_manager.node:main']},
)
